#include "iop.hpp"
#include "kernel.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <vector>

#if defined(__linux__) || defined(__APPLE__)
#include <csignal>
#include <sys/mman.h>
#include <unistd.h>
#define PS2_IOP_PROTECT_OK 1
#endif

namespace ps2::iop {

// page aligned: the code protection makes pages of it read-only (aot::protect_code, off with PS2_IOP_PROTECT=0)
alignas(4096) std::uint8_t g_ram[kRamSize + 16];
Cpu g_cpu;

namespace {

inline std::int32_t simm(std::uint32_t w) { return static_cast<std::int16_t>(w & 0xFFFFu); }

std::vector<std::uint8_t> g_probes;

bool load_probes() {
    const char *spec = std::getenv("PS2_IOP_PROBE");
    if (!spec) return false;
    g_probes.assign(kRamSize / 32, 0);
    for (const char *p = spec; *p;) {
        char *end = nullptr;
        const std::uint32_t a = static_cast<std::uint32_t>(std::strtoul(p, &end, 16)) & (kRamSize - 1);
        g_probes[a >> 5] |= static_cast<std::uint8_t>(1u << ((a >> 2) & 7u));
        p = *end ? end + 1 : end;
    }
    return true;
}

void probe(const Cpu &c, std::uint32_t pc) {
    const kernel::Thread *t = kernel::current();
    std::fprintf(stderr, "[iop-probe] 0x%08X a0 %08X a1 %08X a2 %08X a3 %08X v0 %08X v1 %08X s0 %08X s1 %08X ra %08X thread %d time %llu\n", pc, c.r[4], c.r[5], c.r[6],
                 c.r[7], c.r[2], c.r[3], c.r[16], c.r[17], c.r[31], t ? t->id : 0, static_cast<unsigned long long>(kernel::now()));
    static const char *reg = std::getenv("PS2_IOP_PROBE_MEM");
    if (reg) {
        const std::uint32_t base = phys(c.r[std::atoi(reg) & 31]);
        if (base + 64 <= kRamSize) {
            std::fprintf(stderr, "[iop-probe]   r%s:", reg);
            for (std::uint32_t i = 0; i < 16; ++i) std::fprintf(stderr, " %08X", ram32(base + i * 4));
            std::fprintf(stderr, "\n");
        }
    }
}

using aot::load;
using aot::store;

void bad(Cpu &c, std::uint32_t pc, std::uint32_t w) {
    std::fprintf(stderr, "[iop] unknown instruction %08X at 0x%08X (ra 0x%08X)\n", w, pc, c.r[31]);
    kernel::fault("unknown instruction");
}

// The compiled blocks (ps2/iop_aot.hpp), in a hash table with linear probing on pc. The slots hold pc, length and function
// (no pointer to the Block): one cache line access for each lookup. pc kNoBlock marks an empty slot.
constexpr std::uint32_t kNoBlock = 0xFFFFFFFFu;
std::vector<aot::Block> g_block_table;
std::uint32_t g_block_mask = 0;

inline const aot::Block *find_block(std::uint32_t pc) {
    for (std::uint32_t i = (pc >> 2) & g_block_mask;; i = (i + 1) & g_block_mask) {
        const aot::Block &b = g_block_table[i];
        if (b.pc == pc) return &b;
        if (b.pc == kNoBlock) return nullptr;
    }
}

// PS2_IOP_DUMP: the counts of the block entries (the first instruction of a run, the instruction after a delay slot and the
// instruction after a syscall, an HLE call, a COP0 instruction or a break).
const char *g_dump_path = nullptr;
std::unordered_map<std::uint32_t, std::uint64_t> g_entry_counts;

enum Mode { kFast, kProbing, kCounting };

}

namespace aot {

constexpr std::uint32_t kPage = 4096, kPages = kRamSize / kPage;
std::uint32_t g_code_epoch[kPages];

namespace {
std::vector<std::uint8_t> g_page_blocks;  // 1: the page holds a compiled block that is in one page
// A page that the game writes again after its protection (data next to the code) stays writable for a longer time at each
// new write: 2^n - 1 vblanks after the n-th write (n at most 10). Its blocks check their code at each run, as without the
// protection. Each write after a protection costs a signal and two mprotect calls (with a TLB flush on all cores).
std::vector<std::uint8_t> g_page_writes, g_page_was_protected;
std::vector<std::uint16_t> g_page_wait;
bool g_protect = false;
std::atomic<std::uint64_t> g_faults{0};
std::uint64_t g_reprotects = 0, g_vblanks = 0;
#if PS2_IOP_PROTECT_OK
struct sigaction g_old_segv{};
bool g_handler = false;

void on_segv(int sig, siginfo_t *info, void *context) {
    const auto at = reinterpret_cast<std::uintptr_t>(info->si_addr) - reinterpret_cast<std::uintptr_t>(g_ram);
    if (at < kRamSize && g_page_blocks[at / kPage]) {
        const std::uint32_t page = static_cast<std::uint32_t>(at / kPage);
        // the epoch first, then the write: a block that runs after the write sees the odd epoch
        __atomic_fetch_or(&g_code_epoch[page], 1u, __ATOMIC_SEQ_CST);
        mprotect(g_ram + std::size_t{page} * kPage, kPage, PROT_READ | PROT_WRITE);
        g_faults.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    // not a page of this protection: the handler from before (host/main.cpp writes the reason of the crash)
    if (g_old_segv.sa_flags & SA_SIGINFO) {
        if (g_old_segv.sa_sigaction) return g_old_segv.sa_sigaction(sig, info, context);
    } else if (g_old_segv.sa_handler != SIG_DFL && g_old_segv.sa_handler != SIG_IGN) {
        return g_old_segv.sa_handler(sig);
    }
    std::signal(sig, SIG_DFL);  // the instruction runs again and stops the program
}
#endif
}

void protect_code() {
    if (!g_protect) return;
#if PS2_IOP_PROTECT_OK
    if (!g_handler) {
        struct sigaction sa{};
        sa.sa_sigaction = on_segv;
        sa.sa_flags = SA_SIGINFO | SA_NODEFER;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGSEGV, &sa, &g_old_segv);
        g_handler = true;
    }
    for (std::uint32_t page = 0; page < kPages; ++page) {
        if (!g_page_blocks[page] || !(code_epoch(page) & 1u)) continue;
        if (g_page_was_protected[page]) {  // odd after a protection: a write
            g_page_was_protected[page] = 0;
            if (g_page_writes[page] < 10) ++g_page_writes[page];
            g_page_wait[page] = static_cast<std::uint16_t>((1u << g_page_writes[page]) - 1u);
        }
        if (g_page_wait[page]) {
            --g_page_wait[page];
            continue;
        }
        g_page_was_protected[page] = 1;
        // a new even epoch first, then read-only: a write before the mprotect is in the memory when a block checks its code
        // after this call, and a write after it stops at the fault
        __atomic_store_n(&g_code_epoch[page], (code_epoch(page) | 1u) + 1u, __ATOMIC_SEQ_CST);
        mprotect(g_ram + std::size_t{page} * kPage, kPage, PROT_READ);
        ++g_reprotects;
    }
    if (++g_vblanks % 1200 == 0)
        std::fprintf(stderr, "[iop] code protection: %llu faults, %llu protections in %llu vblanks\n",
                     static_cast<unsigned long long>(g_faults.load()), static_cast<unsigned long long>(g_reprotects),
                     static_cast<unsigned long long>(g_vblanks));
#endif
}

void register_blocks(const Block *blocks, std::uint32_t count) {
    for (std::uint32_t &e : g_code_epoch) e = 1u;  // odd: each block checks its code
    g_page_blocks.assign(kPages, 0);
    g_page_writes.assign(kPages, 0);
    g_page_was_protected.assign(kPages, 0);
    g_page_wait.assign(kPages, 0);
    std::uint32_t size = 1024;
    while (size < count * 4u) size *= 2;
    g_block_table.assign(size, aot::Block{kNoBlock, 0, nullptr});
    g_block_mask = size - 1;
    for (std::uint32_t k = 0; k < count; ++k) {
        std::uint32_t i = (blocks[k].pc >> 2) & g_block_mask;
        while (g_block_table[i].pc != kNoBlock) i = (i + 1) & g_block_mask;
        g_block_table[i] = blocks[k];
    }
    if (std::getenv("PS2_IOP_AOT_OFF")) g_block_table.clear();
#if PS2_IOP_PROTECT_OK
    const char *protect = std::getenv("PS2_IOP_PROTECT");
    g_protect = !(protect && protect[0] == '0') && !g_block_table.empty() && sysconf(_SC_PAGESIZE) == static_cast<long>(kPage);
    if (g_protect)
        for (std::uint32_t k = 0; k < count; ++k) {
            const std::uint32_t first = (blocks[k].pc & 0x1FFFFFFFu) & (kRamSize - 1), last = first + blocks[k].len * 4u - 1u;
            if (first / kPage == last / kPage && last < kRamSize) g_page_blocks[first / kPage] = 1;
        }
#endif
    static bool told = false;
    if (!told && count) std::fprintf(stderr, "[iop] %u compiled blocks%s\n", count, g_block_table.empty() ? " (off)" : "");
    told = told || count;
}

bool switch_pending() { return kernel::switch_pending(); }

void write_dump() {
    if (!g_dump_path) return;
    std::FILE *f = std::fopen(g_dump_path, "wb");
    if (!f) {
        std::fprintf(stderr, "[iop] cannot write %s\n", g_dump_path);
        return;
    }
    const std::uint32_t head[3] = {0x44504F49u, kRamSize, static_cast<std::uint32_t>(g_entry_counts.size())};
    std::fwrite(head, sizeof head, 1, f);
    std::fwrite(g_ram, 1, kRamSize, f);
    for (const auto &[pc, n] : g_entry_counts) {
        const std::uint64_t rec[2] = {pc, n};
        std::fwrite(rec, sizeof rec, 1, f);
    }
    std::fclose(f);
    std::fprintf(stderr, "[iop] dump %s: %zu block entries\n", g_dump_path, g_entry_counts.size());
}

}

std::uint32_t fetch(std::uint32_t pc) {
    const std::uint32_t p = phys(pc);
    if (p < 0x00800000u) return ram32(p);
    return kernel::fetch_special(pc);
}

// The thread switch state (kernel::switch_pending) changes only in a syscall, an HLE call, a COP0 write or an access to
// hardware. Thus run checks it only after these instructions. The budget, pc and npc stay in registers: c.pc and c.npc
// are written before a call that can read or change them and at the return (K180).
// kFast runs a compiled block (ps2/iop_aot.hpp) where one starts, if the budget covers it and the entry is not a delay slot.
template <Mode M> void run(Cpu &c, std::int64_t &budget_ref) {
    std::int64_t budget = budget_ref;
    std::uint32_t cur = c.pc, nxt = c.npc;
    struct WriteBack {
        Cpu &c;
        std::int64_t &to, &from;
        std::uint32_t &cur, &nxt;
        ~WriteBack() {
            to = from;
            c.pc = cur;
            c.npc = nxt;
        }
    } write_back{c, budget_ref, budget, cur, nxt};
    bool slow = false;
    [[maybe_unused]] bool entry = true;
    for (;;) {
        if constexpr (M == kFast) {
            if (nxt == cur + 4u && !g_block_table.empty()) {
                const aot::Block *b = find_block(cur);
                if (b && budget >= b->len) {
                    aot::Exec e{budget, cur, nxt};
                    const int result = b->fn(c, e);
                    if (result != aot::kStale) {
                        budget = e.budget;
                        cur = e.cur;
                        nxt = e.nxt;
                        if (result == aot::kStop) return;
                        continue;
                    }
                }
            }
        }
        if (budget-- <= 0) break;
        const std::uint32_t pc = cur;
        if constexpr (M == kProbing) {
            const std::uint32_t a = pc & (kRamSize - 1);
            if (g_probes[a >> 5] & (1u << ((a >> 2) & 7u))) probe(c, pc);
        }
        if constexpr (M == kCounting) {
            if (entry) ++g_entry_counts[pc];
            entry = nxt != pc + 4u;
        }
        const std::uint32_t w = fetch(pc);
        cur = nxt;
        nxt += 4;
        const std::uint32_t rs = (w >> 21) & 31u, rt = (w >> 16) & 31u, rd = (w >> 11) & 31u, sa = (w >> 6) & 31u;
        std::uint32_t *r = c.r;
        switch (w >> 26) {
        case 0x00:
            switch (w & 63u) {
            case 0x00: r[rd] = r[rt] << sa; break;
            case 0x02: r[rd] = r[rt] >> sa; break;
            case 0x03: r[rd] = static_cast<std::uint32_t>(static_cast<std::int32_t>(r[rt]) >> sa); break;
            case 0x04: r[rd] = r[rt] << (r[rs] & 31u); break;
            case 0x06: r[rd] = r[rt] >> (r[rs] & 31u); break;
            case 0x07: r[rd] = static_cast<std::uint32_t>(static_cast<std::int32_t>(r[rt]) >> (r[rs] & 31u)); break;
            case 0x08: nxt = r[rs]; break;
            case 0x09: { const std::uint32_t t = r[rs]; r[rd] = pc + 8; nxt = t; break; }
            case 0x0C:
                c.pc = cur;
                c.npc = nxt;
                kernel::syscall(c, pc);
                cur = c.pc;
                nxt = c.npc;
                slow = true;
                if constexpr (M == kCounting) entry = true;
                break;
            case 0x0D:
                std::fprintf(stderr, "[iop] break at 0x%08X\n", pc);
                if constexpr (M == kCounting) entry = true;
                break;
            case 0x0F: break;
            case 0x10: r[rd] = c.hi; break;
            case 0x11: c.hi = r[rs]; break;
            case 0x12: r[rd] = c.lo; break;
            case 0x13: c.lo = r[rs]; break;
            case 0x18: {
                const std::int64_t p = static_cast<std::int64_t>(static_cast<std::int32_t>(r[rs])) * static_cast<std::int32_t>(r[rt]);
                c.lo = static_cast<std::uint32_t>(p);
                c.hi = static_cast<std::uint32_t>(static_cast<std::uint64_t>(p) >> 32);
                break;
            }
            case 0x19: {
                const std::uint64_t p = static_cast<std::uint64_t>(r[rs]) * r[rt];
                c.lo = static_cast<std::uint32_t>(p);
                c.hi = static_cast<std::uint32_t>(p >> 32);
                break;
            }
            case 0x1A: {
                const auto n = static_cast<std::int32_t>(r[rs]), d = static_cast<std::int32_t>(r[rt]);
                if (d == 0) { c.lo = n < 0 ? 1u : 0xFFFFFFFFu; c.hi = static_cast<std::uint32_t>(n); }
                else if (n == INT32_MIN && d == -1) { c.lo = static_cast<std::uint32_t>(INT32_MIN); c.hi = 0; }
                else { c.lo = static_cast<std::uint32_t>(n / d); c.hi = static_cast<std::uint32_t>(n % d); }
                break;
            }
            case 0x1B:
                if (r[rt] == 0) { c.lo = 0xFFFFFFFFu; c.hi = r[rs]; }
                else { c.lo = r[rs] / r[rt]; c.hi = r[rs] % r[rt]; }
                break;
            case 0x20: case 0x21: r[rd] = r[rs] + r[rt]; break;
            case 0x22: case 0x23: r[rd] = r[rs] - r[rt]; break;
            case 0x24: r[rd] = r[rs] & r[rt]; break;
            case 0x25: r[rd] = r[rs] | r[rt]; break;
            case 0x26: r[rd] = r[rs] ^ r[rt]; break;
            case 0x27: r[rd] = ~(r[rs] | r[rt]); break;
            case 0x2A: r[rd] = static_cast<std::int32_t>(r[rs]) < static_cast<std::int32_t>(r[rt]); break;
            case 0x2B: r[rd] = r[rs] < r[rt]; break;
            default: bad(c, pc, w); return;
            }
            break;
        case 0x01: {
            const bool link = (rt & 0x1Eu) == 0x10u;
            const bool taken = (rt & 1u) ? static_cast<std::int32_t>(r[rs]) >= 0 : static_cast<std::int32_t>(r[rs]) < 0;
            if (link) r[31] = pc + 8;
            if (taken) nxt = pc + 4 + (static_cast<std::uint32_t>(simm(w)) << 2);
            break;
        }
        case 0x02: nxt = (pc & 0xF0000000u) | ((w & 0x03FFFFFFu) << 2); break;
        case 0x03: r[31] = pc + 8; nxt = (pc & 0xF0000000u) | ((w & 0x03FFFFFFu) << 2); break;
        case 0x04: if (r[rs] == r[rt]) nxt = pc + 4 + (static_cast<std::uint32_t>(simm(w)) << 2); break;
        case 0x05: if (r[rs] != r[rt]) nxt = pc + 4 + (static_cast<std::uint32_t>(simm(w)) << 2); break;
        case 0x06: if (static_cast<std::int32_t>(r[rs]) <= 0) nxt = pc + 4 + (static_cast<std::uint32_t>(simm(w)) << 2); break;
        case 0x07: if (static_cast<std::int32_t>(r[rs]) > 0) nxt = pc + 4 + (static_cast<std::uint32_t>(simm(w)) << 2); break;
        case 0x08: case 0x09: r[rt] = r[rs] + static_cast<std::uint32_t>(simm(w)); break;
        case 0x0A: r[rt] = static_cast<std::int32_t>(r[rs]) < simm(w); break;
        case 0x0B: r[rt] = r[rs] < static_cast<std::uint32_t>(simm(w)); break;
        case 0x0C: r[rt] = r[rs] & (w & 0xFFFFu); break;
        case 0x0D: r[rt] = r[rs] | (w & 0xFFFFu); break;
        case 0x0E: r[rt] = r[rs] ^ (w & 0xFFFFu); break;
        case 0x0F: r[rt] = w << 16; break;
        case 0x10:
            slow = true;
            if constexpr (M == kCounting) entry = true;
            if (rs == 0) r[rt] = rd == 12 ? c.status : rd == 13 ? c.cause : rd == 14 ? c.epc : rd == 15 ? 0x1Fu : 0u;
            else if (rs == 4) {
                if (rd == 12) kernel::set_status(c, r[rt]);
                else if (rd == 13) c.cause = r[rt];
                else if (rd == 14) c.epc = r[rt];
            } else if ((w & 63u) == 0x10) {
                c.status = (c.status & ~0xFu) | ((c.status >> 2) & 0xFu);
            }
            break;
        case 0x20: r[rt] = static_cast<std::uint32_t>(static_cast<std::int8_t>(load<std::uint8_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), slow))); break;
        case 0x21: r[rt] = static_cast<std::uint32_t>(static_cast<std::int16_t>(load<std::uint16_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), slow))); break;
        case 0x22: {
            const std::uint32_t a = r[rs] + static_cast<std::uint32_t>(simm(w)), shift = (3u - (a & 3u)) * 8u;
            const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow);
            r[rt] = (mem << shift) | (shift ? (r[rt] & ((1u << shift) - 1u)) : 0u);
            break;
        }
        case 0x23: r[rt] = load<std::uint32_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), slow); break;
        case 0x24: r[rt] = load<std::uint8_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), slow); break;
        case 0x25: r[rt] = load<std::uint16_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), slow); break;
        case 0x26: {
            const std::uint32_t a = r[rs] + static_cast<std::uint32_t>(simm(w)), shift = (a & 3u) * 8u;
            const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow);
            r[rt] = (mem >> shift) | (shift ? (r[rt] & ~(0xFFFFFFFFu >> shift)) : 0u);
            break;
        }
        case 0x28: store<std::uint8_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), static_cast<std::uint8_t>(r[rt]), slow); break;
        case 0x29: store<std::uint16_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), static_cast<std::uint16_t>(r[rt]), slow); break;
        case 0x2A: {
            const std::uint32_t a = r[rs] + static_cast<std::uint32_t>(simm(w)), shift = (3u - (a & 3u)) * 8u;
            const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow);
            store<std::uint32_t>(a & ~3u, (r[rt] >> shift) | (shift ? (mem & ~(0xFFFFFFFFu >> shift)) : 0u), slow);
            break;
        }
        case 0x2B: store<std::uint32_t>(r[rs] + static_cast<std::uint32_t>(simm(w)), r[rt], slow); break;
        case 0x2E: {
            const std::uint32_t a = r[rs] + static_cast<std::uint32_t>(simm(w)), shift = (a & 3u) * 8u;
            const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow);
            store<std::uint32_t>(a & ~3u, (r[rt] << shift) | (shift ? (mem & ((1u << shift) - 1u)) : 0u), slow);
            break;
        }
        case 0x2F: break;
        case kHleOpcode:
            c.pc = r[31];
            c.npc = c.pc + 4;
            r[0] = 0;
            call_hle(c, w & 0x03FFFFFFu);
            cur = c.pc;
            nxt = c.npc;
            r[0] = 0;
            if constexpr (M == kCounting) entry = true;
            if (kernel::switch_pending()) return;
            continue;
        default:
            bad(c, pc, w);
            return;
        }
        r[0] = 0;
        if (slow) [[unlikely]] {
            slow = false;
            if (kernel::switch_pending()) return;
        }
    }
}

void execute(Cpu &c, std::int64_t &budget) {
    static const bool probing = load_probes();
    static const bool counting = (g_dump_path = std::getenv("PS2_IOP_DUMP")) != nullptr;
    if (probing) run<kProbing>(c, budget);
    else if (counting) run<kCounting>(c, budget);
    else run<kFast>(c, budget);
}

}

// A game build with compiled IOP blocks (scripts/iop_aot.py) has its own register_generated_iop.
__attribute__((weak)) void register_generated_iop() {}
