// No game data: the compiled IOP blocks (ps2/iop_aot.hpp, scripts/iop_aot.py) against the interpreter of runtime/src/iop/cpu.cpp.
// scripts/test_iop_aot.py makes a random IOP program, compiles its blocks with iop_aot.py and links them with this file. Each trial
// runs the program from the same start state twice, with the interpreter alone and with the blocks, and compares the registers,
// pc, npc, the budget and the memory. Trials use small budgets (a block that the budget does not cover), stores with a watch range
// (the slow path), a pending thread switch (the stop after a slow access) and a changed word of the code (a stale block).
// Usage: ps2iopaottest IMAGE CODE_BASE CODE_WORDS DATA_BASE TRIALS SEED (prints "iop_aot: N trials, 0 failed").
#include "iop/iop.hpp"
#include "iop/kernel.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

void register_generated_iop();

namespace ps2::iop {
void execute(Cpu &c, std::int64_t &budget);
}

namespace {
namespace iop = ps2::iop;

struct Result {
    iop::Cpu c;
    std::int64_t budget;
    std::vector<std::uint8_t> ram;
};

Result run_once(const iop::Cpu &start, std::int64_t budget, const std::vector<std::uint8_t> &ram, bool blocks, bool watch, bool pending) {
    std::memcpy(iop::g_ram, ram.data(), iop::kRamSize);
    if (blocks) register_generated_iop();
    else iop::aot::register_blocks(nullptr, 0);
    iop::g_watch_lo = watch ? 0x001F0000u : 0u;
    iop::g_watch_hi = watch ? 0x001F0004u : 0u;
    iop::kernel::g_switch = pending;
    Result r{start, budget, {}};
    iop::execute(r.c, r.budget);
    r.ram.assign(iop::g_ram, iop::g_ram + iop::kRamSize);
    return r;
}

}

int main(int argc, char **argv) {
    if (argc != 7) {
        std::fprintf(stderr, "usage: ps2iopaottest IMAGE CODE_BASE CODE_WORDS DATA_BASE TRIALS SEED\n");
        return 2;
    }
    std::vector<std::uint8_t> ram(iop::kRamSize);
    std::FILE *f = std::fopen(argv[1], "rb");
    if (!f || std::fread(ram.data(), 1, ram.size(), f) != ram.size()) {
        std::fprintf(stderr, "cannot read %s\n", argv[1]);
        return 2;
    }
    std::fclose(f);
    const std::uint32_t code = std::strtoul(argv[2], nullptr, 0), words = std::strtoul(argv[3], nullptr, 0);
    const std::uint32_t data = std::strtoul(argv[4], nullptr, 0);
    const int trials = std::atoi(argv[5]);
    std::mt19937 rng(std::strtoul(argv[6], nullptr, 0));
    int failed = 0;
    for (int t = 0; t < trials; ++t) {
        iop::Cpu start{};
        // half of the values from a small set of edge values: equal operands for the compares and the branches
        static const std::uint32_t kEdge[] = {0u, 1u, 2u, 3u, 7u, 8u, 9u, 0x7FFFu, 0x8000u, 0xFFFFu, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu, 0xFFFF8000u};
        for (int i = 1; i < 32; ++i) start.r[i] = rng() % 2 ? kEdge[rng() % (sizeof kEdge / sizeof kEdge[0])] : rng();
        start.r[28] = data + 0x4000u;
        start.r[29] = data + 0x8000u;
        start.r[31] = code + 4u * (rng() % words);
        start.hi = rng();
        start.lo = rng();
        start.pc = code + 4u * (rng() % words);
        start.npc = start.pc + 4u;
        const std::int64_t budget = rng() % 4 ? 1 + rng() % 120 : 1 + rng() % 4000;
        const bool watch = rng() % 4 == 0, pending = watch && rng() % 2;
        // a quarter of the trials change a word of the code: the blocks over it are stale, the interpreter runs them
        std::vector<std::uint8_t> mem = ram;
        if (rng() % 4 == 0) {
            const std::uint32_t w = 0x24000000u | ((1u + rng() % 26u) << 16) | (rng() & 0xFFFFu);  // ADDIU rt, r0, imm
            std::memcpy(mem.data() + code + 4u * (rng() % words), &w, 4);
        }
        const Result a = run_once(start, budget, mem, false, watch, pending);
        const Result b = run_once(start, budget, mem, true, watch, pending);
        const bool regs = std::memcmp(a.c.r, b.c.r, sizeof a.c.r) == 0 && a.c.hi == b.c.hi && a.c.lo == b.c.lo;
        const bool flow = a.c.pc == b.c.pc && a.c.npc == b.c.npc && a.budget == b.budget;
        if (!regs || !flow || a.ram != b.ram) {
            if (++failed <= 10) {
                std::fprintf(stderr, "FAIL trial %d: start 0x%08X budget %lld watch %d pending %d: pc 0x%08X/0x%08X npc 0x%08X/0x%08X budget %lld/%lld%s%s\n", t,
                             start.pc, static_cast<long long>(budget), watch, pending, a.c.pc, b.c.pc, a.c.npc, b.c.npc,
                             static_cast<long long>(a.budget), static_cast<long long>(b.budget), regs ? "" : " registers", a.ram == b.ram ? "" : " memory");
                for (int i = 0; i < 32; ++i)
                    if (a.c.r[i] != b.c.r[i]) std::fprintf(stderr, "  r%d %08X/%08X\n", i, a.c.r[i], b.c.r[i]);
            }
        }
    }
    std::printf("iop_aot: %d trials, %d failed\n", trials, failed);
    return failed ? 1 : 0;
}
