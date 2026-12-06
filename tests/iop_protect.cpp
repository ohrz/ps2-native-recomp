// Test of the IOP code protection (runtime/src/iop/cpu.cpp, ps2/iop_aot.hpp, off with PS2_IOP_PROTECT=0): the pages with compiled blocks are read-only after
// protect_code. A block with an even epoch of its page skips its code check. A host write into the page (a memcpy, as SIF
// and the EE side do it) stops at the fault, the handler makes the page writable and the epoch odd. Then the block checks
// its code again and gives kStale for the changed word. After the n-th write the page stays writable for 2^n - 1
// vblanks. A write outside the IOP memory still reaches the crash handler from before (here: a handler that exits with
// code 0).
// Build: clang++ -std=gnu++20 -Iruntime/src -Iruntime/include tests/iop_protect.cpp <libps2runtime.a> -lpthread -ldl
#include "iop/iop.hpp"

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

namespace iop = ps2::iop;
using namespace ps2::iop::aot;

namespace {
int g_checks = 0;
constexpr std::uint32_t kPc = 0x00012000u;
constexpr std::uint32_t kWord = 0x24020001u;  // addiu v0, zero, 1

int block(Regs &c, Exec &e) {
    const std::uint8_t *m = iop::g_ram + kPc;
    static std::uint32_t seen = kUnseen;
    if (const std::uint32_t epoch = code_epoch(kPc >> 12); epoch != seen) [[unlikely]] {
        ++g_checks;
        if (code32(m) ^ kWord) return kStale;
        if (!(epoch & 1u)) seen = epoch;
    }
    c.r[2] = 1;
    e.budget -= 1;
    return kDone;
}

int fails = 0;
void expect(bool ok, const char *what) {
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    fails += !ok;
}
}

int main() {
    unsetenv("PS2_IOP_PROTECT");  // the default: on
    // the crash handler from before (host/main.cpp has one): the protection must chain to it
    std::signal(SIGSEGV, [](int) { _exit(fails ? 1 : 0); });
    if (sysconf(_SC_PAGESIZE) != 4096) {
        std::printf("NOT RUN: the page size is not 4096\n");
        return 0;
    }
    std::memcpy(iop::g_ram + kPc, &kWord, 4);
    static const Block blocks[] = {{kPc, 1u, &block}};
    register_blocks(blocks, 1);
    Regs regs{};
    Exec exec{100, kPc, kPc + 4};
    block(regs, exec);
    expect(g_checks == 1 && code_epoch(kPc >> 12) == 1u, "before protect_code each run checks the code (odd epoch)");
    block(regs, exec);
    expect(g_checks == 2, "a second run before protect_code checks again");
    protect_code();
    expect(!(code_epoch(kPc >> 12) & 1u), "protect_code gives an even epoch");
    block(regs, exec);
    block(regs, exec);
    expect(g_checks == 3, "after protect_code only the first run checks the code");
    const std::uint32_t other = 0x24020002u;
    std::memcpy(iop::g_ram + kPc, &other, 4);  // the fault and the handler
    expect(code_epoch(kPc >> 12) & 1u, "a write into the page makes the epoch odd");
    expect(block(regs, exec) == kStale && g_checks == 4, "after the write the block checks and finds the changed word");
    std::memcpy(iop::g_ram + kPc, &kWord, 4);  // no fault: the page is writable
    expect(block(regs, exec) == kDone && block(regs, exec) == kDone && g_checks == 6, "a writable page: each run checks");
    protect_code();  // the first write after a protection: the page stays writable for 1 vblank
    expect(code_epoch(kPc >> 12) & 1u, "after a write the page waits one vblank");
    protect_code();
    block(regs, exec);
    block(regs, exec);
    expect(g_checks == 7, "protect again: one check, then none");
    std::memcpy(iop::g_ram + kPc + 0x100, &other, 4);  // another word of the same page
    expect(code_epoch(kPc >> 12) & 1u, "a write into another word of the page also makes the epoch odd");
    int waits = 0;  // the second write: 3 vblanks writable
    for (; waits < 10 && (code_epoch(kPc >> 12) & 1u); ++waits) protect_code();
    expect(waits == 4, "after the second write the page waits three vblanks");
    std::memcpy(iop::g_ram + 0x00100000u, &other, 4);  // a page without blocks: never protected
    expect(true, "a write into a page without blocks does not stop");
    std::printf("%s\n", fails ? "iop_protect: FAIL" : "iop_protect: PASS");
    std::fflush(stdout);
    // a fault outside the IOP memory goes through the handler of the protection to the handler from before (exit code 0, else 1)
    *reinterpret_cast<volatile int *>(16) = 1;
    return 1;
}
