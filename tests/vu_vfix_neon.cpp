// ----------------------------------------------------------------------------------
//  Title      : Test of vfix and vftoi of the compiled VU programs (vu_ops.hpp)
//  File       : vu_vfix_neon.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: ps2vfixtest [step, default 1]
//               No game data. Compares vfix with vfix_generic and vftoi with
//               vftoi_generic (fractions 0, 4, 12 and 15) on every 32-bit input
//               (step 1), or on every step-th input. The SSE4.1, SSE2 and AArch64
//               versions of vu_ops.hpp are the ones under test, the generic
//               versions are the reference. Then flags_n against flags on
//               vfix results of scattered inputs, each with the 15 dest masks
//               and a start value of the status taken from the input.
//               Output: one line for each part, PASS or FAIL, exit code 1 on a FAIL.
//               Build and run: ninja ps2vfixtest && build/<dir>/ps2vfixtest
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "ps2/vu_ops.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace ps2::vuops;

namespace {

// Keeps the compiler from folding the reference and the version under test into one expression.
__attribute__((noinline)) v4u under_test(v4u x, int part) {
    switch (part) {
    case 0: return vfix(x);
    case 1: return vftoi(x, 0);
    case 2: return vftoi(x, 4);
    case 3: return vftoi(x, 12);
    default: return vftoi(x, 15);
    }
}

__attribute__((noinline)) v4u reference(v4u x, int part) {
    switch (part) {
    case 0: return vfix_generic(x);
    case 1: return vftoi_generic(x, 0);
    case 2: return vftoi_generic(x, 4);
    case 3: return vftoi_generic(x, 12);
    default: return vftoi_generic(x, 15);
    }
}

}

int main(int argc, char **argv) {
    const std::uint64_t step = argc > 1 ? std::strtoull(argv[1], nullptr, 0) : 1;
    static const char *const kNames[5] = {"vfix", "vftoi 0", "vftoi 4", "vftoi 12", "vftoi 15"};
    int failed = 0;
    for (int part = 0; part < 5; ++part) {
        std::uint64_t bad = 0, checked = 0;
        for (std::uint64_t base = 0; base < (1ull << 32); base += 4 * step) {
            const auto lane = [&](std::uint64_t k) { return static_cast<std::uint32_t>(base + k * step); };
            const v4u x{lane(0), lane(1), lane(2), lane(3)};
            const v4u a = under_test(x, part), b = reference(x, part);
            for (int i = 0; i < 4; ++i) {
                if (a[i] != b[i] && bad++ < 5)
                    std::printf("  %s(0x%08X): 0x%08X, reference 0x%08X\n", kNames[part], x[i], a[i], b[i]);
            }
            checked += 4;
        }
        std::printf("%s: %llu inputs, %llu different: %s\n", kNames[part], static_cast<unsigned long long>(checked), static_cast<unsigned long long>(bad), bad ? "FAIL" : "PASS");
        failed += bad != 0;
    }
    {
        std::uint64_t bad = 0, checked = 0;
        ps2::Vu0Regs a{}, b{};
        for (std::uint64_t base = 0; base < (1ull << 32); base += 4 * step * 7) {
            const auto lane = [&](std::uint64_t k) { return static_cast<std::uint32_t>((base + k * step * 7) * 2654435761ull); };
            const v4u x = vfix(v4u{lane(0), lane(1), lane(2), lane(3)});
            for (unsigned dest = 1; dest < 16; ++dest) {
                const std::uint32_t start = static_cast<std::uint32_t>(base >> 4) & 0xFFFu;
                a.status = b.status = start;
                a.mac = b.mac = 0xDEADu;
                flags_n(a, x, dest);
                flags(b, x, dest);
                ++checked;
                if ((a.mac != b.mac || a.status != b.status) && bad++ < 5)
                    std::printf("  flags_n(%08X %08X %08X %08X, dest %u): mac %04X status %03X, flags: mac %04X status %03X\n", x[0], x[1], x[2], x[3], dest, a.mac, a.status, b.mac, b.status);
            }
        }
        std::printf("flags_n: %llu cases, %llu different: %s\n", static_cast<unsigned long long>(checked), static_cast<unsigned long long>(bad), bad ? "FAIL" : "PASS");
        failed += bad != 0;
    }
    return failed ? 1 : 0;
}
