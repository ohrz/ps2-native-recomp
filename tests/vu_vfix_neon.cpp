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
//               (step 1), or on every step-th input. vitof against vitof_generic in the
//               same way. clip_value against clip_value_generic and fp::div against
//               fp::div_generic on edge floats and random floats (2^26 and 2^28 cases
//               at step 1). sfix (one lane) against vfix_generic, and vfix_generic of the
//               vitof result against the vitof result (vurecomp 7 does not fix it). The SSE4.1, SSE2 and AArch64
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
    case 4: return vftoi(x, 15);
    case 5: return vitof(x, 0);
    case 6: return vitof(x, 4);
    case 7: return vitof(x, 12);
    case 8: return vitof(x, 15);
    case 9: return v4u{sfix(x[0]), sfix(x[1]), sfix(x[2]), sfix(x[3])};
    case 10: return vitof(x, 0);
    case 11: return vitof(x, 4);
    case 12: return vitof(x, 12);
    default: return vitof(x, 15);
    }
}

__attribute__((noinline)) v4u reference(v4u x, int part) {
    switch (part) {
    case 0: return vfix_generic(x);
    case 1: return vftoi_generic(x, 0);
    case 2: return vftoi_generic(x, 4);
    case 3: return vftoi_generic(x, 12);
    case 4: return vftoi_generic(x, 15);
    case 5: return vitof_generic(x, 0);
    case 6: return vitof_generic(x, 4);
    case 7: return vitof_generic(x, 12);
    case 8: return vitof_generic(x, 15);
    case 9: return vfix_generic(x);
    // vurecomp 7 uses the result of ITOF as its own shadow (no vfix): vfix of it must not change it
    case 10: return vfix_generic(vitof_generic(x, 0));
    case 11: return vfix_generic(vitof_generic(x, 4));
    case 12: return vfix_generic(vitof_generic(x, 12));
    default: return vfix_generic(vitof_generic(x, 15));
    }
}

std::uint64_t g_state = 0x9E3779B97F4A7C15ull;
std::uint32_t next_random() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return static_cast<std::uint32_t>(g_state >> 16);
}

// A float of each kind: zero, denormal, normal near the ends of the range, exponent 255, ones and random bits.
std::uint32_t edge_float(std::uint32_t r) {
    static const std::uint32_t kEdges[] = {0x00000000u, 0x00000001u, 0x007FFFFFu, 0x00800000u, 0x00800001u, 0x00FFFFFFu, 0x3F800000u,
                                           0x3F800001u, 0x3FFFFFFFu, 0x7F000000u, 0x7F7FFFFFu, 0x7F800000u, 0x7F800001u, 0x7FFFFFFFu,
                                           0x40000000u, 0x3F7FFFFFu};
    const std::uint32_t sign = (r >> 31) << 31;
    switch ((r >> 4) & 7u) {
    case 0: return sign | kEdges[r & 15u];
    case 1: return sign | (((r >> 8) % 6u) << 23) | (next_random() & 0x7FFFFFu);           // exponent 0 to 5
    case 2: return sign | ((250u + (r >> 8) % 6u) << 23) | (next_random() & 0x7FFFFFu);   // exponent 250 to 255
    default: return next_random();
    }
}

}

int main(int argc, char **argv) {
    const std::uint64_t step = argc > 1 ? std::strtoull(argv[1], nullptr, 0) : 1;
    static const char *const kNames[14] = {"vfix", "vftoi 0", "vftoi 4", "vftoi 12", "vftoi 15", "vitof 0", "vitof 4", "vitof 12", "vitof 15",
                                           "sfix", "vfix(vitof 0)", "vfix(vitof 4)", "vfix(vitof 12)", "vfix(vitof 15)"};
    int failed = 0;
    for (int part = 0; part < 14; ++part) {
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
    {
        std::uint64_t bad = 0;
        const std::uint64_t cases = (1ull << 32) / (step * 64);
        ps2::Vu0Regs r{};
        for (std::uint64_t k = 0; k < cases; ++k) {
            ps2::Reg128 v;
            for (int i = 0; i < 4; ++i) v.w[i] = edge_float(next_random());
            const std::uint32_t w = (k & 1u) ? edge_float(next_random()) : v.w[3];
            r.clip = next_random() & 0xFFFFFFu;
            const std::uint32_t a = clip_value(r, v, w), b = clip_value_generic(r, v, w);
            if (a != b && bad++ < 5) std::printf("  clip_value(%08X %08X %08X, w %08X): %06X, generic %06X\n", v.w[0], v.w[1], v.w[2], w, a, b);
        }
        std::printf("clip_value: %llu cases, %llu different: %s\n", static_cast<unsigned long long>(cases), static_cast<unsigned long long>(bad), bad ? "FAIL" : "PASS");
        failed += bad != 0;
    }
    {
        std::uint64_t bad = 0;
        const std::uint64_t cases = (1ull << 32) / (step * 16);
        for (std::uint64_t k = 0; k < cases; ++k) {
            const std::uint32_t a = edge_float(next_random()), b = edge_float(next_random());
            const ps2::fp::Result x = ps2::fp::div(a, b), y = ps2::fp::div_generic(a, b);
            if ((x.value != y.value || x.invalid != y.invalid) && bad++ < 5)
                std::printf("  div(%08X, %08X): %08X %d, generic %08X %d\n", a, b, x.value, x.invalid, y.value, y.invalid);
        }
        std::printf("div: %llu cases, %llu different: %s\n", static_cast<unsigned long long>(cases), static_cast<unsigned long long>(bad), bad ? "FAIL" : "PASS");
        failed += bad != 0;
    }
    return failed ? 1 : 0;
}
