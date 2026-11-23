// ----------------------------------------------------------------------------------
//  Title      : Test of the macro mode arithmetic with four lanes (vu.hpp)
//  File       : vu_macro_simd.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: ps2vumacrotest [random pairs, default 20000000]
//               No game data. Compares the four-lane functions of vu.hpp (PS2_VU_MACRO_SIMD,
//               AVX2 and AArch64) with the scalar functions fp::add, fp::sub and fp::mul
//               of fpu.hpp, lane by lane: all pairs of a set of special values, then random
//               pairs (also pairs with near exponents). Then it compares each COP2 macro
//               instruction (ADD, MADD, OPMSUB and the others) with the scalar
//               reference of arith() on random registers, with the MAC and status flags.
//               Then groups of instructions with the forms without the FPCR switch (_rz),
//               and deferred segments (_rzd forms, vu::redo, eerecomp --defer-high).
//               Also deferred segments with dest as a constant (the two-lane forms of AArch64).
//               Also the vector MAC flags (mac_value) against mac_value_generic.
//               Output: one line for each part, PASS or FAIL, exit code 1 on a FAIL.
//               Build and run: ninja ps2vumacrotest && build/<dir>/ps2vumacrotest
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "ps2/vu_ops.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace {

using namespace ps2;

std::uint64_t g_seed = 0x9E3779B97F4A7C15ull;
std::uint32_t rnd() {
    g_seed ^= g_seed << 13;
    g_seed ^= g_seed >> 7;
    g_seed ^= g_seed << 17;
    return static_cast<std::uint32_t>(g_seed >> 16);
}

int g_failed = 0;
void report(const char *what, std::uint64_t checked, std::uint64_t bad) {
    std::printf("%s %s: %llu checked, %llu different\n", bad ? "FAIL" : "PASS", what, static_cast<unsigned long long>(checked),
                static_cast<unsigned long long>(bad));
    if (bad) ++g_failed;
}

// Special values: the exponents at the edges of the adder and the multiplier, with small and large mantissas
std::vector<std::uint32_t> specials() {
    const std::uint32_t exps[] = {0, 1, 2, 3, 23, 24, 25, 26, 27, 100, 126, 127, 128, 129, 150, 151, 152, 200, 252, 253, 254, 255};
    const std::uint32_t mants[] = {0, 1, 2, 0x3FFFFF, 0x400000, 0x400001, 0x7FFFFE, 0x7FFFFF, 0x555555, 0x2AAAAA, 0x000100};
    std::vector<std::uint32_t> v;
    for (std::uint32_t e : exps)
        for (std::uint32_t m : mants)
            for (std::uint32_t s : {0u, 0x80000000u}) v.push_back(s | (e << 23) | m);
    return v;
}

#if defined(PS2_VU_MACRO_SIMD)
using vu::simd::u4;

std::uint64_t g_bad_print = 0;
template <typename Vec, typename Ref>
std::uint64_t compare4(const char *name, const std::uint32_t (&a)[4], const std::uint32_t (&b)[4], Vec vec, Ref ref) {
    const u4 va = {a[0], a[1], a[2], a[3]}, vb = {b[0], b[1], b[2], b[3]};
    const u4 r = vec(va, vb);
    std::uint64_t bad = 0;
    for (int i = 0; i < 4; ++i) {
        const std::uint32_t want = ref(a[i], b[i]);
        if (r[i] != want) {
            ++bad;
            if (g_bad_print++ < 20) std::printf("  %s(%08X, %08X): %08X, scalar %08X\n", name, a[i], b[i], r[i], want);
        }
    }
    return bad;
}

// One pair of inputs in all four lanes at different places: the other lanes hold other pairs
struct Pairs {
    std::uint64_t checked = 0, bad = 0;
    void run(const std::uint32_t (&a)[4], const std::uint32_t (&b)[4]) {
        bad += compare4("add", a, b, [](u4 x, u4 y) { return vu::simd::add4(x, y); }, [](std::uint32_t x, std::uint32_t y) { return fp::add(x, y); });
        bad += compare4("sub", a, b, [](u4 x, u4 y) { return vu::simd::sub4(x, y); }, [](std::uint32_t x, std::uint32_t y) { return fp::sub(x, y); });
        bad += compare4("mul", a, b, [](u4 x, u4 y) { return vu::simd::mul4(x, y); }, [](std::uint32_t x, std::uint32_t y) { return fp::mul(x, y); });
        checked += 12;
    }
};

// The scalar macro instructions of vu.hpp before the four-lane version (reference)
namespace ref {
inline bool lane(unsigned dest, int i) { return dest & (8u >> i); }
void flags(Vu0Regs &v, const Reg128 &r, unsigned dest) {
    const std::uint32_t mac = vu::mac_value_generic(r, dest);
    v.mac = mac;
    std::uint32_t status = v.status & 0xFF0u;
    if (mac & 0x000Fu) status |= 0x1u;
    if (mac & 0x00F0u) status |= 0x2u;
    if (mac & 0xF000u) status |= 0x8u;
    status |= (status & 0xFu) << 6;
    v.status = (status & ~0x30u) | (v.status & 0x30u);
}
template <typename F>
void arith(Vu0Regs &v, unsigned dest, unsigned fd, F f) {
    Reg128 r = v.vf[fd];
    for (int i = 0; i < 4; ++i)
        if (lane(dest, i)) r.w[i] = f(i);
    flags(v, r, dest);
    if (fd) v.vf[fd] = r;
}
template <typename F>
void arith_acc(Vu0Regs &v, unsigned dest, F f) {
    Reg128 r = v.acc;
    for (int i = 0; i < 4; ++i)
        if (lane(dest, i)) r.w[i] = f(i);
    flags(v, r, dest);
    v.acc = r;
}
}  // namespace ref

void random_regs(Vu0Regs &v, const std::vector<std::uint32_t> &sp) {
    for (auto &r : v.vf)
        for (auto &w : r.w) w = (rnd() & 3) ? (rnd() & 0x80000000u) | ((100u + rnd() % 56u) << 23) | (rnd() & 0x7FFFFFu) : sp[rnd() % sp.size()];
    for (auto &w : v.acc.w) w = (rnd() & 3) ? (rnd() & 0x80000000u) | ((100u + rnd() % 56u) << 23) | (rnd() & 0x7FFFFFu) : sp[rnd() % sp.size()];
    v.vf[0].w[0] = v.vf[0].w[1] = v.vf[0].w[2] = 0;
    v.vf[0].w[3] = 0x3F800000u;
    v.mac = rnd() & 0xFFFFu;
    v.status = rnd() & 0xFFFu;
}

bool same(const Vu0Regs &a, const Vu0Regs &b) {
    return std::memcmp(a.vf, b.vf, sizeof a.vf) == 0 && std::memcmp(&a.acc, &b.acc, sizeof a.acc) == 0 && a.mac == b.mac && a.status == b.status;
}

void instructions(std::uint64_t count, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0;
    for (std::uint64_t n = 0; n < count; ++n) {
        Vu0Regs v{};
        random_regs(v, sp);
        Vu0Regs w = v;
        const unsigned dest = rnd() & 15u, fd = rnd() & 31u, fs = rnd() & 31u, ft = rnd() & 31u;
        const std::uint32_t t = v.vf[ft].w[rnd() & 3u];
        const int op = static_cast<int>(rnd() % 22u);
        switch (op) {
        case 0: vu::add(v, dest, fd, fs, ft); ref::arith(w, dest, fd, [&](int i) { return fp::add(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 1: vu::addbc(v, dest, fd, fs, t); ref::arith(w, dest, fd, [&](int i) { return fp::add(w.vf[fs].w[i], t); }); break;
        case 2: vu::sub(v, dest, fd, fs, ft); ref::arith(w, dest, fd, [&](int i) { return fp::sub(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 3: vu::subbc(v, dest, fd, fs, t); ref::arith(w, dest, fd, [&](int i) { return fp::sub(w.vf[fs].w[i], t); }); break;
        case 4: vu::mul(v, dest, fd, fs, ft); ref::arith(w, dest, fd, [&](int i) { return fp::mul(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 5: vu::mulbc(v, dest, fd, fs, t); ref::arith(w, dest, fd, [&](int i) { return fp::mul(w.vf[fs].w[i], t); }); break;
        case 6: vu::madd(v, dest, fd, fs, ft); ref::arith(w, dest, fd, [&](int i) { return fp::add(w.acc.w[i], fp::mul(w.vf[fs].w[i], w.vf[ft].w[i])); }); break;
        case 7: vu::maddbc(v, dest, fd, fs, t); ref::arith(w, dest, fd, [&](int i) { return fp::add(w.acc.w[i], fp::mul(w.vf[fs].w[i], t)); }); break;
        case 8: vu::msub(v, dest, fd, fs, ft); ref::arith(w, dest, fd, [&](int i) { return fp::sub(w.acc.w[i], fp::mul(w.vf[fs].w[i], w.vf[ft].w[i])); }); break;
        case 9: vu::msubbc(v, dest, fd, fs, t); ref::arith(w, dest, fd, [&](int i) { return fp::sub(w.acc.w[i], fp::mul(w.vf[fs].w[i], t)); }); break;
        case 10: vu::adda(v, dest, fs, ft); ref::arith_acc(w, dest, [&](int i) { return fp::add(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 11: vu::addabc(v, dest, fs, t); ref::arith_acc(w, dest, [&](int i) { return fp::add(w.vf[fs].w[i], t); }); break;
        case 12: vu::suba(v, dest, fs, ft); ref::arith_acc(w, dest, [&](int i) { return fp::sub(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 13: vu::subabc(v, dest, fs, t); ref::arith_acc(w, dest, [&](int i) { return fp::sub(w.vf[fs].w[i], t); }); break;
        case 14: vu::mula(v, dest, fs, ft); ref::arith_acc(w, dest, [&](int i) { return fp::mul(w.vf[fs].w[i], w.vf[ft].w[i]); }); break;
        case 15: vu::mulabc(v, dest, fs, t); ref::arith_acc(w, dest, [&](int i) { return fp::mul(w.vf[fs].w[i], t); }); break;
        case 16: vu::madda(v, dest, fs, ft); ref::arith_acc(w, dest, [&](int i) { return fp::add(w.acc.w[i], fp::mul(w.vf[fs].w[i], w.vf[ft].w[i])); }); break;
        case 17: vu::maddabc(v, dest, fs, t); ref::arith_acc(w, dest, [&](int i) { return fp::add(w.acc.w[i], fp::mul(w.vf[fs].w[i], t)); }); break;
        case 18: vu::msuba(v, dest, fs, ft); ref::arith_acc(w, dest, [&](int i) { return fp::sub(w.acc.w[i], fp::mul(w.vf[fs].w[i], w.vf[ft].w[i])); }); break;
        case 19: vu::msubabc(v, dest, fs, t); ref::arith_acc(w, dest, [&](int i) { return fp::sub(w.acc.w[i], fp::mul(w.vf[fs].w[i], t)); }); break;
        case 20: {
            vu::opmula(v, fs, ft);
            const Reg128 s = w.vf[fs], u = w.vf[ft];
            w.acc.w[0] = fp::mul(s.w[1], u.w[2]);
            w.acc.w[1] = fp::mul(s.w[2], u.w[0]);
            w.acc.w[2] = fp::mul(s.w[0], u.w[1]);
            ref::flags(w, w.acc, 14u);
            break;
        }
        default: {
            vu::opmsub(v, fd, fs, ft);
            const Reg128 s = w.vf[fs], u = w.vf[ft];
            Reg128 r = w.vf[fd];
            r.w[0] = fp::sub(w.acc.w[0], fp::mul(s.w[1], u.w[2]));
            r.w[1] = fp::sub(w.acc.w[1], fp::mul(s.w[2], u.w[0]));
            r.w[2] = fp::sub(w.acc.w[2], fp::mul(s.w[0], u.w[1]));
            ref::flags(w, r, 14u);
            if (fd) w.vf[fd] = r;
            break;
        }
        }
        ++checked;
        if (!same(v, w)) {
            if (bad++ < 10) std::printf("  instruction %d dest %X fd %u fs %u ft %u: different (mac %X/%X status %X/%X)\n", op, dest, fd, fs, ft, v.mac, w.mac, v.status, w.status);
        }
    }
    report("macro instructions against the scalar reference", checked, bad);
}

// One macro instruction: G false calls the normal form, G true the form without the FPCR switch (suffix _rz).
template <bool G>
void one(Vu0Regs &v, int op, unsigned dest, unsigned fd, unsigned fs, unsigned ft, std::uint32_t t) {
#define PS2_T_OP(name, ...) \
    if constexpr (G) vu::name##_rz(v, __VA_ARGS__); \
    else vu::name(v, __VA_ARGS__);
    switch (op) {
    case 0: PS2_T_OP(add, dest, fd, fs, ft) break;
    case 1: PS2_T_OP(addbc, dest, fd, fs, t) break;
    case 2: PS2_T_OP(sub, dest, fd, fs, ft) break;
    case 3: PS2_T_OP(subbc, dest, fd, fs, t) break;
    case 4: PS2_T_OP(mul, dest, fd, fs, ft) break;
    case 5: PS2_T_OP(mulbc, dest, fd, fs, t) break;
    case 6: PS2_T_OP(madd, dest, fd, fs, ft) break;
    case 7: PS2_T_OP(maddbc, dest, fd, fs, t) break;
    case 8: PS2_T_OP(msub, dest, fd, fs, ft) break;
    case 9: PS2_T_OP(msubbc, dest, fd, fs, t) break;
    case 10: PS2_T_OP(adda, dest, fs, ft) break;
    case 11: PS2_T_OP(addabc, dest, fs, t) break;
    case 12: PS2_T_OP(suba, dest, fs, ft) break;
    case 13: PS2_T_OP(subabc, dest, fs, t) break;
    case 14: PS2_T_OP(mula, dest, fs, ft) break;
    case 15: PS2_T_OP(mulabc, dest, fs, t) break;
    case 16: PS2_T_OP(madda, dest, fs, ft) break;
    case 17: PS2_T_OP(maddabc, dest, fs, t) break;
    case 18: PS2_T_OP(msuba, dest, fs, ft) break;
    case 19: PS2_T_OP(msubabc, dest, fs, t) break;
    case 20: PS2_T_OP(opmula, fs, ft) break;
    default: PS2_T_OP(opmsub, fd, fs, ft) break;
    }
#undef PS2_T_OP
}

// Groups of the generated code (recomp/codegen.cpp): a sequence of instructions between vu::fpcr_on and vu::fpcr_off
// with the _rz forms must give the same registers as the normal forms. fpcr_off must set the FPCR to its old value.
void groups(std::uint64_t count, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0, fpcr_bad = 0;
    for (std::uint64_t n = 0; n < count; ++n) {
        Vu0Regs v{};
        random_regs(v, sp);
        Vu0Regs w = v;
        struct Step { int op; unsigned dest, fd, fs, ft, lane; };
        Step steps[6];
        const unsigned len = 2u + rnd() % 5u;
        for (unsigned k = 0; k < len; ++k)
            steps[k] = {static_cast<int>(rnd() % 22u), rnd() & 15u, rnd() & 31u, rnd() & 31u, rnd() & 31u, rnd() & 3u};
        for (unsigned k = 0; k < len; ++k) {
            const Step &x = steps[k];
            one<false>(v, x.op, x.dest, x.fd, x.fs, x.ft, v.vf[x.ft].w[x.lane]);
        }
        const std::uint64_t before = vu::fpcr_on();
        for (unsigned k = 0; k < len; ++k) {
            const Step &x = steps[k];
            one<true>(w, x.op, x.dest, x.fd, x.fs, x.ft, w.vf[x.ft].w[x.lane]);
        }
        vu::fpcr_off(before);
        if (vu::fpcr_on() != before) ++fpcr_bad;
        vu::fpcr_off(before);
        ++checked;
        if (!same(v, w) && bad++ < 10) std::printf("  group %llu: different\n", static_cast<unsigned long long>(n));
    }
    report("groups of macro instructions without the FPCR switch", checked, bad + fpcr_bad);
}

// One macro instruction in the deferred form (suffix _rzd, eerecomp --defer-high).
void one_d(vu::Hi &hi, Vu0Regs &v, int op, unsigned dest, unsigned fd, unsigned fs, unsigned ft, std::uint32_t t) {
#define PS2_T_OP(name, ...) vu::name##_rzd(hi, v, __VA_ARGS__);
    switch (op) {
    case 0: PS2_T_OP(add, dest, fd, fs, ft) break;
    case 1: PS2_T_OP(addbc, dest, fd, fs, t) break;
    case 2: PS2_T_OP(sub, dest, fd, fs, ft) break;
    case 3: PS2_T_OP(subbc, dest, fd, fs, t) break;
    case 4: PS2_T_OP(mul, dest, fd, fs, ft) break;
    case 5: PS2_T_OP(mulbc, dest, fd, fs, t) break;
    case 6: PS2_T_OP(madd, dest, fd, fs, ft) break;
    case 7: PS2_T_OP(maddbc, dest, fd, fs, t) break;
    case 8: PS2_T_OP(msub, dest, fd, fs, ft) break;
    case 9: PS2_T_OP(msubbc, dest, fd, fs, t) break;
    case 10: PS2_T_OP(adda, dest, fs, ft) break;
    case 11: PS2_T_OP(addabc, dest, fs, t) break;
    case 12: PS2_T_OP(suba, dest, fs, ft) break;
    case 13: PS2_T_OP(subabc, dest, fs, t) break;
    case 14: PS2_T_OP(mula, dest, fs, ft) break;
    case 15: PS2_T_OP(mulabc, dest, fs, t) break;
    case 16: PS2_T_OP(madda, dest, fs, ft) break;
    case 17: PS2_T_OP(maddabc, dest, fs, t) break;
    case 18: PS2_T_OP(msuba, dest, fs, ft) break;
    case 19: PS2_T_OP(msubabc, dest, fs, t) break;
    case 20: PS2_T_OP(opmula, fs, ft) break;
    default: PS2_T_OP(opmsub, fd, fs, ft) break;
    }
#undef PS2_T_OP
}

// The same with dest as a constant and the call inlined, as in the generated units: an operation whose dest has only
// lanes of one half takes the two-lane form (vu.hpp, PS2_VU_HALF, AArch64).
template <unsigned D>
void one_dc(vu::Hi &hi, Vu0Regs &v, int op, unsigned fd, unsigned fs, unsigned ft, std::uint32_t t) {
#if defined(__clang__)
#define PS2_T_OP(name, ...) [[clang::always_inline]] vu::name##_rzd(hi, v, __VA_ARGS__);
#else
#define PS2_T_OP(name, ...) vu::name##_rzd(hi, v, __VA_ARGS__);
#endif
    switch (op) {
    case 0: PS2_T_OP(add, D, fd, fs, ft) break;
    case 1: PS2_T_OP(addbc, D, fd, fs, t) break;
    case 2: PS2_T_OP(sub, D, fd, fs, ft) break;
    case 3: PS2_T_OP(subbc, D, fd, fs, t) break;
    case 4: PS2_T_OP(mul, D, fd, fs, ft) break;
    case 5: PS2_T_OP(mulbc, D, fd, fs, t) break;
    case 6: PS2_T_OP(madd, D, fd, fs, ft) break;
    case 7: PS2_T_OP(maddbc, D, fd, fs, t) break;
    case 8: PS2_T_OP(msub, D, fd, fs, ft) break;
    case 9: PS2_T_OP(msubbc, D, fd, fs, t) break;
    case 10: PS2_T_OP(adda, D, fs, ft) break;
    case 11: PS2_T_OP(addabc, D, fs, t) break;
    case 12: PS2_T_OP(suba, D, fs, ft) break;
    case 13: PS2_T_OP(subabc, D, fs, t) break;
    case 14: PS2_T_OP(mula, D, fs, ft) break;
    case 15: PS2_T_OP(mulabc, D, fs, t) break;
    case 16: PS2_T_OP(madda, D, fs, ft) break;
    case 17: PS2_T_OP(maddabc, D, fs, t) break;
    case 18: PS2_T_OP(msuba, D, fs, ft) break;
    case 19: PS2_T_OP(msubabc, D, fs, t) break;
    case 20: PS2_T_OP(opmula, fs, ft) break;
    default: PS2_T_OP(opmsub, fd, fs, ft) break;
    }
#undef PS2_T_OP
}
template <unsigned... D>
void one_dk(std::integer_sequence<unsigned, D...>, vu::Hi &hi, Vu0Regs &v, int op, unsigned dest, unsigned fd, unsigned fs, unsigned ft, std::uint32_t t) {
    using Fn = void (*)(vu::Hi &, Vu0Regs &, int, unsigned, unsigned, unsigned, std::uint32_t);
    static constexpr Fn table[] = {one_dc<D>...};
    table[dest & 15u](hi, v, op, fd, fs, ft, t);
}

// Deferred segments of the generated code (codegen.cpp group_macro_ops with --defer-high): the _rzd forms, then vu::redo.
// If redo is true, the registers go back to the copy and the segment runs again with the _rz forms. The result must be
// the same as with the normal forms, with the flags on and off. Half of the registers are special values, thus many
// segments have a high result. The count of the segments that ran again is in the line.
// K true: dest as a constant (one_dk).
template <bool K>
void deferred(std::uint64_t count, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0, again = 0;
    const bool flags = vu::g_macro_flags;
    for (std::uint64_t n = 0; n < count; ++n) {
        vu::g_macro_flags = (n & 1u) != 0;
        Vu0Regs v{};
        random_regs(v, sp);
        Vu0Regs w = v;
        struct Step { int op; unsigned dest, fd, fs, ft, lane; };
        Step steps[6];
        const unsigned len = 2u + rnd() % 5u;
        for (unsigned k = 0; k < len; ++k)
            steps[k] = {static_cast<int>(rnd() % 22u), rnd() & 15u, rnd() & 31u, rnd() & 31u, rnd() & 31u, rnd() & 3u};
        for (unsigned k = 0; k < len; ++k) {
            const Step &x = steps[k];
            one<false>(v, x.op, x.dest, x.fd, x.fs, x.ft, v.vf[x.ft].w[x.lane]);
        }
        const std::uint64_t before = vu::fpcr_on();
        const Vu0Regs copy = w;
        vu::Hi hi{};
        for (unsigned k = 0; k < len; ++k) {
            const Step &x = steps[k];
            if constexpr (K) one_dk(std::make_integer_sequence<unsigned, 16>{}, hi, w, x.op, x.dest, x.fd, x.fs, x.ft, w.vf[x.ft].w[x.lane]);
            else one_d(hi, w, x.op, x.dest, x.fd, x.fs, x.ft, w.vf[x.ft].w[x.lane]);
        }
        if (vu::redo(hi)) {
            if (!vu::g_macro_flags) ++again;
            w = copy;
            for (unsigned k = 0; k < len; ++k) {
                const Step &x = steps[k];
                one<true>(w, x.op, x.dest, x.fd, x.fs, x.ft, w.vf[x.ft].w[x.lane]);
            }
        }
        vu::fpcr_off(before);
        ++checked;
        if (!same(v, w) && bad++ < 10) std::printf("  deferred segment %llu: different\n", static_cast<unsigned long long>(n));
    }
    vu::g_macro_flags = flags;
    std::printf("  %llu of %llu segments without flags ran again\n", static_cast<unsigned long long>(again), static_cast<unsigned long long>(checked / 2));
    report(K ? "deferred segments with dest as a constant (two-lane forms)" : "deferred segments (_rzd forms and redo)", checked, bad);
}
#endif

void mac_flags(std::uint64_t count, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0;
    for (std::uint64_t n = 0; n < count; ++n) {
        Reg128 r;
        for (auto &w : r.w) w = (rnd() & 1) ? sp[rnd() % sp.size()] : rnd();
        if (n % 7 == 0) r.w[rnd() & 3] = 0x7FFFFFFFu | (rnd() & 0x80000000u);
        const unsigned dest = rnd() & 15u;
        ++checked;
        if (vu::mac_value(r, dest) != vu::mac_value_generic(r, dest)) ++bad;
    }
    report("vector MAC flags against the scalar loop", checked, bad);
}

// The flags of the compiled vector programs: the vector form (vu_ops.hpp, flags with a v4u) against the scalar form (with a Reg128)
void program_flags(std::uint64_t count, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0;
    for (std::uint64_t n = 0; n < count; ++n) {
        Reg128 x;
        for (auto &w : x.w) w = (rnd() & 1) ? sp[rnd() % sp.size()] : rnd();
        if (n % 7 == 0) x.w[rnd() & 3] = 0x7FFFFFFFu | (rnd() & 0x80000000u);
        const unsigned dest = rnd() & 15u;
        Vu0Regs a{}, b{};
        a.status = b.status = rnd() & 0xFFFu;
        a.mac = b.mac = rnd() & 0xFFFFu;
        vuops::v4u v;
        std::memcpy(&v, &x, 16);
        vuops::flags(a, v, dest);
        vuops::flags(b, x, dest);
        ++checked;
        if (a.mac != b.mac || a.status != b.status) ++bad;
    }
    report("vector program flags against the scalar form", checked, bad);
}

}  // namespace

// FTOI0, FTOI4, FTOI12 and FTOI15 (vu::ftoi) against fp::to_fixed for each lane, with each dest mask: all exponents with
// edge mantissas and both signs, then random inputs. ft = fs and ft = 0 (no write) are in the random part.
void ftoi_check(std::uint64_t randoms, const std::vector<std::uint32_t> &sp) {
    std::uint64_t checked = 0, bad = 0;
    std::vector<std::uint32_t> in = sp;
    for (std::uint32_t e = 0; e < 256; ++e)
        for (std::uint32_t m : {0u, 1u, 0x400000u, 0x7FFFFFu})
            for (std::uint32_t s : {0u, 0x80000000u}) in.push_back(s | (e << 23) | m);
    for (std::uint64_t n = 0; n < randoms / 4; ++n) in.push_back(rnd());
    const int fractions[4] = {0, 4, 12, 15};
    for (std::size_t i = 0; i < in.size(); ++i) {
        const int fraction = fractions[i & 3];
        const unsigned dest = 1u + static_cast<unsigned>(i % 15u);
        const unsigned fs = 1u + static_cast<unsigned>(rnd() % 31u);
        unsigned ft = static_cast<unsigned>(rnd() % 32u);
        if ((i & 7u) == 0) ft = fs;
        Vu0Regs v{};
        for (int r = 1; r < 32; ++r)
            for (int k = 0; k < 4; ++k) v.vf[r].w[k] = rnd();
        for (int k = 0; k < 4; ++k) v.vf[fs].w[k] = in[(i + static_cast<std::size_t>(k) * 7u) % in.size()];
        Vu0Regs want = v;
        vu::ftoi_scalar(want, dest, ft, fs, fraction);
        vu::ftoi(v, dest, ft, fs, fraction);
        ++checked;
        if (std::memcmp(&v, &want, sizeof v) != 0) {
            if (bad < 4) std::printf("  ftoi%d dest %X ft %u fs %u x %08X: %08X, want %08X\n", fraction, dest, ft, fs, want.vf[fs].w[0], v.vf[ft].w[0], want.vf[ft].w[0]);
            ++bad;
        }
    }
    report("ftoi (FTOI0, FTOI4, FTOI12, FTOI15)", checked, bad);
}

int main(int argc, char **argv) {
    const std::uint64_t randoms = argc > 1 ? std::strtoull(argv[1], nullptr, 0) : 20000000ull;
    const std::vector<std::uint32_t> sp = specials();
#if defined(PS2_VU_MACRO_SIMD)
    {
        Pairs p;
        // all pairs of special values, each pair in each lane once (the other lanes hold the neighbours)
        for (std::size_t i = 0; i < sp.size(); ++i)
            for (std::size_t j = 0; j < sp.size(); ++j) {
                const std::uint32_t a[4] = {sp[i], sp[j], sp[(i + 1) % sp.size()], sp[(j + 3) % sp.size()]};
                const std::uint32_t b[4] = {sp[j], sp[i], sp[(j + 5) % sp.size()], sp[(i + 7) % sp.size()]};
                p.run(a, b);
            }
        report("special values (add, sub, mul)", p.checked, p.bad);
    }
    {
        Pairs p;
        for (std::uint64_t n = 0; n < randoms; n += 4) {
            std::uint32_t a[4], b[4];
            for (int i = 0; i < 4; ++i) {
                a[i] = rnd();
                // half of the pairs: exponents near each other (the subtraction that cancels bits, the carry)
                if (rnd() & 1) b[i] = (rnd() & 0x807FFFFFu) | ((((a[i] >> 23) & 0xFFu) + (rnd() % 7u) - 3u) & 0xFFu) << 23;
                else b[i] = rnd();
                if ((rnd() & 15) == 0) b[i] = a[i] ^ 0x80000000u ^ (rnd() & 7u);  // nearly equal magnitudes, other sign
            }
            p.run(a, b);
        }
        report("random pairs (add, sub, mul)", p.checked, p.bad);
    }
    instructions(randoms / 8, sp);
    groups(randoms / 32, sp);
    deferred<false>(randoms / 32, sp);
    deferred<true>(randoms / 32, sp);
#else
    std::printf("NOT RUN four-lane arithmetic: this build has no PS2_VU_MACRO_SIMD (AVX2 or AArch64)\n");
#endif
    ftoi_check(randoms, sp);
    mac_flags(randoms / 4, sp);
    program_flags(randoms / 4, sp);
    return g_failed ? 1 : 0;
}
