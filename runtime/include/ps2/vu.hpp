#pragma once

#include "cpu.hpp"
#include "fpu.hpp"
#include "memory.hpp"

#include <cstdint>
#include <cstdlib>
#include <cstring>

#if defined(__SSE2__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace ps2::vu {
// The report of PS2_VU_TIME, for a runner that ends with std::_Exit (no atexit functions).
void exit_reports();

inline bool lane(unsigned dest, int i) { return dest & (8u >> i); }

template <typename F>
inline void apply(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, F f) {
    Reg128 r = v.vf[fd];
    for (int i = 0; i < 4; ++i)
        if (lane(dest, i)) r.w[i] = f(i);
    if (fd) v.vf[fd] = r;
}

// The MAC flags of the lanes in dest: zero (bits 0-3), sign (bits 4-7) and overflow (bits 12-15). Lane x is bit 3 of a nibble.
inline std::uint32_t mac_value_generic(const Reg128 &r, unsigned dest) {
    std::uint32_t mac = 0;
    for (int i = 0; i < 4; ++i) {
        if (!lane(dest, i)) continue;
        const std::uint32_t bit = 3u - static_cast<std::uint32_t>(i);
        const std::uint32_t x = r.w[i];
        if (!(x & 0x7F800000u)) mac |= 1u << bit;
        if (x & 0x80000000u) mac |= 1u << (bit + 4);
        if ((x & 0x7FFFFFFFu) == 0x7FFFFFFFu) mac |= 1u << (bit + 12);
    }
    return mac;
}

// The same value as mac_value_generic for all inputs, with vector compares and no loop over the lanes
// (tests/vu_flags.cpp compares the two).
#if defined(__SSE2__)
inline constexpr std::uint8_t kMacReverse4[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
inline __attribute__((always_inline)) std::uint32_t mac_value(const Reg128 &r, unsigned dest) {
    __m128i x;
    std::memcpy(&x, &r, 16);
    const unsigned zero = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_and_si128(x, _mm_set1_epi32(0x7F800000)), _mm_setzero_si128()))));
    const unsigned sign = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(x)));
    const unsigned over = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_and_si128(x, _mm_set1_epi32(0x7FFFFFFF)), _mm_set1_epi32(0x7FFFFFFF)))));
    return (kMacReverse4[zero] & dest) | ((kMacReverse4[sign] & dest) << 4) | ((kMacReverse4[over] & dest) << 12);
}
#elif defined(__aarch64__)
inline __attribute__((always_inline)) std::uint32_t mac_value(const Reg128 &r, unsigned dest) {
    uint32x4_t x;
    std::memcpy(&x, &r, 16);
    // Each lane gets its flag bits at the MAC positions. The lanes have no common bits, thus the sum of the lanes is their OR.
    static constexpr std::uint32_t kZero[4] = {0x8u, 0x4u, 0x2u, 0x1u}, kSign[4] = {0x80u, 0x40u, 0x20u, 0x10u}, kOver[4] = {0x8000u, 0x4000u, 0x2000u, 0x1000u};
    const uint32x4_t zero = vandq_u32(vceqzq_u32(vandq_u32(x, vdupq_n_u32(0x7F800000u))), vld1q_u32(kZero));
    const uint32x4_t sign = vandq_u32(vreinterpretq_u32_s32(vshrq_n_s32(vreinterpretq_s32_u32(x), 31)), vld1q_u32(kSign));
    const uint32x4_t over = vandq_u32(vceqq_u32(vandq_u32(x, vdupq_n_u32(0x7FFFFFFFu)), vdupq_n_u32(0x7FFFFFFFu)), vld1q_u32(kOver));
    const std::uint32_t all = vaddvq_u32(vorrq_u32(vorrq_u32(zero, sign), over));
    return all & (dest | (dest << 4) | (dest << 12));
}
#else
inline std::uint32_t mac_value(const Reg128 &r, unsigned dest) { return mac_value_generic(r, dest); }
#endif

// The MAC and status flags of the macro operations (COP2) are about a third of their instructions. Only CFC2 of the
// registers 16 and 17 and a VU0 microprogram (its flag instructions start from these values) read them.
// PS2_VU0_MACRO_FLAGS=0 stops them for a game that has none of these readers. A reader turns them on again
// (macro_flags_needed in cop.cpp and vu_micro.cpp) with one line in the log: the values before it are old then.
inline bool g_macro_flags = [] {
    const char *e = std::getenv("PS2_VU0_MACRO_FLAGS");
    return !(e && e[0] == '0');
}();
void macro_flags_needed(const char *reader);

inline __attribute__((always_inline)) void macro_flags(PS2_NE Vu0Regs &v, const Reg128 &r, unsigned dest) {
    const std::uint32_t mac = mac_value(r, dest);
    v.mac = mac;
    std::uint32_t status = v.status & 0xFF0u;
    if (mac & 0x000Fu) status |= 0x1u;
    if (mac & 0x00F0u) status |= 0x2u;
    if (mac & 0xF000u) status |= 0x8u;
    status |= (status & 0xFu) << 6;
    v.status = (status & ~0x30u) | (v.status & 0x30u);
}

// Macro mode (COP2) arithmetic with four lanes at a time. The result is the same as fp::add and fp::mul (the
// truncating adder and multiplier of the console) for each lane and each input, but there are no branches that
// depend on the data. tests/vu_macro_simd.cpp compares the two on special and random inputs.
// Only AVX2 and AArch64 use it: these have a shift with a different count for each lane.
#if defined(__AVX2__) || defined(__aarch64__)
#define PS2_VU_MACRO_SIMD 1
namespace simd {

typedef std::uint32_t u4 __attribute__((vector_size(16)));
typedef std::int32_t i4 __attribute__((vector_size(16)));
typedef std::uint64_t u4w __attribute__((vector_size(32)));
typedef float f4 __attribute__((vector_size(16)));

#define PS2_VU_SIMD_INLINE inline __attribute__((always_inline))

PS2_VU_SIMD_INLINE u4 load(const Reg128 &r) {
    u4 v;
    std::memcpy(&v, &r, 16);
    return v;
}
PS2_VU_SIMD_INLINE Reg128 to_reg(u4 v) {
    Reg128 r;
    std::memcpy(&r, &v, 16);
    return r;
}
PS2_VU_SIMD_INLINE u4 splat(std::uint32_t x) { return u4{x, x, x, x}; }
PS2_VU_SIMD_INLINE u4 sel(i4 mask, u4 yes, u4 no) { return ((u4)mask & yes) | (~(u4)mask & no); }
// All bits of a lane set for each lane in dest (x is bit 3)
PS2_VU_SIMD_INLINE i4 dest_mask(unsigned dest) {
    const u4 d = splat(dest) & u4{8u, 4u, 2u, 1u};
    return d != 0u;
}

// The count of leading zero bits, for 0 < x < 2^25
PS2_VU_SIMD_INLINE u4 clz25(u4 x) {
#if defined(__aarch64__)
    return vclzq_u32(x);
#else
    // Below 2^24 the conversion to float is exact and its exponent is the position of the highest bit.
    const f4 f = __builtin_convertvector((i4)x, f4);
    const u4 lz = 158u - ((u4)f >> 23);
    return sel(x >= 0x01000000u, splat(7u), lz);
#endif
}

// fp::pack for each lane: e above 255 gives the largest magnitude, e of 0 or below gives a zero with the sign
PS2_VU_SIMD_INLINE u4 pack(u4 sign, i4 e, u4 m) {
    const u4 normal = sign | ((u4)e << 23) | (m & 0x7FFFFFu);
    return sel(e > 255, sign | 0x7FFFFFFFu, sel(e <= 0, sign, normal));
}

PS2_VU_SIMD_INLINE u4 flush(u4 x) { return sel((x & 0x7F800000u) == 0u, x & 0x80000000u, x); }

// fp::add for each lane
PS2_VU_SIMD_INLINE u4 add4_exact(u4 a, u4 b) {
    a = flush(a);
    b = flush(b);
    const u4 aa = a & 0x7FFFFFFFu, ba = b & 0x7FFFFFFFu;
    const i4 swap = (i4)ba > (i4)aa;
    const u4 hi = sel(swap, b, a), lo = sel(swap, a, b);
    const u4 ha = hi & 0x7FFFFFFFu, la = lo & 0x7FFFFFFFu;
    const i4 e = (i4)(ha >> 23);
    const u4 diff = (u4)(e - (i4)(la >> 23));
    const u4 ma = ((ha & 0x7FFFFFu) | 0x800000u) << 1;
    // fp::add takes 0 for a difference above 25. Here the shift does it: the operand has 25 bits.
    const u4 mb = (((la & 0x7FFFFFu) | 0x800000u) << 1) >> __builtin_elementwise_min(diff, splat(31u));
    const i4 opposite = ((hi ^ lo) & 0x80000000u) != 0u;
    // different signs: subtract and move the highest bit to bit 24
    const u4 ms = ma - mb;
    const u4 shift = __builtin_elementwise_min(clz25(ms), splat(31u)) - 7u;
    const u4 msn = ms << (shift & 31u);
    const i4 es = e - (i4)shift;
    // same signs: add, a carry moves the result one bit to the right
    const u4 md = ma + mb;
    const i4 carry = (md & 0x2000000u) != 0u;
    const u4 mdn = sel(carry, md >> 1, md);
    const i4 ed = e - carry;
    u4 r = pack(hi & 0x80000000u, (i4)sel(opposite, (u4)es, (u4)ed), sel(opposite, msn, mdn) >> 1);
    r = sel(opposite & (ms == 0u), splat(0u), r);
    r = sel(aa == 0u, b, r);
    return sel(ba == 0u, sel(aa != 0u, a, a & b), r);
}


// fp::mul for each lane
PS2_VU_SIMD_INLINE u4 mul4_exact(u4 a, u4 b) {
    const u4 sign = (a ^ b) & 0x80000000u;
    const u4 ea = (a >> 23) & 0xFFu, eb = (b >> 23) & 0xFFu;
    const u4w m = __builtin_convertvector((a & 0x7FFFFFu) | 0x800000u, u4w) * __builtin_convertvector((b & 0x7FFFFFu) | 0x800000u, u4w);
    // The product has 47 or 48 bits. t has 24 or 25 bits, a 25-bit t is the case "m >> 47" of fp::mul.
    const u4 t = __builtin_convertvector(m >> 23, u4);
    const i4 top = t >= 0x01000000u;
    const i4 e = (i4)(ea + eb) - 127 - top;
    const u4 r = pack(sign, e, sel(top, t >> 1, t));
    return sel((ea == 0u) | (eb == 0u), sign, r);
}

#if defined(__aarch64__)
// The float unit of the A53 gives the same bits as fp::add and fp::mul in the mode "round toward zero" with "flush to zero" (FZ):
// - fp::mul cuts the exact product to 24 bits. That is the product rounded toward zero. FZ gives a zero with the sign for a zero
//   exponent at the input and for a result below the smallest normal float, as pack() does.
// - fp::add cuts the smaller operand below the guard bit before the add: for an exponent difference d it loses d - 1 bits, for
//   d >= 25 all bits. cut() clears these bits first. Then the sum of the two operands is exact before the rounding, and the
//   rounding toward zero gives the bits of fp::add (also the +0 of x - x and the sign of the zeros).
// - The VU has no infinity and no NaN: the exponent 255 is a number, and a result above the largest float is the largest value
//   with the exponent 255. On the A53 an input with the exponent 255 gives a result with the exponent 255 (infinity or NaN), and
//   an overflow gives the largest finite float (exponent 254) in this mode. Thus a result with an exponent of 254 or more in a
//   lane (high_result) goes to the exact form (add4_exact, mul4_exact). All other results have the bits of the VU. One check
//   of the result replaces the checks of the two input exponents. In the GoW2 fight 0.36 % of the operations have such a
//   result in a lane, but only 0.006 % in a lane of dest (KNOWLEDGE K275 of fpga-recomp).
// The FPCR has the mode only between the two MSR instructions. The "+w" operands tie the float operation to them, so the compiler
// cannot move it out. Use these functions only in functions that have no other float operation (the macro instructions).
// Test: tests/vu_macro_simd.cpp (special values and random pairs against fp::add and fp::mul).
PS2_VU_SIMD_INLINE bool high_result(u4 r) {
    return vmaxvq_u32(vcgeq_u32(vshlq_n_u32((uint32x4_t)r, 1), vdupq_n_u32(0xFE000000u))) != 0u;
}
// Clears the bits of the operand with the smaller exponent that fp::add loses: d - 1 bits for an exponent difference d of
// 1 to 24, the full operand (the result is +0) for d of 25 or more. The other operand is not zero then.
// Byte 0 of x >> 23 is the exponent (byte 1 holds the sign). UQSUB on the bytes gives in byte 0 the amount d by which the
// exponent of an operand is smaller than the other one (0 for the larger one). The table gives for d the shift of a mask
// of low bits (USHL of all ones with a negative count is a right shift): -32 (no bit) for d 0 and 1, d - 33 (d - 1 bits)
// for d 2 to 24, 0 (all bits) for d 25 to 31. TBL gives 0 (all bits) for an index of 32 or more. USHL reads only byte 0
// of the count. The A53 does a 128-bit vector instruction in two clocks: this form has 10 instructions, the form
// before had 14 (a micro benchmark on the ZCU106: add with cut 20.2 ns against 24.4 ns).
alignas(16) inline constexpr std::int8_t kCutShift[32] = {-32, -32, -31, -30, -29, -28, -27, -26, -25, -24, -23, -22, -21, -20, -19, -18,
                                                          -17, -16, -15, -14, -13, -12, -11, -10, -9, 0, 0, 0, 0, 0, 0, 0};
PS2_VU_SIMD_INLINE void cut(u4 &a, u4 &b) {
    const uint8x16x2_t table = vld1q_u8_x2(reinterpret_cast<const std::uint8_t *>(kCutShift));
    const uint8x16_t ea = vreinterpretq_u8_u32(vshrq_n_u32((uint32x4_t)a, 23)), eb = vreinterpretq_u8_u32(vshrq_n_u32((uint32x4_t)b, 23));
    const uint8x16_t sa = vqtbl2q_u8(table, vqsubq_u8(eb, ea)), sb = vqtbl2q_u8(table, vqsubq_u8(ea, eb));
    a = (u4)vbicq_u32((uint32x4_t)a, vshlq_u32(vdupq_n_u32(~0u), vreinterpretq_s32_u8(sa)));
    b = (u4)vbicq_u32((uint32x4_t)b, vshlq_u32(vdupq_n_u32(~0u), vreinterpretq_s32_u8(sb)));
}
PS2_VU_SIMD_INLINE std::uint64_t fpcr_rz() {
    std::uint64_t old;
    asm volatile("mrs %0, fpcr" : "=r"(old));
    return old;
}
// S false: the caller has set the mode before (fpcr_on, fpcr_off). The empty asm after the operation keeps the sum and
// the product apart (no fused multiply-add). The empty asm before the operation ties the operands to a place after the
// MSR of fpcr_on. Without it the compiler can do the operation before that MSR, when it has the operands in registers
// from before: the asm of fpcr_on does not stop a value that the compiler does not load from the memory again (PS2_NE,
// attr.hpp).
template <bool S = true>
PS2_VU_SIMD_INLINE u4 add4(u4 a, u4 b) {
    u4 ca = a, cb = b;
    cut(ca, cb);
    f4 r;
    if constexpr (!S) {
        f4 fa = (f4)ca, fb = (f4)cb;
        asm volatile("" : "+w"(fa), "+w"(fb));
        r = fa + fb;
        asm volatile("" : "+w"(r));
    } else {
        const std::uint64_t old = fpcr_rz(), mode = old | (1u << 24) | (3u << 22);
        f4 fa = (f4)ca, fb = (f4)cb;
        asm volatile("msr fpcr, %2" : "+w"(fa), "+w"(fb) : "r"(mode));
        r = fa + fb;
        asm volatile("msr fpcr, %1" : "+w"(r) : "r"(old));
    }
    if (__builtin_expect(high_result((u4)r), 0)) return add4_exact(a, b);
    return (u4)r;
}
template <bool S = true>
PS2_VU_SIMD_INLINE u4 mul4(u4 a, u4 b) {
    f4 r;
    if constexpr (!S) {
        f4 fa = (f4)a, fb = (f4)b;
        asm volatile("" : "+w"(fa), "+w"(fb));
        r = fa * fb;
        asm volatile("" : "+w"(r));
    } else {
        const std::uint64_t old = fpcr_rz(), mode = old | (1u << 24) | (3u << 22);
        f4 fa = (f4)a, fb = (f4)b;
        asm volatile("msr fpcr, %2" : "+w"(fa), "+w"(fb) : "r"(mode));
        r = fa * fb;
        asm volatile("msr fpcr, %1" : "+w"(r) : "r"(old));
    }
    if (__builtin_expect(high_result((u4)r), 0)) return mul4_exact(a, b);
    return (u4)r;
}
// Deferred check (eerecomp --defer-high): add4d and mul4d do not branch on a high result. They set the lanes of the high
// results in h, and the caller checks h one time for a segment of operations (redo). The caller must have set the mode.
PS2_VU_SIMD_INLINE u4 high_mask(u4 r) { return (u4)vcgeq_u32(vshlq_n_u32((uint32x4_t)r, 1), vdupq_n_u32(0xFE000000u)); }
PS2_VU_SIMD_INLINE u4 add4d(u4 &h, u4 a, u4 b) {
    u4 ca = a, cb = b;
    cut(ca, cb);
    f4 fa = (f4)ca, fb = (f4)cb;
    asm volatile("" : "+w"(fa), "+w"(fb));
    f4 r = fa + fb;
    asm volatile("" : "+w"(r));
    h |= high_mask((u4)r);
    return (u4)r;
}
PS2_VU_SIMD_INLINE u4 mul4d(u4 &h, u4 a, u4 b) {
    f4 fa = (f4)a, fb = (f4)b;
    asm volatile("" : "+w"(fa), "+w"(fb));
    f4 r = fa * fb;
    asm volatile("" : "+w"(r));
    h |= high_mask((u4)r);
    return (u4)r;
}
// Two lanes (64-bit vectors) for an operation whose dest has only lanes of one half (x and y, or z and w). The A53 does
// a 64-bit vector instruction in one clock and a 128-bit vector instruction in two. The bits are those of add4d and mul4d.
typedef std::uint32_t u2 __attribute__((vector_size(8)));
typedef std::int32_t i2 __attribute__((vector_size(8)));
typedef float f2 __attribute__((vector_size(8)));
PS2_VU_SIMD_INLINE u2 splat2(std::uint32_t x) { return u2{x, x}; }
PS2_VU_SIMD_INLINE u2 high_mask2(u2 r) { return (u2)vcge_u32(vshl_n_u32((uint32x2_t)r, 1), vdup_n_u32(0xFE000000u)); }
PS2_VU_SIMD_INLINE void cut2(u2 &a, u2 &b) {  // cut for two lanes
    const uint8x16x2_t table = vld1q_u8_x2(reinterpret_cast<const std::uint8_t *>(kCutShift));
    const uint8x8_t ea = vreinterpret_u8_u32(vshr_n_u32((uint32x2_t)a, 23)), eb = vreinterpret_u8_u32(vshr_n_u32((uint32x2_t)b, 23));
    const uint8x8_t sa = vqtbl2_u8(table, vqsub_u8(eb, ea)), sb = vqtbl2_u8(table, vqsub_u8(ea, eb));
    a = (u2)vbic_u32((uint32x2_t)a, vshl_u32(vdup_n_u32(~0u), vreinterpret_s32_u8(sa)));
    b = (u2)vbic_u32((uint32x2_t)b, vshl_u32(vdup_n_u32(~0u), vreinterpret_s32_u8(sb)));
}
PS2_VU_SIMD_INLINE u2 add2d(u2 &h, u2 a, u2 b) {
    u2 ca = a, cb = b;
    cut2(ca, cb);
    f2 fa = (f2)ca, fb = (f2)cb;
    asm volatile("" : "+w"(fa), "+w"(fb));
    f2 r = fa + fb;
    asm volatile("" : "+w"(r));
    h |= high_mask2((u2)r);
    return (u2)r;
}
PS2_VU_SIMD_INLINE u2 mul2d(u2 &h, u2 a, u2 b) {
    f2 fa = (f2)a, fb = (f2)b;
    asm volatile("" : "+w"(fa), "+w"(fb));
    f2 r = fa * fb;
    asm volatile("" : "+w"(r));
    h |= high_mask2((u2)r);
    return (u2)r;
}
PS2_VU_SIMD_INLINE u2 sub2d(u2 &h, u2 a, u2 b) { return add2d(h, a, b ^ 0x80000000u); }
#else
template <bool S = true>
PS2_VU_SIMD_INLINE u4 add4(u4 a, u4 b) { return add4_exact(a, b); }
template <bool S = true>
PS2_VU_SIMD_INLINE u4 mul4(u4 a, u4 b) { return mul4_exact(a, b); }
// The exact forms have no high result: h does not change.
PS2_VU_SIMD_INLINE u4 add4d(u4 &, u4 a, u4 b) { return add4_exact(a, b); }
PS2_VU_SIMD_INLINE u4 mul4d(u4 &, u4 a, u4 b) { return mul4_exact(a, b); }
#endif
PS2_VU_SIMD_INLINE u4 sub4d(u4 &h, u4 a, u4 b) { return add4d(h, a, b ^ 0x80000000u); }

template <bool S = true>
PS2_VU_SIMD_INLINE u4 sub4(u4 a, u4 b) { return add4<S>(a, b ^ 0x80000000u); }

#undef PS2_VU_SIMD_INLINE

}  // namespace simd
#endif

template <typename F>
inline void arith(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, F f) {
    Reg128 r = v.vf[fd];
    for (int i = 0; i < 4; ++i)
        if (lane(dest, i)) r.w[i] = f(i);
    if (g_macro_flags) macro_flags(v, r, dest);
    if (fd) v.vf[fd] = r;
}

template <typename F>
inline void arith_acc(PS2_NE Vu0Regs &v, unsigned dest, F f) {
    Reg128 r = v.acc;
    for (int i = 0; i < 4; ++i)
        if (lane(dest, i)) r.w[i] = f(i);
    if (g_macro_flags) macro_flags(v, r, dest);
    v.acc = r;
}

#if defined(PS2_VU_MACRO_SIMD)
#define PS2_VU_SIMD_ALWAYS inline __attribute__((always_inline))
// The flags with the result as a value: the result stays in a vector register. With a reference (macro_flags) the result
// went through the stack in each operation, also with PS2_VU0_MACRO_FLAGS=0. A call (a cold function) is worse: the
// caller then keeps its vector registers on the stack (K234 of fpga-recomp).
PS2_VU_SIMD_ALWAYS void macro_flags_value(PS2_NE Vu0Regs &v, simd::u4 r, unsigned dest) {
    macro_flags(v, simd::to_reg(r), dest);
}
// The result goes into the lanes of dest of fd (of ACC), the flags come from the lanes of dest. The inputs are read
// before the write, as in arith: fd can be one of the sources.
PS2_INLINE_HELPER void arith4(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, simd::u4 value) {
    const simd::u4 r = simd::sel(simd::dest_mask(dest), value, simd::load(v.vf[fd]));
    if (__builtin_expect(g_macro_flags, 0)) macro_flags_value(v, r, dest);
    if (fd) v.vf[fd] = simd::to_reg(r);
}
PS2_INLINE_HELPER void arith4_acc(PS2_NE Vu0Regs &v, unsigned dest, simd::u4 value) {
    const simd::u4 r = simd::sel(simd::dest_mask(dest), value, simd::load(v.acc));
    if (__builtin_expect(g_macro_flags, 0)) macro_flags_value(v, r, dest);
    v.acc = simd::to_reg(r);
}
PS2_INLINE_HELPER simd::u4 vf4(PS2_NE const Vu0Regs &v, unsigned i) { return simd::load(v.vf[i]); }
// The deferred forms (_rzd): no flags, and the high lanes h of the lanes of dest go into hi. A lane outside dest does not
// change fd, thus its high result has no effect. h is a reference: the value argument sets it before the body reads it.
PS2_INLINE_HELPER void arith4d(simd::u4 &hi, const simd::u4 &h, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, simd::u4 value) {
    hi |= h & (simd::u4)simd::dest_mask(dest);
    const simd::u4 r = simd::sel(simd::dest_mask(dest), value, simd::load(v.vf[fd]));
    if (fd) v.vf[fd] = simd::to_reg(r);
}
PS2_INLINE_HELPER void arith4_accd(simd::u4 &hi, const simd::u4 &h, PS2_NE Vu0Regs &v, unsigned dest, simd::u4 value) {
    hi |= h & (simd::u4)simd::dest_mask(dest);
    v.acc = simd::to_reg(simd::sel(simd::dest_mask(dest), value, simd::load(v.acc)));
}
#if defined(__aarch64__)
// The two-lane forms of the deferred operations. PS2_VU_HALF(dest): 0 if dest has only x and y, 2 if dest has only z and
// w, else -1 (four lanes). The units give dest as a constant: in an inlined operation the choice has no cost. (Clang
// makes __builtin_constant_p false in a function that is not always_inline, thus the test is on the value.)
#define PS2_VU_HALF(dest) (((dest) & 3u) == 0u ? 0 : ((dest) & 12u) == 0u ? 2 : -1)
PS2_INLINE_HELPER simd::u2 load2(const Reg128 &r, int o) {
    simd::u2 v;
    std::memcpy(&v, &r.w[o], 8);
    return v;
}
PS2_INLINE_HELPER simd::u2 vf2(PS2_NE const Vu0Regs &v, unsigned i, int o) { return load2(v.vf[i], o); }
PS2_INLINE_HELPER simd::u2 dest_mask2(unsigned dest, int o) {
    return (simd::u2)((simd::u2{dest, dest} & simd::u2{8u >> o, 4u >> o}) != 0u);
}
PS2_INLINE_HELPER void arith2d(simd::u4 &hi, const simd::u2 &h, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, int o, simd::u2 value) {
    const simd::u2 m = dest_mask2(dest, o), hm = h & m;
    hi |= __builtin_shufflevector(hm, simd::u2{}, 0, 1, 2, 3);
    if (fd) {
        const simd::u2 r = (m & value) | (~m & load2(v.vf[fd], o));
        std::memcpy(&v.vf[fd].w[o], &r, 8);
    }
}
PS2_INLINE_HELPER void arith2_accd(simd::u4 &hi, const simd::u2 &h, PS2_NE Vu0Regs &v, unsigned dest, int o, simd::u2 value) {
    const simd::u2 m = dest_mask2(dest, o), hm = h & m;
    hi |= __builtin_shufflevector(hm, simd::u2{}, 0, 1, 2, 3);
    const simd::u2 r = (m & value) | (~m & load2(v.acc, o));
    std::memcpy(&v.acc.w[o], &r, 8);
}
#endif
// One copy of each instruction for the whole program: the generated units call them at about 16000 places.
// PS2_VU_MACRO_INLINE=1 (for a PGO build): the compiler can inline them where the profile shows hot calls. On the
// ZCU106 (fight of GoW2) this gave 1.17 ms less CPU time on the emulation thread for each frame.
#if defined(PS2_VU_MACRO_INLINE) && PS2_VU_MACRO_INLINE
#define PS2_VU_MACRO_OP inline
#else
#define PS2_VU_MACRO_OP inline __attribute__((noinline))
#endif

template <bool S = true>
PS2_VU_MACRO_OP void add(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) { arith4(v, dest, fd, simd::add4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void addbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) { arith4(v, dest, fd, simd::add4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void sub(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) { arith4(v, dest, fd, simd::sub4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void subbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) { arith4(v, dest, fd, simd::sub4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void mul(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) { arith4(v, dest, fd, simd::mul4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void mulbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) { arith4(v, dest, fd, simd::mul4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void madd(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith4(v, dest, fd, simd::add4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), vf4(v, ft))));
}
template <bool S = true>
PS2_VU_MACRO_OP void maddbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith4(v, dest, fd, simd::add4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), simd::splat(t))));
}
template <bool S = true>
PS2_VU_MACRO_OP void msub(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith4(v, dest, fd, simd::sub4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), vf4(v, ft))));
}
template <bool S = true>
PS2_VU_MACRO_OP void msubbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith4(v, dest, fd, simd::sub4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), simd::splat(t))));
}
inline void max(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    apply(v, dest, fd, [&](int i) { return fp::vu_max(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void maxbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    apply(v, dest, fd, [&](int i) { return fp::vu_max(v.vf[fs].w[i], t); });
}
inline void mini(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    apply(v, dest, fd, [&](int i) { return fp::vu_min(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void minibc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    apply(v, dest, fd, [&](int i) { return fp::vu_min(v.vf[fs].w[i], t); });
}

template <bool S = true>
PS2_VU_MACRO_OP void adda(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) { arith4_acc(v, dest, simd::add4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void addabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) { arith4_acc(v, dest, simd::add4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void suba(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) { arith4_acc(v, dest, simd::sub4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void subabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) { arith4_acc(v, dest, simd::sub4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void mula(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) { arith4_acc(v, dest, simd::mul4<S>(vf4(v, fs), vf4(v, ft))); }
template <bool S = true>
PS2_VU_MACRO_OP void mulabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) { arith4_acc(v, dest, simd::mul4<S>(vf4(v, fs), simd::splat(t))); }
template <bool S = true>
PS2_VU_MACRO_OP void madda(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith4_acc(v, dest, simd::add4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), vf4(v, ft))));
}
template <bool S = true>
PS2_VU_MACRO_OP void maddabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith4_acc(v, dest, simd::add4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), simd::splat(t))));
}
template <bool S = true>
PS2_VU_MACRO_OP void msuba(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith4_acc(v, dest, simd::sub4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), vf4(v, ft))));
}
template <bool S = true>
PS2_VU_MACRO_OP void msubabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith4_acc(v, dest, simd::sub4<S>(simd::load(v.acc), simd::mul4<S>(vf4(v, fs), simd::splat(t))));
}

// ACC.xyz = fs.yzx * ft.zxy, ACC.w stays. OPMSUB: fd.xyz = ACC.xyz - fs.yzx * ft.zxy, fd.w stays.
template <bool S = true>
PS2_INLINE_HELPER simd::u4 outer4(PS2_NE const Vu0Regs &v, unsigned fs, unsigned ft) {
    const simd::u4 s = vf4(v, fs), t = vf4(v, ft);
    return simd::mul4<S>(__builtin_shufflevector(s, s, 1, 2, 0, 3), __builtin_shufflevector(t, t, 2, 0, 1, 3));
}
template <bool S = true>
PS2_VU_MACRO_OP void opmula(PS2_NE Vu0Regs &v, unsigned fs, unsigned ft) { arith4_acc(v, 14u, outer4<S>(v, fs, ft)); }
template <bool S = true>
PS2_VU_MACRO_OP void opmsub(PS2_NE Vu0Regs &v, unsigned fd, unsigned fs, unsigned ft) { arith4(v, 14u, fd, simd::sub4<S>(simd::load(v.acc), outer4<S>(v, fs, ft))); }
PS2_INLINE_HELPER simd::u4 outer4d(simd::u4 &h, PS2_NE const Vu0Regs &v, unsigned fs, unsigned ft) {
    const simd::u4 s = vf4(v, fs), t = vf4(v, ft);
    return simd::mul4d(h, __builtin_shufflevector(s, s, 1, 2, 0, 3), __builtin_shufflevector(t, t, 2, 0, 1, 3));
}
// The deferred forms of the operations (eerecomp --defer-high, codegen.cpp group_macro_ops). The mode is set (as _rz).
PS2_VU_MACRO_OP void add_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::add2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::add4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void addbc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::add2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::add4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void sub_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::sub2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::sub4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void subbc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::sub2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::sub4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void mul_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::mul4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void mulbc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::mul4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void madd_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::add2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o))));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::add4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), vf4(v, ft))));
}
PS2_VU_MACRO_OP void maddbc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::add2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t))));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::add4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), simd::splat(t))));
}
PS2_VU_MACRO_OP void msub_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::sub2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o))));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::sub4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), vf4(v, ft))));
}
PS2_VU_MACRO_OP void msubbc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2d(hi, h2, v, dest, fd, o, simd::sub2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t))));
        return;
    }
#endif
    simd::u4 h{};
    arith4d(hi, h, v, dest, fd, simd::sub4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), simd::splat(t))));
}
PS2_VU_MACRO_OP void adda_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::add2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::add4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void addabc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::add2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::add4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void suba_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::sub2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::sub4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void subabc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::sub2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::sub4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void mula_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::mul4d(h, vf4(v, fs), vf4(v, ft)));
}
PS2_VU_MACRO_OP void mulabc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t)));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::mul4d(h, vf4(v, fs), simd::splat(t)));
}
PS2_VU_MACRO_OP void madda_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::add2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o))));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::add4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), vf4(v, ft))));
}
PS2_VU_MACRO_OP void maddabc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::add2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t))));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::add4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), simd::splat(t))));
}
PS2_VU_MACRO_OP void msuba_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::sub2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), vf2(v, ft, o))));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::sub4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), vf4(v, ft))));
}
PS2_VU_MACRO_OP void msubabc_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
#if defined(__aarch64__)
    if (const int o = PS2_VU_HALF(dest); o >= 0) {
        simd::u2 h2{};
        arith2_accd(hi, h2, v, dest, o, simd::sub2d(h2, load2(v.acc, o), simd::mul2d(h2, vf2(v, fs, o), simd::splat2(t))));
        return;
    }
#endif
    simd::u4 h{};
    arith4_accd(hi, h, v, dest, simd::sub4d(h, simd::load(v.acc), simd::mul4d(h, vf4(v, fs), simd::splat(t))));
}
PS2_VU_MACRO_OP void opmula_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned fs, unsigned ft) {
    simd::u4 h{};
    arith4_accd(hi, h, v, 14u, outer4d(h, v, fs, ft));
}
PS2_VU_MACRO_OP void opmsub_rzd(simd::u4 &hi, PS2_NE Vu0Regs &v, unsigned fd, unsigned fs, unsigned ft) {
    simd::u4 h{};
    arith4d(hi, h, v, 14u, fd, simd::sub4d(h, simd::load(v.acc), outer4d(h, v, fs, ft)));
}
#else
inline void add(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith(v, dest, fd, [&](int i) { return fp::add(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void addbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith(v, dest, fd, [&](int i) { return fp::add(v.vf[fs].w[i], t); });
}
inline void sub(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith(v, dest, fd, [&](int i) { return fp::sub(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void subbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith(v, dest, fd, [&](int i) { return fp::sub(v.vf[fs].w[i], t); });
}
inline void mul(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith(v, dest, fd, [&](int i) { return fp::mul(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void mulbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith(v, dest, fd, [&](int i) { return fp::mul(v.vf[fs].w[i], t); });
}
inline void madd(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith(v, dest, fd, [&](int i) { return fp::add(v.acc.w[i], fp::mul(v.vf[fs].w[i], v.vf[ft].w[i])); });
}
inline void maddbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith(v, dest, fd, [&](int i) { return fp::add(v.acc.w[i], fp::mul(v.vf[fs].w[i], t)); });
}
inline void msub(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    arith(v, dest, fd, [&](int i) { return fp::sub(v.acc.w[i], fp::mul(v.vf[fs].w[i], v.vf[ft].w[i])); });
}
inline void msubbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    arith(v, dest, fd, [&](int i) { return fp::sub(v.acc.w[i], fp::mul(v.vf[fs].w[i], t)); });
}
inline void max(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    apply(v, dest, fd, [&](int i) { return fp::vu_max(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void maxbc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    apply(v, dest, fd, [&](int i) { return fp::vu_max(v.vf[fs].w[i], t); });
}
inline void mini(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    apply(v, dest, fd, [&](int i) { return fp::vu_min(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void minibc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fd, unsigned fs, std::uint32_t t) {
    apply(v, dest, fd, [&](int i) { return fp::vu_min(v.vf[fs].w[i], t); });
}

inline void adda(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith_acc(v, dest, [&](int i) { return fp::add(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void addabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith_acc(v, dest, [&](int i) { return fp::add(v.vf[fs].w[i], t); });
}
inline void suba(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith_acc(v, dest, [&](int i) { return fp::sub(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void subabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith_acc(v, dest, [&](int i) { return fp::sub(v.vf[fs].w[i], t); });
}
inline void mula(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith_acc(v, dest, [&](int i) { return fp::mul(v.vf[fs].w[i], v.vf[ft].w[i]); });
}
inline void mulabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith_acc(v, dest, [&](int i) { return fp::mul(v.vf[fs].w[i], t); });
}
inline void madda(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith_acc(v, dest, [&](int i) { return fp::add(v.acc.w[i], fp::mul(v.vf[fs].w[i], v.vf[ft].w[i])); });
}
inline void maddabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith_acc(v, dest, [&](int i) { return fp::add(v.acc.w[i], fp::mul(v.vf[fs].w[i], t)); });
}
inline void msuba(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, unsigned ft) {
    arith_acc(v, dest, [&](int i) { return fp::sub(v.acc.w[i], fp::mul(v.vf[fs].w[i], v.vf[ft].w[i])); });
}
inline void msubabc(PS2_NE Vu0Regs &v, unsigned dest, unsigned fs, std::uint32_t t) {
    arith_acc(v, dest, [&](int i) { return fp::sub(v.acc.w[i], fp::mul(v.vf[fs].w[i], t)); });
}

inline void opmula(PS2_NE Vu0Regs &v, unsigned fs, unsigned ft) {
    const Reg128 s = v.vf[fs], t = v.vf[ft];
    v.acc.w[0] = fp::mul(s.w[1], t.w[2]);
    v.acc.w[1] = fp::mul(s.w[2], t.w[0]);
    v.acc.w[2] = fp::mul(s.w[0], t.w[1]);
    macro_flags(v, v.acc, 14u);
}

inline void opmsub(PS2_NE Vu0Regs &v, unsigned fd, unsigned fs, unsigned ft) {
    const Reg128 s = v.vf[fs], t = v.vf[ft];
    Reg128 r = v.vf[fd];
    r.w[0] = fp::sub(v.acc.w[0], fp::mul(s.w[1], t.w[2]));
    r.w[1] = fp::sub(v.acc.w[1], fp::mul(s.w[2], t.w[0]));
    r.w[2] = fp::sub(v.acc.w[2], fp::mul(s.w[0], t.w[1]));
    macro_flags(v, r, 14u);
    if (fd) v.vf[fd] = r;
}

#endif

// Groups of macro instructions (recomp/codegen.cpp): fpcr_on sets the mode of add4 and mul4 one time for the group, the
// operations with the suffix _rz do not change the FPCR, and fpcr_off sets the old FPCR again. The code of a group has
// no other float operation: only these operations, integer operations and ld128_rz, st128_rz. These give the old FPCR
// to the slow memory path, because a handler can use float operations.
#if defined(PS2_VU_MACRO_SIMD) && defined(__aarch64__)
inline std::uint64_t fpcr_on() {
    std::uint64_t old;
    asm volatile("mrs %0, fpcr" : "=r"(old));
    asm volatile("msr fpcr, %0" ::"r"(old | (1u << 24) | (3u << 22)) : "memory");
    return old;
}
inline void fpcr_off(std::uint64_t old) { asm volatile("msr fpcr, %0" ::"r"(old) : "memory"); }
#else
inline std::uint64_t fpcr_on() { return 0; }
inline void fpcr_off(std::uint64_t) {}
#endif
inline void ld128_rz(std::uint64_t old, std::uint32_t a, Reg128 &out) {
    if (fast_ok(a)) [[likely]] {
        std::memcpy(&out, host<std::uint8_t>(a), 16);
        return;
    }
    fpcr_off(old);
    slow_ld128(a, out);
    fpcr_on();
}
inline void st128_rz(std::uint64_t old, std::uint32_t a, const Reg128 &v) {
    if (!g_watch_on) [[likely]]
        if (fast_ok(a)) [[likely]] {
            std::memcpy(host<std::uint8_t>(a), &v, 16);
            return;
        }
    fpcr_off(old);
    st128(a, v);
    fpcr_on();
}
#if defined(PS2_VU_MACRO_SIMD)
inline constexpr auto &add_rz = add<false>;
inline constexpr auto &addbc_rz = addbc<false>;
inline constexpr auto &sub_rz = sub<false>;
inline constexpr auto &subbc_rz = subbc<false>;
inline constexpr auto &mul_rz = mul<false>;
inline constexpr auto &mulbc_rz = mulbc<false>;
inline constexpr auto &madd_rz = madd<false>;
inline constexpr auto &maddbc_rz = maddbc<false>;
inline constexpr auto &msub_rz = msub<false>;
inline constexpr auto &msubbc_rz = msubbc<false>;
inline constexpr auto &adda_rz = adda<false>;
inline constexpr auto &addabc_rz = addabc<false>;
inline constexpr auto &suba_rz = suba<false>;
inline constexpr auto &subabc_rz = subabc<false>;
inline constexpr auto &mula_rz = mula<false>;
inline constexpr auto &mulabc_rz = mulabc<false>;
inline constexpr auto &madda_rz = madda<false>;
inline constexpr auto &maddabc_rz = maddabc<false>;
inline constexpr auto &msuba_rz = msuba<false>;
inline constexpr auto &msubabc_rz = msubabc<false>;
inline constexpr auto &opmula_rz = opmula<false>;
inline constexpr auto &opmsub_rz = opmsub<false>;
#else
inline constexpr auto &add_rz = add;
inline constexpr auto &addbc_rz = addbc;
inline constexpr auto &sub_rz = sub;
inline constexpr auto &subbc_rz = subbc;
inline constexpr auto &mul_rz = mul;
inline constexpr auto &mulbc_rz = mulbc;
inline constexpr auto &madd_rz = madd;
inline constexpr auto &maddbc_rz = maddbc;
inline constexpr auto &msub_rz = msub;
inline constexpr auto &msubbc_rz = msubbc;
inline constexpr auto &adda_rz = adda;
inline constexpr auto &addabc_rz = addabc;
inline constexpr auto &suba_rz = suba;
inline constexpr auto &subabc_rz = subabc;
inline constexpr auto &mula_rz = mula;
inline constexpr auto &mulabc_rz = mulabc;
inline constexpr auto &madda_rz = madda;
inline constexpr auto &maddabc_rz = maddabc;
inline constexpr auto &msuba_rz = msuba;
inline constexpr auto &msubabc_rz = msubabc;
inline constexpr auto &opmula_rz = opmula;
inline constexpr auto &opmsub_rz = opmsub;
#endif

// A segment of deferred operations (eerecomp --defer-high, codegen.cpp group_macro_ops). The generated code keeps a copy
// of each register that the segment writes, runs the _rzd forms, then calls redo. If redo is true, the code sets the
// copies again and runs the segment again with the _rz forms. These give the bits of the console also for a high result,
// and the flags. The _rzd forms do not make the flags, thus a segment runs again while the flags are on.
#if defined(PS2_VU_MACRO_SIMD)
using Hi = simd::u4;
inline bool redo(const Hi &hi) {
#if defined(PS2_VU_REDO_ALWAYS)  // test: each segment runs two times
    (void)hi;
    return true;
#elif defined(__aarch64__)
    return __builtin_expect(vmaxvq_u32((uint32x4_t)hi) != 0u, 0) || __builtin_expect(g_macro_flags, 0);
#else
    return (hi[0] | hi[1] | hi[2] | hi[3]) != 0u || g_macro_flags;
#endif
}
#else
// The _rzd forms are the full operations: there is nothing to do again.
struct Hi {};
inline bool redo(const Hi &) { return false; }
template <typename... A>
inline void add_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { add(v, a...); }
template <typename... A>
inline void addbc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { addbc(v, a...); }
template <typename... A>
inline void sub_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { sub(v, a...); }
template <typename... A>
inline void subbc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { subbc(v, a...); }
template <typename... A>
inline void mul_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { mul(v, a...); }
template <typename... A>
inline void mulbc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { mulbc(v, a...); }
template <typename... A>
inline void madd_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { madd(v, a...); }
template <typename... A>
inline void maddbc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { maddbc(v, a...); }
template <typename... A>
inline void msub_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { msub(v, a...); }
template <typename... A>
inline void msubbc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { msubbc(v, a...); }
template <typename... A>
inline void adda_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { adda(v, a...); }
template <typename... A>
inline void addabc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { addabc(v, a...); }
template <typename... A>
inline void suba_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { suba(v, a...); }
template <typename... A>
inline void subabc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { subabc(v, a...); }
template <typename... A>
inline void mula_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { mula(v, a...); }
template <typename... A>
inline void mulabc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { mulabc(v, a...); }
template <typename... A>
inline void madda_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { madda(v, a...); }
template <typename... A>
inline void maddabc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { maddabc(v, a...); }
template <typename... A>
inline void msuba_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { msuba(v, a...); }
template <typename... A>
inline void msubabc_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { msubabc(v, a...); }
template <typename... A>
inline void opmula_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { opmula(v, a...); }
template <typename... A>
inline void opmsub_rzd(Hi &, PS2_NE Vu0Regs &v, A... a) { opmsub(v, a...); }
#endif

inline void abs(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs) {
    apply(v, dest, ft, [&](int i) { return v.vf[fs].w[i] & fp::kAbs; });
}
inline void move(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs) {
    apply(v, dest, ft, [&](int i) { return v.vf[fs].w[i]; });
}
inline void mr32(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs) {
    const Reg128 s = v.vf[fs];
    apply(v, dest, ft, [&](int i) { return s.w[(i + 1) & 3]; });
}
inline void ftoi_scalar(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs, int fraction) {
    apply(v, dest, ft, [&](int i) { return fp::to_fixed(v.vf[fs].w[i], fraction); });
}
#if defined(PS2_VU_MACRO_SIMD) && defined(__aarch64__)
// FTOI0, FTOI4, FTOI12 and FTOI15 with four lanes: FCVTZS with fraction bits multiplies by 2^fraction without a rounding step,
// truncates and saturates (0x7FFFFFFF, 0x80000000), as fp::to_fixed. A denormal gives 0. The magnitude is first cut at the
// largest finite float, thus an exponent of 255 (a number on the VU, an infinity or a NaN on the A53) saturates. The fraction
// is a constant in the generated code, thus the switch goes away. Test: tests/vu_macro_simd.cpp (part "ftoi").
inline void ftoi(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs, int fraction) {
    const simd::u4 x = simd::load(v.vf[fs]);
    const simd::u4 m = __builtin_elementwise_min(x & 0x7FFFFFFFu, simd::splat(0x7F7FFFFFu)) | (x & 0x80000000u);
    const float32x4_t f = (float32x4_t)m;
    simd::u4 r;
    switch (fraction) {
    case 0: r = (simd::u4)vcvtq_s32_f32(f); break;
    case 4: r = (simd::u4)vcvtq_n_s32_f32(f, 4); break;
    case 12: r = (simd::u4)vcvtq_n_s32_f32(f, 12); break;
    case 15: r = (simd::u4)vcvtq_n_s32_f32(f, 15); break;
    default: ftoi_scalar(v, dest, ft, fs, fraction); return;
    }
    if (ft) v.vf[ft] = simd::to_reg(simd::sel(simd::dest_mask(dest), r, simd::load(v.vf[ft])));
}
#else
inline void ftoi(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs, int fraction) { ftoi_scalar(v, dest, ft, fs, fraction); }
#endif
inline void itof(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned fs, int fraction) {
    apply(v, dest, ft, [&](int i) { return fp::from_fixed(v.vf[fs].sw[i], fraction); });
}

inline void clip(PS2_NE Vu0Regs &v, unsigned fs, unsigned ft) {
    const std::int32_t w = fp::key(v.vf[ft].w[3] & fp::kAbs);
    std::uint32_t flags = 0;
    for (int i = 0; i < 3; ++i) {
        const std::int32_t x = fp::key(v.vf[fs].w[i]);
        if (x > w) flags |= 1u << (i * 2);
        if (x < -w) flags |= 2u << (i * 2);
    }
    v.clip = ((v.clip << 6) | flags) & 0xFFFFFFu;
}

inline void div(PS2_NE Vu0Regs &v, std::uint32_t s, std::uint32_t t) {
    const fp::Result r = fp::div(s, t);
    v.q = r.value;
    v.status = (v.status & ~0x30u) | (r.invalid ? 0x20u : 0u);
}
inline void sqrt(PS2_NE Vu0Regs &v, std::uint32_t t) { v.q = fp::sqrt(t); }
inline void rsqrt(PS2_NE Vu0Regs &v, std::uint32_t s, std::uint32_t t) {
    const fp::Result r = fp::rsqrt(s, t);
    v.q = r.value;
    v.status = (v.status & ~0x30u) | (r.invalid ? 0x20u : 0u);
}

inline void mfir(PS2_NE Vu0Regs &v, unsigned dest, unsigned ft, unsigned is) {
    const std::uint32_t value = static_cast<std::uint32_t>(static_cast<std::int32_t>(static_cast<std::int16_t>(v.vi[is])));
    apply(v, dest, ft, [&](int) { return value; });
}

inline void set_vi(PS2_NE Vu0Regs &v, unsigned index, std::uint32_t value) {
    if (index) v.vi[index] = static_cast<std::uint16_t>(value);
}

inline std::uint32_t rand_next(std::uint32_t r) {
    const std::uint32_t bit = ((r >> 4) ^ (r >> 22)) & 1u;
    return ((r << 1) | bit) & 0x7FFFFFu;
}

}
