#pragma once

#include "cpu.hpp"

#include <cstdint>
#include <cstring>

namespace ps2 {

inline constexpr std::uint32_t kRamSize = 32u << 20;
inline constexpr std::uint32_t kScratchpadBase = 0x70000000u;
inline constexpr std::uint32_t kScratchpadSize = 16u << 10;

#ifdef PS2_LIVE_EE
// A library of main processor code compiled while the game runs (ee_live_abi.hpp) reaches the memory through a pointer it is handed
// when it is loaded: it is not linked to the runner's g_ram.
extern std::uint8_t *g_live_ram;
extern std::uint8_t *g_live_spr;
#define PS2_RAM g_live_ram
#define PS2_SPR g_live_spr
#else
#if defined(PS2_RAM_HOST)
// The RAM and the scratchpad are maps at fixed host addresses (host() below, memory.cpp makes the maps).
inline std::uint8_t *const g_ram = reinterpret_cast<std::uint8_t *>(static_cast<std::uintptr_t>(PS2_RAM_HOST));
inline std::uint8_t *const g_spr = reinterpret_cast<std::uint8_t *>(static_cast<std::uintptr_t>(PS2_RAM_HOST) + kScratchpadBase);
#else
extern std::uint8_t g_ram[];
extern std::uint8_t g_spr[];
#endif
#define PS2_RAM g_ram
#define PS2_SPR g_spr
#endif

extern bool g_watch_on;
extern std::uint32_t g_watch_base, g_watch_end;
void watch_hit(std::uint32_t a, std::uint32_t v, const char *via);
void watch_span(std::uint32_t a, std::uint32_t n, const char *via);
void init_watch();

// The watch of PS2_WATCH is on. PS2_NO_WATCH gives a build without the watch in the stores of the compiled code.
inline bool watch_on() {
#if defined(PS2_NO_WATCH)
    return false;
#else
    return g_watch_on;
#endif
}

// PS2_NO_WATCH: a build without the watch of PS2_WATCH in the stores of the compiled code. The check is a load and a
// branch for each store.
template <typename T>
inline bool watched([[maybe_unused]] std::uint32_t a, [[maybe_unused]] std::uint32_t v) {
    if (watch_on() && a >= g_watch_base && a < g_watch_end) [[unlikely]] watch_hit(a, v, "store");
    return false;
}

std::uint8_t slow_ld8(std::uint32_t a);
std::uint16_t slow_ld16(std::uint32_t a);
std::uint32_t slow_ld32(std::uint32_t a);
std::uint64_t slow_ld64(std::uint32_t a);
void slow_ld128(std::uint32_t a, Reg128 &out);
void slow_st8(std::uint32_t a, std::uint8_t v);
void slow_st16(std::uint32_t a, std::uint16_t v);
void slow_st32(std::uint32_t a, std::uint32_t v);
void slow_st64(std::uint32_t a, std::uint64_t v);
void slow_st128(std::uint32_t a, const Reg128 &v);

// The fast path of an access: the address is in the first 32 MiB of the RAM or in the scratchpad.
inline bool fast_ok(std::uint32_t a) {
    if (a < kRamSize) [[likely]] return true;
    return (a >> 14) == (kScratchpadBase >> 14);
}

// The host address of a guest address that has a fast path (fast_ok).
// PS2_RAM_HOST=<address>: the RAM is a map at this host address and the scratchpad a map at this address +
// kScratchpadBase (memory.cpp). Then the host address is the guest address plus a constant, and the compiled code
// needs no address of an array. With PS2_RAM_HOST=0 the guest address is the host address. The guest address 0 is then
// the host address 0: thus the access functions ask fast_ok() and do not compare a host address with nullptr, and
// the build needs -fno-delete-null-pointer-checks.
template <typename T>
inline T *host(std::uint32_t a) {
#if defined(PS2_RAM_HOST) && !defined(PS2_LIVE_EE)
    return reinterpret_cast<T *>(static_cast<std::uintptr_t>(PS2_RAM_HOST) + a);
#else
    if (a < kRamSize) [[likely]] return reinterpret_cast<T *>(PS2_RAM + a);
    return reinterpret_cast<T *>(PS2_SPR + (a & (kScratchpadSize - 1)));
#endif
}

template <typename T>
inline T load(const void *p) {
    T v;
    std::memcpy(&v, p, sizeof v);
    return v;
}

template <typename T>
inline void store(void *p, T v) { std::memcpy(p, &v, sizeof v); }

inline std::uint8_t ld8(std::uint32_t a) {
    if (fast_ok(a)) return *host<std::uint8_t>(a);
    return slow_ld8(a);
}

inline std::uint16_t ld16(std::uint32_t a) {
    if (fast_ok(a)) return load<std::uint16_t>(host<std::uint8_t>(a));
    return slow_ld16(a);
}

inline std::uint32_t ld32(std::uint32_t a) {
    if (fast_ok(a)) return load<std::uint32_t>(host<std::uint8_t>(a));
    return slow_ld32(a);
}

inline std::uint64_t ld64(std::uint32_t a) {
    if (fast_ok(a)) return load<std::uint64_t>(host<std::uint8_t>(a));
    return slow_ld64(a);
}

inline void ld128(std::uint32_t a, Reg128 &out) {
    if (fast_ok(a)) { std::memcpy(&out, host<std::uint8_t>(a), 16); return; }
    slow_ld128(a, out);
}

inline void st8(std::uint32_t a, std::uint8_t v) {
    watched<std::uint8_t>(a, v);
    if (fast_ok(a)) { *host<std::uint8_t>(a) = v; return; }
    slow_st8(a, v);
}

inline void st16(std::uint32_t a, std::uint16_t v) {
    watched<std::uint16_t>(a, v);
    if (fast_ok(a)) { store(host<std::uint8_t>(a), v); return; }
    slow_st16(a, v);
}

inline void st32(std::uint32_t a, std::uint32_t v) {
    watched<std::uint32_t>(a, v);
    if (fast_ok(a)) { store(host<std::uint8_t>(a), v); return; }
    slow_st32(a, v);
}

inline void st64(std::uint32_t a, std::uint64_t v) {
    watched<std::uint32_t>(a, static_cast<std::uint32_t>(v));
    if (fast_ok(a)) { store(host<std::uint8_t>(a), v); return; }
    slow_st64(a, v);
}

inline void st128(std::uint32_t a, const Reg128 &v) {
    watched<std::uint32_t>(a, v.w[0]);
    if (fast_ok(a)) { std::memcpy(host<std::uint8_t>(a), &v, 16); return; }
    slow_st128(a, v);
}

inline std::uint64_t mask_below(std::uint32_t bits) { return bits >= 64 ? ~0ull : (1ull << bits) - 1; }

// The unaligned loads and stores. The _mem functions have the rule of the instruction: mem is the aligned word
// of the memory. A load function changes rt. A store function gives the word for the memory.
inline void lwl_mem(Reg128 &rt, std::uint32_t a, std::uint32_t mem) {
    const std::uint32_t shift = (3u - (a & 3u)) * 8u;
    const std::uint32_t v = (mem << shift) | (rt.w[0] & static_cast<std::uint32_t>(mask_below(shift)));
    rt.sd[0] = static_cast<std::int32_t>(v);
}

inline void lwr_mem(Reg128 &rt, std::uint32_t a, std::uint32_t mem) {
    const std::uint32_t shift = (a & 3u) * 8u;
    const std::uint32_t v = (mem >> shift) | (rt.w[0] & ~static_cast<std::uint32_t>(mask_below(32 - shift)));
    if (shift == 0) rt.sd[0] = static_cast<std::int32_t>(v);
    else rt.w[0] = v;
}

inline void ldl_mem(Reg128 &rt, std::uint32_t a, std::uint64_t mem) {
    const std::uint32_t shift = (7u - (a & 7u)) * 8u;
    rt.d[0] = (mem << shift) | (rt.d[0] & mask_below(shift));
}

inline void ldr_mem(Reg128 &rt, std::uint32_t a, std::uint64_t mem) {
    const std::uint32_t shift = (a & 7u) * 8u;
    rt.d[0] = (mem >> shift) | (rt.d[0] & ~mask_below(64 - shift));
}

inline std::uint32_t swl_mem(const Reg128 &rt, std::uint32_t a, std::uint32_t mem) {
    const std::uint32_t shift = (3u - (a & 3u)) * 8u;
    return (rt.w[0] >> shift) | (mem & ~static_cast<std::uint32_t>(mask_below(32 - shift)));
}

inline std::uint32_t swr_mem(const Reg128 &rt, std::uint32_t a, std::uint32_t mem) {
    const std::uint32_t shift = (a & 3u) * 8u;
    return (rt.w[0] << shift) | (mem & static_cast<std::uint32_t>(mask_below(shift)));
}

inline std::uint64_t sdl_mem(const Reg128 &rt, std::uint32_t a, std::uint64_t mem) {
    const std::uint32_t shift = (7u - (a & 7u)) * 8u;
    return (rt.d[0] >> shift) | (mem & ~mask_below(64 - shift));
}

inline std::uint64_t sdr_mem(const Reg128 &rt, std::uint32_t a, std::uint64_t mem) {
    const std::uint32_t shift = (a & 7u) * 8u;
    return (rt.d[0] << shift) | (mem & mask_below(shift));
}

inline void lwl(Reg128 &rt, std::uint32_t a) { lwl_mem(rt, a, ld32(a & ~3u)); }
inline void lwr(Reg128 &rt, std::uint32_t a) { lwr_mem(rt, a, ld32(a & ~3u)); }
inline void ldl(Reg128 &rt, std::uint32_t a) { ldl_mem(rt, a, ld64(a & ~7u)); }
inline void ldr(Reg128 &rt, std::uint32_t a) { ldr_mem(rt, a, ld64(a & ~7u)); }
inline void swl(const Reg128 &rt, std::uint32_t a) { const std::uint32_t mem = ld32(a & ~3u); st32(a & ~3u, swl_mem(rt, a, mem)); }
inline void swr(const Reg128 &rt, std::uint32_t a) { const std::uint32_t mem = ld32(a & ~3u); st32(a & ~3u, swr_mem(rt, a, mem)); }
inline void sdl(const Reg128 &rt, std::uint32_t a) { const std::uint64_t mem = ld64(a & ~7u); st64(a & ~7u, sdl_mem(rt, a, mem)); }
inline void sdr(const Reg128 &rt, std::uint32_t a) { const std::uint64_t mem = ld64(a & ~7u); st64(a & ~7u, sdr_mem(rt, a, mem)); }

// Accesses of the hot functions of the units (eerecomp --hot-split, recomp/codegen.cpp, split_hot_slow). The guard
// gives the host address, thus these functions have no slow path and no watch.
//   PS2_HOT, PS2_HOT_ST         guard of a load and of a store: the host address
//   PS2_HOT_U, PS2_HOT_UST      guard of an unaligned load and store (m: the low address bits): a HotAddr
//   PS2_HOT_RZ, PS2_HOT_ST_RZ   guard in a macro group: the old FPCR is set before the function leaves
// If the address has no fast path, the hot function leaves: entry gets the number of the access, and the label
// slow_exit has the tail call to the slow function of the unit. A store also leaves while the watch is on.
struct HotAddr {
    std::uint32_t a;   // address of the instruction
    std::uint8_t *p;   // host address of the aligned word
};

inline std::uint8_t hld8(const std::uint8_t *p) { return *p; }
inline std::uint16_t hld16(const std::uint8_t *p) { return load<std::uint16_t>(p); }
inline std::uint32_t hld32(const std::uint8_t *p) { return load<std::uint32_t>(p); }
inline std::uint64_t hld64(const std::uint8_t *p) { return load<std::uint64_t>(p); }
#if defined(__aarch64__) && defined(__clang__)
// A 16-byte memcpy stays a call of llvm.memcpy until the back end: the register then goes through the Cpu struct (a store and a
// load at once) before the next MMI operation reads it. A load of a vector type is a value that the next operation takes in a
// register (with the vector forms of mmi.hpp).
using U8x16Unaligned = std::uint8_t __attribute__((vector_size(16), aligned(1), may_alias));
inline void hld128(const std::uint8_t *p, Reg128 &out) { out.ub16 = *reinterpret_cast<const U8x16Unaligned *>(p); }
#else
inline void hld128(const std::uint8_t *p, Reg128 &out) { std::memcpy(&out, p, 16); }
#endif
inline void hst8(std::uint8_t *p, std::uint8_t v) { *p = v; }
inline void hst16(std::uint8_t *p, std::uint16_t v) { store(p, v); }
inline void hst32(std::uint8_t *p, std::uint32_t v) { store(p, v); }
inline void hst64(std::uint8_t *p, std::uint64_t v) { store(p, v); }
#if defined(__aarch64__) && defined(__clang__)
inline void hst128(std::uint8_t *p, const Reg128 &v) { *reinterpret_cast<U8x16Unaligned *>(p) = v.ub16; }
#else
inline void hst128(std::uint8_t *p, const Reg128 &v) { std::memcpy(p, &v, 16); }
#endif
inline void hlwl(Reg128 &rt, HotAddr h) { lwl_mem(rt, h.a, load<std::uint32_t>(h.p)); }
inline void hlwr(Reg128 &rt, HotAddr h) { lwr_mem(rt, h.a, load<std::uint32_t>(h.p)); }
inline void hldl(Reg128 &rt, HotAddr h) { ldl_mem(rt, h.a, load<std::uint64_t>(h.p)); }
inline void hldr(Reg128 &rt, HotAddr h) { ldr_mem(rt, h.a, load<std::uint64_t>(h.p)); }
inline void hswl(const Reg128 &rt, HotAddr h) { store(h.p, swl_mem(rt, h.a, load<std::uint32_t>(h.p))); }
inline void hswr(const Reg128 &rt, HotAddr h) { store(h.p, swr_mem(rt, h.a, load<std::uint32_t>(h.p))); }
inline void hsdl(const Reg128 &rt, HotAddr h) { store(h.p, sdl_mem(rt, h.a, load<std::uint64_t>(h.p))); }
inline void hsdr(const Reg128 &rt, HotAddr h) { store(h.p, sdr_mem(rt, h.a, load<std::uint64_t>(h.p))); }

#define PS2_HOT_LEAVE(k) { entry = (k); goto slow_exit; }
// The two tests of a guard are in the macro, not in an inline function: a profile (PGO) counts the branches of an inline
// function for all its calls together. Then the scratchpad test is not cold at any access, and the compiler puts it
// between the hot instructions. In the macro each access has its own counters.
#define PS2_HOT_MISS(g, k) if ((g) >= ps2::kRamSize) [[unlikely]] { if (((g) >> 14) != (ps2::kScratchpadBase >> 14)) PS2_HOT_LEAVE(k) }
#define PS2_HOT_MISS_ST(g, k) if ((g) >= ps2::kRamSize || ps2::watch_on()) [[unlikely]] { if (ps2::watch_on() || ((g) >> 14) != (ps2::kScratchpadBase >> 14)) PS2_HOT_LEAVE(k) }
#define PS2_HOT(a, k) ({ const std::uint32_t ps2_g = (a); PS2_HOT_MISS(ps2_g, k) ps2::host<std::uint8_t>(ps2_g); })
#define PS2_HOT_ST(a, k) ({ const std::uint32_t ps2_g = (a); PS2_HOT_MISS_ST(ps2_g, k) ps2::host<std::uint8_t>(ps2_g); })
// A group of accesses with one guard (eerecomp --guard-groups, group_guards in recomp/codegen.cpp).
// PS2_HOT_G and PS2_HOT_ST_G: the first access. d is the distance from its address to the lowest address of the group
// (as a 32-bit number), s is the size of the address range minus 1. The guard passes if the full range is in the RAM
// or in the scratchpad.
// PS2_HOT_N and PS2_HOT_ST_N: the other accesses. They have no guard.
// Each macro keeps the statements and the compare operations of PS2_HOT_MISS: the hash of a function in a profile
// (PGO) counts them. Thus a profile of the units without the groups stays valid. The compiler removes the conditions
// of hot_never.
constexpr std::uint32_t hot_never(std::uint32_t) { return 0u; }
#define PS2_HOT_OUT(l, s) ((((l) >> 14) ^ (ps2::kScratchpadBase >> 14)) | ((((l) + (s)) >> 14) ^ (ps2::kScratchpadBase >> 14)))
#define PS2_HOT_G(a, d, s, k) ({ const std::uint32_t ps2_g = (a), ps2_l = ps2_g + (d); if (ps2_l >= ps2::kRamSize - (s)) [[unlikely]] { if (PS2_HOT_OUT(ps2_l, s) != 0u) PS2_HOT_LEAVE(k) } ps2::host<std::uint8_t>(ps2_g); })
#define PS2_HOT_ST_G(a, d, s, k) ({ const std::uint32_t ps2_g = (a), ps2_l = ps2_g + (d); if (ps2_l >= ps2::kRamSize - (s) || ps2::watch_on()) [[unlikely]] { if (ps2::watch_on() || PS2_HOT_OUT(ps2_l, s) != 0u) PS2_HOT_LEAVE(k) } ps2::host<std::uint8_t>(ps2_g); })
#define PS2_HOT_N(a, k) ({ const std::uint32_t ps2_g = (a); if (ps2::hot_never(ps2_g) >= 1u) [[unlikely]] { if (ps2::hot_never(ps2_g) != 0u) PS2_HOT_LEAVE(k) } ps2::host<std::uint8_t>(ps2_g); })
#define PS2_HOT_ST_N(a, k) ({ const std::uint32_t ps2_g = (a); if (ps2::hot_never(ps2_g) >= 1u || ps2::hot_never(ps2_g)) [[unlikely]] { if (ps2::hot_never(ps2_g) || ps2::hot_never(ps2_g) != 0u) PS2_HOT_LEAVE(k) } ps2::host<std::uint8_t>(ps2_g); })
// The base form of a group (eerecomp --group-base, group_guards in recomp/codegen.cpp).
// PS2_HOT_GB and PS2_HOT_ST_GB: the first access. The guard is the same as in PS2_HOT_G. Then the macro writes the host
// address of the reference address r to the local variable gb, and gives the host address p (an expression of gb).
// PS2_HOT_NB and PS2_HOT_ST_NB: the other accesses. p is gb plus a constant, thus the compiler can use the register of
// gb with an offset. The guard of the group makes sure that all addresses of the group are in a range where the host
// address is linear. kHotLine sets the low 4 bits of a host address to 0 (an aligned access of 16 bytes).
// The statements and compare operations are the same as in the macros of the group above (profile hash).
inline constexpr std::uintptr_t kHotLine = ~std::uintptr_t{15};
#define PS2_HOT_GB(a, d, s, k, gb, r, p) ({ const std::uint32_t ps2_g = (a), ps2_l = ps2_g + (d); if (ps2_l >= ps2::kRamSize - (s)) [[unlikely]] { if (PS2_HOT_OUT(ps2_l, s) != 0u) PS2_HOT_LEAVE(k) } gb = reinterpret_cast<std::uintptr_t>(ps2::host<std::uint8_t>(r)); reinterpret_cast<std::uint8_t *>(p); })
#define PS2_HOT_ST_GB(a, d, s, k, gb, r, p) ({ const std::uint32_t ps2_g = (a), ps2_l = ps2_g + (d); if (ps2_l >= ps2::kRamSize - (s) || ps2::watch_on()) [[unlikely]] { if (ps2::watch_on() || PS2_HOT_OUT(ps2_l, s) != 0u) PS2_HOT_LEAVE(k) } gb = reinterpret_cast<std::uintptr_t>(ps2::host<std::uint8_t>(r)); reinterpret_cast<std::uint8_t *>(p); })
#define PS2_HOT_NB(p, k) ({ if (ps2::hot_never(0u) >= 1u) [[unlikely]] { if (ps2::hot_never(0u) != 0u) PS2_HOT_LEAVE(k) } reinterpret_cast<std::uint8_t *>(p); })
#define PS2_HOT_ST_NB(p, k) ({ if (ps2::hot_never(0u) >= 1u || ps2::hot_never(0u)) [[unlikely]] { if (ps2::hot_never(0u) || ps2::hot_never(0u) != 0u) PS2_HOT_LEAVE(k) } reinterpret_cast<std::uint8_t *>(p); })
#define PS2_HOT_U(a, m, k) ({ const std::uint32_t ps2_a = (a), ps2_g = ps2_a & ~(m); PS2_HOT_MISS(ps2_g, k) ps2::HotAddr{ps2_a, ps2::host<std::uint8_t>(ps2_g)}; })
#define PS2_HOT_UST(a, m, k) ({ const std::uint32_t ps2_a = (a), ps2_g = ps2_a & ~(m); PS2_HOT_MISS_ST(ps2_g, k) ps2::HotAddr{ps2_a, ps2::host<std::uint8_t>(ps2_g)}; })
#define PS2_HOT_RZ(a, k) ({ const std::uint32_t ps2_g = (a); if (ps2_g >= ps2::kRamSize) [[unlikely]] { if ((ps2_g >> 14) != (ps2::kScratchpadBase >> 14)) { vu::fpcr_off(fpcr_old); PS2_HOT_LEAVE(k) } } ps2::host<std::uint8_t>(ps2_g); })
#define PS2_HOT_ST_RZ(a, k) ({ const std::uint32_t ps2_g = (a); if (ps2_g >= ps2::kRamSize || ps2::watch_on()) [[unlikely]] { if (ps2::watch_on() || (ps2_g >> 14) != (ps2::kScratchpadBase >> 14)) { vu::fpcr_off(fpcr_old); PS2_HOT_LEAVE(k) } } ps2::host<std::uint8_t>(ps2_g); })

}
