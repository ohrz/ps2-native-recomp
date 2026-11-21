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
extern std::uint8_t g_ram[];
extern std::uint8_t g_spr[];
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

template <typename T>
inline T *fast(std::uint32_t a) {
    if (a < kRamSize) [[likely]] return reinterpret_cast<T *>(PS2_RAM + a);
    if ((a >> 14) == (kScratchpadBase >> 14)) return reinterpret_cast<T *>(PS2_SPR + (a & (kScratchpadSize - 1)));
    return nullptr;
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
    if (auto *p = fast<std::uint8_t>(a)) return *p;
    return slow_ld8(a);
}

inline std::uint16_t ld16(std::uint32_t a) {
    if (auto *p = fast<std::uint8_t>(a)) return load<std::uint16_t>(p);
    return slow_ld16(a);
}

inline std::uint32_t ld32(std::uint32_t a) {
    if (auto *p = fast<std::uint8_t>(a)) return load<std::uint32_t>(p);
    return slow_ld32(a);
}

inline std::uint64_t ld64(std::uint32_t a) {
    if (auto *p = fast<std::uint8_t>(a)) return load<std::uint64_t>(p);
    return slow_ld64(a);
}

inline void ld128(std::uint32_t a, Reg128 &out) {
    if (auto *p = fast<std::uint8_t>(a)) { std::memcpy(&out, p, 16); return; }
    slow_ld128(a, out);
}

inline void st8(std::uint32_t a, std::uint8_t v) {
    watched<std::uint8_t>(a, v);
    if (auto *p = fast<std::uint8_t>(a)) { *p = v; return; }
    slow_st8(a, v);
}

inline void st16(std::uint32_t a, std::uint16_t v) {
    watched<std::uint16_t>(a, v);
    if (auto *p = fast<std::uint8_t>(a)) { store(p, v); return; }
    slow_st16(a, v);
}

inline void st32(std::uint32_t a, std::uint32_t v) {
    watched<std::uint32_t>(a, v);
    if (auto *p = fast<std::uint8_t>(a)) { store(p, v); return; }
    slow_st32(a, v);
}

inline void st64(std::uint32_t a, std::uint64_t v) {
    watched<std::uint32_t>(a, static_cast<std::uint32_t>(v));
    if (auto *p = fast<std::uint8_t>(a)) { store(p, v); return; }
    slow_st64(a, v);
}

inline void st128(std::uint32_t a, const Reg128 &v) {
    watched<std::uint32_t>(a, v.w[0]);
    if (auto *p = fast<std::uint8_t>(a)) { std::memcpy(p, &v, 16); return; }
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
inline void hld128(const std::uint8_t *p, Reg128 &out) { std::memcpy(&out, p, 16); }
inline void hst8(std::uint8_t *p, std::uint8_t v) { *p = v; }
inline void hst16(std::uint8_t *p, std::uint16_t v) { store(p, v); }
inline void hst32(std::uint8_t *p, std::uint32_t v) { store(p, v); }
inline void hst64(std::uint8_t *p, std::uint64_t v) { store(p, v); }
inline void hst128(std::uint8_t *p, const Reg128 &v) { std::memcpy(p, &v, 16); }
inline void hlwl(Reg128 &rt, HotAddr h) { lwl_mem(rt, h.a, load<std::uint32_t>(h.p)); }
inline void hlwr(Reg128 &rt, HotAddr h) { lwr_mem(rt, h.a, load<std::uint32_t>(h.p)); }
inline void hldl(Reg128 &rt, HotAddr h) { ldl_mem(rt, h.a, load<std::uint64_t>(h.p)); }
inline void hldr(Reg128 &rt, HotAddr h) { ldr_mem(rt, h.a, load<std::uint64_t>(h.p)); }
inline void hswl(const Reg128 &rt, HotAddr h) { store(h.p, swl_mem(rt, h.a, load<std::uint32_t>(h.p))); }
inline void hswr(const Reg128 &rt, HotAddr h) { store(h.p, swr_mem(rt, h.a, load<std::uint32_t>(h.p))); }
inline void hsdl(const Reg128 &rt, HotAddr h) { store(h.p, sdl_mem(rt, h.a, load<std::uint64_t>(h.p))); }
inline void hsdr(const Reg128 &rt, HotAddr h) { store(h.p, sdr_mem(rt, h.a, load<std::uint64_t>(h.p))); }

#define PS2_HOT_LEAVE(k) { entry = (k); goto slow_exit; }
#define PS2_HOT(a, k) ({ std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(a); if (ps2_p == nullptr) [[unlikely]] PS2_HOT_LEAVE(k) ps2_p; })
#define PS2_HOT_ST(a, k) ({ std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(a); if (ps2_p == nullptr || ps2::watch_on()) [[unlikely]] PS2_HOT_LEAVE(k) ps2_p; })
#define PS2_HOT_U(a, m, k) ({ const std::uint32_t ps2_a = (a); std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(ps2_a & ~(m)); if (ps2_p == nullptr) [[unlikely]] PS2_HOT_LEAVE(k) ps2::HotAddr{ps2_a, ps2_p}; })
#define PS2_HOT_UST(a, m, k) ({ const std::uint32_t ps2_a = (a); std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(ps2_a & ~(m)); if (ps2_p == nullptr || ps2::watch_on()) [[unlikely]] PS2_HOT_LEAVE(k) ps2::HotAddr{ps2_a, ps2_p}; })
#define PS2_HOT_RZ(a, k) ({ std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(a); if (ps2_p == nullptr) [[unlikely]] { vu::fpcr_off(fpcr_old); PS2_HOT_LEAVE(k) } ps2_p; })
#define PS2_HOT_ST_RZ(a, k) ({ std::uint8_t *const ps2_p = ps2::fast<std::uint8_t>(a); if (ps2_p == nullptr || ps2::watch_on()) [[unlikely]] { vu::fpcr_off(fpcr_old); PS2_HOT_LEAVE(k) } ps2_p; })

}
