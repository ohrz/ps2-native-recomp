#pragma once

#include "cpu.hpp"
#include "fpu.hpp"
#include "memory.hpp"
#include "mmi.hpp"
#include "vu.hpp"

#include <cstdint>

namespace ps2 {

using UnitFn = void (PS2_UNIT_CC *)(Cpu &, std::uint32_t entry, std::uint32_t depth);

inline constexpr std::uint32_t kMaxDepth = 192;

struct UnitInfo {
    std::uint32_t base;
    std::uint32_t size;
    UnitFn function;
    const std::uint16_t *entries;
};

struct ModuleInfo {
    const char *name;
    // Zero for relocatable modules, which are found in memory by their header.
    // A fixed base is a code window the game itself rewrites: the module is a
    // precompiled image of one content that can occupy it, and the checks say
    // whether it is the one in place now.
    std::uint32_t fixed_base;
    std::uint32_t size;
    const std::uint32_t *checks;
    std::uint32_t check_count;
    const UnitInfo *units;
    std::uint32_t count;
};

void register_units(const UnitInfo *units, std::uint32_t count);
void register_modules(const ModuleInfo *modules, std::uint32_t count);
// More modules while the game runs (runtime/src/ee_live.cpp): the table stays valid for as long as the game runs.
void add_modules(const ModuleInfo *modules, std::uint32_t count);
// True when some module of a code window is in place (its checked words are what the memory holds now) where pc is.
bool window_module_in_place(std::uint32_t pc);

PS2_UNIT_CC void dispatch(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth);
PS2_UNIT_CC void call(PS2_NE Cpu &c, std::uint32_t target, std::uint32_t depth);
void bad_entry(PS2_NE Cpu &c, std::uint32_t unit_base);
bool preempt(PS2_NE Cpu &c);

void syscall(PS2_NE Cpu &c, std::uint32_t pc);
void breakpoint(PS2_NE Cpu &c, std::uint32_t pc);
void trap(PS2_NE Cpu &c, std::uint32_t pc);
void stop(PS2_NE Cpu &c, std::uint32_t pc, const char *what);
void probe(PS2_NE Cpu &c, std::uint32_t pc);

std::uint32_t mfc0(PS2_NE Cpu &c, std::uint32_t reg, std::uint32_t sel);
void mtc0(PS2_NE Cpu &c, std::uint32_t reg, std::uint32_t value);
void set_interrupts(PS2_NE Cpu &c, bool enabled);
std::uint32_t eret(PS2_NE Cpu &c);
bool cpcond0(PS2_NE Cpu &c);

std::uint32_t cfc1(PS2_NE Cpu &c, std::uint32_t reg);
void ctc1(PS2_NE Cpu &c, std::uint32_t reg, std::uint32_t value);

std::uint32_t cfc2(PS2_NE Cpu &c, std::uint32_t reg);
void ctc2(PS2_NE Cpu &c, std::uint32_t reg, std::uint32_t value);
void vcallms(PS2_NE Cpu &c, std::uint32_t address);
bool vu0_busy(PS2_NE Cpu &c);
void vu0_wait(PS2_NE Cpu &c);
std::uint8_t *vu0_data();

inline void set32(Reg128 &r, std::uint32_t v) { r.sd[0] = static_cast<std::int32_t>(v); }
inline void set64(Reg128 &r, std::uint64_t v) { r.d[0] = v; }

inline void fpu_compare(Cpu &c, bool condition) {
    c.fcr31 = condition ? (c.fcr31 | kFpuCondition) : (c.fcr31 & ~kFpuCondition);
}

inline std::uint32_t vu0_addr(std::uint32_t vi) { return (vi & 0xFFu) * 16u; }

inline void lqc2_vu(Cpu &c, unsigned dest, unsigned ft, std::uint32_t vi) {
    Reg128 data;
    __builtin_memcpy(&data, vu0_data() + vu0_addr(vi), 16);
    vu::apply(c.vu0, dest, ft, [&](int i) { return data.w[i]; });
}

inline void sqc2_vu(Cpu &c, unsigned dest, unsigned fs, std::uint32_t vi) {
    std::uint8_t *p = vu0_data() + vu0_addr(vi);
    for (int i = 0; i < 4; ++i)
        if (vu::lane(dest, i)) __builtin_memcpy(p + i * 4, &c.vu0.vf[fs].w[i], 4);
}

}
