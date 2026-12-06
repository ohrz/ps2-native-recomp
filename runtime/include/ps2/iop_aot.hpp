#pragma once

// IOP code compiled ahead of time (docs/iop-aot.md). scripts/iop_aot.py turns the hot blocks of a profile run (PS2_IOP_DUMP)
// into C++ functions, one for each block entry. The interpreter (runtime/src/iop/cpu.cpp) runs such a function in place of the
// instructions of the block when the words in memory are still the words of the profile, the budget covers the longest path of
// the block and the entry is not a delay slot. Thus each block runs the same instructions with the same budget as the
// interpreter, and the IOP timing stays the same.

#include <cstdint>
#include <cstring>

namespace ps2::iop {

extern std::uint8_t g_ram[];
extern std::uint32_t g_watch_hi;

std::uint8_t read8(std::uint32_t a);
std::uint16_t read16(std::uint32_t a);
std::uint32_t read32(std::uint32_t a);
void write8(std::uint32_t a, std::uint8_t v);
void write16(std::uint32_t a, std::uint16_t v);
void write32(std::uint32_t a, std::uint32_t v);

namespace aot {

inline constexpr std::uint32_t kRamMask = (2u << 20) - 1u;

// The first members of iop::Cpu.
struct Regs {
    std::uint32_t r[32];
    std::uint32_t hi, lo;
};

// cur and nxt are pc and npc of the interpreter. budget counts down by one for each instruction.
struct Exec {
    std::int64_t budget;
    std::uint32_t cur, nxt;
};

// A block function first compares the words in memory with the code of the profile. If they differ, it returns kStale and
// changes nothing. Else it runs the block and returns kStop when the run must stop (a load or store reached hardware and a
// thread switch is pending), or kDone.
enum : int { kDone = 0, kStop = 1, kStale = 2 };
using BlockFn = int (*)(Regs &, Exec &);

// The code check of a block costs loads of the IOP memory at each run. The runtime makes the 4 KiB
// pages with compiled blocks read-only at each vblank start (protect_code in runtime/src/iop/cpu.cpp). A write into such a
// page, from any place (IOP store, DMA, SIF, the EE side, another thread), stops at the fault: the handler makes the
// page writable and its epoch odd. Thus an even epoch tells that the page did not change since the last check of the block:
// a block in one page checks its code only when the epoch of its page is not the one of its last good check. This is on by
// default where the host has 4 KiB pages and mprotect. With PS2_IOP_PROTECT=0 (or without these) each epoch stays odd and
// each block checks its code at each run.
extern std::uint32_t g_code_epoch[];
inline constexpr std::uint32_t kUnseen = 0xFFFFFFFEu;  // never an epoch: the first run of a block checks its code
inline std::uint32_t code_epoch(std::uint32_t page) { return __atomic_load_n(&g_code_epoch[page], __ATOMIC_RELAXED); }

struct Block {
    std::uint32_t pc;
    std::uint32_t len;  // the words of the block, also the longest path in instructions
    BlockFn fn;
};

inline std::uint64_t code64(const std::uint8_t *p) {
    std::uint64_t v;
    std::memcpy(&v, p, 8);
    return v;
}

inline std::uint32_t code32(const std::uint8_t *p) {
    std::uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}

void register_blocks(const Block *blocks, std::uint32_t count);
// Makes the changed pages with compiled blocks read-only again (iop::vblank calls it at the start). Off with PS2_IOP_PROTECT=0.
void protect_code();
bool switch_pending();
// PS2_IOP_DUMP: write the IOP memory and the counts of the block entries (host/main.cpp calls it before the exit).
void write_dump();

// Loads and stores of the interpreter and of the compiled blocks. RAM (and its mirrors below 8 MiB) is accessed here. Other
// addresses go to read32 and the other functions of hw.cpp and set slow: a hardware access can wake a thread.
template <typename T> inline T load(std::uint32_t a, bool &slow) {
    const std::uint32_t p = a & 0x1FFFFFFFu;
    if (p < 0x00800000u) [[likely]] {
        T v;
        std::memcpy(&v, g_ram + (p & kRamMask), sizeof(T));
        return v;
    }
    slow = true;
    if constexpr (sizeof(T) == 1) return read8(a);
    else if constexpr (sizeof(T) == 2) return read16(a);
    else return read32(a);
}

template <typename T> inline void store(std::uint32_t a, T v, bool &slow) {
    const std::uint32_t p = a & 0x1FFFFFFFu;
    if (p < 0x00800000u && !g_watch_hi) [[likely]] {
        std::memcpy(g_ram + (p & kRamMask), &v, sizeof(T));
        return;
    }
    slow = true;
    if constexpr (sizeof(T) == 1) write8(a, v);
    else if constexpr (sizeof(T) == 2) write16(a, v);
    else write32(a, v);
}

}

}
