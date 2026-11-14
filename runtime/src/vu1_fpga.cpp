// ----------------------------------------------------------------------------------
//  Title      : VU1 in the FPGA: the VIF1 work as commands in the GIF stream
//  File       : vu1_fpga.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-12
// ----------------------------------------------------------------------------------
//  Description: See vu1_fpga.hpp. The layout of a command tag (bits of the quadword):
//                 14 .. 0    NLOOP: quadwords of payload
//                 47 .. 16   kMagic
//                 59 .. 58   FLG = 2
//                 71 .. 64   op: 1 CODE, 2 DATA, 3 RUN
//                 CODE: 82 .. 72 first pair. A payload quadword has two pairs (bits 63 .. 0 first).
//                 DATA: 81 .. 72 qword address, 96 .. 88 wl, 104 .. 97 skip, 120 .. 105 wmask
//                 RUN:  85 .. 72 pc (byte address), 97 .. 88 TOP, 107 .. 98 ITOP, 108 cont
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "vu1_fpga.hpp"

#include "gs/gif.hpp"
#include "hw.hpp"
#include "vu_micro.hpp"
#include "ps2/vu_ops.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace ps2::vu1fpga {

namespace {

enum class Mode { off, fpga, model };

Mode mode() {
    static const Mode m = [] {
        const char *e = std::getenv("PS2_VU1_FPGA");
        if (!e || !*e || std::strcmp(e, "0") == 0) return Mode::off;
        return std::strcmp(e, "model") == 0 ? Mode::model : Mode::fpga;
    }();
    return m;
}

alignas(64) std::uint8_t g_view[16384];
alignas(64) std::uint8_t g_unit[16384];  // model: the data memory of the unit
std::vector<std::uint8_t> g_packet;
std::uint64_t g_commands[4], g_quadwords, g_code_differences;
std::uint32_t g_top, g_itop;
bool g_sync;                     // a FLUSH after the last RUN: DATA commands get the sync bit
std::uint64_t g_sync_data;       // DATA commands with the sync bit

void begin(std::uint32_t op, std::uint32_t nloop, std::uint64_t hi) {
    const std::uint64_t lo = nloop | (static_cast<std::uint64_t>(kMagic) << 16) | (2ull << 58);
    hi = (hi & ~0xFFull) | op;
    g_packet.resize(16u + static_cast<std::size_t>(nloop) * 16u);
    std::memcpy(g_packet.data(), &lo, 8);
    std::memcpy(g_packet.data() + 8, &hi, 8);
    ++g_commands[op];
    g_quadwords += 1u + nloop;
}

// The model of vu1_port.vhd: the same fields and the same address rules.
void model(const std::uint8_t *p) {
    std::uint64_t lo, hi;
    std::memcpy(&lo, p, 8);
    std::memcpy(&hi, p + 8, 8);
    const std::uint32_t nloop = static_cast<std::uint32_t>(lo) & 0x7FFFu;
    const std::uint8_t *q = p + 16;
    switch (hi & 0xFFu) {
    case 1: {
        std::uint32_t pair = static_cast<std::uint32_t>(hi >> 8) & 0x7FFu;
        bool changed = false;
        for (std::uint32_t i = 0; i < nloop * 2u; ++i, pair = (pair + 1u) & 0x7FFu) {
            if (std::memcmp(g_vu1_code + pair * 8u, q + i * 8u, 8) == 0) continue;
            std::memcpy(g_vu1_code + pair * 8u, q + i * 8u, 8);
            changed = true;
            ++g_code_differences;
        }
        if (changed) vu::code_changed(1);
        break;
    }
    case 2: {
        std::uint32_t a = static_cast<std::uint32_t>(hi >> 8) & 0x3FFu;
        const std::uint32_t wl = static_cast<std::uint32_t>(hi >> 24) & 0x1FFu, skip = static_cast<std::uint32_t>(hi >> 33) & 0xFFu;
        const std::uint32_t wmask = static_cast<std::uint32_t>(hi >> 41) & 0xFFFFu;
        std::uint32_t cycle = 0;
        for (std::uint32_t i = 0; i < nloop; ++i) {
            const std::uint32_t row = cycle < 3u ? cycle : 3u;
            for (std::uint32_t l = 0; l < 4; ++l)
                if ((wmask >> (4u * row + l)) & 1u) std::memcpy(g_unit + (a & 0x3FFu) * 16u + l * 4u, q + i * 16u + l * 4u, 4);
            ++a;
            if (++cycle >= wl) {
                cycle = 0;
                a += skip;
            }
        }
        break;
    }
    case 3: {
        const std::uint32_t pc = ((hi >> 44) & 1u) ? vu::tpc(1) : static_cast<std::uint32_t>(hi >> 8) & 0x3FFFu;
        std::memcpy(g_vu1_mem, g_unit, sizeof g_unit);
        vu::set_tops(static_cast<std::uint32_t>(hi >> 24) & 0x3FFu, static_cast<std::uint32_t>(hi >> 34) & 0x3FFu);
        vu::run(1, pc);
        std::memcpy(g_unit, g_vu1_mem, sizeof g_unit);
        break;
    }
    default: break;
    }
}

void send() {
    if (mode() == Mode::model) model(g_packet.data());
    else gif::vu1_command(g_packet.data(), static_cast<std::uint32_t>(g_packet.size() / 16u));
}

}

bool enabled() { return mode() != Mode::off; }

std::uint8_t *view() { return g_view; }

void code(std::uint32_t first, std::uint32_t count) {
    const std::uint32_t qwords = (count + 1u) / 2u;
    begin(1, qwords, static_cast<std::uint64_t>(first & 0x7FFu) << 8);
    for (std::uint32_t i = 0; i < qwords * 2u; ++i)  // an odd count: the pair after the last pair goes with it (it does not change)
        std::memcpy(g_packet.data() + 16u + i * 8u, g_vu1_code + ((first + i) & 0x7FFu) * 8u, 8);
    send();
}

void data(std::uint32_t addr, std::uint32_t num, std::uint32_t wl, std::uint32_t skip, std::uint32_t wmask) {
    if (!num) return;
    if (g_sync) ++g_sync_data;
    begin(2, num, (static_cast<std::uint64_t>(addr & 0x3FFu) << 8) | (static_cast<std::uint64_t>(wl & 0x1FFu) << 24) |
                      (static_cast<std::uint64_t>(skip & 0xFFu) << 33) | (static_cast<std::uint64_t>(wmask & 0xFFFFu) << 41) |
                      (static_cast<std::uint64_t>(g_sync ? 1u : 0u) << 57));
    std::uint32_t a = addr, cycle = 0;
    for (std::uint32_t i = 0; i < num; ++i) {
        std::memcpy(g_packet.data() + 16u + i * 16u, g_view + (a & 0x3FFu) * 16u, 16);
        ++a;
        if (++cycle >= wl) {
            cycle = 0;
            a += skip;
        }
    }
    send();
}

void flush() { g_sync = true; }

void run(std::uint32_t pc, std::uint32_t top, std::uint32_t itop, bool cont) {
    g_sync = false;
    g_top = top;
    g_itop = itop;
    begin(3, 0, (static_cast<std::uint64_t>(pc & 0x3FFFu) << 8) | (static_cast<std::uint64_t>(top & 0x3FFu) << 24) |
                    (static_cast<std::uint64_t>(itop & 0x3FFu) << 34) | (static_cast<std::uint64_t>(cont ? 1u : 0u) << 44));
    send();
}

void start(std::uint32_t pc) { run(pc, g_top, g_itop, false); }

void resync() {
    if (!enabled()) return;
    std::memcpy(g_view, g_vu1_mem, sizeof g_view);
    std::memcpy(g_unit, g_vu1_mem, sizeof g_unit);
    g_top = vu::top();
    g_itop = vu::itop();
    if (mode() == Mode::model) return;  // the model uses the memories of the state
    for (std::uint32_t first = 0; first < 2048u; first += 256u) code(first, 256u);
    for (std::uint32_t addr = 0; addr < 1024u; addr += 256u) data(addr, 256u, 1u, 0u, 0xFFFFu);
    std::fprintf(stderr, "[vu1-fpga] saved state: the micro memory and the data memory go to the unit\n");
}

void stats() {
    if (!enabled()) return;
    std::fprintf(stderr, "[vu1-fpga] %s: CODE %llu DATA %llu (%llu with sync) RUN %llu, %llu quadwords, %llu code pairs that differ in the model\n",
                 mode() == Mode::model ? "model" : "fpga", static_cast<unsigned long long>(g_commands[1]),
                 static_cast<unsigned long long>(g_commands[2]), static_cast<unsigned long long>(g_sync_data),
                 static_cast<unsigned long long>(g_commands[3]),
                 static_cast<unsigned long long>(g_quadwords), static_cast<unsigned long long>(g_code_differences));
}

}
