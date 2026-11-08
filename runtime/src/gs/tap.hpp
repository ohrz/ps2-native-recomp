// ----------------------------------------------------------------------------------
//  Title      : GS input stream: one interface for GS backends (fpga-recomp PLAN M5)
//  File       : tap.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-07
// ----------------------------------------------------------------------------------
//  Description: All data that changes the state of the GS goes through the render side of the
//               runtime in one order: GIF transfers of the three paths, reads of GS memory
//               (TRXDIR 1), resets and the vertical blank with the display registers. A Backend
//               gets this stream. The runtime sends it to the attached backend before its own
//               CPU GS uses the data. Backends: the dump writer (PS2_GS_DUMP=<file>, dump.cpp),
//               and the FPGA GS (PS2_GS=fpga, fpga.cpp). A backend that draws turns off the
//               rasterizer of the CPU GS. The model is GSInterface of paraLLEl-GS (read only).
//               The dump format is in docs/gs-dump.md.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

#include "gs.hpp"

#include <cstdint>
#include <memory>

namespace ps2::gs::tap {

enum class Reset : std::uint8_t {
    gs = 0,    // full reset: GS memory and registers to zero (render_reset)
    soft = 1,  // CSR RESET: the drawing registers to zero, the CLUT stays (soft_reset)
    gif = 2,   // GIF reset: the three paths forget the packet in progress (gif::render_reset)
};

// The state of the display at a vertical blank. The GS of the runtime makes the picture from these values (gs::display).
struct Vsync {
    std::uint64_t frame;     // frame number of the runtime (frame_count)
    DisplayRegs regs;        // PMODE, SMODE2, DISPFB1/2, DISPLAY1/2
    std::uint32_t crt_mode;  // mode of SetGsCrt (hw::crt_mode): 2 NTSC, 3 PAL, 0x50 480p, ...
    std::uint32_t pal;       // 1 if the runtime runs a PAL game (g_options.pal)
};

class Backend {
public:
    virtual ~Backend() = default;
    // GIF data of one path (1, 2 or 3), qwc quadwords, in the order of the GS
    virtual void gif(int path, const std::uint8_t *data, std::uint32_t qwc) = 0;
    // The EE reads qwords quadwords of GS memory (local to host transfer)
    virtual void read(std::uint32_t qwords) = 0;
    virtual void reset(Reset kind) = 0;
    // Start of the vertical blank. The runtime makes its pictures (--frames-dir) just before this call.
    virtual void vsync(const Vsync &v) = 0;

    // Optional: the GS register writes after the GIF unpack, in the order of the GS. A backend that returns true here
    // gets reg() and image(). PACKED data comes as the register value of the GS (RGBAQ with Q, UV, XYZF2 or XYZF3 for ADC).
    // Q is 1.0 after each GIF tag (gif.cpp). There is no event for this: RGBAQ always comes with the Q it uses.
    // The runtime then uses its slower PACKED path. The reference for a GIF unpack in hardware (fpga-recomp PLAN M5d).
    virtual bool wants_registers() const { return false; }
    virtual void reg(std::uint32_t reg, std::uint64_t value) { (void)reg, (void)value; }
    // Data of an IMAGE transfer (host to local), qwords quadwords
    virtual void image(const std::uint8_t *data, std::uint32_t qwords) { (void)data, (void)qwords; }
    // A saved state replaced GS memory, registers and GIF paths. The stream does not contain that state.
    virtual void state_loaded() {}

    // Optional: the backend draws in place of the CPU GS (PS2_GS=fpga). attach() then turns off the rasterizer, the IMAGE
    // writes, the CLUT loads and the local copies of the CPU GS (cpu_raster() in gs.cpp). The GIF unpack and the registers of
    // the CPU GS stay: the reads of GS memory (TRXDIR 1) and the saved states use them.
    virtual bool draws() const { return false; }
    // Only for a backend that draws: copy GS memory [first, first + bytes) into memory (4 MiB, the layout of gs::memory()).
    // The GS calls it on the render side when it reads GS memory that it did not draw itself: the display (--frames-dir) and
    // a saved state. The backend makes the source range of a TRXDIR 1 read current itself, at its place in the GIF stream.
    virtual void sync_memory(std::uint8_t *memory, std::uint32_t first, std::uint32_t bytes) { (void)memory, (void)first, (void)bytes; }
};

// true when the attached backend wants the register writes (attach sets it); the GS reads it on each register write
extern bool g_registers;
// true when the attached backend draws (attach sets it from Backend::draws); the CPU GS then does not draw
extern bool g_backend_draws;

// The attached backend, or nullptr. Only one backend at a time. Attach it before the render and VU threads start:
// the GS reads the pointer and g_registers without a lock.
Backend *backend();
void attach(std::unique_ptr<Backend> b);
// Attaches the dump writer if the environment has PS2_GS_DUMP=<file>, or the FPGA GS if it has PS2_GS=fpga or
// PS2_GS=fpga-mirror (a build with PS2_GS_FPGA, fpga.cpp). gs::init calls it one time.
void attach_from_environment();
#ifdef PS2_GS_FPGA
// The FPGA GS of fpga-recomp (fpga.cpp). mirror: the CPU GS draws too, the FPGA GS gets the same stream. nullptr on an error.
std::unique_ptr<Backend> make_fpga(bool mirror);
#endif
// The values of a Vsync record now. Call it on the emulation thread: it owns the display registers.
Vsync vsync_now();

}
