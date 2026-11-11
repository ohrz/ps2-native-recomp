#pragma once

#include "gs.hpp"

namespace ps2::gs::raster {

void reset();
// Pixel history for the draw trace (gs.cpp): with PS2_TRACE_PIXEL=<x>,<y>, every primitive of a traced frame that reaches
// that pixel of whatever buffer it draws to prints what happened there (software renderer only: PS2_GS=cpu).
struct Probe {
    bool on = false;
    std::uint64_t frame = 0, number = 0;
};
extern Probe g_probe;
void draw(const State &s, const Vertex *v, int count);
// PS2_GS_PIXSTAT=1: count the primitives and the pixels (inside the scissor, before the tests) of each class
// (point, line, triangle, sprite) x (texture, bilinear) x (alpha blend). stats() of gs.cpp prints the table.
void pixel_stats();
// PS2_GS_PIXSTAT_WIN=A,B: the counters work only after vsync A up to vsync B. The caller counts the vsyncs with pixel_vsync().
// The table also gives the box positions of the triangles (the scan positions of a box scan).
void pixel_vsync();
// PS2_GS_OVLSTAT=1: table of the textured primitives with a texel read of a word that an earlier pixel of the same
// primitive wrote (the true order of the overlap mode of the FPGA GS). The window is PS2_GS_PIXSTAT_WIN.
void ovl_stats();

}
