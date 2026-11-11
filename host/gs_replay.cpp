// ----------------------------------------------------------------------------------
//  Title      : GS dump replay with the CPU GS of the runtime (fpga-recomp PLAN M5)
//  File       : gs_replay.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-07
// ----------------------------------------------------------------------------------
//  Description: ps2gsreplay DUMP [--frames-dir DIR] [--frame-at N]... [--frame-every N] [--stats] [--redump FILE]
//               Sends the records of a GS dump (PS2_GS_DUMP, docs/gs-dump.md) to the CPU GS of
//               the runtime. No EE, no IOP, no game. At each vertical blank of a selected frame,
//               the program writes DIR/frame_NNNNN.ppm. These are the same files as the files of
//               ps2run --frames-dir with the same options. Thus the hashes of the two runs must be
//               the same. The default is --frame-every 60 as in ps2run. Exit code 1 on an error.
//               --redump FILE writes the stream again (test of the writer). PS2_GS_DUMP has no effect here.
//               A dump that ends inside a record gives a warning: the records before it are good.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "gs/dump.hpp"
#include "gs/gif.hpp"
#include "gs/gs.hpp"
#include "gs/raster.hpp"
#include "hw.hpp"

#include "ps2/os.hpp"
#include "ps2/system.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace {

int usage() {
    std::fprintf(stderr, "usage: ps2gsreplay DUMP [--frames-dir DIR] [--frame-at N]... [--frame-every N] [--stats] [--redump FILE]\n");
    return 2;
}

// The same file as dump_frame in runtime/src/system.cpp
bool write_ppm(const std::string &path, const std::vector<std::uint32_t> &rgba, std::uint32_t w, std::uint32_t h) {
    std::FILE *f = ps2::os::open(path, "wb");
    if (!f) return false;
    std::fprintf(f, "P6\n%u %u\n255\n", w, h);
    for (std::uint32_t p : rgba) {
        const std::uint8_t px[3] = {static_cast<std::uint8_t>(p), static_cast<std::uint8_t>(p >> 8), static_cast<std::uint8_t>(p >> 16)};
        std::fwrite(px, 1, 3, f);
    }
    return std::fclose(f) == 0;
}

}

int main(int argc, char **argv) {
    if (argc < 2) return usage();
    std::string dump_path = argv[1], frames_dir, redump;
    bool stats = false;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--frames-dir" && i + 1 < argc) frames_dir = argv[++i];
        else if (a == "--frame-at" && i + 1 < argc) ps2::g_options.frame_capture_frames.push_back(std::strtoull(argv[++i], nullptr, 10));
        else if (a == "--frame-every" && i + 1 < argc) ps2::g_options.frame_every = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        else if (a == "--stats") stats = true;
        else if (a == "--redump" && i + 1 < argc) redump = argv[++i];
        else return usage();
    }
    std::sort(ps2::g_options.frame_capture_frames.begin(), ps2::g_options.frame_capture_frames.end());

    ps2::gs::dump::Reader reader(dump_path);
    if (!reader.ok()) {
        std::fprintf(stderr, "ps2gsreplay: %s\n", reader.error().c_str());
        return 1;
    }
    // The replay is the reference: the CPU GS, also in a build with WebGPU (PS2_GS=gpu or both selects the GPU)
    if (ps2::os::env("PS2_GS").empty()) ps2::os::set_env("PS2_GS", "cpu");
    // gs::init attaches the dump writer from PS2_GS_DUMP. A value left over from the recording run would overwrite the input.
    std::error_code same_error;
    if (!redump.empty() && std::filesystem::equivalent(redump, dump_path, same_error)) {
        std::fprintf(stderr, "ps2gsreplay: --redump names the input dump\n");
        return 2;
    }
    ps2::os::set_env("PS2_GS_DUMP", redump);
    ps2::gs::init();  // GS memory and registers start at zero; the dump has the resets of the run

    std::uint64_t counts[5] = {}, gif_qwords = 0, pictures = 0;
    std::vector<std::uint8_t> scratch;
    std::uint32_t crt_mode = ~0u;
    ps2::gs::dump::Reader::Record r;
    while (reader.next(r)) {
        switch (r.type) {
        case ps2::gs::dump::kGif:
            if (r.arg < 1 || r.arg > 3 || r.payload.size() % 16) {
                std::fprintf(stderr, "ps2gsreplay: bad GIF record (path %u, %zu bytes)\n", r.arg, r.payload.size());
                return 1;
            }
            ps2::gif::render(r.arg, r.payload.data(), static_cast<std::uint32_t>(r.payload.size() / 16));
            gif_qwords += r.payload.size() / 16;
            break;
        case ps2::gs::dump::kStateLoaded:
            std::fprintf(stderr, "ps2gsreplay: the run loaded a saved state here, the dump does not contain it\n");
            return 1;
        case ps2::gs::dump::kRead: {
            std::uint32_t qwords = 0;
            std::memcpy(&qwords, r.payload.data(), 4);
            if (qwords > ps2::gs::kMemorySize / 16) {
                std::fprintf(stderr, "ps2gsreplay: bad READ record (%u quadwords)\n", qwords);
                return 1;
            }
            scratch.resize(static_cast<std::size_t>(qwords) * 16);
            ps2::gs::render_read_image(scratch.data(), qwords);
            break;
        }
        case ps2::gs::dump::kReset:
            switch (static_cast<ps2::gs::tap::Reset>(r.arg)) {
            case ps2::gs::tap::Reset::gs: ps2::gs::render_reset(); break;
            case ps2::gs::tap::Reset::soft: ps2::gs::soft_reset(); break;
            case ps2::gs::tap::Reset::gif: ps2::gif::render_reset(); break;
            }
            break;
        case ps2::gs::dump::kVsync: {
            const ps2::gs::tap::Vsync v = ps2::gs::dump::Reader::vsync(r);
            ps2::gs::raster::pixel_vsync();
            if (v.crt_mode != crt_mode) {  // gs::display needs the mode (TV modes cut lines). SMODE2 has INT (bit 0) and FFMD (bit 1).
                crt_mode = v.crt_mode;
                ps2::hw::gs_set_crt(v.regs.smode2 & 1u, v.crt_mode, (v.regs.smode2 >> 1) & 1u);
            }
            ps2::g_options.pal = v.pal != 0;  // after gs_set_crt: it sets pal from the mode, the run may have forced it (--pal, --ntsc)
            if (!frames_dir.empty() && ps2::frame_capture_requested(v.frame)) {
                std::vector<std::uint32_t> rgba;
                std::uint32_t w = 0, h = 0;
                if (ps2::gs::display(v.regs, rgba, w, h)) {
                    char name[32];
                    std::snprintf(name, sizeof name, "/frame_%05llu.ppm", static_cast<unsigned long long>(v.frame));
                    if (!write_ppm(frames_dir + name, rgba, w, h)) {
                        std::fprintf(stderr, "ps2gsreplay: cannot write %s%s\n", frames_dir.c_str(), name);
                        return 1;
                    }
                    ++pictures;
                }
            }
            if (ps2::gs::tap::Backend *b = ps2::gs::tap::backend()) b->vsync(v);  // PS2_GS_DUMP during a replay writes the dump again
            break;
        }
        default: break;  // a later version can add record types: the length lets the reader step over them
        }
        ++counts[r.type < 5 ? r.type : 0];
    }
    if (!reader.error().empty()) {
        std::fprintf(stderr, "ps2gsreplay: %s: %s\n", dump_path.c_str(), reader.error().c_str());
        return 1;
    }
    if (reader.truncated()) std::fprintf(stderr, "ps2gsreplay: warning: %s ends inside a record, the records before it are replayed\n", dump_path.c_str());
    std::printf("ps2gsreplay: %llu GIF records (%llu qwords), %llu reads, %llu resets, %llu vsyncs, %llu pictures, %llu primitives\n",
                static_cast<unsigned long long>(counts[1]), static_cast<unsigned long long>(gif_qwords), static_cast<unsigned long long>(counts[2]),
                static_cast<unsigned long long>(counts[3]), static_cast<unsigned long long>(counts[4]), static_cast<unsigned long long>(pictures),
                static_cast<unsigned long long>(ps2::gs::primitives_drawn()));
    if (stats) ps2::gs::stats();
    return 0;
}
