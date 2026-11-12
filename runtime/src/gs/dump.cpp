// ----------------------------------------------------------------------------------
//  Title      : GS dump and GS backend interface (fpga-recomp PLAN M5)
//  File       : dump.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-07
// ----------------------------------------------------------------------------------
//  Description: tap::attach and the dump writer and reader. Format: docs/gs-dump.md.
//               The code is for little endian hosts (x86-64, aarch64).
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "dump.hpp"

#include "../hw.hpp"
#include "gs.hpp"
#include "ps2/os.hpp"
#include "ps2/system.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <utility>
#include <vector>

static_assert(std::endian::native == std::endian::little, "the GS dump format is little endian (docs/gs-dump.md)");

namespace ps2::gs::tap {

namespace {
std::unique_ptr<Backend> g_backend;
}

bool g_registers = false;
bool g_backend_draws = false;

Backend *backend() { return g_backend.get(); }

void attach(std::unique_ptr<Backend> b) {
    g_backend = std::move(b);
    g_registers = g_backend && g_backend->wants_registers();
    g_backend_draws = g_backend && g_backend->draws();
}

void attach_from_environment() {
    const std::string gs = os::env("PS2_GS");
    if (gs == "fpga" || gs == "fpga-mirror") {
#ifdef PS2_GS_FPGA
        if (!os::env("PS2_GS_DUMP").empty()) std::fprintf(stderr, "[gs] PS2_GS_DUMP is not written: PS2_GS=%s uses the backend slot\n", gs.c_str());
        if (auto fpga = make_fpga(gs == "fpga-mirror")) {
            attach(std::move(fpga));
            return;
        }
        std::fprintf(stderr, "[gs] PS2_GS=%s: the FPGA GS is not available, the CPU GS draws\n", gs.c_str());
#else
        std::fprintf(stderr, "[gs] PS2_GS=%s: this build has no FPGA GS (PS2_GS_FPGA_DIR), the CPU GS draws\n", gs.c_str());
#endif
        return;
    }
    const std::string path = os::env("PS2_GS_DUMP");
    if (path.empty()) return;
    auto writer = dump::make_writer(path);
    if (!writer) {
        std::fprintf(stderr, "[gs] PS2_GS_DUMP: cannot write %s\n", path.c_str());
        return;
    }
    std::fprintf(stderr, "[gs] GS dump to %s\n", path.c_str());
    attach(std::move(writer));
}

Vsync vsync_now() { return Vsync{frame_count(), display_regs(), hw::crt_mode(), g_options.pal ? 1u : 0u}; }

}

namespace ps2::gs::dump {

namespace {

class Writer final : public tap::Backend {
public:
    explicit Writer(std::FILE *f) : file_(f) {
        const std::uint32_t words[2] = {kVersion, 0};
        std::fwrite(kMagic, 1, sizeof kMagic, file_);
        std::fwrite(words, 4, 2, file_);
    }
    ~Writer() override { std::fclose(file_); }

    void gif(int path, const std::uint8_t *data, std::uint32_t qwc) override { put(kGif, static_cast<std::uint8_t>(path), data, qwc * 16u); }
    void read(std::uint32_t qwords) override { put(kRead, 0, &qwords, sizeof qwords); }
    void reset(tap::Reset kind) override { put(kReset, static_cast<std::uint8_t>(kind), nullptr, 0); }
    void vsync(const tap::Vsync &v) override {
        const VsyncRecord r{v.frame, v.regs.pmode, v.regs.smode2, v.regs.dispfb[0], v.regs.dispfb[1], v.regs.display[0], v.regs.display[1], v.crt_mode, v.pal};
        put(kVsync, 0, &r, sizeof r);
        // the runtime can stop at any frame: the file is complete up to the last vertical blank
        if ((std::fflush(file_) != 0 || std::ferror(file_)) && !warned_) {
            warned_ = true;
            std::fprintf(stderr, "[gs] PS2_GS_DUMP: write error (disk full?), the dump is not complete\n");
        }
    }
    // A saved state replaced GS memory and the registers of the CPU GS. The dump gets both as GIF data of PATH3: GS memory
    // as one IMAGE transfer (PSMCT32, 1024 x 1024 pixels at block 0, that is each word of the 4 MiB), then the registers.
    // Not in the dump: the CLUT buffer (it comes back with the next CLUT load) and an open GIF tag or vertex queue.
    void state_loaded() override {
        const State &s = g_state;
        std::vector<std::uint8_t> q;
        const auto qw = [&q](std::uint64_t lo, std::uint64_t hi) {
            const std::size_t at = q.size();
            q.resize(at + 16);
            std::memcpy(q.data() + at, &lo, 8);
            std::memcpy(q.data() + at + 8, &hi, 8);
        };
        const auto regs_packet = [&qw](const std::pair<std::uint32_t, std::uint64_t> *regs, std::uint32_t n) {
            qw(n | (1ull << 15) | (1ull << 60), 0xEu);
            for (std::uint32_t i = 0; i < n; ++i) qw(regs[i].second, regs[i].first);
        };
        const std::pair<std::uint32_t, std::uint64_t> xfer[] = {{0x50, 16ull << 48}, {0x51, 0}, {0x52, 1024ull | (1024ull << 32)}, {0x53, 0}};
        regs_packet(xfer, 4);
        const std::uint32_t total = 1024u * 1024u / 4u;  // quadwords of the image
        for (std::uint32_t done = 0; done < total;) {
            const std::uint32_t n = std::min<std::uint32_t>(total - done, 0x7FFFu);
            qw(n | (done + n == total ? 1ull << 15 : 0ull) | (2ull << 58), 0);
            for (std::uint32_t i = done; i < done + n; ++i) {
                std::uint32_t px[4];
                for (std::uint32_t k = 0; k < 4; ++k) px[k] = read_pixel(0, 0, 16, (i * 4 + k) % 1024u, (i * 4 + k) / 1024u);
                qw(px[0] | (static_cast<std::uint64_t>(px[1]) << 32), px[2] | (static_cast<std::uint64_t>(px[3]) << 32));
            }
            done += n;
        }
        const std::uint64_t cld_off = ~(7ull << 61);  // TEX0 without CLD: no CLUT load from the state record
        const std::pair<std::uint32_t, std::uint64_t> regs[] = {
            {0x1B, s.prmode}, {0x1A, s.prmodecont}, {0x02, s.st}, {0x03, s.uv}, {0x0A, s.fog}, {0x1C, s.texclut}, {0x22, s.scanmsk},
            {0x3B, s.texa}, {0x3D, s.fogcol}, {0x44, s.dimx}, {0x45, s.dthe}, {0x46, s.colclamp}, {0x49, s.pabe},
            {0x06, s.ctx[0].tex0 & cld_off}, {0x07, s.ctx[1].tex0 & cld_off}, {0x08, s.ctx[0].clamp}, {0x09, s.ctx[1].clamp},
            {0x14, s.ctx[0].tex1}, {0x15, s.ctx[1].tex1}, {0x18, s.ctx[0].xyoffset}, {0x19, s.ctx[1].xyoffset},
            {0x34, s.ctx[0].miptbp1}, {0x35, s.ctx[1].miptbp1}, {0x36, s.ctx[0].miptbp2}, {0x37, s.ctx[1].miptbp2},
            {0x40, s.ctx[0].scissor}, {0x41, s.ctx[1].scissor}, {0x42, s.ctx[0].alpha}, {0x43, s.ctx[1].alpha},
            {0x47, s.ctx[0].test}, {0x48, s.ctx[1].test}, {0x4A, s.ctx[0].fba}, {0x4B, s.ctx[1].fba},
            {0x4C, s.ctx[0].frame}, {0x4D, s.ctx[1].frame}, {0x4E, s.ctx[0].zbuf}, {0x4F, s.ctx[1].zbuf},
            {0x50, s.bitbltbuf}, {0x51, s.trxpos}, {0x52, s.trxreg}, {0x00, s.prim}, {0x01, s.rgbaq}};
        regs_packet(regs, sizeof regs / sizeof regs[0]);
        put(kGif, 3, q.data(), static_cast<std::uint32_t>(q.size()));
        std::fprintf(stderr, "[gs] PS2_GS_DUMP: a saved state was loaded, GS memory and the registers go into the dump (not the CLUT buffer)\n");
    }

private:
    // Record header: type, argument, two bytes zero, payload length (32 bits)
    void put(Type type, std::uint8_t arg, const void *payload, std::uint32_t bytes) {
        const std::uint8_t head[4] = {type, arg, 0, 0};
        std::fwrite(head, 1, 4, file_);
        std::fwrite(&bytes, 4, 1, file_);
        if (bytes) std::fwrite(payload, 1, bytes, file_);
    }
    std::FILE *file_;
    bool warned_ = false;
};

}

std::unique_ptr<tap::Backend> make_writer(const std::string &path) {
    std::FILE *f = os::open(path, "wb");
    if (!f) return nullptr;
    return std::make_unique<Writer>(f);
}

Reader::Reader(const std::string &path) {
    file_ = os::open(path, "rb");
    if (!file_) {
        error_ = "cannot open " + path;
        return;
    }
    if (std::fseek(file_, 0, SEEK_END) == 0) {
        const long end = std::ftell(file_);
        size_ = end > 0 ? static_cast<std::uint64_t>(end) : 0;
    }
    std::rewind(file_);
    char magic[8];
    std::uint32_t words[2];
    if (std::fread(magic, 1, 8, file_) != 8 || std::memcmp(magic, kMagic, 8) != 0 || std::fread(words, 4, 2, file_) != 2) error_ = path + " is not a GS dump";
    else if (words[0] != kVersion) error_ = path + ": version " + std::to_string(words[0]) + ", this program reads version " + std::to_string(kVersion);
    at_ = 16;
}

Reader::~Reader() {
    if (file_) std::fclose(file_);
}

bool Reader::next(Record &r) {
    if (!ok()) return false;
    std::uint8_t head[4];
    std::uint32_t bytes;
    const std::size_t got = std::fread(head, 1, 4, file_);
    if (got == 0) {
        if (std::ferror(file_)) error_ = "read error";
        return false;
    }
    if (got != 4 || std::fread(&bytes, 4, 1, file_) != 1) {
        truncated_ = true;
        return false;
    }
    at_ += 8;
    if (bytes > size_ - std::min(size_, at_)) {  // a length past the end of the file: cut off, or not a dump
        truncated_ = true;
        return false;
    }
    r.type = static_cast<Type>(head[0]);
    r.arg = head[1];
    const bool size_ok = r.type == kGif ? bytes % 16 == 0 && r.arg >= 1 && r.arg <= 3
                         : r.type == kRead ? bytes == 4
                         : r.type == kReset ? bytes == 0 && r.arg <= 2
                         : r.type == kVsync ? bytes == sizeof(VsyncRecord)
                         : r.type == kStateLoaded ? bytes == 0
                         : true;  // a later record type: the reader steps over it
    if (!size_ok) {
        error_ = "bad record (type " + std::to_string(r.type) + ", argument " + std::to_string(r.arg) + ", " + std::to_string(bytes) + " bytes)";
        return false;
    }
    r.payload.resize(bytes);
    if (bytes && std::fread(r.payload.data(), 1, bytes, file_) != bytes) {
        truncated_ = true;
        return false;
    }
    at_ += bytes;
    return true;
}

tap::Vsync Reader::vsync(const Record &r) {
    VsyncRecord v{};
    std::memcpy(&v, r.payload.data(), std::min(r.payload.size(), sizeof v));
    return tap::Vsync{v.frame, DisplayRegs{v.pmode, v.smode2, {v.dispfb1, v.dispfb2}, {v.display1, v.display2}}, v.crt_mode, v.pal};
}

}
