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
#include "ps2/os.hpp"
#include "ps2/system.hpp"

#include <algorithm>
#include <bit>
#include <cstring>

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
    void state_loaded() override {
        put(kStateLoaded, 0, nullptr, 0);
        std::fprintf(stderr, "[gs] PS2_GS_DUMP: a saved state was loaded, a replay of this dump stops there\n");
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
