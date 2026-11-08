// ----------------------------------------------------------------------------------
//  Title      : GS dump: write and read the GS input stream (fpga-recomp PLAN M5)
//  File       : dump.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-07
// ----------------------------------------------------------------------------------
//  Description: The file format is in docs/gs-dump.md. The writer is a tap::Backend.
//               The reader gives the records one after the other (host/gs_replay.cpp).
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

#include "tap.hpp"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace ps2::gs::dump {

inline constexpr char kMagic[8] = {'F', 'R', 'G', 'S', 'D', 'U', 'M', 'P'};
inline constexpr std::uint32_t kVersion = 1;

enum Type : std::uint8_t { kGif = 1, kRead = 2, kReset = 3, kVsync = 4, kStateLoaded = 5 };

// Payload of a kVsync record, 64 bytes, little endian
struct VsyncRecord {
    std::uint64_t frame;
    std::uint64_t pmode, smode2, dispfb1, dispfb2, display1, display2;
    std::uint32_t crt_mode, pal;
};
static_assert(sizeof(VsyncRecord) == 64);

std::unique_ptr<tap::Backend> make_writer(const std::string &path);

class Reader {
public:
    struct Record {
        Type type;
        std::uint8_t arg;                  // kGif: path, kReset: tap::Reset
        std::vector<std::uint8_t> payload;
    };
    // Opens the file and checks the header. error() tells why it failed.
    explicit Reader(const std::string &path);
    ~Reader();
    bool ok() const { return file_ != nullptr && error_.empty(); }
    const std::string &error() const { return error_; }
    // The file ends inside a record (the run stopped while the writer had data in its buffer). The records before are good.
    bool truncated() const { return truncated_; }
    // The next record, false at the end of the file or on an error
    bool next(Record &r);
    static tap::Vsync vsync(const Record &r);

private:
    std::FILE *file_ = nullptr;
    std::string error_;
    std::uint64_t size_ = 0, at_ = 0;  // file size and read position, to check the length fields
    bool truncated_ = false;
};

}
