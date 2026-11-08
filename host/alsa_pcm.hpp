// ----------------------------------------------------------------------------------
//  Title      : ALSA playback through dlopen (fpga-recomp)
//  File       : alsa_pcm.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: The root file system of the ZCU106 has libasound.so.2, but no ALSA
//               headers and no libasound.so link (no libasound2-dev). Thus this class
//               loads libasound.so.2 at run time with dlopen and declares the few
//               functions itself. The values of the enums are the stable ABI values of
//               alsa-lib (SND_PCM_STREAM_PLAYBACK 0, SND_PCM_FORMAT_S16_LE 2,
//               SND_PCM_ACCESS_RW_INTERLEAVED 3, SND_PCM_NONBLOCK 1).
//               A program without libasound.so.2 runs: open() then fails with a message.
//               Format: 16-bit signed little endian, interleaved, the rate and the
//               channels of open(). The device is open in the non-blocking mode. write()
//               waits for space in steps of at most 100 ms and stops when `run` becomes
//               false. Thus no call waits for a device that stopped. An underrun
//               (-EPIPE) is recovered with snd_pcm_recover and counted.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace ps2alsa {

class Pcm {
public:
    Pcm() = default;
    ~Pcm();
    Pcm(const Pcm &) = delete;
    Pcm &operator=(const Pcm &) = delete;

    // device: an ALSA name, for example "default", "plughw:CARD=xlnxhdmisndcard,DEV=0" or "null".
    // latency_us: the ALSA buffer time. Returns false and sets error() if a step fails.
    bool open(const std::string &device, unsigned rate, unsigned channels, unsigned latency_us);
    // Writes the frames. Returns the number of frames written. It is less than `frames` only if
    // `run` became false or an error occurred that snd_pcm_recover did not repair (error() is set).
    std::size_t write(const std::int16_t *samples, std::size_t frames, const std::atomic<bool> &run);
    // The same, until all frames are written or an error occurs.
    std::size_t write(const std::int16_t *samples, std::size_t frames);
    // Frames that ALSA holds and did not play yet (snd_pcm_delay), -1 if unknown.
    long delay();
    // drain true: plays the frames that wait first (snd_pcm_drain), false: drops them (snd_pcm_drop).
    void close(bool drain = true);

    bool is_open() const { return pcm_ != nullptr; }
    const std::string &error() const { return error_; }
    std::uint64_t underruns() const { return underruns_; }
    // Number of times that the device took no frame for 1 s while write() waited.
    std::uint64_t stalls() const { return stalls_; }

private:
    void *pcm_ = nullptr;  // snd_pcm_t *
    unsigned channels_ = 2;
    std::string error_;
    std::uint64_t underruns_ = 0;
    std::uint64_t stalls_ = 0;
};

}  // namespace ps2alsa
