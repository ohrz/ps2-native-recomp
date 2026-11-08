// ----------------------------------------------------------------------------------
//  Title      : Game sound to an ALSA device for the run without a window (fpga-recomp)
//  File       : alsa_out.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: host/main.cpp uses this unit in the run without a window (Linux, PLAN M7
//               of fpga-recomp). On the ZCU106 the device is the HDMI card of the audio
//               formatter (xlnx_pl_snd_card, ALSA ID "xlnxhdmisndcard").
//
//               PS2_AUDIO_ALSA          not set: the HDMI card if /proc/asound/cards has
//                                       it, else no sound (the PC runs do not change).
//                                       0 or off: no sound. Other values: the ALSA device.
//               PS2_AUDIO_STRETCH=0     no time stretch (as in the window run)
//               PS2_AUDIO_STRETCH_MAX   the largest stretch ratio (1.5 to 20, default 5)
//               PS2_AUDIO_PACE=1        the emulation waits while more than 80 ms of sound
//                                       wait (as pace() of host/window.cpp). Default off.
//
//               Pace: the sound never sets the speed of the emulation (default). The run
//               without a window has its own pace (PS2_GS=fpga: the GS vsync). The SPU2
//               gives 48000 Hz for each second of emulated time. When the game is slow,
//               ps2sound::SoundPipe (host/stretch.hpp) stretches the sound up to the
//               largest ratio and plays silence below it. When the device takes no sound,
//               push() drops the new sound above 500 ms. Thus push() never waits.
//
//               Threads: push() and frame() on the emulation thread. A device thread takes
//               blocks of `period` frames from SoundPipe::render and writes them to the
//               device. The device clock sets the speed of the device thread.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

#include "alsa_pcm.hpp"
#include "stretch.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace ps2alsa {

// ALSA ID of the HDMI card of the ZCU106 design zcu106_hdmi_gs (card name "xlnx-hdmi-snd-card-0",
// the kernel keeps the first 15 letters and digits)
constexpr const char *kHdmiCardId = "xlnxhdmisndcard";

// The ALSA device for the run without a window. setting: the value of PS2_AUDIO_ALSA (nullptr: not
// set). cards: the text of /proc/asound/cards. Returns "" for no sound.
std::string choose_device(const char *setting, const std::string &cards);
// The text of /proc/asound/cards, "" if the file does not exist.
std::string read_cards();

struct OutConfig {
    std::string device;            // ALSA device name
    unsigned rate = 48000;         // the SPU2 rate
    unsigned latency_us = 85000;   // ALSA buffer: 4 periods of about 21 ms
    std::size_t period = 1024;     // frames of one render and write (4096 bytes, a multiple of 64 for xlnx_formatter_pcm)
    bool pace = false;             // PS2_AUDIO_PACE=1
    ps2sound::PipeConfig pipe;
};
// OutConfig with the values of PS2_AUDIO_STRETCH, PS2_AUDIO_STRETCH_MAX and PS2_AUDIO_PACE. The device stays empty.
OutConfig config_from_env();

class Out {
public:
    // Writes a block to the device. Returns false after an error. Stops early when `run` becomes false.
    using Writer = std::function<bool(const std::int16_t *lr, std::size_t frames, const std::atomic<bool> &run)>;

    Out() = default;
    ~Out();
    Out(const Out &) = delete;
    Out &operator=(const Out &) = delete;

    // Opens config.device and starts the device thread. Returns false (see error()) if the device does not open.
    bool start(const OutConfig &config);
    // The same with another writer instead of the ALSA device (unit test).
    bool start(const OutConfig &config, Writer writer);
    // Emulation thread: the sound of the SPU2. Never waits.
    void push(const std::int16_t *lr, std::size_t frames);
    // Emulation thread, once for each video frame. Returns the seconds that it waited (only with pace).
    double frame();
    // Stops the device thread (it waits at most about 100 ms for the device) and closes the device.
    void stop();

    bool running() const { return run_.load(std::memory_order_relaxed); }
    const std::string &error() const { return error_; }
    ps2sound::PipeStats stats() const;
    // One line about the run: sound pushed, played, stretched, dropped, silence.
    std::string summary() const;

private:
    void device_loop();

    OutConfig config_;
    std::unique_ptr<ps2sound::SoundPipe> pipe_;
    Pcm pcm_;
    Writer writer_;
    std::thread device_;
    std::atomic<bool> run_{false};
    std::atomic<bool> failed_{false};
    std::string error_;
    bool stuck_ = false;  // pace: the device took no sound for 1 s, the emulation does not wait for it
};

}  // namespace ps2alsa
