// ----------------------------------------------------------------------------------
//  Title      : Game sound to an ALSA device for the run without a window (fpga-recomp)
//  File       : alsa_out.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: See alsa_out.hpp.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "alsa_out.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <thread>
#include <vector>

namespace ps2alsa {
namespace {

double seconds() {
    using clock = std::chrono::steady_clock;
    static const clock::time_point start = clock::now();
    return std::chrono::duration<double>(clock::now() - start).count();
}

std::string trim(const std::string &s) {
    const auto first = s.find_first_not_of(" \t");
    if (first == std::string::npos) return {};
    return s.substr(first, s.find_last_not_of(" \t") - first + 1);
}

}  // namespace

std::string choose_device(const char *setting, const std::string &cards) {
    if (setting) {
        const std::string value = trim(setting);
        if (value.empty() || value == "0" || value == "off") return {};
        return value;
    }
    // A line of /proc/asound/cards: " 1 [xlnxhdmisndcard]: xlnx-hdmi-snd-ca - xlnx-hdmi-snd-card-0"
    std::istringstream in(cards);
    for (std::string line; std::getline(in, line);) {
        const auto open = line.find('['), close = line.find(']');
        if (open == std::string::npos || close == std::string::npos || close < open) continue;
        const std::string id = trim(line.substr(open + 1, close - open - 1));
        if (id == kHdmiCardId) return "plughw:CARD=" + id + ",DEV=0";
    }
    return {};
}

std::string read_cards() {
    std::ifstream f("/proc/asound/cards");
    std::ostringstream text;
    text << f.rdbuf();
    return text.str();
}

OutConfig config_from_env() {
    OutConfig config;
    const char *stretch = std::getenv("PS2_AUDIO_STRETCH");
    config.pipe.stretch = !(stretch && std::string(stretch) == "0");
    if (const char *limit = std::getenv("PS2_AUDIO_STRETCH_MAX")) {
        const double ratio = std::atof(limit);
        if (ratio >= 1.5 && ratio <= 20.0) config.pipe.max_ratio = ratio;
    }
    // PS2_AUDIO_BUFFER_MS=N (40..1000): the waiting sound that the pipe steers to (default 60 ms). A larger value
    // fills the gaps of an emulation that is late for some vsyncs and then catches up (PS2_GS_FPGA_PACE=timer).
    if (const char *buffer = std::getenv("PS2_AUDIO_BUFFER_MS")) {
        const double ms = std::atof(buffer);
        if (ms >= 40.0 && ms <= 1000.0) {
            config.pipe.target_ms = ms;
            config.pipe.pace_ms = ms + 20.0;
            config.pipe.pace_stretch_ms = std::max(config.pipe.pace_stretch_ms, ms + 60.0);
            config.pipe.restart_ms = ms * 0.8;
        }
    }
    const char *pace = std::getenv("PS2_AUDIO_PACE");
    config.pace = pace && std::string(pace) == "1";
    return config;
}

Out::~Out() { stop(); }

bool Out::start(const OutConfig &config) {
    stop();
    // The HDMI sound of the ZCU106 can refuse the parameters for some time (Input/output error) after a sink was connected or
    // after the program before it closed the device. Try again for up to 5 s.
    bool opened = false;
    for (int attempt = 0; attempt < 10 && !opened; ++attempt) {
        if (attempt) std::this_thread::sleep_for(std::chrono::milliseconds(500));
        opened = pcm_.open(config.device, config.rate, 2, config.latency_us);
        if (!opened && attempt == 0) std::fprintf(stderr, "[audio] %s, the device is tried again for 5 s\n", pcm_.error().c_str());
    }
    if (!opened) {
        error_ = pcm_.error();
        return false;
    }
    return start(config, [this](const std::int16_t *lr, std::size_t frames, const std::atomic<bool> &run) {
        const std::uint64_t stalls = pcm_.stalls();
        const std::size_t done = pcm_.write(lr, frames, run);
        if (pcm_.stalls() > stalls) std::fprintf(stderr, "[audio] the ALSA device took no sound for 1 s\n");
        return done == frames || !run.load(std::memory_order_relaxed);
    });
}

bool Out::start(const OutConfig &config, Writer writer) {
    if (pipe_) stop();
    config_ = config;
    writer_ = std::move(writer);
    error_.clear();
    failed_ = false;
    stuck_ = false;
    pipe_ = std::make_unique<ps2sound::SoundPipe>(config_.pipe);
    run_ = true;
    device_ = std::thread([this] { device_loop(); });
    return true;
}

void Out::device_loop() {
    std::vector<std::int16_t> block(config_.period * 2);
    // PS2_AUDIO_LOG=1: each second a line with the changes of the pipe statistics (steady clock in seconds), to find the
    // time of a gap or a stretch.
    const char *log_env = std::getenv("PS2_AUDIO_LOG");
    const bool log = log_env && std::string(log_env) == "1";
    ps2sound::PipeStats last{};
    double next_log = seconds() + 1.0;
    while (run_.load(std::memory_order_relaxed)) {
        if (log && seconds() >= next_log) {
            next_log += 1.0;
            const ps2sound::PipeStats s = pipe_->stats();
            const double rate = config_.rate;
            if (s.stretched != last.stretched || s.silence != last.silence || s.dry != last.dry || s.dropped != last.dropped)
                std::fprintf(stderr, "[audio-log] t %.1f: pushed %.3f, stretched %.3f, silence %.3f, dry %llu, dropped %.3f s\n",
                             std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(),
                             (s.pushed - last.pushed) / rate, (s.stretched - last.stretched) / rate, (s.silence - last.silence) / rate,
                             static_cast<unsigned long long>(s.dry - last.dry), (s.dropped - last.dropped) / rate);
            last = s;
        }
        pipe_->render(block.data(), config_.period, seconds());
        if (!writer_(block.data(), config_.period, run_)) {
            std::fprintf(stderr, "[audio] ALSA write failed, the sound stops: %s\n", pcm_.error().c_str());
            failed_ = true;
            break;
        }
    }
}

void Out::push(const std::int16_t *lr, std::size_t frames) {
    if (pipe_) pipe_->push(lr, frames, seconds());
}

double Out::frame() {
    if (!pipe_) return 0.0;
    pipe_->frame(seconds());
    if (!config_.pace || failed_.load(std::memory_order_relaxed) || (stuck_ && pipe_->full())) return 0.0;
    // as pace() of host/window.cpp: wait while more than pace_ms of sound wait, at most 1 s
    const double started = seconds();
    while (pipe_->full() && seconds() - started < 1.0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const double waited = seconds() - started;
    pipe_->note_wait(waited);
    if (!stuck_ && waited >= 1.0)
        std::fprintf(stderr, "[audio] the ALSA device took no sound for 1 s, the emulation does not wait for it until it takes sound again\n");
    stuck_ = waited >= 1.0;
    return waited;
}

void Out::stop() {
    if (!pipe_) return;
    run_ = false;
    if (device_.joinable()) device_.join();
    pcm_.close(false);
}

ps2sound::PipeStats Out::stats() const { return pipe_ ? pipe_->stats() : ps2sound::PipeStats{}; }

std::string Out::summary() const {
    const ps2sound::PipeStats s = stats();
    const double rate = config_.rate;
    char line[400];
    std::snprintf(line, sizeof line,
                  "%.2f s of sound pushed, %.2f s dropped, %.2f s played (%.2f s of it stretched, slowest tempo x%.2f), "
                  "ran dry %llu times (%.2f s of silence), %llu ALSA underruns",
                  static_cast<double>(s.pushed) / rate, static_cast<double>(s.dropped) / rate, static_cast<double>(s.played) / rate,
                  static_cast<double>(s.stretched) / rate, 1.0 / s.slowest, static_cast<unsigned long long>(s.dry),
                  static_cast<double>(s.silence) / rate, static_cast<unsigned long long>(pcm_.underruns()));
    return line;
}

}  // namespace ps2alsa
