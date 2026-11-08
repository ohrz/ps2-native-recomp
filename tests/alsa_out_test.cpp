// ----------------------------------------------------------------------------------
//  Title      : Unit test of the ALSA sound of the run without a window (fpga-recomp)
//  File       : alsa_out_test.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: ps2alsatest DIR
//               Tests host/alsa_pcm.cpp and host/alsa_out.cpp with the ALSA plugins "null"
//               and "file" (no sound card, no game, no runtime). Needs libasound.so.2.
//               DIR is a directory for the files of the "file" plugin.
//                 1. choose_device: PS2_AUDIO_ALSA values and texts of /proc/asound/cards
//                 2. Pcm "null": 1 s of a 440 Hz tone
//                 3. Pcm "file": the file is byte for byte the tone
//                 4. Pcm: a device that does not exist does not open
//                 5. Out "file" with a device clock in real time and the game in real time:
//                    the file has the tone (length, frequency, level, left = -right)
//                 6. Out with a device that takes no sound: push() does not wait, the sound
//                    above 500 ms is dropped, stop() returns quickly
//                 7. Out "null" (Pcm in the non-blocking mode): start and stop
//               One line PASS or FAIL for each check. Exit code 1 if a check fails. A check
//               that does not end in 20 s (a call waits) gives FAIL and exit code 1.
//               ps2alsatest --tone DEVICE SECONDS
//               Plays the 440 Hz tone on DEVICE (board test, the board has no alsa-utils).
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "alsa_out.hpp"
#include "alsa_pcm.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr unsigned kRate = 48000;
constexpr double kPi = 3.14159265358979323846;
int g_fails = 0;
std::atomic<const char *> g_phase{"start"};  // the check that runs now, for the watchdog

// A call that waits for ever is a failure of the "never stall" rule, not a hang of make test.
void start_watchdog() {
    std::thread([] {
        const char *phase = g_phase.load();
        auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
        for (;;) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (g_phase.load() != phase) {
                phase = g_phase.load();
                deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
            } else if (std::chrono::steady_clock::now() > deadline) {
                std::printf("FAIL %s: no end after 20 s (a call waits)\nFAIL ps2alsatest: timeout\n", phase);
                std::fflush(stdout);
                std::_Exit(1);
            }
        }
    }).detach();
}

void check(bool ok, const std::string &name, const std::string &detail) {
    std::printf("%s %s: %s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.c_str());
    g_fails += !ok;
}

double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// 440 Hz, left 8000 x sin, right -4000 x sin (right = -left / 2: a swap or a lost channel shows)
std::vector<std::int16_t> tone(unsigned frames) {
    std::vector<std::int16_t> t(frames * 2);
    for (unsigned i = 0; i < frames; ++i) {
        const double v = std::sin(2.0 * kPi * 440.0 * i / kRate);
        t[2 * i] = static_cast<std::int16_t>(std::lround(8000.0 * v));
        t[2 * i + 1] = static_cast<std::int16_t>(std::lround(-4000.0 * v));
    }
    return t;
}

std::vector<std::int16_t> read_raw(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    std::vector<char> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<std::int16_t> samples(bytes.size() / 2);
    std::copy(bytes.begin(), bytes.begin() + static_cast<long>(samples.size() * 2), reinterpret_cast<char *>(samples.data()));
    return samples;
}

std::string file_device(const std::string &path) { return "file:'" + path + "',raw"; }

void test_choose_device() {
    const std::string hdmi = " 0 [xlnxhdmisndcard]: xlnx-hdmi-snd-ca - xlnx-hdmi-snd-card-0\n                      xlnx-hdmi-snd-card-0\n";
    const std::string two = " 0 [DisplayPort    ]: DisplayPort - DisplayPort\n                      DisplayPort\n" +
                            std::string(" 1 [xlnxhdmisndcard]: xlnx-hdmi-snd-ca - xlnx-hdmi-snd-card-0\n                      xlnx-hdmi-snd-card-0\n");
    const std::string pc = " 0 [PCH            ]: HDA-Intel - HDA Intel PCH\n                      HDA Intel PCH at 0xf7f10000 irq 32\n";
    struct Case {
        const char *setting;
        std::string cards, expect, name;
    } cases[] = {
        {nullptr, hdmi, "plughw:CARD=xlnxhdmisndcard,DEV=0", "not set, HDMI card"},
        {nullptr, two, "plughw:CARD=xlnxhdmisndcard,DEV=0", "not set, HDMI card is card 1"},
        {nullptr, pc, "", "not set, PC card only"},
        {nullptr, "--- no soundcards ---\n", "", "not set, no card"},
        {nullptr, "", "", "not set, no /proc/asound"},
        {"0", hdmi, "", "0"},
        {"off", hdmi, "", "off"},
        {"", hdmi, "", "empty"},
        {"null", pc, "null", "null"},
        {" hw:1,0 ", hdmi, "hw:1,0", "hw:1,0 with spaces"},
    };
    int bad = 0;
    std::string detail;
    for (const Case &c : cases) {
        const std::string got = ps2alsa::choose_device(c.setting, c.cards);
        if (got != c.expect) {
            ++bad;
            detail += " [" + c.name + ": '" + got + "' instead of '" + c.expect + "']";
        }
    }
    check(bad == 0, "choose_device", bad ? detail : std::to_string(std::size(cases)) + " cases");
}

void test_pcm(const std::string &dir, const std::vector<std::int16_t> &one_second) {
    {
        ps2alsa::Pcm pcm;
        const bool ok = pcm.open("null", kRate, 2, 85000) && pcm.write(one_second.data(), kRate) == kRate;
        check(ok, "pcm null", ok ? "48000 frames written" : pcm.error());
    }
    {
        const std::string out = dir + "/pcm.raw";
        std::remove(out.c_str());
        ps2alsa::Pcm pcm;
        bool ok = pcm.open(file_device(out), kRate, 2, 85000) && pcm.write(one_second.data(), kRate) == kRate;
        const std::string err = pcm.error();
        pcm.close(true);
        const std::vector<std::int16_t> got = read_raw(out);
        const bool same = got == one_second;
        ok = ok && same;
        check(ok, "pcm file", std::to_string(got.size() * 2) + " bytes, " + (same ? "equal to the tone" : "different") + (err.empty() ? "" : " (" + err + ")"));
    }
    {
        ps2alsa::Pcm pcm;
        const bool ok = !pcm.open("hw:CARD=nosuchcard_recomp,DEV=0", kRate, 2, 85000);
        check(ok, "pcm missing device", ok ? pcm.error() : "open did not fail");
    }
}

// The writer of a device with its own clock: the "file" plugin (slave null) takes all at once,
// thus the writer waits until the time of the block in real time.
struct ClockedFile {
    ps2alsa::Pcm pcm;
    double next = -1.0;
    bool operator()(const std::int16_t *lr, std::size_t frames, const std::atomic<bool> &run) {
        if (next < 0.0) next = now();
        next += static_cast<double>(frames) / kRate;
        while (run.load() && now() < next) std::this_thread::sleep_for(std::chrono::microseconds(500));
        return pcm.write(lr, frames, run) == frames || !run.load();
    }
};

void test_out_realtime(const std::string &dir, const std::vector<std::int16_t> &one_second) {
    const std::string out = dir + "/out.raw";
    std::remove(out.c_str());
    ClockedFile device;
    if (!device.pcm.open(file_device(out), kRate, 2, 85000)) {
        check(false, "out real time", device.pcm.error());
        return;
    }
    ps2alsa::OutConfig config;
    config.device = "file (test)";
    ps2alsa::Out sound;
    sound.start(config, [&device](const std::int16_t *lr, std::size_t frames, const std::atomic<bool> &run) { return device(lr, frames, run); });
    // the game in real time: batches of 32 frames as the SPU2, one video frame each 960 frames (PAL)
    const double start = now();
    for (unsigned i = 0; i < kRate; i += 32) {
        sound.push(one_second.data() + i * 2, 32);
        if (i % 960 == 0) sound.frame();
        const double due = start + static_cast<double>(i + 32) / kRate;
        while (now() < due) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // the queue plays out
    sound.stop();
    device.pcm.close(true);
    const ps2sound::PipeStats stats = sound.stats();
    const std::vector<std::int16_t> got = read_raw(out);
    const std::size_t frames = got.size() / 2;
    std::size_t first = frames, last = 0, bad_lr = 0, crossings = 0;
    for (std::size_t i = 0; i < frames; ++i)
        if (got[2 * i] != 0 || got[2 * i + 1] != 0) {
            first = std::min(first, i);
            last = i;
        }
    double energy = 0.0;
    for (std::size_t i = first; i <= last && first < frames; ++i) {
        bad_lr += std::abs(got[2 * i] + 2 * got[2 * i + 1]) > 4;  // right = -left / 2, with the rounding of a fade or a cross-fade
        energy += static_cast<double>(got[2 * i]) * got[2 * i];
        if (i > first && (got[2 * i] >= 0) != (got[2 * i - 2] >= 0)) ++crossings;
    }
    const std::size_t length = first < frames ? last - first + 1 : 0;
    const double rms = length ? std::sqrt(energy / static_cast<double>(length)) : 0.0;
    const double hz = length ? crossings / 2.0 / (static_cast<double>(length) / kRate) : 0.0;
    char detail[400];
    std::snprintf(detail, sizeof detail,
                  "%zu frames of sound in %zu, %.1f Hz, RMS %.0f, %zu frames with right != -left / 2, played %llu (stretched %llu, silence %llu), "
                  "dropped %llu, dry %llu",
                  length, frames, hz, rms, bad_lr, static_cast<unsigned long long>(stats.played), static_cast<unsigned long long>(stats.stretched),
                  static_cast<unsigned long long>(stats.silence), static_cast<unsigned long long>(stats.dropped), static_cast<unsigned long long>(stats.dry));
    // The sound is one block of 1 s, 440 Hz, RMS of the left channel 8000 / sqrt(2) = 5657. The controller of SoundPipe can stretch a little
    // while the queue fills at the start (tempo near 1, the pitch stays), thus the block can be up to 10 % longer. The block
    // has no gap: its length is the number of frames played (+ the fade at the end). The silence after it is not a gap.
    const bool ok = length >= kRate * 98 / 100 && length <= kRate * 110 / 100 && length <= stats.played + kRate / 100 && std::fabs(hz - 440.0) < 4.0 &&
                    std::fabs(rms - 5657.0) < 280.0 && bad_lr == 0 && stats.dropped == 0 && stats.dry <= 1;
    check(ok, "out real time", detail);
}

void test_out_stuck(const std::vector<std::int16_t> &one_second) {
    ps2alsa::OutConfig config;
    config.device = "stuck (test)";
    ps2alsa::Out sound;
    std::atomic<int> calls{0};
    sound.start(config, [&calls](const std::int16_t *, std::size_t, const std::atomic<bool> &run) {
        ++calls;
        while (run.load()) std::this_thread::sleep_for(std::chrono::milliseconds(5));  // the device takes nothing
        return true;
    });
    // 3 s of sound as fast as possible
    double longest = 0.0;
    const double start = now();
    for (int round = 0; round < 3; ++round)
        for (unsigned i = 0; i < kRate; i += 32) {
            const double t = now();
            sound.push(one_second.data() + i * 2, 32);
            if (i % 960 == 0) sound.frame();
            longest = std::max(longest, now() - t);
        }
    const double pushing = now() - start;
    const double t = now();
    sound.stop();
    const double stopping = now() - t;
    const ps2sound::PipeStats stats = sound.stats();
    char detail[300];
    std::snprintf(detail, sizeof detail, "3 s of sound pushed in %.1f ms (longest call %.3f ms), %.2f s dropped, stop %.1f ms, %d writer calls",
                  pushing * 1e3, longest * 1e3, static_cast<double>(stats.dropped) / kRate, stopping * 1e3, calls.load());
    // about 0.5 s fits (kDropAbove of host/stretch.cpp), the rest is dropped
    const bool ok = pushing < 0.5 && longest < 0.05 && stats.dropped >= kRate * 2 && stats.dropped <= kRate * 26 / 10 && stopping < 0.5;
    check(ok, "out stuck device", detail);
}

void test_out_null() {
    ps2alsa::OutConfig config;
    config.device = "null";
    ps2alsa::Out sound;
    const bool started = sound.start(config);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const double t = now();
    sound.stop();
    const double stopping = now() - t;
    const bool ok = started && stopping < 0.5 && !sound.running();
    check(ok, "out null", started ? "started and stopped in " + std::to_string(static_cast<int>(stopping * 1e3)) + " ms" : sound.error());
}

}  // namespace

int main(int argc, char **argv) {
    const bool tone_mode = argc == 4 && std::string(argv[1]) == "--tone";
    if (argc != 2 && !tone_mode) {
        std::fprintf(stderr, "usage: ps2alsatest DIR | ps2alsatest --tone DEVICE SECONDS\n");
        return 2;
    }
    const std::vector<std::int16_t> one_second = tone(kRate);
    if (tone_mode) {
        ps2alsa::Pcm pcm;
        if (!pcm.open(argv[2], kRate, 2, 85000)) {
            std::printf("FAIL tone: %s\n", pcm.error().c_str());
            return 1;
        }
        const long seconds = std::max(1L, std::strtol(argv[3], nullptr, 10));
        std::size_t done = 0;
        for (long s = 0; s < seconds; ++s) done += pcm.write(one_second.data(), kRate);
        pcm.close(true);
        const bool ok = done == static_cast<std::size_t>(seconds) * kRate;
        std::printf("%s tone: %zu frames of 440 Hz to %s, %llu underruns, %llu stalls\n", ok ? "PASS" : "FAIL", done, argv[2],
                    static_cast<unsigned long long>(pcm.underruns()), static_cast<unsigned long long>(pcm.stalls()));
        return ok ? 0 : 1;
    }
    const std::string dir = argv[1];
    start_watchdog();
    g_phase = "choose_device";
    test_choose_device();
    g_phase = "pcm";
    test_pcm(dir, one_second);
    g_phase = "out real time";
    test_out_realtime(dir, one_second);
    g_phase = "out stuck device";
    test_out_stuck(one_second);
    g_phase = "out null";
    test_out_null();
    std::printf("%s ps2alsatest: %d failed\n", g_fails ? "FAIL" : "PASS", g_fails);
    return g_fails ? 1 : 0;
}
