// ----------------------------------------------------------------------------------
//  Title      : ALSA playback through dlopen (fpga-recomp)
//  File       : alsa_pcm.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: See alsa_pcm.hpp. Link with ${CMAKE_DL_LIBS} (-ldl). glibc 2.34 and later
//               have dlopen in libc, the option does no harm there.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "alsa_pcm.hpp"

#include <cerrno>
#include <chrono>
#include <dlfcn.h>
#include <mutex>

namespace ps2alsa {
namespace {

// Stable ABI values of alsa-lib (asoundlib.h)
constexpr int kStreamPlayback = 0;       // SND_PCM_STREAM_PLAYBACK
constexpr int kFormatS16Le = 2;          // SND_PCM_FORMAT_S16_LE
constexpr int kAccessRwInterleaved = 3;  // SND_PCM_ACCESS_RW_INTERLEAVED
constexpr int kNonBlock = 1;             // SND_PCM_NONBLOCK
constexpr int kWaitMs = 100;             // the longest wait of one snd_pcm_wait

struct Lib {
    void *handle = nullptr;
    int (*pcm_open)(void **, const char *, int, int) = nullptr;
    int (*pcm_set_params)(void *, int, int, unsigned, unsigned, int, unsigned) = nullptr;
    long (*pcm_writei)(void *, const void *, unsigned long) = nullptr;
    int (*pcm_wait)(void *, int) = nullptr;
    int (*pcm_recover)(void *, int, int) = nullptr;
    int (*pcm_delay)(void *, long *) = nullptr;
    int (*pcm_drain)(void *) = nullptr;
    int (*pcm_drop)(void *) = nullptr;
    int (*pcm_nonblock)(void *, int) = nullptr;
    int (*pcm_close)(void *) = nullptr;
    const char *(*strerror)(int) = nullptr;
    std::string error;
};

template <typename F>
bool sym(Lib &lib, F &fn, const char *name) {
    fn = reinterpret_cast<F>(dlsym(lib.handle, name));
    if (!fn) lib.error = std::string("libasound.so.2 has no ") + name;
    return fn != nullptr;
}

const Lib &lib() {
    static Lib l;
    static std::once_flag once;
    std::call_once(once, [] {
        l.handle = dlopen("libasound.so.2", RTLD_NOW | RTLD_LOCAL);
        if (!l.handle) {
            const char *e = dlerror();
            l.error = std::string("dlopen libasound.so.2: ") + (e ? e : "?");
            return;
        }
        if (!(sym(l, l.pcm_open, "snd_pcm_open") && sym(l, l.pcm_set_params, "snd_pcm_set_params") &&
              sym(l, l.pcm_writei, "snd_pcm_writei") && sym(l, l.pcm_wait, "snd_pcm_wait") &&
              sym(l, l.pcm_recover, "snd_pcm_recover") && sym(l, l.pcm_delay, "snd_pcm_delay") &&
              sym(l, l.pcm_drain, "snd_pcm_drain") && sym(l, l.pcm_drop, "snd_pcm_drop") &&
              sym(l, l.pcm_nonblock, "snd_pcm_nonblock") && sym(l, l.pcm_close, "snd_pcm_close") &&
              sym(l, l.strerror, "snd_strerror"))) {
            dlclose(l.handle);
            l.handle = nullptr;
        }
    });
    return l;
}

}  // namespace

Pcm::~Pcm() { close(false); }

bool Pcm::open(const std::string &device, unsigned rate, unsigned channels, unsigned latency_us) {
    close(false);
    underruns_ = stalls_ = 0;
    const Lib &l = lib();
    if (!l.handle) {
        error_ = l.error;
        return false;
    }
    void *pcm = nullptr;
    int rc = l.pcm_open(&pcm, device.c_str(), kStreamPlayback, kNonBlock);
    if (rc < 0) {
        error_ = "snd_pcm_open " + device + ": " + l.strerror(rc);
        return false;
    }
    // soft_resample 1: a plug device converts another rate, a hw device refuses it
    rc = l.pcm_set_params(pcm, kFormatS16Le, kAccessRwInterleaved, channels, rate, 1, latency_us);
    if (rc < 0) {
        error_ = "snd_pcm_set_params " + device + ": " + l.strerror(rc);
        l.pcm_close(pcm);
        return false;
    }
    pcm_ = pcm;
    channels_ = channels;
    error_.clear();
    return true;
}

std::size_t Pcm::write(const std::int16_t *samples, std::size_t frames, const std::atomic<bool> &run) {
    if (!pcm_) return 0;
    const Lib &l = lib();
    using clock = std::chrono::steady_clock;
    clock::time_point progress = clock::now();
    bool stalled = false;
    std::size_t done = 0;
    while (done < frames && run.load(std::memory_order_relaxed)) {
        long n = l.pcm_writei(pcm_, samples + done * channels_, frames - done);
        if (n == -EAGAIN || n == 0) {
            // no space: wait for the device, at most kWaitMs, then look at `run` again
            n = l.pcm_wait(pcm_, kWaitMs);
            if (n >= 0) {
                if (!stalled && clock::now() - progress > std::chrono::seconds(1)) {
                    stalled = true;
                    ++stalls_;
                }
                continue;
            }
        }
        if (n < 0) {
            if (n == -EPIPE) ++underruns_;
            const int rc = l.pcm_recover(pcm_, static_cast<int>(n), 1);
            if (rc < 0) {
                error_ = std::string("snd_pcm_writei: ") + l.strerror(rc);
                break;
            }
            continue;
        }
        done += static_cast<std::size_t>(n);
        progress = clock::now();
        stalled = false;
    }
    return done;
}

std::size_t Pcm::write(const std::int16_t *samples, std::size_t frames) {
    const std::atomic<bool> run{true};
    return write(samples, frames, run);
}

long Pcm::delay() {
    if (!pcm_) return -1;
    long d = 0;
    return lib().pcm_delay(pcm_, &d) < 0 ? -1 : d;
}

void Pcm::close(bool drain) {
    if (!pcm_) return;
    const Lib &l = lib();
    if (drain) {
        // snd_pcm_drain of a non-blocking device returns -EAGAIN at once: drain in the blocking mode
        l.pcm_nonblock(pcm_, 0);
        l.pcm_drain(pcm_);
    } else {
        l.pcm_drop(pcm_);
    }
    l.pcm_close(pcm_);
    pcm_ = nullptr;
}

}  // namespace ps2alsa
