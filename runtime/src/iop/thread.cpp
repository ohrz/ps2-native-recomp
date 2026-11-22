#include "thread.hpp"

#include "iop.hpp"
#include "ps2/memory.hpp"
#include "ps2/os.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#if defined(__linux__)
#include <pthread.h>
#include <time.h>
#endif

namespace ps2::iop::async {

namespace {

const bool g_enabled = [] {
    const bool on = os::env("PS2_IOP_THREAD") == "1";
    if (on) std::fprintf(stderr, "[iop-thread] PS2_IOP_THREAD: the IOP runs on its own thread, one time slice behind the EE\n");
    return on;
}();

std::chrono::nanoseconds spin_env(const char *name, long long default_us) {
    const std::string text = os::env(name);
    return std::chrono::nanoseconds((text.empty() ? default_us : std::atoll(text.c_str())) * 1000);
}
// The time that a thread spins before it sleeps in a wait. PS2_IOP_SPIN_US: the IOP thread, when it waits for the next job
// (default 50 microseconds; a longer spin uses more CPU time, a shorter one adds a wake-up to the next launch).
// PS2_IOP_EE_SPIN_US: the EE thread, when it waits for the end of a job (default 2000 microseconds).
const std::chrono::nanoseconds g_iop_spin = spin_env("PS2_IOP_SPIN_US", 50);
const std::chrono::nanoseconds g_ee_spin = spin_env("PS2_IOP_EE_SPIN_US", 2000);

thread_local bool t_on_iop = false;   // the IOP job runs on this thread (the IOP thread, or run_inline)
thread_local bool t_inline = false;   // the job runs in run_inline on the EE thread

// The handover between the two threads. EE thread: kIdle -> kWork (launch), kRequest -> kWork (served), kDone -> kIdle (join).
// IOP thread: kWork -> kRequest (on_ee), kWork -> kDone (end of the job). The release store of each change and the acquire load
// that sees it order all other memory accesses of the two threads.
enum : int { kIdle = 0, kWork = 1, kRequest = 2, kDone = 3 };
std::atomic<int> g_state{kIdle};
// The sleep after the spin: a thread that sleeps counts itself in g_sleepers. A change of g_state notifies only if a thread
// sleeps. The two seq_cst operations on each side make sure that the notifier sees the sleeper or the sleeper sees the change.
// The objects are never destroyed: the IOP thread can still wait on them when the process exits.
std::atomic<int> g_sleepers{0};
std::mutex &g_sleep_lock = *new std::mutex;
std::condition_variable &g_wake = *new std::condition_variable;
std::uint64_t g_cycles = 0;                         // the job (EE cycles), written by launch before kWork
const std::function<void()> *g_request = nullptr;  // written by the IOP thread before kRequest

struct Write {
    std::uint32_t at, offset, n;
    const char *via;
};
std::vector<Write> g_writes;  // the IOP thread adds during a job, the EE thread applies at a join
std::vector<std::uint8_t> g_bytes;

struct Stats {
    std::uint64_t jobs = 0, inline_jobs = 0, border_waits = 0, access_joins = 0, access_waits = 0, requests = 0, writes = 0, bytes = 0;
    double border_wait_ms = 0, access_wait_ms = 0;
};
Stats g_stats;

#if defined(__linux__)
std::atomic<bool> g_clock_set{false};
clockid_t g_clock{};
#endif

void pause() {
#if defined(__aarch64__)
    asm volatile("yield");
#elif defined(__x86_64__)
    __builtin_ia32_pause();
#endif
}

// Waits until g_state is not `value` any more and gives the new value. It spins first, then it sleeps.
int wait_change(int value, std::chrono::nanoseconds spin) {
    int s = g_state.load(std::memory_order_acquire);
    if (s != value) return s;
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0;; ++i) {
        pause();
        s = g_state.load(std::memory_order_acquire);
        if (s != value) return s;
        if ((i & 63u) == 63u && std::chrono::steady_clock::now() - start > spin) break;
    }
    std::unique_lock<std::mutex> hold(g_sleep_lock);
    g_sleepers.fetch_add(1, std::memory_order_seq_cst);
    while ((s = g_state.load(std::memory_order_seq_cst)) == value) g_wake.wait(hold);
    g_sleepers.fetch_sub(1, std::memory_order_relaxed);
    return s;
}

void set_state(int value) {
    g_state.store(value, std::memory_order_seq_cst);
    if (g_sleepers.load(std::memory_order_seq_cst) > 0) {
        { const std::lock_guard<std::mutex> hold(g_sleep_lock); }
        g_wake.notify_all();
    }
}

void loop() {
    t_on_iop = true;
#if defined(__linux__)
    pthread_setname_np(pthread_self(), "ps2-iop");
    if (pthread_getcpuclockid(pthread_self(), &g_clock) == 0) g_clock_set.store(true, std::memory_order_release);
#endif
    for (;;) {
        int s = g_state.load(std::memory_order_acquire);
        while (s != kWork) s = wait_change(s, g_iop_spin);
        iop::run(g_cycles);
        set_state(kDone);
    }
}

void apply_writes() {
    for (const Write &w : g_writes) {
        std::memcpy(ps2::g_ram + w.at, g_bytes.data() + w.offset, w.n);
        if (w.via) ps2::watch_span(w.at, w.n, w.via);
    }
    g_writes.clear();
    g_bytes.clear();
}

}

bool enabled() { return g_enabled; }

bool on_iop_thread() { return t_on_iop; }

void launch(std::uint64_t ee_cycles) {
    static const bool started = [] {
        std::thread(loop).detach();
        return true;
    }();
    (void)started;
    g_cycles = ee_cycles;
    ++g_stats.jobs;
    set_state(kWork);
}

void join(bool access) {
    int s = g_state.load(std::memory_order_acquire);
    if (s != kIdle) {
        const auto start = std::chrono::steady_clock::now();
        bool waited = false;
        while (s != kDone) {
            if (s == kRequest) {
                apply_writes();
                (*g_request)();
                ++g_stats.requests;
                set_state(kWork);
                s = kWork;
            }
            const int next = wait_change(s, g_ee_spin);
            waited = waited || s == kWork;
            s = next;
        }
        g_state.store(kIdle, std::memory_order_relaxed);
        if (access) ++g_stats.access_joins;
        if (waited) {
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            if (access) {
                ++g_stats.access_waits;
                g_stats.access_wait_ms += ms;
            } else {
                ++g_stats.border_waits;
                g_stats.border_wait_ms += ms;
            }
        }
    }
    if (!g_writes.empty()) apply_writes();
}

void ee_write(std::uint32_t at, const void *data, std::uint32_t n, const char *via) {
    if (!t_on_iop) {
        std::memcpy(ps2::g_ram + at, data, n);
        if (via) ps2::watch_span(at, n, via);
        return;
    }
    const auto offset = static_cast<std::uint32_t>(g_bytes.size());
    const auto *bytes = static_cast<const std::uint8_t *>(data);
    g_bytes.insert(g_bytes.end(), bytes, bytes + n);
    g_writes.push_back(Write{at, offset, n, via});
    ++g_stats.writes;
    g_stats.bytes += n;
}

void on_ee(const std::function<void()> &fn) {
    if (!t_on_iop) {
        fn();
        return;
    }
    if (t_inline) {
        // As a join directly after the launch: the writes of the job before the request, then the request
        apply_writes();
        fn();
        ++g_stats.requests;
        return;
    }
    g_request = &fn;
    set_state(kRequest);
    int s = kRequest;
    while (s == kRequest) s = wait_change(s, g_iop_spin);
}

void run_inline(std::uint64_t ee_cycles) {
    t_on_iop = t_inline = true;
    iop::run(ee_cycles);
    t_on_iop = t_inline = false;
    ++g_stats.inline_jobs;
    if (!g_writes.empty()) apply_writes();
}

void report() {
    if (!g_enabled) return;
    double cpu_ms = -1;
#if defined(__linux__)
    if (g_clock_set.load(std::memory_order_acquire)) {
        timespec ts{};
        if (clock_gettime(g_clock, &ts) == 0) cpu_ms = static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) / 1e6;
    }
#endif
    std::fprintf(stderr,
                 "[iop-thread] %llu jobs on the thread, %llu inline; border joins that waited %llu (%.1f ms); access joins %llu, of them waited %llu (%.1f ms); "
                 "EE requests %llu; EE writes %llu (%llu bytes); IOP thread CPU %.1f ms\n",
                 static_cast<unsigned long long>(g_stats.jobs), static_cast<unsigned long long>(g_stats.inline_jobs),
                 static_cast<unsigned long long>(g_stats.border_waits), g_stats.border_wait_ms,
                 static_cast<unsigned long long>(g_stats.access_joins), static_cast<unsigned long long>(g_stats.access_waits),
                 g_stats.access_wait_ms, static_cast<unsigned long long>(g_stats.requests), static_cast<unsigned long long>(g_stats.writes),
                 static_cast<unsigned long long>(g_stats.bytes), cpu_ms);
}

}
