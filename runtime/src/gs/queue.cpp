#include "queue.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <ctime>
#include <thread>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#include <emscripten/threading.h>
#elif defined(__linux__)
#include <ctime>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>
#elif defined(_WIN32)
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <chrono>
#include <thread>
#endif

namespace ps2::gs::queue {

namespace {

constexpr std::uint64_t align16(std::uint64_t n) { return (n + 15) & ~15ull; }

Ring g_render, g_vu, g_vu2;

// PS2_QUEUE_STATS=1 prints, every 2 s per ring, how the hand-over behaves.
struct QStats {
    std::atomic<std::uint64_t> posts{0}, bytes{0}, sleeps{0}, sleep_us{0}, notifies{0}, full_waits{0}, full_us{0}, empty_polls{0};
    std::uint64_t last_print = 0;
};
QStats g_qs[2];
bool qs_on() { static const bool on = std::getenv("PS2_QUEUE_STATS") != nullptr; return on; }
std::uint64_t now_us() { return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
void futex_wait(std::atomic<std::uint32_t> &word, std::uint32_t seen, int timeout_ms) {
    timespec limit{timeout_ms / 1000, static_cast<long>(timeout_ms % 1000) * 1000000L};
    syscall(SYS_futex, reinterpret_cast<std::uint32_t *>(&word), FUTEX_WAIT_PRIVATE, seen, timeout_ms < 0 ? nullptr : &limit, nullptr, 0);
}

void futex_wake(std::atomic<std::uint32_t> &word) { syscall(SYS_futex, reinterpret_cast<std::uint32_t *>(&word), FUTEX_WAKE_PRIVATE, INT_MAX, nullptr, nullptr, 0); }
#elif defined(_WIN32)
void futex_wait(std::atomic<std::uint32_t> &word, std::uint32_t seen, int timeout_ms) {
    WaitOnAddress(&word, &seen, sizeof seen, timeout_ms < 0 ? INFINITE : static_cast<DWORD>(timeout_ms));
}

void futex_wake(std::atomic<std::uint32_t> &word) { WakeByAddressAll(&word); }
#endif

}

#ifdef __EMSCRIPTEN__
EM_ASYNC_JS(void, ps2_wait_async, (std::atomic<std::uint32_t> *word, std::uint32_t seen, int timeout_ms), {
    const result = Atomics.waitAsync(HEAP32, word >> 2, seen, timeout_ms);
    if (result.async) await result.value;
});
#endif

void wait(std::atomic<std::uint32_t> &value, std::uint32_t seen) {
#ifdef __EMSCRIPTEN__
    emscripten_futex_wait(&value, seen, INFINITY);
#elif defined(__linux__) || defined(_WIN32)
    futex_wait(value, seen, -1);
#else
    value.wait(seen);
#endif
}

void notify(std::atomic<std::uint32_t> &value) {
#ifdef __EMSCRIPTEN__
    emscripten_futex_wake(&value, INT_MAX);
#elif defined(__linux__) || defined(_WIN32)
    futex_wake(value);
#else
    value.notify_all();
#endif
}

Ring &render() { return g_render; }
Ring &vu() { return g_vu; }
Ring &vu2() { return g_vu2; }
bool vif_active() { return g_vu2.active(); }
thread_local Role g_role = Role::Emulation;

Ring &outbox() {
    if (g_role == Role::Emulation && g_vu.active()) return g_vu;
    if (g_role == Role::Vif) return g_vu2;
    return g_render;
}

bool active() { return g_render.active(); }
bool vu_active() { return g_vu.active(); }

void post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy) { outbox().post(type, arg0, arg1, data, bytes, lazy); }

namespace {

// PS2_LAZY_WAKE_KB=<n>: a lazy post wakes the sleeping consumer only when this many KiB of lazy posts did not wake it (default 128,
// 0 wakes for each post as before). The vector unit thread sends the GIF packets of VU1 (XGKICK) and of PATH2/3 lazily: about 2600
// messages for each GoW2 picture, and each wake of the render thread is a system call on both threads. The consumer still finds
// all messages in their order, so the result does not change, only when the render thread starts on them.
std::uint64_t lazy_limit() {
    static const std::uint64_t limit = [] {
        const char *text = std::getenv("PS2_LAZY_WAKE_KB");
        return (text ? std::strtoull(text, nullptr, 10) : 128ull) * 1024ull;
    }();
    return limit;
}

}

void Ring::start(std::size_t capacity) {
    buffer_ = std::make_unique<std::uint8_t[]>(capacity);
    capacity_ = capacity;
}

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
// The copy thread (PS2_VIF_COPY=1). Jobs go through a ring of kJobs entries: the producer writes submitted, the thread writes done.
// While the producer has given jobs in the last kSpinUs, the thread looks for new jobs without a sleep.
struct Ring::Copier {
    struct Job {
        std::uint8_t *to;
        const void *from;
        std::uint32_t bytes;
    };
    static constexpr std::uint64_t kJobs = 4096, kMinBytes = 512;
    static constexpr int kSpinUs = 200;
    Job jobs[kJobs];
    alignas(64) std::atomic<std::uint64_t> submitted{0};
    std::atomic<std::uint32_t> wake_word{0};
    alignas(64) std::atomic<std::uint64_t> done{0};
    std::atomic<std::uint32_t> sleeping{0};
    std::uint64_t n_jobs = 0, n_bytes = 0, n_waits = 0, wait_ns = 0;  // producer only

    void loop() {
        std::uint64_t at = 0;
        auto last = std::chrono::steady_clock::now();
        for (;;) {
            const std::uint64_t until = submitted.load(std::memory_order_acquire);
            if (at != until) {
                for (; at != until; ++at) {
                    const Job &j = jobs[at % kJobs];
                    std::memcpy(j.to, j.from, j.bytes);
                    done.store(at + 1, std::memory_order_release);
                }
                last = std::chrono::steady_clock::now();
                continue;
            }
            if (std::chrono::steady_clock::now() - last < std::chrono::microseconds(kSpinUs)) {
#if defined(__aarch64__)
                asm volatile("yield");
#elif defined(__x86_64__)
                __builtin_ia32_pause();
#endif
                continue;
            }
            const std::uint32_t seen = wake_word.load(std::memory_order_acquire);
            sleeping.store(1, std::memory_order_seq_cst);
            if (submitted.load(std::memory_order_seq_cst) == at) futex_wait(wake_word, seen, 50);
            sleeping.store(0, std::memory_order_relaxed);
            last = std::chrono::steady_clock::now();
        }
    }
};

#else
struct Ring::Copier {
    std::atomic<std::uint64_t> submitted{0}, done{0};
    std::uint64_t n_jobs = 0, n_bytes = 0, n_waits = 0, wait_ns = 0;
};
#endif

void Ring::start_copier() {
#if defined(__linux__) && !defined(__EMSCRIPTEN__)
    if (copier_) return;
    copier_ = new Copier;
    std::thread([c = copier_] { c->loop(); }).detach();
    std::fprintf(stderr, "[queue] PS2_VIF_COPY: a thread copies the VIF1 DMA data into the ring\n");
#endif
}

void Ring::copy_in(std::uint8_t *to, const void *from, std::uint32_t bytes, bool stable) {
#if defined(__linux__) && !defined(__EMSCRIPTEN__)
    if (stable && copier_ && bytes >= Copier::kMinBytes) {
        Copier &c = *copier_;
        const std::uint64_t s = c.submitted.load(std::memory_order_relaxed);
        while (s - c.done.load(std::memory_order_acquire) >= Copier::kJobs) {
        }
        c.jobs[s % Copier::kJobs] = Copier::Job{to, from, bytes};
        c.submitted.store(s + 1, std::memory_order_seq_cst);
        if (c.sleeping.load(std::memory_order_seq_cst)) {
            c.wake_word.fetch_add(1);
            futex_wake(c.wake_word);
        }
        ++c.n_jobs;
        c.n_bytes += bytes;
        return;
    }
#endif
    std::memcpy(to, from, bytes);
}

void Ring::wait_copies(std::uint64_t seq) {
    if (!copier_) return;
    Copier &c = *copier_;
    if (c.done.load(std::memory_order_acquire) >= seq) return;
    const auto t0 = std::chrono::steady_clock::now();
    while (c.done.load(std::memory_order_acquire) < seq) {
#if defined(__aarch64__)
        asm volatile("yield");
#elif defined(__x86_64__)
        __builtin_ia32_pause();
#endif
    }
    ++c.n_waits;
    c.wait_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
    if (qs_on() && c.n_waits % 4096 == 0)
        std::fprintf(stderr, "[queue] PS2_VIF_COPY: %llu jobs, %.1f MB, %llu waits of the producer, %.1f ms waited\n", static_cast<unsigned long long>(c.n_jobs),
                     c.n_bytes / 1048576.0, static_cast<unsigned long long>(c.n_waits), c.wait_ns / 1e6);
}

// copier: the full open batch waits for one batch; the batch sealed before it is published now.
void Ring::seal() {
    if (open_at_ == kNone) return;
    if (sealed_end_ != kNone) {
        wait_copies(sealed_seq_);
        head_.store(sealed_end_, std::memory_order_seq_cst);
        if (consumer_waiting_.load(std::memory_order_seq_cst)) wake_consumer();
    }
    sealed_end_ = open_end_;
    sealed_seq_ = copier_->submitted.load(std::memory_order_relaxed);
    open_at_ = kNone;
}

void Ring::publish() {
    if (open_at_ == kNone && sealed_end_ == kNone) return;
    if (copier_) wait_copies(copier_->submitted.load(std::memory_order_relaxed));
    open_at_ = kNone;
    sealed_end_ = kNone;
    head_.store(wpos_, std::memory_order_seq_cst);  // the same pairing with consumer_waiting_ as in put
    if (consumer_waiting_.load(std::memory_order_seq_cst)) wake_consumer();
}

// The DMA of VIF1 gives about two kVif1 messages for each tag (the two words of the tag, then the data). One message for each
// run of words gives fewer headers, fewer head stores and fewer wakes. The data of an open batch is contiguous in the ring:
// when the words do not fit before the end of the ring or in the free space, the batch is published and a new one opens.
void Ring::post_batch(Type type, const std::uint32_t *words, std::uint32_t count, bool stable) {
    const std::uint32_t bytes = count * 4u;
    if (open_at_ != kNone) {
        std::uint8_t *at = buffer_.get() + open_at_ % capacity_;
        Header h;
        std::memcpy(&h, at, sizeof h);
        const std::uint64_t total = std::uint64_t{h.bytes} + bytes;
        const std::uint64_t end = open_at_ + sizeof(Header) + align16(total);
        if (h.type == type && total <= kBatchBytes && open_at_ % capacity_ + sizeof(Header) + align16(total) <= capacity_ &&
            end - tail_.load(std::memory_order_acquire) <= capacity_) {
            copy_in(at + sizeof h + h.bytes, words, bytes, stable);
            h.bytes = static_cast<std::uint32_t>(total);
            h.arg0 += count;
            std::memcpy(at, &h, sizeof h);
            open_end_ = end;
            wpos_ = end;
            if (total >= kBatchBytes) {
                if (copier_) seal();
                else publish();
            }
            return;
        }
        if (copier_) seal();
        else publish();
    }
    put(type, count, 0, words, bytes, false, bytes < kBatchBytes || copier_, stable);  // hold: the head stays unpublished
    if (copier_ && bytes >= kBatchBytes) seal();
}

void Ring::post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy) {
    publish();
    put(type, arg0, arg1, data, bytes, lazy, false);
}

// hold: the message opens a batch (post_batch), its head is not published.
void Ring::put(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy, bool hold, bool stable) {
    const std::uint64_t need = sizeof(Header) + align16(bytes);
    std::uint64_t head = wpos_;  // equal to head_ unless a batch is open or sealed (copier)
    for (;;) {
        const std::uint64_t pos = head % capacity_;
        const std::uint64_t pad = pos + need > capacity_ ? capacity_ - pos : 0;
        const std::uint32_t seen = freed_.load(std::memory_order_acquire);
        if (head + pad + need - tail_.load(std::memory_order_acquire) <= capacity_) {
            if (pad) {
                const Header wrap{kWrap, 0, 0, 0};
                std::memcpy(buffer_.get() + pos, &wrap, sizeof wrap);
                head += pad;
            }
            break;
        }
        // The ring is full: the consumer must make room, so it must not sleep on lazy posts.
        flush();
        producer_waiting_.store(1);
        if (head + pad + need - tail_.load() > capacity_) {
            const std::uint64_t t0 = qs_on() ? now_us() : 0;
            wait(freed_, seen);
            if (qs_on()) { QStats &q = g_qs[this == &g_render ? 0 : 1]; q.full_waits.fetch_add(1); q.full_us.fetch_add(now_us() - t0); }
        }
    }
    std::uint8_t *at = buffer_.get() + head % capacity_;
    const Header h{type, bytes, arg0, arg1};
    std::memcpy(at, &h, sizeof h);
    if (bytes) copy_in(at + sizeof h, data, bytes, stable);
    wpos_ = head + need;
    if (hold) {
        open_at_ = head;
        open_end_ = head + need;
        return;
    }
    // Sequentially consistent store and load: either the consumer sees the new head after it set consumer_waiting_, or the
    // load below sees the flag (wait_for_work does the opposite order).
    head_.store(head + need, std::memory_order_seq_cst);
    if (qs_on()) { QStats &q = g_qs[this == &g_render ? 0 : 1]; q.posts.fetch_add(1, std::memory_order_relaxed); q.bytes.fetch_add(need, std::memory_order_relaxed); }
    if (lazy) {
        lazy_bytes_ += need;
        if (lazy_bytes_ < lazy_limit()) return;
    }
    lazy_bytes_ = 0;
    if (consumer_waiting_.load(std::memory_order_seq_cst)) wake_consumer();
}

void Ring::wake_consumer() {
    if (consumer_waiting_.exchange(0)) {
        posted_.fetch_add(1);
        if (qs_on()) g_qs[this == &g_render ? 0 : 1].notifies.fetch_add(1, std::memory_order_relaxed);
        notify(posted_);
    }
}

void Ring::flush() {
    publish();
    if (!lazy_bytes_) return;
    lazy_bytes_ = 0;
    if (consumer_waiting_.load(std::memory_order_seq_cst)) wake_consumer();
}

bool Ring::peek(Header &header, const std::uint8_t *&payload) {
    std::uint64_t tail = tail_.load(std::memory_order_relaxed);
    const std::uint64_t head = head_.load(std::memory_order_acquire);
    while (tail != head) {
        const std::uint64_t pos = tail % capacity_;
        std::memcpy(&header, buffer_.get() + pos, sizeof header);
        if (header.type != kWrap) {
            payload = buffer_.get() + pos + sizeof header;
            return true;
        }
        tail += capacity_ - pos;
        tail_.store(tail, std::memory_order_release);
    }
    return false;
}

void Ring::pop(const Header &header) {
    // The same pairing as in post: either the producer sees the new tail after it set producer_waiting_, or this load sees the flag.
    tail_.store(tail_.load(std::memory_order_relaxed) + sizeof(Header) + align16(header.bytes), std::memory_order_seq_cst);
    if (producer_waiting_.load(std::memory_order_seq_cst) && producer_waiting_.exchange(0)) {
        freed_.fetch_add(1);
        notify(freed_);
    }
}

void Ring::wake() {
    posted_.fetch_add(1);
    if (consumer_waiting_.exchange(0)) notify(posted_);
}

// Looking for new work for a few microseconds before going to sleep: a sleep and the wake-up of the other thread are two system calls
// (several microseconds each, 6000 to 15000 times a second between the vector-unit thread and the window thread in a fight), and the
// next message is usually less than 20 microseconds away. PS2_SPIN_US=<n> sets how long. Measured on the laptop (docs/speed.md, lane cpu):
// it does not make the game faster (60 fps is reached without it) and costs 3 to 5 % more processor time, so the default is 0 (off).
static int spin_us() {
    static const int us = [] {
        const char *text = std::getenv("PS2_SPIN_US");
        return text ? std::atoi(text) : 0;
    }();
    return us;
}

void Ring::wait_for_work(int timeout_ms) {
#if (defined(__linux__) || defined(_WIN32)) && !defined(__EMSCRIPTEN__)
    if (const int us = spin_us(); us > 0) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(us);
        do {
            if (head_.load(std::memory_order_acquire) != tail_.load(std::memory_order_relaxed)) return;
            for (int i = 0; i < 16; ++i) {
#if defined(__x86_64__) || defined(_M_X64)
                __builtin_ia32_pause();
#endif
            }
        } while (std::chrono::steady_clock::now() < until);
    }
#endif
    const std::uint32_t seen = posted_.load();
    consumer_waiting_.store(1);
    if (head_.load() != tail_.load()) {
        consumer_waiting_.store(0);
        return;
    }
#ifdef __EMSCRIPTEN__
    if (emscripten_is_main_browser_thread()) ps2_wait_async(&posted_, seen, timeout_ms);
    else emscripten_futex_wait(&posted_, seen, timeout_ms);
#elif defined(__linux__) || defined(_WIN32)
    if (qs_on()) {
        QStats &q = g_qs[this == &g_render ? 0 : 1];
        const std::uint64_t t0 = now_us();
        futex_wait(posted_, seen, timeout_ms);
        const std::uint64_t t1 = now_us();
        q.sleeps.fetch_add(1);
        q.sleep_us.fetch_add(t1 - t0);
        if (t1 - q.last_print > 2000000) {
            if (q.last_print) std::fprintf(stderr, "[queue %s] per second: posts %llu, MB %.1f, consumer sleeps %llu (%.0f ms asleep), wakes sent %llu, producer stalls %llu (%.0f ms)\n", this == &g_render ? "render" : "vu",
                (unsigned long long)(q.posts.exchange(0) / 2), q.bytes.exchange(0) / 2.0 / 1048576.0, (unsigned long long)(q.sleeps.exchange(0) / 2), q.sleep_us.exchange(0) / 2000.0, (unsigned long long)(q.notifies.exchange(0) / 2), (unsigned long long)(q.full_waits.exchange(0) / 2), q.full_us.exchange(0) / 2000.0);
            q.last_print = t1;
        }
    } else {
        futex_wait(posted_, seen, timeout_ms);
    }
#else
    (void)seen;
    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 1)));
#endif
    // Awake (a wake, a time-out or a lost race): the producer must not make a system call for a consumer that does not sleep.
    consumer_waiting_.store(0, std::memory_order_relaxed);
}

}

#include "ps2/hitch.hpp"

namespace ps2::hitch {

double thread_cpu_ms() {
#ifdef _WIN32
    FILETIME created, exited, kernel, user;
    if (!GetThreadTimes(GetCurrentThread(), &created, &exited, &kernel, &user)) return 0.0;
    const auto ticks = [](const FILETIME &t) { return static_cast<double>((static_cast<unsigned long long>(t.dwHighDateTime) << 32) | t.dwLowDateTime); };
    return (ticks(kernel) + ticks(user)) / 1e4;
#elif defined(CLOCK_THREAD_CPUTIME_ID)
    timespec time{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &time) != 0) return 0.0;
    return static_cast<double>(time.tv_sec) * 1000.0 + static_cast<double>(time.tv_nsec) / 1e6;
#else
    return 0.0;
#endif
}

}  // namespace ps2::hitch
