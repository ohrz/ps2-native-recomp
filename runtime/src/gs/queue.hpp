#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ps2::gs::queue {

enum Type : std::uint32_t { kWrap, kGif, kGifReset, kReset, kSoftReset, kVblank, kPresent, kDownload, kVif1, kVif1Write, kVuReset, kState, kVuFence, kDownloadAsync, kPath3Idle,
                            kVu1Start,      // ctc2 to CMSAR1: arg0 is the start address of VU1 (cop.cpp), for the vector unit thread
                            kRenderFence }; // the render thread has done all messages before this one (gs::sync_render_thread)

enum class Role { Emulation, Vu, Render };

struct Header {
    std::uint32_t type, bytes, arg0, arg1;
};

class Ring {
public:
    void start(std::size_t capacity);
    bool active() const { return capacity_ != 0; }
    bool empty() const { return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire); }  // everything posted is done (a message is popped after its work)
    // lazy: do not wake a sleeping consumer for this message until the messages that did not wake it hold PS2_LAZY_WAKE_KB or more.
    // The producer must call flush() before it waits for anything that the consumer must do first (lazy posts only).
    void post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy = false);
    bool peek(Header &header, const std::uint8_t *&payload);
    void pop(const Header &header);
    void wait_for_work(int timeout_ms);
    void wake();
    void flush();  // producer: wake a sleeping consumer for the lazy posts

private:
    void wake_consumer();
    std::unique_ptr<std::uint8_t[]> buffer_;
    std::uint64_t capacity_ = 0;
    // One cache line for each writer. The producer writes head_ and posted_, the consumer writes tail_ and freed_. Each waiting flag
    // has its own line: the other side reads it once for each message, and a write of the neighbour would make that read a miss.
    alignas(64) std::atomic<std::uint64_t> head_{0};
    std::atomic<std::uint32_t> posted_{0};  // futex word of the consumer: changes only when the producer wakes it
    std::uint64_t lazy_bytes_ = 0;          // producer only: bytes of lazy posts that did not wake the consumer
    alignas(64) std::atomic<std::uint64_t> tail_{0};
    std::atomic<std::uint32_t> freed_{0};  // futex word of the producer: changes only when the consumer wakes it
    alignas(64) std::atomic<std::uint32_t> consumer_waiting_{0};
    alignas(64) std::atomic<std::uint32_t> producer_waiting_{0};
};

Ring &render();
Ring &vu();
Role &role();
Ring &outbox();

bool active();
bool vu_active();
void post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy = false);

void wait(std::atomic<std::uint32_t> &value, std::uint32_t seen);
void notify(std::atomic<std::uint32_t> &value);

}
