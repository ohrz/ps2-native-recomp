#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ps2::gs::queue {

enum Type : std::uint32_t { kWrap, kGif, kGifReset, kReset, kSoftReset, kVblank, kPresent, kDownload, kVif1, kVif1Write, kVuReset, kState, kVuFence, kDownloadAsync, kPath3Idle,
                            kVu1Start,      // ctc2 to CMSAR1: arg0 is the start address of VU1 (cop.cpp), for the vector unit thread
                            kRenderFence,   // the render thread has done all messages before this one (gs::sync_render_thread)
                            // From the VIF thread to the vector unit thread (PS2_VIF_THREAD=1, vif::apply):
                            kVuData,        // UNPACK result: arg0 first qword | count << 10 | skip << 19, arg1 write length | lane mask << 16, the qwords
                            kVuCode,        // MPG: arg0 address in pairs, arg1 count of pairs, the pairs
                            kVuRun,         // MSCAL, MSCALF, MSCNT: arg0 address in bytes (bit 31: MSCNT, continue at TPC), arg1 TOP | ITOP << 16
                            kMskPath3 };    // MSKPATH3: arg0 the mask bit

enum class Role { Emulation, Vu, Render, Vif };

struct Header {
    std::uint32_t type, bytes, arg0, arg1;
};

class Ring {
public:
    void start(std::size_t capacity);
    bool active() const { return capacity_ != 0; }
    bool empty() const { return !batch_open() && head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire); }  // everything posted is done (a message is popped after its work)
    // lazy: do not wake a sleeping consumer for this message until the messages that did not wake it hold PS2_LAZY_WAKE_KB or more.
    // The producer must call flush() before it waits for anything that the consumer must do first (lazy posts only).
    void post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy = false);
    bool peek(Header &header, const std::uint8_t *&payload);
    void pop(const Header &header);
    void wait_for_work(int timeout_ms);
    void wake();
    void flush();  // producer: wake a sleeping consumer for the lazy posts
    // Producer: add the words to the open message of this type (arg0 counts the words) or open a new one. The consumer
    // sees the open message after publish(), flush(), the next post() or when it holds kBatchBytes.
    // stable: the words do not change until the next publish() (VIF1 DMA data in the EE memory, dmac.cpp). With the copy
    // thread (start_copier), the copy of large pieces then runs on that thread.
    void post_batch(Type type, const std::uint32_t *words, std::uint32_t count, bool stable = false);
    void publish();
    bool batch_open() const { return open_at_ != kNone || sealed_end_ != kNone; }  // producer only
    // PS2_VIF_COPY=1: a thread copies the stable pieces of post_batch into the ring. A batch is published only after its
    // copies are done. A full batch is published when the next batch is full (one batch later), thus the copy of a batch runs
    // in parallel to the work of the producer on the next pieces.
    void start_copier();

private:
    struct Copier;
    void wake_consumer();
    void put(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy, bool hold, bool stable = false);
    void copy_in(std::uint8_t *to, const void *from, std::uint32_t bytes, bool stable);
    void wait_copies(std::uint64_t seq);
    void seal();
    static constexpr std::uint64_t kNone = ~0ull, kBatchBytes = 16384;
    std::uint64_t open_at_ = kNone;  // producer only: ring position of the header of the open batch, not published
    std::uint64_t open_end_ = 0;     // producer only: the head after the open batch
    std::uint64_t wpos_ = 0;         // producer only: the end of all written messages (head_ is the published end)
    std::uint64_t sealed_end_ = kNone;  // producer only (copier): the end of a full batch that is not published
    std::uint64_t sealed_seq_ = 0;      // producer only (copier): the copies that the sealed batch needs
    Copier *copier_ = nullptr;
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
// PS2_VIF_THREAD=1: the VIF thread reads vu() and sends its results and all other messages in their order to vu2(), which the vector
// unit thread reads. Without it vu2() is not active and the vector unit thread reads vu().
Ring &vu2();
bool vif_active();
// The role of this thread. Inline: the VIF, GIF and VU code ask for it often (one TLS access, no call).
extern thread_local Role g_role;
inline Role &role() { return g_role; }
Ring &outbox();

bool active();
bool vu_active();
void post(Type type, std::uint32_t arg0, std::uint32_t arg1, const void *data, std::uint32_t bytes, bool lazy = false);

void wait(std::atomic<std::uint32_t> &value, std::uint32_t seen);
void notify(std::atomic<std::uint32_t> &value);

}
