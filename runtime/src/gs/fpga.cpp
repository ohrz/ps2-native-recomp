// ----------------------------------------------------------------------------------
//  Title      : FPGA GS backend: the GS input stream to the GS in the FPGA (fpga-recomp)
//  File       : fpga.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: A tap::Backend (tap.hpp) for the FPGA GS of fpga-recomp on the ZCU106
//               (gs_top with gs_core, register map gs_regs.h, C library gsfpga.c). The build
//               needs PS2_GS_FPGA_DIR (CMakeLists.txt). The design is in
//               firmware/recomp/docs/gs-fpga-backend.md of fpga-recomp (PLAN M6).
//
//               PS2_GS=fpga         the FPGA GS draws, the CPU GS does not draw (draws() is true).
//               PS2_GS=fpga-mirror  the CPU GS draws, the FPGA GS gets the same stream (a check).
//
//               Stream: all GIF data goes into the GIF ring in the order of the render side. The
//               ring has no path field and the FPGA has one GIF unpack. Thus the backend keeps
//               one tag walker for each path. Data of a path waits while another path has an
//               open GIF tag. A TRXDIR write with XDIR 1 (local to host) gives a read of GS
//               memory: the backend waits for GIF idle, flushes the cache of gs_mem and copies
//               the source range from DDR into gs::memory(). XDIR 2 (local to local) is not in
//               gs_core: the backend does the copy in gs::memory() and writes the destination
//               pages back with IMAGE transfers.
//               Vsync: wait for GIF idle, write the display registers, start one frame of the
//               display path (gs_pcrtc, gs_fbout). Display (gs_drm.c of fpga-recomp), opened
//               at the first vsync with a picture: live mode (K69), the frame buffers of
//               gs_fbout are in one DRM dumb buffer. After a complete frame the backend asks for
//               a page flip, and before the next START it waits for the flip (gs_drm_wait, sync
//               rule of K69: the display never shows the buffer that the GS writes). Copy mode
//               (fallback): a thread copies the complete buffer from the reserved region into a
//               dumb buffer.
//
//               Environment (defaults are the layout of K66):
//               PS2_GS_FPGA_UIO=/dev/uioN   register block and interrupt (default: the UIO named "gs")
//               PS2_GS_FPGA_REGS=0xB0000000 register block through /dev/mem if there is no UIO
//               PS2_GS_FPGA_MEM=0x70000000  reserved region (32 MiB): GS memory +0, GIF ring +4 MiB
//                                           (1 MiB), frame buffers +8 MiB
//               PS2_GS_FPGA_FB=1280x720     geometry of gs_fbout (synthesis generics FB_W, FB_H)
//               PS2_GS_FPGA_SHOW=live|copy|none  display (default live, copy if live fails)
//               PS2_GS_FPGA_MODE=WxH[@R]    DRM mode. Default: the PS2 mode of PLAN D7 (PAL
//                                           720x576@50, NTSC 640x480@60). The mode follows the
//                                           PAL bit of the vsync: a change opens the display again.
//                                           720p gives no picture on this HDMI design (K67)
//               PS2_GS_FPGA_PACE=none|vsync|timer  wait at each vsync (default none). Without PACE the live
//                                           display paces with the flip wait only. A game that skips frames
//                                           (PS2_EE_SCALE) sends few flips: then PACE=vsync keeps the emulation
//                                           at the vsync rate of the HDMI output. PACE=timer also catches up a
//                                           lag of up to 6 vsyncs: the mean time of a vsync must be below the period
//               PS2_GS_FPGA_COMPARE=N       fpga-mirror: compare the GS memory every N frames
//               PS2_GS_FPGA_ASYNC=1         the vsync does not wait for the GS (fpga-recomp K173). A LABEL write
//                                           with a fence number goes into the stream. The present thread
//                                           starts the display frame when SIGLBLID shows the number
//               PS2_GS_FPGA_CLEAR=0         no clear of the GS memory at the open and at a GS reset
//                                           (MEM_CTRL CLEAR if the bitstream has it, else zero IMAGE data)
//               PS2_GS_FPGA_MODEL=<file>    no device: a model of the register block. The model
//                                           writes the ring content and the vsync records as a GS
//                                           dump (docs/gs-dump.md). Offline test of the stream.
//               PS2_GS_FPGA_MODEL_MEM=<file> the GS memory of the model (4 MiB), for the unit test
//               PS2_GS_FPGA_MODEL_STUCK=1   the model reads nothing from the ring (test of the fallback)
//               PS2_GS_FPGA_MODEL_CORE_FLAGS=N  test: the sticky flags of gs_core in CORE_STATUS of the model
//               PS2_GS_FPGA_MODEL_QW_NS=N   test: the model GS needs N ns for each quadword. GIF_RD_PTR
//                                           and GIF_STATUS follow this time, the dump does not change
//               PS2_GS_FPGA_MODEL_LOAD_NS=N test: each 64-bit load from the model memory takes N ns
//                                           (the loads from device memory of the board, K67)
//               PS2_GS_FPGA_VERBOSE=1       one line for each special event
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#include "ps2/system.hpp"
#include "dump.hpp"
#include "gs.hpp"
#include "tap.hpp"
#include "../evdev_pad.hpp"

#include "ps2/os.hpp"

extern "C" {
#include "gsfpga.h"
#include "gs_drm.h"
}

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <cerrno>

#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

namespace ps2::gs::tap {

namespace {

constexpr std::uint32_t kQw = 16;
constexpr std::uint32_t kGsMem = 4u << 20;            // GS memory (gs_mem, MEM_BASE_MB)
constexpr std::uint32_t kRegion = 32u << 20;          // reserved region of K66
constexpr std::uint32_t kRingOffset = 0x400000u;      // GIF ring in the region
constexpr std::uint32_t kRingSize = 0x100000u;        // 1 MiB
constexpr std::uint32_t kFbOffset = 0x800000u;        // frame buffers in the region
constexpr std::uint32_t kPage = 8192;                 // GS page: 64 x 32 pixels PSMCT32
constexpr std::uint32_t kWaitUs = 2000000;            // GIF idle, ring space, flush
constexpr std::uint32_t kClearProbeUs = 50000;        // first MEM_CTRL CLEAR (about 7.2 ms in simulation, K79)
constexpr std::uint32_t kFrameUs = 200000;            // end of one display frame

std::uint64_t env_u64(const char *name, std::uint64_t fallback) {
    const std::string v = os::env(name);
    if (v.empty()) return fallback;
    return std::strtoull(v.c_str(), nullptr, 0);
}

bool env_size(const char *name, unsigned &w, unsigned &h) {
    const std::string v = os::env(name);
    return !v.empty() && std::sscanf(v.c_str(), "%ux%u", &w, &h) == 2;
}

void put64(std::uint8_t *p, std::uint64_t v) { std::memcpy(p, &v, 8); }

// ------------------------------------------------------------------------------------------------
// Model of the register block (PS2_GS_FPGA_MODEL): the ring is read at once, each GIF_WR_PTR write
// gives a GIF record of path 3, each CSR RESET a RESET record of kind 1. The backend writes the
// VSYNC records. The GS memory of the model stays zero (there is no drawing).
// Test (PS2_GS_FPGA_MODEL_QW_NS): a GS that needs time. The model writes the dump at the GIF_WR_PTR write
// as before, but GIF_RD_PTR and GIF_STATUS show a GS that reads one quadword in each qw_ns. Thus the
// ring waits and the drain at the vsync of the backend take time, as on the board (O19).
// ------------------------------------------------------------------------------------------------
std::uint64_t now_ns() {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}

struct Model {
    std::FILE *file = nullptr;
    bool armed = false;  // false during the open sequence of the backend: no RESET record
    std::uint32_t regs[GS_REGS_BLOCK_SIZE / 4] = {};
    std::uint8_t *ring = nullptr;  // the ring in this process
    std::uint32_t rd = 0, mem_status = 0, irq = 0, front = 0, frames = 0, vsync = 0;
    bool gif_on = false;

    void record(std::uint8_t type, std::uint8_t arg, const void *payload, std::uint32_t bytes) {
        const std::uint8_t head[4] = {type, arg, 0, 0};
        std::fwrite(head, 1, 4, file);
        std::fwrite(&bytes, 4, 1, file);
        if (bytes) std::fwrite(payload, 1, bytes, file);
    }
    bool stuck = false;  // test: the model reads nothing from the ring (PS2_GS_FPGA_MODEL_STUCK=1)
    std::uint32_t core_flags = 0;  // test: CORE_STATUS bits 15 to 0 (PS2_GS_FPGA_MODEL_CORE_FLAGS)
    std::uint64_t qw_ns = 0, load_ns = 0;  // test: PS2_GS_FPGA_MODEL_QW_NS, PS2_GS_FPGA_MODEL_LOAD_NS
    struct Segment {
        std::uint32_t start, qwc;  // ring offset in bytes, quadwords
        std::uint64_t begin_ns;    // the model GS starts on the segment at this time
    };
    std::deque<Segment> pending;   // timed model: data that the model GS did not read
    std::uint64_t done_ns = 0;     // timed model: end of the last segment
    std::uint32_t timed_rd = 0;    // timed model: GIF_RD_PTR
    void advance() {
        const std::uint32_t size = regs[GS_REGS_OFF_GIF_SIZE / 4];
        const std::uint64_t t = now_ns();
        while (!pending.empty() && size) {
            const Segment &s = pending.front();
            const std::uint64_t read = t > s.begin_ns ? (t - s.begin_ns) / qw_ns : 0;
            if (read < s.qwc) {
                timed_rd = static_cast<std::uint32_t>((s.start + read * kQw) % size);
                return;
            }
            timed_rd = static_cast<std::uint32_t>((s.start + static_cast<std::uint64_t>(s.qwc) * kQw) % size);
            pending.pop_front();
        }
    }
    void add_segment(std::uint32_t old_wr, std::uint32_t wr) {
        const std::uint32_t size = regs[GS_REGS_OFF_GIF_SIZE / 4];
        if (!gif_on || !size || wr >= size || wr % kQw || wr == old_wr) return;
        const std::uint32_t qwc = ((wr + size - old_wr) % size) / kQw;
        const std::uint64_t begin = std::max(now_ns(), done_ns);
        pending.push_back(Segment{old_wr, qwc, begin});
        done_ns = begin + qwc * qw_ns;
    }
    void consume(std::uint32_t wr) {
        const std::uint32_t size = regs[GS_REGS_OFF_GIF_SIZE / 4];
        if (!gif_on || !size || wr >= size || wr % kQw || stuck) return;
        if (wr < rd) {  // the data wraps at the ring end
            record(dump::kGif, 3, ring + rd, size - rd);
            rd = 0;
        }
        if (wr > rd) record(dump::kGif, 3, ring + rd, wr - rd);
        rd = wr;
    }
    static std::uint32_t read32(void *ctx, std::uint32_t off) {
        Model &m = *static_cast<Model *>(ctx);
        switch (off) {
        case GS_REGS_OFF_ID: return GS_REGS_ID_VALUE;
        case GS_REGS_OFF_GIF_STATUS:
            if (m.qw_ns) m.advance();
            return (m.stuck && m.regs[GS_REGS_OFF_GIF_WR_PTR / 4] != m.rd) || !m.pending.empty() ? 0 : GS_REGS_GIF_STATUS_IDLE;
        case GS_REGS_OFF_GIF_RD_PTR:
            if (!m.qw_ns || m.stuck) return m.rd;
            m.advance();
            return m.timed_rd;
        case GS_REGS_OFF_MEM_STATUS: return m.mem_status;
        case GS_REGS_OFF_DISP_STATUS: return 0;
        case GS_REGS_OFF_VSYNC_COUNT: return ++m.vsync;
        case GS_REGS_OFF_IRQ_STATUS: return m.irq;
        case GS_REGS_OFF_FB_STATUS: return m.front << 1;
        case GS_REGS_OFF_FB_COUNT: return m.frames & 0xFFFFu;
        case GS_REGS_OFF_CORE_STATUS: return GS_REGS_CORE_STATUS_PRESENT | GS_REGS_CORE_STATUS_IDLE | (m.core_flags & GS_REGS_CORE_STATUS_FLAGS_MASK);
        default: return off < GS_REGS_BLOCK_SIZE ? m.regs[off / 4] : 0;
        }
    }
    static void write32(void *ctx, std::uint32_t off, std::uint32_t v) {
        Model &m = *static_cast<Model *>(ctx);
        switch (off) {
        case GS_REGS_OFF_GIF_CTRL:
            m.gif_on = (v & GS_REGS_GIF_CTRL_ENABLE) != 0;
            if (!m.gif_on) m.rd = 0, m.timed_rd = 0, m.pending.clear();
            m.regs[off / 4] = v;
            break;
        case GS_REGS_OFF_GIF_WR_PTR:
            if (m.qw_ns && !m.stuck) m.add_segment(m.regs[off / 4], v);
            m.regs[off / 4] = v;
            m.consume(v);
            break;
        case GS_REGS_OFF_MEM_CTRL:
            if (v & GS_REGS_MEM_CTRL_FLUSH) m.mem_status |= GS_REGS_MEM_STATUS_FLUSH_DONE;
            break;
        case GS_REGS_OFF_MEM_STATUS: m.mem_status &= ~(v & (GS_REGS_MEM_STATUS_ERROR | GS_REGS_MEM_STATUS_FLUSH_DONE)); break;
        case GS_REGS_OFF_IRQ_STATUS: m.irq &= ~(v & (GS_REGS_IRQ_ST_FRAME_DONE | GS_REGS_IRQ_ST_FRAME_DROP)); break;
        case GS_REGS_OFF_DISP_CTRL:
            m.regs[off / 4] = v & ~GS_REGS_DISP_CTRL_START;
            if (v & GS_REGS_DISP_CTRL_START) {
                m.front ^= 1;
                ++m.frames;
                m.irq |= GS_REGS_IRQ_ST_FRAME_DONE;
            }
            break;
        case GS_REGS_OFF_CSR:
            if ((v & GS_REGS_CSR_RESET) && m.armed) m.record(dump::kReset, 1, nullptr, 0);
            break;
        default:
            if (off < GS_REGS_BLOCK_SIZE) m.regs[off / 4] = v;
            break;
        }
    }
    static void close(void *ctx) {
        Model &m = *static_cast<Model *>(ctx);
        if (m.file) std::fclose(m.file);
        m.file = nullptr;
    }
};

// One GIF tag walker for each path (the rules of gif.cpp, scan)
struct Walk {
    bool active = false, ad = false;
    std::uint32_t nloop = 0, loop = 0, nreg = 0, reg = 0, flg = 0;
    std::uint64_t regs = 0;
};

class Fpga final : public Backend {
public:
    explicit Fpga(bool mirror) : mirror_(mirror) {}
    ~Fpga() override;
    bool open();

    void gif(int path, const std::uint8_t *data, std::uint32_t qwc) override;
    void read(std::uint32_t qwords) override { (void)qwords; }  // the range was copied at the TRXDIR write
    void reset(Reset kind) override;
    void vsync(const Vsync &v) override;
    void state_loaded() override;
    bool draws() const override { return !mirror_; }
    void sync_memory(std::uint8_t *memory, std::uint32_t first, std::uint32_t bytes) override;

private:
    // stream
    void route(int path, const std::uint8_t *data, std::uint32_t qwc);
    void feed(int path, const std::uint8_t *data, std::uint32_t qwc);
    std::uint32_t walk(Walk &w, const std::uint8_t *data, std::uint32_t qwc);
    int owner() const;
    void release();
    void send(const void *data, std::uint32_t qwc);
    // actions at a TRXDIR write
    void on_trx(std::uint32_t reg, std::uint64_t value);
    void read_source();
    void local_copy();
    void upload_pages(const std::uint8_t *memory, std::uint32_t first, std::uint32_t end);
    void restore_transfer_regs();
    void apply_pending_upload();
    // hardware
    bool drain();
    bool flush();
    void copy_from_ddr(std::uint8_t *memory, std::uint32_t first, std::uint32_t bytes);
    void fail(const char *what, int code);
    void pace(const Vsync &v);
    void compare(std::uint64_t frame);
    void show_loop();
    // vsync: the display frame (frame wait, flip, display registers, start). drain_first: wait for GIF idle first.
    void present(const Vsync &v, bool drain_first, std::chrono::steady_clock::time_point *tp);
    // PS2_GS_FPGA_ASYNC=1 (K173)
    void vsync_async(const Vsync &v);
    void present_loop();
    void quiesce();
    void stop_present();
    void report_core_status();

    bool mirror_;
    std::atomic<bool> failed_{false};  // the present thread (PS2_GS_FPGA_ASYNC) can also fail
    bool verbose_ = false;
    bool clear_ = true;
    double send_ms_ = 0;  // PS2_GS_FPGA_VERBOSE=1: time in the ring writes since the last vsync
    std::chrono::steady_clock::time_point last_vsync_{};
    bool vu1_ = false;       // PS2_VU1_FPGA=1 and the bitstream has VU1 (gs_regs.vhd: VU1_RUNS, VU1_PAIRS, VU1_UNSUP)
    static constexpr std::uint32_t kOffVu1Runs = 0x0D0, kOffVu1Pairs = 0x0D4, kOffVu1Unsup = 0x0D8;
    bool hw_clear_ = false;  // the bitstream has MEM_CTRL CLEAR (K79): a GS reset clears the memory without IMAGE data
    gsfpga_t dev_{};
    gsfpga_region_t region_{};
    std::vector<std::uint8_t> model_memory_;
    Model *model_ = nullptr;
    bool fb_ok_ = false;
    unsigned fb_w_ = 1280, fb_h_ = 720;
    std::uint32_t disp_flags_ = ~0u;
    std::uint64_t priv_[6] = {};
    bool priv_valid_ = false;
    bool frame_started_ = false;
    // stream state
    Walk walk_[4];
    std::uint64_t trx_[3] = {};  // BITBLTBUF, TRXPOS, TRXREG as the stream wrote them
    bool copy_pending_ = false;  // XDIR 2 at the end of the open tag
    bool read_pending_ = false;  // XDIR 1 (only when the backend draws)
    std::uint32_t upload_first_ = 0, upload_end_ = 0;  // fpga-mirror: pages that the CPU GS copied
    struct Held {
        int path;
        std::vector<std::uint8_t> data;
    };
    std::vector<Held> held_;
    std::vector<std::uint8_t> scratch_;
    // pace
    std::string pace_;
    std::chrono::steady_clock::time_point next_frame_{};
    bool timer_on_ = false;
    std::uint32_t vs_base_ = 0;
    bool vs_valid_ = false;
    // mirror compare
    std::uint64_t compare_every_ = 0;
    // PS2_GS_FPGA_ASYNC=1: present thread (K173)
    struct Job {
        Vsync v;
        std::uint32_t seq;
    };
    static constexpr std::uint32_t kFenceTag = 0xA5000000u, kFenceMask = 0x00FFFFFFu;
    static constexpr int kFenceTimeoutMs = 500;
    static constexpr std::size_t kMaxJobs = 3;  // the emulation waits when the present thread has more jobs
    bool async_ = false;
    std::thread pres_;
    std::mutex pres_mutex_;
    std::condition_variable pres_cv_;
    std::deque<Job> jobs_;
    bool pres_busy_ = false, pres_stop_ = false;
    std::uint32_t fence_seq_ = 0;
    std::uint64_t n_presented_ = 0, n_skipped_ = 0, n_fence_timeouts_ = 0;
    double fence_wait_ms_ = 0;
    // display thread
    std::thread show_;
    std::mutex show_mutex_;
    std::condition_variable show_cv_;
    int show_front_ = -1;
    bool show_stop_ = false;
    const std::uint8_t *fb_virt_[2] = {};
    unsigned mode_w_ = 0, mode_h_ = 0, mode_r_ = 0;  // PS2_GS_FPGA_MODE, 0: the PS2 mode (D7)
    unsigned show_w_ = 0, show_h_ = 0, show_r_ = 0;  // the mode of the open display
    std::string show_mode_;
    bool display_tried_ = false;  // the display opens at the first vsync with a picture
    bool display_pal_ = false;    // the PAL bit at the open of the display
    bool live_ = false;           // the frame buffers are in the DRM dumb buffer of drm_
    gs_drm_t drm_{};              // live: used in the render thread only
    std::uint32_t border_w_ = 0, border_h_ = 0;  // live: picture size of the last black border
    gsfpga_region_t fb_region_{}; // live: the dumb buffer (physical address of debugfs, no map)
    std::uint64_t n_flip_errors_ = 0;
    bool drm_lost_ = false;       // live: a flip did not complete in 1 s (no HDMI sink, no vblank)
    void open_display(bool pal);
    void close_display();
    gsfpga_fb_cfg_t reserved_fb() const;
    // statistics
    std::uint64_t n_qw_ = 0, n_held_ = 0, n_downloads_ = 0, n_copies_ = 0, n_frames_ = 0, n_drops_ = 0, n_gif_reset_open_ = 0;
    std::uint64_t n_compare_ = 0, n_compare_bad_ = 0, n_shown_ = 0;
    std::uint64_t n_syncs_ = 0, n_read_bytes_ = 0;  // sync_memory calls, bytes of copy_from_ddr
};

// The sticky flags of gs_core since the last GS reset (CORE_STATUS bits 15 to 0, gs_core.vhd). A flag
// shows a feature that the core does not draw, thus the picture can differ from the CPU GS (PLAN O24).
// Flag 7 is normal: the CPU GS of the backend does TRXDIR 1 and 2 (D15).
void Fpga::report_core_status() {
    static const char *const kNames[16] = {"PRIM 7", "TME with a point or a line", "FGE", "3", "ZBUF format", "DATE",
                                           "FRAME format", "TRXDIR 1 or 2", "8", "filter change in the pipeline",
                                           "latency of gs_pixel", "o_over of gs_tri_iip", "12", "13", "14", "15"};
    std::uint32_t core = 0;
    gsfpga_reg_read(&dev_, GS_REGS_OFF_CORE_STATUS, &core);
    if (!(core & GS_REGS_CORE_STATUS_PRESENT)) return;
    const std::uint32_t flags = core & GS_REGS_CORE_STATUS_FLAGS_MASK;
    std::string names;
    for (unsigned i = 0; i < 16; ++i)
        if (flags & (1u << i)) names += std::string(names.empty() ? "" : ", ") + std::to_string(i) + " " + kNames[i];
    std::fprintf(stderr, "[gs-fpga] CORE_STATUS 0x%08X: flags 0x%04X (%s)%s\n", core, flags, names.empty() ? "none" : names.c_str(),
                 (flags & ~(1u << 7)) ? ", the picture can differ from the CPU GS" : "");
}

Fpga::~Fpga() {
    stop_present();
    close_display();
    if (n_flip_errors_) std::fprintf(stderr, "[gs-fpga] %llu errors of the page flip\n", static_cast<unsigned long long>(n_flip_errors_));
    std::fprintf(stderr,
                 "[gs-fpga] %llu quadwords, %llu held chunks, %llu reads, %llu local copies, %llu frames, %llu dropped, %llu shown,"
                 " %llu GIF resets with an open tag, %llu compares (%llu with differences)\n",
                 static_cast<unsigned long long>(n_qw_), static_cast<unsigned long long>(n_held_), static_cast<unsigned long long>(n_downloads_),
                 static_cast<unsigned long long>(n_copies_), static_cast<unsigned long long>(n_frames_), static_cast<unsigned long long>(n_drops_),
                 static_cast<unsigned long long>(n_shown_), static_cast<unsigned long long>(n_gif_reset_open_),
                 static_cast<unsigned long long>(n_compare_), static_cast<unsigned long long>(n_compare_bad_));
    std::fprintf(stderr, "[gs-fpga] read-back of the GS memory: %llu complete syncs, %.1f MiB from the memory region\n", static_cast<unsigned long long>(n_syncs_),
                 static_cast<double>(n_read_bytes_) / 1048576.0);
    if (async_)
        std::fprintf(stderr, "[gs-fpga] PS2_GS_FPGA_ASYNC: %llu display frames, %llu skipped, %llu fence timeouts, fence wait %.1f ms\n",
                     static_cast<unsigned long long>(n_presented_), static_cast<unsigned long long>(n_skipped_),
                     static_cast<unsigned long long>(n_fence_timeouts_), fence_wait_ms_);
    report_core_status();
    if (vu1_) {
        std::uint32_t runs = 0, pairs = 0, unsup = 0;
        gsfpga_reg_read(&dev_, kOffVu1Runs, &runs);
        gsfpga_reg_read(&dev_, kOffVu1Pairs, &pairs);
        gsfpga_reg_read(&dev_, kOffVu1Unsup, &unsup);
        std::fprintf(stderr, "[gs-fpga] VU1 in the FPGA: %u programs, %u pairs (the counters have 32 bits), %u commands or words that it does not know\n", runs, pairs,
                     unsup & 0x7FFFFFFFu);
    }
    if (model_) Model::close(model_);  // also with a failed open: flush the dump
    gsfpga_close(&dev_);
    if (!model_) gsfpga_region_unmap(&region_);
    delete model_;
}

// Fallback: the FPGA GS stops. When it drew, the CPU GS draws from here on (render side, the only reader of
// g_backend_draws). gs::memory() gets the DDR content first, without a flush: lines in the cache of gs_mem are lost.
void Fpga::fail(const char *what, int code) {
    if (failed_.exchange(true)) return;
    std::fprintf(stderr, "[gs-fpga] %s: %s. The FPGA GS stops%s\n", what, gsfpga_strerror(code), mirror_ ? "" : ", the CPU GS draws from here on");
    if (!mirror_ && g_backend_draws) {
        if (region_.virt) copy_from_ddr(ps2::gs::memory(), 0, kGsMem);
        g_backend_draws = false;
    }
}

// The UIO device with the name "gs" (device tree overlay of K66), or an empty string
std::string find_uio() {
    DIR *d = opendir("/sys/class/uio");
    if (!d) return {};
    std::string found;
    while (dirent *e = readdir(d)) {
        if (std::strncmp(e->d_name, "uio", 3) != 0) continue;
        const std::string name_path = std::string("/sys/class/uio/") + e->d_name + "/name";
        if (std::FILE *f = std::fopen(name_path.c_str(), "r")) {
            char name[32] = {};
            if (std::fgets(name, sizeof name, f) && std::strncmp(name, "gs", 2) == 0 && (name[2] == '\n' || name[2] == 0)) found = std::string("/dev/") + e->d_name;
            std::fclose(f);
        }
        if (!found.empty()) break;
    }
    closedir(d);
    return found;
}

bool Fpga::open() {
    verbose_ = os::env("PS2_GS_FPGA_VERBOSE") == "1";
    clear_ = os::env("PS2_GS_FPGA_CLEAR") != "0";
    pace_ = os::env("PS2_GS_FPGA_PACE");
    compare_every_ = mirror_ ? env_u64("PS2_GS_FPGA_COMPARE", 0) : 0;
    env_size("PS2_GS_FPGA_FB", fb_w_, fb_h_);
    show_mode_ = os::env("PS2_GS_FPGA_SHOW");
    if (show_mode_.empty()) show_mode_ = "live";
    {
        const std::string m = os::env("PS2_GS_FPGA_MODE");
        if (!m.empty() && std::sscanf(m.c_str(), "%ux%u@%u", &mode_w_, &mode_h_, &mode_r_) < 2) mode_w_ = mode_h_ = mode_r_ = 0;
    }
    const std::uint64_t base = env_u64("PS2_GS_FPGA_MEM", 0x70000000u);
    const std::string model_path = os::env("PS2_GS_FPGA_MODEL");
    int r;
    if (!model_path.empty()) {
        model_ = new Model;
        model_->file = os::open(model_path, "wb");
        if (!model_->file) {
            std::fprintf(stderr, "[gs-fpga] PS2_GS_FPGA_MODEL: cannot write %s\n", model_path.c_str());
            return false;
        }
        const std::uint32_t words[2] = {dump::kVersion, 0};
        std::fwrite(dump::kMagic, 1, sizeof dump::kMagic, model_->file);
        std::fwrite(words, 4, 2, model_->file);
        model_memory_.assign(kRegion, 0);
        const std::string mem_path = os::env("PS2_GS_FPGA_MODEL_MEM");  // test: the GS memory of the model from a file (4 MiB)
        if (!mem_path.empty()) {
            if (std::FILE *f = os::open(mem_path, "rb")) {
                if (std::fread(model_memory_.data(), 1, kGsMem, f) != kGsMem) std::fprintf(stderr, "[gs-fpga] PS2_GS_FPGA_MODEL_MEM: %s has less than 4 MiB\n", mem_path.c_str());
                std::fclose(f);
            }
        }
        gsfpga_region_init(&region_, model_memory_.data(), base, kRegion, 0);
        model_->ring = model_memory_.data() + kRingOffset;
        model_->stuck = os::env("PS2_GS_FPGA_MODEL_STUCK") == "1";
        model_->core_flags = static_cast<std::uint32_t>(env_u64("PS2_GS_FPGA_MODEL_CORE_FLAGS", 0));
        model_->qw_ns = env_u64("PS2_GS_FPGA_MODEL_QW_NS", 0);
        model_->load_ns = env_u64("PS2_GS_FPGA_MODEL_LOAD_NS", 0);
        static const gsfpga_ops_t ops = {Model::read32, Model::write32, nullptr, nullptr, nullptr, nullptr, nullptr};
        r = gsfpga_open_ops(&dev_, &ops, model_);
    } else {
        std::string uio = os::env("PS2_GS_FPGA_UIO");
        if (uio.empty()) uio = find_uio();
        if (!uio.empty()) r = gsfpga_open_uio(&dev_, uio.c_str(), 0, 0);
        else r = gsfpga_open_devmem(&dev_, nullptr, env_u64("PS2_GS_FPGA_REGS", 0xB0000000u), 0);
        if (r != GSFPGA_OK) {
            std::fprintf(stderr, "[gs-fpga] cannot open the register block (%s): %s\n", uio.empty() ? "/dev/mem" : uio.c_str(), gsfpga_strerror(r));
            return false;
        }
        r = gsfpga_region_map(&region_, nullptr, base, kRegion, 0);
    }
    if (r != GSFPGA_OK) {
        std::fprintf(stderr, "[gs-fpga] open: %s\n", gsfpga_strerror(r));
        return false;
    }
    r = gsfpga_reset(&dev_, kWaitUs);
    if (r == GSFPGA_OK) r = gsfpga_gif_setup(&dev_, &region_, kRingOffset, kRingSize, kWaitUs);
    if (r != GSFPGA_OK) {
        std::fprintf(stderr, "[gs-fpga] reset and GIF ring: %s\n", gsfpga_strerror(r));
        return false;
    }
    std::uint32_t core = 0;
    gsfpga_reg_read(&dev_, GS_REGS_OFF_CORE_STATUS, &core);
    if (!(core & GS_REGS_CORE_STATUS_PRESENT)) {
        std::fprintf(stderr, "[gs-fpga] CORE_STATUS 0x%08X: the bitstream has no drawing core (CORE_EN)\n", core);
        return false;
    }
    if (const char *e = std::getenv("PS2_VU1_FPGA"); e && e[0] == '1') {  // vu1_fpga.cpp sends VU1 commands: the bitstream must have VU1
        std::uint32_t vu = 0;
        gsfpga_reg_read(&dev_, kOffVu1Unsup, &vu);
        if (!(vu & 0x80000000u)) {
            std::fprintf(stderr, "[gs-fpga] VU1_UNSUP 0x%08X: the bitstream has no VU1 (GS_VU1), do not set PS2_VU1_FPGA=1\n", vu);
            return false;
        }
        vu1_ = true;
    }
    if (clear_ && !model_) {  // the CPU GS starts with zero memory. A bitstream without MEM_CTRL CLEAR gives a timeout
        hw_clear_ = gsfpga_mem_clear(&dev_, kClearProbeUs) == GSFPGA_OK;
        if (verbose_) std::fprintf(stderr, "[gs-fpga] memory clear: %s\n", hw_clear_ ? "MEM_CTRL CLEAR" : "not in the bitstream, zero IMAGE data at a GS reset");
    }
    const std::uint32_t fb_bytes = fb_w_ * fb_h_ * GSFPGA_PIXEL_BYTES;
    const gsfpga_fb_cfg_t fb = reserved_fb();
    r = gsfpga_fb_setup(&dev_, &fb);
    if (r == GSFPGA_OK) {
        fb_ok_ = true;
        for (unsigned i = 0; i < 2; ++i) {
            fb_virt_[i] = static_cast<const std::uint8_t *>(gsfpga_fb_ptr(&dev_, i));
            volatile std::uint64_t *p = reinterpret_cast<volatile std::uint64_t *>(const_cast<std::uint8_t *>(fb_virt_[i]));
            for (std::uint32_t k = 0; k < fb_bytes / 8; ++k) p[k] = 0;  // gs_fbout does not write the border
        }
    } else {
        std::fprintf(stderr, "[gs-fpga] frame buffers %ux%u: %s, no display path\n", fb_w_, fb_h_, gsfpga_strerror(r));
    }
    if (model_) model_->armed = true;
    else ps2::evdev::start_evdev_pad();
    async_ = !model_ && os::env("PS2_GS_FPGA_ASYNC") == "1";
    if (async_) pres_ = std::thread([this] { present_loop(); });  // the board has no window: keyboard and controller come from /dev/input
    std::fprintf(stderr, "[gs-fpga] FPGA GS %s (%s), region 0x%llX, ring 1 MiB, frame buffers %ux%u, display %s\n", mirror_ ? "mirror" : "draws",
                 model_ ? "model" : "hardware", static_cast<unsigned long long>(base), fb_w_, fb_h_, model_ ? "none" : show_mode_.c_str());
    return true;
}

gsfpga_fb_cfg_t Fpga::reserved_fb() const {
    const std::uint32_t fb_bytes = fb_w_ * fb_h_ * GSFPGA_PIXEL_BYTES;
    return {&region_, {kFbOffset, kFbOffset + fb_bytes}, fb_w_, fb_h_, fb_w_ * GSFPGA_PIXEL_BYTES};
}

// The display opens at the first vsync with a picture, because the PS2 mode (PAL or NTSC) is known only then.
// Live: gs_drm_live makes the two buffers in one dumb buffer, and FB_BASE0 and FB_BASE1 move into it. If this fails,
// the copy mode starts (thread, buffers in the reserved region).
void Fpga::open_display(bool pal) {
    display_tried_ = true;
    display_pal_ = pal;
    const unsigned w = mode_w_ ? mode_w_ : pal ? 720u : 640u, h = mode_w_ ? mode_h_ : pal ? 576u : 480u;
    const unsigned rate = mode_w_ ? mode_r_ : pal ? 50u : 60u;
    show_w_ = w, show_h_ = h, show_r_ = rate;
    if (show_mode_ == "live") {
        drm_.fd = -1;
        if (gs_drm_find(&drm_, nullptr, w, h, rate, stderr) == 0 && gs_drm_live(&drm_, fb_w_, fb_h_, stderr) == 0) {
            const std::uint32_t fb_bytes = fb_w_ * fb_h_ * GSFPGA_PIXEL_BYTES;
            gsfpga_region_init(&fb_region_, nullptr, drm_.addr, 2u * fb_bytes, 0);
            const gsfpga_fb_cfg_t fb = {&fb_region_, {0, fb_bytes}, fb_w_, fb_h_, fb_w_ * GSFPGA_PIXEL_BYTES};
            const int r = gsfpga_fb_setup(&dev_, &fb);  // gs_drm_live wrote zero into both buffers
            if (r == GSFPGA_OK) {
                live_ = true;
                std::fprintf(stderr, "[gs-fpga] DRM live output %s mode %ux%u@%u, GS frame buffers at 0x%08llX\n", drm_.path,
                             drm_.mode.hdisplay, drm_.mode.vdisplay, drm_.mode.vrefresh, static_cast<unsigned long long>(drm_.addr));
                return;
            }
            std::fprintf(stderr, "[gs-fpga] frame buffers in the DRM buffer: %s\n", gsfpga_strerror(r));
            const gsfpga_fb_cfg_t back = reserved_fb();
            gsfpga_fb_setup(&dev_, &back);
        }
        if (drm_.fd >= 0) gs_drm_close(&drm_);
        std::fprintf(stderr, "[gs-fpga] no DRM live output, the display uses the copy mode\n");
        show_mode_ = "copy";
    }
    if (show_mode_ == "copy") {
        show_stop_ = false;
        show_front_ = -1;
        show_ = std::thread([this] { show_loop(); });
    }
}

// Stop the display (end of the run, or a change of the PAL bit). Live: wait for the last frame and the open flip,
// then FB_BASE goes back to the reserved region before the DRM device closes. Thus gs_fbout never writes into a
// released buffer. Copy: stop the thread.
void Fpga::close_display() {
    {
        std::lock_guard lock(show_mutex_);
        show_stop_ = true;
    }
    show_cv_.notify_all();
    if (show_.joinable()) show_.join();
    if (live_) {
        if (frame_started_) {
            const int r = gsfpga_frame_wait(&dev_, kFrameUs);
            if (r == GSFPGA_OK) ++n_frames_;
            else if (r == GSFPGA_E_FRAME_DROP) ++n_drops_;
            frame_started_ = false;
        }
        if (drm_.pending) gs_drm_wait(&drm_, 1000u);
        const gsfpga_fb_cfg_t fb = reserved_fb();
        gsfpga_fb_setup(&dev_, &fb);
        gs_drm_close(&drm_);
        live_ = false;
    }
}

// ------------------------------------------------------------------------------------------------
// Stream
// ------------------------------------------------------------------------------------------------

int Fpga::owner() const {
    for (int p = 1; p <= 3; ++p)
        if (walk_[p].active) return p;
    return 0;
}

void Fpga::gif(int path, const std::uint8_t *data, std::uint32_t qwc) {
    if (failed_ || !qwc || path < 1 || path > 3) return;
    apply_pending_upload();
    route(path, data, qwc);
}

// The ring sees no tag of one path inside an open tag of another path. Held data keeps its order.
void Fpga::route(int path, const std::uint8_t *data, std::uint32_t qwc) {
    const int open = owner();
    if ((open && open != path) || (!open && !held_.empty())) {
        held_.push_back(Held{path, std::vector<std::uint8_t>(data, data + static_cast<std::size_t>(qwc) * kQw)});
        ++n_held_;
        if (verbose_) std::fprintf(stderr, "[gs-fpga] path %d waits (%u quadwords), path %d has an open tag\n", path, qwc, open);
        if (!open) release();
        return;
    }
    feed(path, data, qwc);
    release();
}

void Fpga::release() {
    while (!held_.empty() && !failed_) {
        const int open = owner();
        if (open && open != held_.front().path) return;
        Held h = std::move(held_.front());
        held_.erase(held_.begin());
        feed(h.path, h.data.data(), static_cast<std::uint32_t>(h.data.size() / kQw));
    }
}

void Fpga::send(const void *data, std::uint32_t qwc) {
    if (failed_ || !qwc) return;
    std::size_t written = 0;
    const auto t0 = verbose_ ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    const int r = gsfpga_gif_write(&dev_, data, qwc, kWaitUs, &written);
    if (verbose_) send_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    n_qw_ += written;
    if (r != GSFPGA_OK) fail("write into the GIF ring", r);
}

// Sends the data of one path. A TRXDIR write can stop the walk: the action needs the FPGA at that point of the stream.
void Fpga::feed(int path, const std::uint8_t *data, std::uint32_t qwc) {
    std::uint32_t at = 0;
    while (at < qwc && !failed_) {
        const std::uint32_t n = walk(walk_[path], data + static_cast<std::size_t>(at) * kQw, qwc - at);
        send(data + static_cast<std::size_t>(at) * kQw, n);
        at += n;
        if (read_pending_) {  // XDIR 1: the FPGA has the TRXDIR quadword, the source range goes to gs::memory() now
            read_pending_ = false;
            read_source();
        }
        if (copy_pending_ && !walk_[path].active) {  // the tag with the XDIR 2 write is complete
            copy_pending_ = false;
            local_copy();
        }
    }
}

// Walks the quadwords and gives each A+D write of the registers 0x50 to 0x53 to on_trx. Returns the number of quadwords that
// it walked: all, or fewer when an action needs the FPGA now (a read after XDIR 1, a copy at the end of the tag with XDIR 2).
std::uint32_t Fpga::walk(Walk &w, const std::uint8_t *data, std::uint32_t qwc) {
    std::uint32_t i = 0;
    while (i < qwc) {
        const std::uint8_t *q = data + static_cast<std::size_t>(i) * kQw;
        if (!w.active) {
            std::uint64_t tag, regs;
            std::memcpy(&tag, q, 8);
            std::memcpy(&regs, q + 8, 8);
            w.nloop = static_cast<std::uint32_t>(tag) & 0x7FFFu;
            w.flg = static_cast<std::uint32_t>(tag >> 58) & 3u;
            w.nreg = static_cast<std::uint32_t>(tag >> 60) & 0xFu;
            if (!w.nreg) w.nreg = 16;
            w.regs = regs;
            w.loop = w.reg = 0;
            w.ad = false;
            if (w.flg == 0)
                for (std::uint32_t r = 0; r < w.nreg; ++r) w.ad = w.ad || ((w.regs >> (r * 4)) & 0xFu) == 0xEu;
            w.active = w.nloop != 0;
            ++i;
            continue;
        }
        if (w.flg == 0 && w.ad) {
            while (i < qwc && w.active) {
                const std::uint8_t *a = data + static_cast<std::size_t>(i) * kQw;
                if (((w.regs >> (w.reg * 4)) & 0xFu) == 0xEu && a[8] >= 0x50 && a[8] <= 0x53) {
                    std::uint64_t value;
                    std::memcpy(&value, a, 8);
                    on_trx(a[8], value);
                }
                if (++w.reg >= w.nreg) {
                    w.reg = 0;
                    if (++w.loop >= w.nloop) w.active = false;
                }
                ++i;
                if (read_pending_ || (copy_pending_ && !w.active)) return i;
            }
            continue;
        }
        const std::uint64_t done = static_cast<std::uint64_t>(w.loop) * w.nreg + w.reg;
        const std::uint64_t left = static_cast<std::uint64_t>(w.nloop) * w.nreg - done;
        std::uint64_t take, used;
        if (w.flg == 0) {
            take = used = std::min<std::uint64_t>(left, qwc - i);
        } else if (w.flg == 1) {
            take = std::min<std::uint64_t>((left + 1) / 2, qwc - i);
            used = std::min<std::uint64_t>(take * 2, left);
        } else {
            take = std::min<std::uint64_t>(w.nloop - w.loop, qwc - i);
            w.loop += static_cast<std::uint32_t>(take);
            if (w.loop >= w.nloop) w.active = false;
            i += static_cast<std::uint32_t>(take);
            continue;
        }
        w.loop = static_cast<std::uint32_t>((done + used) / w.nreg);
        w.reg = static_cast<std::uint32_t>((done + used) % w.nreg);
        if (used == left) w.active = false;
        i += static_cast<std::uint32_t>(take);
    }
    return i;
}

// ------------------------------------------------------------------------------------------------
// Transfers that gs_core does not do (flag 7): XDIR 1 and XDIR 2
// ------------------------------------------------------------------------------------------------

std::uint32_t bits_per_pixel(std::uint32_t psm) {
    switch (psm) {
    case PSMCT24: case PSMZ24: return 24;
    case PSMCT16: case PSMCT16S: case PSMZ16: case PSMZ16S: return 16;
    case PSMT8: case PSMT8H: return 8;
    case PSMT4: case PSMT4HL: case PSMT4HH: return 4;
    default: return 32;
    }
}

std::uint32_t page_address(std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y, std::uint32_t pw, std::uint32_t ph) {
    const std::uint32_t per_row = std::max<std::uint32_t>(1, bw * 64 / pw);
    return bp * 256 + ((x / pw) + (y / ph) * per_row) * kPage;
}

// The byte range of GS memory that a rectangle of a buffer uses (the rule of download_source in gs.cpp). All of it if the
// rectangle is out of range.
void buffer_range(std::uint32_t bp, std::uint32_t bw, std::uint32_t psm, std::uint32_t x, std::uint32_t y, std::uint32_t w, std::uint32_t h,
                  std::uint32_t &first, std::uint32_t &end) {
    const bool half = bits_per_pixel(psm) == 16;
    const std::uint32_t pw = psm == PSMT8 || psm == PSMT4 ? 128 : 64, ph = psm == PSMT4 ? 128 : psm == PSMT8 || half ? 64 : 32;
    first = page_address(bp, bw, x, y, pw, ph);
    end = page_address(bp, bw, x + w - 1, y + h - 1, pw, ph) + kPage;
    if (!w || !h || x + w > 2048 || y + h > 2048 || end > kGsMem || first >= end) first = 0, end = kGsMem;
    first &= ~(kPage - 1);
    end = std::min(kGsMem, (end + kPage - 1) & ~(kPage - 1));
}


void Fpga::on_trx(std::uint32_t reg, std::uint64_t value) {
    if (reg >= 0x50 && reg <= 0x52) {
        trx_[reg - 0x50] = value;
    } else if ((value & 3u) == 1u && !mirror_) {
        read_pending_ = true;  // after this quadword: the CPU GS reads the source range from gs::memory()
    } else if ((value & 3u) == 2u) {
        copy_pending_ = true;  // at the end of the tag: no packet goes into an open tag
    }
}

// XDIR 1: the CPU GS answers the read from gs::memory() (render_read_image). Copy the source range from DDR into it.
void Fpga::read_source() {
    ++n_downloads_;
    const std::uint64_t buf = trx_[0], pos = trx_[1], reg = trx_[2];
    std::uint32_t first, end;
    buffer_range(static_cast<std::uint32_t>(buf) & 0x3FFFu, static_cast<std::uint32_t>(buf >> 16) & 0x3Fu, static_cast<std::uint32_t>(buf >> 24) & 0x3Fu,
                 static_cast<std::uint32_t>(pos) & 0x7FFu, static_cast<std::uint32_t>(pos >> 16) & 0x7FFu, static_cast<std::uint32_t>(reg) & 0xFFFu,
                 static_cast<std::uint32_t>(reg >> 32) & 0xFFFu, first, end);
    if (verbose_) std::fprintf(stderr, "[gs-fpga] read: GS memory 0x%06X to 0x%06X from the DDR\n", first, end);
    if (drain() && flush()) copy_from_ddr(ps2::gs::memory(), first, end - first);
}

// XDIR 2: gs_core has no copy unit. Do the copy of gs.cpp (local_copy) and write the destination pages to the FPGA.
void Fpga::local_copy() {
    ++n_copies_;
    const std::uint64_t buf = trx_[0], pos = trx_[1], reg = trx_[2];
    const std::uint32_t sbp = static_cast<std::uint32_t>(buf) & 0x3FFFu, sbw = static_cast<std::uint32_t>(buf >> 16) & 0x3Fu, spsm = static_cast<std::uint32_t>(buf >> 24) & 0x3Fu;
    const std::uint32_t dbp = static_cast<std::uint32_t>(buf >> 32) & 0x3FFFu, dbw = static_cast<std::uint32_t>(buf >> 48) & 0x3Fu, dpsm = static_cast<std::uint32_t>(buf >> 56) & 0x3Fu;
    const std::uint32_t ssax = static_cast<std::uint32_t>(pos) & 0x7FFu, ssay = static_cast<std::uint32_t>(pos >> 16) & 0x7FFu;
    const std::uint32_t dsax = static_cast<std::uint32_t>(pos >> 32) & 0x7FFu, dsay = static_cast<std::uint32_t>(pos >> 48) & 0x7FFu;
    const std::uint32_t dir = static_cast<std::uint32_t>(pos >> 59) & 3u;
    const std::uint32_t rrw = static_cast<std::uint32_t>(reg) & 0xFFFu, rrh = static_cast<std::uint32_t>(reg >> 32) & 0xFFFu;
    std::uint32_t sfirst, send_, dfirst, dend;
    buffer_range(sbp, sbw, spsm, ssax, ssay, rrw, rrh, sfirst, send_);
    buffer_range(dbp, dbw, dpsm, dsax, dsay, rrw, rrh, dfirst, dend);
    if (verbose_) std::fprintf(stderr, "[gs-fpga] local copy %ux%u: source 0x%06X-0x%06X, destination 0x%06X-0x%06X\n", rrw, rrh, sfirst, send_, dfirst, dend);
    if (mirror_) {  // the CPU GS makes the copy in gs::memory() after this tag: write its pages at the next call
        upload_first_ = upload_end_ > upload_first_ ? std::min(upload_first_, dfirst) : dfirst;
        upload_end_ = std::max(upload_end_, dend);
        return;
    }
    if (!drain() || !flush()) return;
    std::uint8_t *mem = ps2::gs::memory();
    copy_from_ddr(mem, sfirst, send_ - sfirst);
    copy_from_ddr(mem, dfirst, dend - dfirst);
    std::vector<std::uint32_t> pixels(static_cast<std::size_t>(rrw) * rrh);
    for (std::uint32_t y = 0; y < rrh; ++y)
        for (std::uint32_t x = 0; x < rrw; ++x) pixels[static_cast<std::size_t>(y) * rrw + x] = ps2::gs::read_pixel(spsm, sbp, sbw, (ssax + x) & 0x7FFu, (ssay + y) & 0x7FFu);
    for (std::uint32_t y = 0; y < rrh; ++y) {
        const std::uint32_t sy = (dir & 2u) ? rrh - 1 - y : y;
        for (std::uint32_t x = 0; x < rrw; ++x) {
            const std::uint32_t sx = (dir & 1u) ? rrw - 1 - x : x;
            ps2::gs::write_pixel(dpsm, dbp, dbw, (dsax + x) & 0x7FFu, (dsay + y) & 0x7FFu, pixels[static_cast<std::size_t>(sy) * rrw + sx]);
        }
    }
    upload_pages(mem, dfirst, dend);
    restore_transfer_regs();
}

void Fpga::apply_pending_upload() {
    if (!mirror_ || upload_end_ <= upload_first_ || owner() || failed_) return;
    upload_pages(ps2::gs::memory(), upload_first_, upload_end_);
    restore_transfer_regs();
    upload_first_ = upload_end_ = 0;
}

// GS memory [first, end) into the FPGA, page for page: one IMAGE transfer of 64 x 32 pixels PSMCT32 with DBW 1 covers
// exactly one page (8 KiB) in any format. The caller restores BITBLTBUF, TRXPOS and TRXREG after it.
void Fpga::upload_pages(const std::uint8_t *memory, std::uint32_t first, std::uint32_t end) {
    constexpr std::uint32_t kPageQw = 6 + kPage / kQw;  // A+D tag, 4 registers, IMAGE tag, 512 data quadwords
    constexpr std::uint32_t kBatch = 64;
    first &= ~(kPage - 1);
    end = std::min(end, kGsMem);
    scratch_.resize(static_cast<std::size_t>(kBatch) * kPageQw * kQw);
    std::uint32_t in_batch = 0;
    for (std::uint32_t page = first / kPage; page < (end + kPage - 1) / kPage && !failed_; ++page) {
        std::uint8_t *q = scratch_.data() + static_cast<std::size_t>(in_batch) * kPageQw * kQw;
        const std::uint64_t dbp = static_cast<std::uint64_t>(page) * 32;  // a block has 256 bytes
        put64(q, 4u | (1ull << 15) | (1ull << 60));  // PACKED, NLOOP 4, EOP, NREG 1
        put64(q + 8, 0xEu);                           // A+D
        put64(q + 16, (dbp << 32) | (1ull << 48));    // BITBLTBUF: DBP, DBW 1, DPSM PSMCT32
        put64(q + 24, 0x50);
        put64(q + 32, 0);                             // TRXPOS
        put64(q + 40, 0x51);
        put64(q + 48, 64u | (32ull << 32));           // TRXREG 64 x 32
        put64(q + 56, 0x52);
        put64(q + 64, 0);                             // TRXDIR 0: host to local
        put64(q + 72, 0x53);
        put64(q + 80, (kPage / kQw) | (1ull << 15) | (2ull << 58));  // IMAGE, NLOOP 512, EOP
        put64(q + 88, 0);
        std::uint8_t *d = q + 96;
        for (std::uint32_t y = 0; y < 32; ++y)
            for (std::uint32_t x = 0; x < 64; ++x, d += 4) std::memcpy(d, memory + ps2::gs::address32(static_cast<std::uint32_t>(dbp), 1, x, y), 4);
        if (++in_batch == kBatch) {
            send(scratch_.data(), in_batch * kPageQw);
            in_batch = 0;
        }
    }
    send(scratch_.data(), in_batch * kPageQw);
}

void Fpga::restore_transfer_regs() {
    std::uint8_t q[4 * kQw];
    put64(q, 3u | (1ull << 15) | (1ull << 60));
    put64(q + 8, 0xEu);
    for (int i = 0; i < 3; ++i) {
        put64(q + 16 + i * 16, trx_[i]);
        put64(q + 24 + i * 16, 0x50u + static_cast<std::uint32_t>(i));
    }
    send(q, 4);
}

// ------------------------------------------------------------------------------------------------
// Hardware steps
// ------------------------------------------------------------------------------------------------

bool Fpga::drain() {
    if (failed_) return false;
    const int r = gsfpga_gif_wait_idle(&dev_, kWaitUs);
    if (r != GSFPGA_OK) fail("wait for GIF idle", r);
    return r == GSFPGA_OK;
}

bool Fpga::flush() {
    if (failed_) return false;
    const int r = gsfpga_mem_flush(&dev_, kWaitUs);
    if (r != GSFPGA_OK) fail("flush of the GS memory cache", r);
    return r == GSFPGA_OK;
}

// The region is device memory (/dev/mem of a no-map region): aligned 64-bit loads only (K67: unaligned loads fault)
void Fpga::copy_from_ddr(std::uint8_t *memory, std::uint32_t first, std::uint32_t bytes) {
    first &= ~7u;
    if (first >= kGsMem) return;
    bytes = std::min(bytes, kGsMem - first) & ~7u;
    const volatile std::uint64_t *s = reinterpret_cast<const volatile std::uint64_t *>(static_cast<const std::uint8_t *>(region_.virt) + first);
    std::uint64_t *d = reinterpret_cast<std::uint64_t *>(memory + first);
    const std::uint64_t t0 = model_ && model_->load_ns ? now_ns() : 0;
    for (std::uint32_t i = 0; i < bytes / 8; ++i) d[i] = s[i];
    n_read_bytes_ += bytes;
    if (t0)  // test: the time of the loads from device memory, the thread stays busy as on the board
        while (now_ns() - t0 < static_cast<std::uint64_t>(bytes / 8) * model_->load_ns) {
        }
}

void Fpga::sync_memory(std::uint8_t *memory, std::uint32_t first, std::uint32_t bytes) {
    if (failed_) return;
    ++n_syncs_;
    apply_pending_upload();
    if (drain() && flush()) copy_from_ddr(memory, first, bytes);
}

void Fpga::reset(Reset kind) {
    if (failed_) return;
    if (kind != Reset::gif) quiesce();  // a GS reset changes the registers of the display
    apply_pending_upload();
    if (kind == Reset::gif) {
        if (owner()) {  // the GIF unpack of the FPGA is in the tag: reset it after the earlier data (GIF_CTRL UNPACK_RESET, K79)
            ++n_gif_reset_open_;
            if (verbose_) std::fprintf(stderr, "[gs-fpga] GIF reset while path %d has an open tag: GIF_CTRL UNPACK_RESET\n", owner());
            const int r = gsfpga_gif_unpack_reset(&dev_, kWaitUs);
            if (r != GSFPGA_OK) {
                fail("GIF unpack reset", r);
                return;
            }
        }
        for (Walk &w : walk_) w = Walk{};
        held_.clear();
        copy_pending_ = read_pending_ = false;
        return;
    }
    if (owner()) std::fprintf(stderr, "[gs-fpga] GS reset while path %d has an open tag: CSR RESET also resets the GIF unpack of the FPGA\n", owner());
    if (!drain()) return;
    if (kind == Reset::gs && clear_) {  // render_reset sets the GS memory to zero
        if (hw_clear_) {
            const int r = gsfpga_mem_clear(&dev_, kWaitUs);
            if (r != GSFPGA_OK) {
                fail("clear of the GS memory", r);
                return;
            }
        } else {
            static const std::vector<std::uint8_t> zero(kGsMem, 0);
            upload_pages(zero.data(), 0, kGsMem);
            if (!drain()) return;
        }
    }
    const int r = gsfpga_gs_reset(&dev_);
    if (r != GSFPGA_OK) fail("CSR RESET", r);
    trx_[0] = trx_[1] = trx_[2] = 0;
}

// A saved state replaced GS memory and the registers of the CPU GS. Give both to the FPGA. Not possible: the CLUT buffer
// (it comes back with the next CLUT load) and an open GIF tag or vertex queue of the state.
void Fpga::state_loaded() {
    if (failed_) return;
    quiesce();
    for (Walk &w : walk_) w = Walk{};
    held_.clear();
    copy_pending_ = read_pending_ = false;
    upload_first_ = upload_end_ = 0;
    if (!drain()) return;
    upload_pages(ps2::gs::memory(), 0, kGsMem);
    const State &s = ps2::gs::g_state;
    const std::uint64_t cld_off = ~(7ull << 61);  // TEX0 without CLD: no CLUT load from a replay
    const std::pair<std::uint32_t, std::uint64_t> regs[] = {
        {0x1B, s.prmode}, {0x1A, s.prmodecont}, {0x02, s.st}, {0x03, s.uv}, {0x0A, s.fog}, {0x1C, s.texclut}, {0x22, s.scanmsk},
        {0x3B, s.texa}, {0x3D, s.fogcol}, {0x44, s.dimx}, {0x45, s.dthe}, {0x46, s.colclamp}, {0x49, s.pabe},
        {0x06, s.ctx[0].tex0 & cld_off}, {0x07, s.ctx[1].tex0 & cld_off}, {0x08, s.ctx[0].clamp}, {0x09, s.ctx[1].clamp},
        {0x14, s.ctx[0].tex1}, {0x15, s.ctx[1].tex1}, {0x18, s.ctx[0].xyoffset}, {0x19, s.ctx[1].xyoffset},
        {0x34, s.ctx[0].miptbp1}, {0x35, s.ctx[1].miptbp1}, {0x36, s.ctx[0].miptbp2}, {0x37, s.ctx[1].miptbp2},
        {0x40, s.ctx[0].scissor}, {0x41, s.ctx[1].scissor}, {0x42, s.ctx[0].alpha}, {0x43, s.ctx[1].alpha},
        {0x47, s.ctx[0].test}, {0x48, s.ctx[1].test}, {0x4A, s.ctx[0].fba}, {0x4B, s.ctx[1].fba},
        {0x4C, s.ctx[0].frame}, {0x4D, s.ctx[1].frame}, {0x4E, s.ctx[0].zbuf}, {0x4F, s.ctx[1].zbuf},
        {0x50, s.bitbltbuf}, {0x51, s.trxpos}, {0x52, s.trxreg}, {0x00, s.prim}, {0x01, s.rgbaq}};
    const std::uint32_t n = sizeof regs / sizeof regs[0];
    std::vector<std::uint8_t> q((n + 1) * kQw);
    put64(q.data(), n | (1ull << 15) | (1ull << 60));
    put64(q.data() + 8, 0xEu);
    for (std::uint32_t i = 0; i < n; ++i) {
        put64(q.data() + (i + 1) * kQw, regs[i].second);
        put64(q.data() + (i + 1) * kQw + 8, regs[i].first);
    }
    send(q.data(), n + 1);
    trx_[0] = s.bitbltbuf, trx_[1] = s.trxpos, trx_[2] = s.trxreg;
    std::fprintf(stderr, "[gs-fpga] saved state: GS memory and %u registers to the FPGA (not the CLUT buffer)\n", n);
}

void Fpga::pace(const Vsync &v) {
    if (pace_ == "vsync") {
        std::uint32_t c = 0;
        if (gsfpga_vsync_count(&dev_, &c) != GSFPGA_OK) return;
        if (!vs_valid_) vs_base_ = c, vs_valid_ = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (c == vs_base_) {
            if (std::chrono::steady_clock::now() > deadline) {
                std::fprintf(stderr, "[gs-fpga] PS2_GS_FPGA_PACE=vsync: VSYNC_COUNT does not change, the timer paces from here on\n");
                pace_ = "timer";
                break;
            }
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            if (gsfpga_vsync_count(&dev_, &c) != GSFPGA_OK) return;
        }
        vs_base_ = c;
        if (pace_ == "vsync") return;
    }
    if (pace_ == "timer") {
        const auto period = v.pal ? std::chrono::nanoseconds(20000000) : std::chrono::nanoseconds(16683333);
        const auto now = std::chrono::steady_clock::now();
        // A late vsync does not wait. The emulation catches up a lag of up to kCatchUp periods (the work of a vsync
        // changes, M12 of fpga-recomp), a longer lag starts the clock again.
        constexpr int kCatchUp = 6;
        const bool restart = timer_on_ && now - next_frame_ > kCatchUp * period;  // too late: report a late vsync
        if (!timer_on_ || restart) next_frame_ = now, timer_on_ = true;
        next_frame_ += period;
        ps2::ee_scale_feedback(restart ? -std::chrono::duration<double, std::milli>(period).count()
                                       : std::chrono::duration<double, std::milli>(next_frame_ - now).count());
        std::this_thread::sleep_until(next_frame_);
    }
}

void Fpga::compare(std::uint64_t frame) {
    if (!drain() || !flush()) return;
    const volatile std::uint32_t *f = static_cast<const volatile std::uint32_t *>(region_.virt);
    const std::uint32_t *c = reinterpret_cast<const std::uint32_t *>(ps2::gs::memory());
    std::uint32_t bad = 0, first = 0;
    for (std::uint32_t i = 0; i < kGsMem / 4; i += 2) {  // 64-bit loads from device memory
        const std::uint64_t v = *reinterpret_cast<const volatile std::uint64_t *>(f + i);
        for (std::uint32_t k = 0; k < 2; ++k)
            if (static_cast<std::uint32_t>(v >> (32 * k)) != c[i + k]) {
                if (!bad) first = (i + k) * 4;
                ++bad;
            }
    }
    ++n_compare_;
    if (bad) ++n_compare_bad_;
    std::fprintf(stderr, "[gs-fpga] compare frame %llu: %s", static_cast<unsigned long long>(frame), bad ? "" : "GS memory equal\n");
    if (bad) std::fprintf(stderr, "%u of %u words differ, first at 0x%06X\n", bad, kGsMem / 4, first);
}

void Fpga::vsync(const Vsync &v) {
    if (failed_) return;
    if (async_) {
        vsync_async(v);
        return;
    }
    using clk = std::chrono::steady_clock;  // PS2_GS_FPGA_VERBOSE=1: the time of each step of the vsync
    clk::time_point tp[6];
    tp[0] = clk::now();
    apply_pending_upload();
    if (!held_.empty()) std::fprintf(stderr, "[gs-fpga] vsync %llu: %zu chunks still wait for an open tag\n", static_cast<unsigned long long>(v.frame), held_.size());
    if (!live_ || !pace_.empty()) pace(v);  // live: the flip wait before START is the pace, PACE adds to it
    tp[1] = clk::now();
    present(v, true, tp);
    if (failed_) return;
    if (verbose_) {
        auto ms = [&](int a, int b) { return std::chrono::duration<double, std::milli>(tp[b] - tp[a]).count(); };
        const double since = last_vsync_.time_since_epoch().count() ? std::chrono::duration<double, std::milli>(tp[0] - last_vsync_).count() : 0.0;
        std::fprintf(stderr, "[gs-fpga] vsync %llu: since the last vsync %.3f (ring writes %.3f), pace %.3f, frame wait %.3f, drain %.3f, registers %.3f, flip wait and start %.3f ms\n",
                     static_cast<unsigned long long>(v.frame), since, send_ms_, ms(0, 1), ms(1, 2), ms(2, 3), ms(3, 4), ms(4, 5));
        send_ms_ = 0;
        last_vsync_ = tp[5];
    }
    if (compare_every_ && v.frame % compare_every_ == 0) compare(v.frame);
}

// PS2_GS_FPGA_ASYNC=1 (K173): a LABEL write (fence) goes into the stream, and the present thread gets the vsync. The
// LABEL write of the stream (gs_events of fpga-recomp) changes LBLID only after gs_core has drawn all earlier data.
// The fence has the tag kFenceTag in the bits 31..24. A LABEL write of the game has no tag: the present thread then
// waits for the next fence or for the timeout.
void Fpga::vsync_async(const Vsync &v) {
    using clk = std::chrono::steady_clock;
    const clk::time_point t0 = clk::now();
    apply_pending_upload();
    if (!held_.empty()) std::fprintf(stderr, "[gs-fpga] vsync %llu: %zu chunks still wait for an open tag\n", static_cast<unsigned long long>(v.frame), held_.size());
    if (!live_ || !pace_.empty()) pace(v);  // live: the flip wait of the present thread paces through kMaxJobs, PACE adds to it
    const clk::time_point t1 = clk::now();
    const std::uint32_t seq = ++fence_seq_ & kFenceMask;
    std::uint8_t q[2 * kQw];
    put64(q, 1u | (1ull << 15) | (1ull << 60));  // NLOOP 1, EOP, PACKED, one register: A+D
    put64(q + 8, 0xEu);
    put64(q + 16, static_cast<std::uint64_t>(kFenceTag | seq) | (0xFFFFFFFFull << 32));  // LABEL: id, mask
    put64(q + 24, 0x62u);
    route(0, q, 2);  // path 0: the fence waits for the end of an open tag of each path
    const clk::time_point t2 = clk::now();
    {
        std::unique_lock lock(pres_mutex_);
        pres_cv_.wait(lock, [&] { return jobs_.size() < kMaxJobs || pres_stop_; });
        jobs_.push_back(Job{v, seq});
    }
    pres_cv_.notify_all();
    const clk::time_point t3 = clk::now();
    if (verbose_) {
        auto ms = [](clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
        const double since = last_vsync_.time_since_epoch().count() ? ms(last_vsync_, t0) : 0.0;
        std::fprintf(stderr, "[gs-fpga] vsync %llu: since the last vsync %.3f (ring writes %.3f), pace %.3f, frame wait %.3f, drain %.3f, registers %.3f, flip wait and start %.3f ms\n",
                     static_cast<unsigned long long>(v.frame), since, send_ms_, ms(t0, t1), 0.0, ms(t1, t2), 0.0, ms(t2, t3));
        send_ms_ = 0;
        last_vsync_ = t3;
    }
    if (compare_every_ && v.frame % compare_every_ == 0) compare(v.frame);
}

// The present thread: wait for the fence of the oldest job. When the fences of newer jobs are also done, it takes the
// newest of them (the older display frames are skipped).
void Fpga::present_loop() {
    using clk = std::chrono::steady_clock;
    for (;;) {
        std::uint32_t seq;
        {
            std::unique_lock lock(pres_mutex_);
            pres_cv_.wait(lock, [&] { return !jobs_.empty() || pres_stop_; });
            if (jobs_.empty()) return;  // stop
            seq = jobs_.front().seq;
            pres_busy_ = true;
        }
        const clk::time_point t0 = clk::now();
        std::uint32_t done = 0;  // the last fence that the GS gave
        bool ok = false;
        while (!failed_) {
            std::uint64_t sl = 0;
            if (gsfpga_priv_read(&dev_, GSFPGA_PRIV_SIGLBLID, &sl) != GSFPGA_OK) break;
            const std::uint32_t lbl = static_cast<std::uint32_t>(sl >> 32);
            if ((lbl & ~kFenceMask) == kFenceTag) {
                done = lbl & kFenceMask;
                if (((done - seq) & kFenceMask) < (kFenceMask >> 1)) {  // done >= seq (modulo 2 ** 24)
                    ok = true;
                    break;
                }
            }
            if (clk::now() - t0 > std::chrono::milliseconds(kFenceTimeoutMs)) {
                ++n_fence_timeouts_;
                done = seq;
                break;
            }
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        if (!ok && failed_) done = seq;
        fence_wait_ms_ += std::chrono::duration<double, std::milli>(clk::now() - t0).count();
        Job job;
        {
            std::lock_guard lock(pres_mutex_);
            job = jobs_.front();
            jobs_.pop_front();
            while (!jobs_.empty() && ((done - jobs_.front().seq) & kFenceMask) < (kFenceMask >> 1)) {
                job = jobs_.front();
                jobs_.pop_front();
                ++n_skipped_;
            }
        }
        pres_cv_.notify_all();
        if (!failed_) {
            clk::time_point tp[6];
            present(job.v, false, tp);
            ++n_presented_;
        }
        {
            std::lock_guard lock(pres_mutex_);
            pres_busy_ = false;
        }
        pres_cv_.notify_all();
    }
}

// Wait until the present thread has no job (before a GS reset or a saved state).
void Fpga::quiesce() {
    if (!async_) return;
    std::unique_lock lock(pres_mutex_);
    pres_cv_.wait(lock, [&] { return (jobs_.empty() && !pres_busy_) || pres_stop_; });
}

void Fpga::stop_present() {
    if (!pres_.joinable()) return;
    quiesce();
    {
        std::lock_guard lock(pres_mutex_);
        pres_stop_ = true;
    }
    pres_cv_.notify_all();
    pres_.join();
}

void Fpga::present(const Vsync &v, bool drain_first, std::chrono::steady_clock::time_point *tp) {
    using clk = std::chrono::steady_clock;
    if (frame_started_) {  // the frame of the last vsync: give its buffer to the display thread
        frame_started_ = false;
        const int r = gsfpga_frame_wait(&dev_, kFrameUs);
        if (verbose_ && r != GSFPGA_OK) std::fprintf(stderr, "[gs-fpga] vsync %llu: frame wait %s\n", static_cast<unsigned long long>(v.frame), gsfpga_strerror(r));
        if (r == GSFPGA_OK) {
            ++n_frames_;
            unsigned front = 0;
            if (gsfpga_fb_front(&dev_, &front) == GSFPGA_OK) {
                if (live_) {  // the flip occurs at the next vblank of the HDMI output
                    if (gs_drm_flip(&drm_, front) == 0) ++n_shown_;
                    else if (n_flip_errors_++ < 3) std::fprintf(stderr, "[gs-fpga] DRM page flip: %s\n", std::strerror(errno));
                } else if (show_.joinable()) {
                    {
                        std::lock_guard lock(show_mutex_);
                        show_front_ = static_cast<int>(front);
                    }
                    show_cv_.notify_one();
                }
            }
        } else if (r == GSFPGA_E_FRAME_DROP) {
            ++n_drops_;
        } else if (r != GSFPGA_E_TIMEOUT) {  // a timeout: gs_pcrtc found no picture (K62)
            fail("wait for the frame", r);
            return;
        }
    }
    tp[2] = clk::now();
    if (drain_first && !drain()) return;  // the picture shows the GS memory after all earlier GIF data
    tp[3] = clk::now();
    const std::uint64_t p[6] = {v.regs.pmode, v.regs.smode2, v.regs.dispfb[0], v.regs.dispfb[1], v.regs.display[0], v.regs.display[1]};
    static const gsfpga_priv_reg_t ids[6] = {GSFPGA_PRIV_PMODE, GSFPGA_PRIV_SMODE2, GSFPGA_PRIV_DISPFB1, GSFPGA_PRIV_DISPFB2, GSFPGA_PRIV_DISPLAY1, GSFPGA_PRIV_DISPLAY2};
    for (int i = 0; i < 6; ++i)
        if (!priv_valid_ || p[i] != priv_[i]) {
            const int r = gsfpga_priv_write(&dev_, ids[i], p[i]);
            if (r != GSFPGA_OK) return fail("write of a display register", r);
            priv_[i] = p[i];
        }
    priv_valid_ = true;
    const bool tv = v.crt_mode == 0 || v.crt_mode == 2 || v.crt_mode == 3;
    const std::uint32_t flags = (tv ? GS_REGS_DISP_CTRL_TV : 0u) | (v.pal ? GS_REGS_DISP_CTRL_PAL : 0u);
    if (flags != disp_flags_) {
        const int r = gsfpga_disp_config(&dev_, flags);
        if (r != GSFPGA_OK) return fail("DISP_CTRL", r);
        disp_flags_ = flags;
    }
    if (model_) {
        const dump::VsyncRecord rec{v.frame, p[0], p[1], p[2], p[3], p[4], p[5], v.crt_mode, v.pal};
        model_->record(dump::kVsync, 0, &rec, sizeof rec);
        std::fflush(model_->file);  // a run that ends with _Exit keeps the dump up to this vsync
    }
    if (fb_ok_ && !model_ && show_mode_ != "none" && (v.regs.pmode & 3u)) {
        if (!display_tried_) {
            open_display(v.pal);
        } else if (!mode_w_ && v.pal != display_pal_) {  // the PS2 mode follows the PAL bit (D7)
            std::fprintf(stderr, "[gs-fpga] PAL bit %d: the display changes to the %s mode\n", v.pal ? 1 : 0, v.pal ? "PAL" : "NTSC");
            close_display();
            open_display(v.pal);
        }
    }
    tp[4] = clk::now();
    // K69: the display shows the front buffer now. Without an HDMI sink there is no vblank and the flip does not complete.
    // Then each vsync would wait 1 s. After one timeout the display is lost: the vsync only looks for the event (1 ms)
    // and does not wait for a vblank. When the event comes again, the display is back.
    if (live_ && !drm_lost_) {
        if (gs_drm_wait(&drm_, 1000u) != 0) {
            if (n_flip_errors_++ < 3) std::fprintf(stderr, "[gs-fpga] DRM wait for the flip: no event\n");
            if (drm_.pending) {
                drm_lost_ = true;
                std::fprintf(stderr, "[gs-fpga] vsync %llu: no flip event in 1 s, the HDMI display is lost\n", static_cast<unsigned long long>(v.frame));
            }
        }
    } else if (live_ && drm_.pending && gs_drm_wait(&drm_, 1u) == 0) {
        drm_lost_ = false;
        std::fprintf(stderr, "[gs-fpga] vsync %llu: flip event, the HDMI display is back\n", static_cast<unsigned long long>(v.frame));
    }
    // gs_fbout does not write the border of a picture that is smaller than the buffer: the pixels of a larger
    // picture before stay there (GoW2: 640 to 512 pixels). At each change of the size, the border becomes black.
    if (live_ && (v.regs.pmode & 3u)) {
        std::uint32_t pw = 0, ph = 0;
        if (picture_size(v.regs, pw, ph) && (pw != border_w_ || ph != border_h_)) {
            gs_drm_clear_border(&drm_, pw, ph);
            border_w_ = pw, border_h_ = ph;
        }
    }
    if (fb_ok_ && (v.regs.pmode & 3u)) {  // PMODE EN1 or EN2: gs_pcrtc has a picture
        const int r = gsfpga_disp_start(&dev_, kFrameUs);
        if (r != GSFPGA_OK) return fail("start of a display frame", r);
        frame_started_ = true;
    }
    tp[5] = clk::now();
}

// Copy mode (fallback of the live mode): a thread copies the complete buffer from the reserved region into a dumb
// buffer of the mode (gs_drm_find, gs_drm_set of gs_drm.c). It uses no register, only the front index of vsync().
// The source is device memory (K71): aligned 64-bit loads only. A copy that is slower than the frames skips frames.
void Fpga::show_loop() {
    gs_drm_t drm{};
    drm.fd = -1;
    if (gs_drm_find(&drm, nullptr, show_w_, show_h_, show_r_, stderr) != 0) {
        std::fprintf(stderr, "[gs-fpga] no DRM device, no picture on HDMI\n");
        return;
    }
    const unsigned mw = drm.mode.hdisplay, mh = drm.mode.vdisplay;
    drm_mode_create_dumb cd{};
    cd.width = mw, cd.height = mh, cd.bpp = 32;
    drm_mode_fb_cmd fbc{};
    drm_mode_map_dumb md{};
    std::uint8_t *dst = nullptr;
    bool ok = ioctl(drm.fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd) == 0;
    if (ok) {
        fbc.width = mw, fbc.height = mh, fbc.pitch = cd.pitch, fbc.bpp = 32, fbc.depth = 24, fbc.handle = cd.handle;
        md.handle = cd.handle;
        ok = ioctl(drm.fd, DRM_IOCTL_MODE_ADDFB, &fbc) == 0 && ioctl(drm.fd, DRM_IOCTL_MODE_MAP_DUMB, &md) == 0;
    }
    if (ok) {
        void *p = mmap(nullptr, cd.size, PROT_READ | PROT_WRITE, MAP_SHARED, drm.fd, static_cast<off_t>(md.offset));
        ok = p != MAP_FAILED;
        if (ok) dst = static_cast<std::uint8_t *>(p), std::memset(dst, 0, cd.size);
    }
    if (!ok || gs_drm_set(&drm, fbc.fb_id, 0, 0, stderr) != 0) {
        std::fprintf(stderr, "[gs-fpga] DRM copy output: %s, no picture on HDMI\n", std::strerror(errno));
        if (dst) munmap(dst, cd.size);
        gs_drm_close(&drm);
        return;
    }
    std::fprintf(stderr, "[gs-fpga] DRM copy output %s mode %ux%u@%u\n", drm.path, mw, mh, drm.mode.vrefresh);
    // the center of the GS buffer at the center of the mode (as gs_drmshow)
    const std::uint32_t cols = std::min(fb_w_, mw), rows = std::min(fb_h_, mh);
    const std::uint32_t sx = ((fb_w_ - cols) / 2) & ~1u, sy = (fb_h_ - rows) / 2, dx = (mw - cols) / 2, dy = (mh - rows) / 2;
    const std::uint32_t stride = fb_w_ * GSFPGA_PIXEL_BYTES;
    for (;;) {
        int front;
        {
            std::unique_lock lock(show_mutex_);
            show_cv_.wait(lock, [this] { return show_stop_ || show_front_ >= 0; });
            if (show_stop_) break;
            front = show_front_;
            show_front_ = -1;
        }
        for (std::uint32_t y = 0; y < rows; ++y) {
            const volatile std::uint64_t *s = reinterpret_cast<const volatile std::uint64_t *>(fb_virt_[front] + (sy + y) * stride + sx * 4u);
            std::uint32_t *o = reinterpret_cast<std::uint32_t *>(dst + (dy + y) * cd.pitch) + dx;
            for (std::uint32_t x = 0; x + 1 < cols; x += 2) {
                const std::uint64_t v2 = s[x / 2];
                o[x] = static_cast<std::uint32_t>(v2), o[x + 1] = static_cast<std::uint32_t>(v2 >> 32);
            }
        }
        ++n_shown_;
    }
    munmap(dst, cd.size);
    gs_drm_close(&drm);  // the close releases the frame buffer and the dumb buffer
}

}  // namespace

std::unique_ptr<Backend> make_fpga(bool mirror) {
    auto b = std::make_unique<Fpga>(mirror);
    if (!b->open()) return nullptr;
    return b;
}

}  // namespace ps2::gs::tap
