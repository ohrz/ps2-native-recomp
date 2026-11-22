// No game data: the render of the sound chip (runtime/src/iop/spu2.cpp) against a copy of the render as it was before the fast
// paths (commit a3bcf26, namespace ref below). Both get the same synthetic state: random sample RAM with valid and invalid ADPCM
// headers, loop and end flags, random voice registers (pitch up to 0xFFFF, ADSR in all phases and modes, volume sweeps on and
// off), key on and key off between the ticks, all routing masks, reverb on and off, and IRQ addresses that hit blocks. After
// each tick the test compares all fields of each voice, the end flags of the blocks, the core registers, the whole SPU2 RAM
// (rings and reverb), the output samples and the order of the IRQ hits.
// Build: ninja ps2spu2test. Run: ps2spu2test [ticks [seeds]] (prints "spu2 render: ... 0 failed"), or ps2spu2test bench [ticks]
// (the time of one tick of a typical state, before and after).
#include "iop/hw.hpp"
#include "iop/iop.hpp"
#include "iop/kernel.hpp"
#include "load_stats.hpp"
#include "ps2/os.hpp"
#include "ps2/state.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>

// The code under test: spu2.cpp in this file, in its own namespace (the runtime library has the real one), with the interrupt
// line of the test.
namespace ps2::iop::spu2_test_hw {
void raise_interrupt(unsigned line);
}
#define hw spu2_test_hw
#define spu2 spu2_new
#include "iop/spu2.cpp"
#undef spu2
#undef hw


// The render as it was before the fast paths (spu2.cpp of commit a3bcf26). The parts that the render does not use are left out.
// check_irq calls the IRQ hit of the test in place of the trace and the interrupt line.
// It is in an anonymous namespace as in spu2.cpp, thus the compiler can inline it in the same way (for the bench).
namespace ref {
namespace {
void hit(int core);

constexpr std::uint32_t kRamWords = 1u << 20;
constexpr std::uint32_t kRamMask = kRamWords - 1;
constexpr std::uint64_t kCyclesPerSample = 768;
constexpr unsigned kBatch = 32;
constexpr unsigned kInputFrames = 512;
constexpr std::uint32_t kInputBase[2] = {0x2000u, 0x2400u};
constexpr std::uint32_t kRingWords = 0x200;
static_assert(kRingWords % kBatch == 0, "a batch must not straddle the ring end");

enum Phase { kOff, kAttack, kDecay, kSustain, kRelease };

struct Envelope {
    int counter = 0;
    std::int32_t level = 0;

    void step(int rate, bool decrease, bool exponential) {
        const int shift = rate >> 2;
        int cycles = 1 << std::max(0, shift - 11);
        if (exponential && !decrease && level > 0x6000) cycles *= 4;
        if (++counter < cycles) return;
        counter = 0;
        int delta = (decrease ? -8 + (rate & 3) : 7 - (rate & 3)) << std::max(0, 11 - shift);
        if (exponential && decrease) delta = delta * level / 0x8000;
        level = std::clamp(level + delta, 0, 0x7FFF);
    }
};

struct Voice {
    std::uint16_t voll = 0, volr = 0, pitch = 0, adsr1 = 0, adsr2 = 0;
    Envelope vol[2];
    std::uint32_t ssa = 0, lsax = 0, next = 0, block[2] = {};
    bool lsax_written = false, key_on = false, end = false;
    Phase phase = kOff;
    Envelope env;
    std::int16_t buffer[56] = {};
    std::int32_t s1 = 0, s2 = 0;
    std::uint32_t position = 0;
};

struct Transfer {
    std::uint32_t madr = 0, bytes = 0;
    int channel = -1;
};

struct Core {
    Voice voices[24];
    std::uint16_t attr = 0, admas = 0;
    std::uint32_t irqa = 0x800u, tsa = 0;
    std::uint16_t mvol[2] = {0x3FFF, 0x3FFF}, bvol[2] = {0x7FFF, 0x7FFF}, avol[2] = {0x7FFF, 0x7FFF}, evol[2] = {};
    bool irq = false;
    std::int16_t input[kInputFrames][2] = {};
    unsigned input_read = 0, input_count = 0;
    std::deque<Transfer> transfers;
    std::uint16_t regs[0x200] = {};
    // reads of STATX that still say "not ready" after the core was just enabled (not part of a save state: it ends within moments)
    std::uint32_t statx_settling = 0;
};

std::vector<std::uint16_t> g_ram(kRamWords);
Core g_cores[2];
bool g_block_end[2][24][2];

bool *block_end(const Voice &v) {
    const int c = &v >= g_cores[1].voices ? 1 : 0;
    return g_block_end[c][&v - g_cores[c].voices];
}
bool g_reverb_off = false;  // PS2_SPU2_REVERB=0 leaves the reverb out (to compare with the sound from before it existed)

void check_irq(std::uint32_t address, std::uint32_t words) {
    for (Core &k : g_cores) {
        if (!(k.attr & 0x40u) || k.irq) continue;
        if (((k.irqa - address) & kRamMask) >= words) continue;
        k.irq = true;
        hit(static_cast<int>(&k - g_cores));
    }
}

void decode_block(Voice &v, std::int16_t *out) {
    static const int kFilter[5][2] = {{0, 0}, {60, 0}, {115, -52}, {98, -55}, {122, -60}};
    const std::uint32_t at = v.next & kRamMask;
    const std::uint16_t header = g_ram[at];
    const int shift = header & 0xF, filter = std::min((header >> 4) & 0xF, 4);
    const unsigned flags = header >> 8;
    for (int i = 0; i < 28; ++i) {
        const std::uint16_t word = g_ram[(at + 1 + i / 4) & kRamMask];
        std::int32_t sample = static_cast<std::int16_t>(((word >> ((i & 3) * 4)) & 0xF) << 12) >> shift;
        sample += (v.s1 * kFilter[filter][0] + v.s2 * kFilter[filter][1] + 32) >> 6;
        sample = std::clamp(sample, -32768, 32767);
        v.s2 = v.s1;
        v.s1 = sample;
        out[i] = static_cast<std::int16_t>(sample);
    }
    v.block[out == v.buffer ? 0 : 1] = at;
    block_end(v)[out == v.buffer ? 0 : 1] = (flags & 1u) != 0;
    if ((flags & 4u) && !v.lsax_written) v.lsax = at;
    v.next = (flags & 1u) ? v.lsax : ((at + 8) & kRamMask);
}

void key_on(Voice &v) {
    v.key_on = false;
    v.lsax_written = false;
    v.end = false;
    v.next = v.ssa;
    v.s1 = v.s2 = 0;
    v.position = 0;
    v.phase = kAttack;
    v.env = Envelope{};
    decode_block(v, v.buffer);
    decode_block(v, v.buffer + 28);
    check_irq(v.block[0], 8);
}

void update_envelope(Voice &v) {
    Envelope &e = v.env;
    switch (v.phase) {
    case kAttack:
        e.step((v.adsr1 >> 8) & 0x7F, false, v.adsr1 & 0x8000u);
        if (e.level >= 0x7FFF) v.phase = kDecay;
        break;
    case kDecay:
        e.step(((v.adsr1 >> 4) & 0xF) << 2, true, true);
        if (e.level <= ((v.adsr1 & 0xF) + 1) * 0x800) v.phase = kSustain;
        break;
    case kSustain:
        e.step((v.adsr2 >> 6) & 0x7F, v.adsr2 & 0x4000u, v.adsr2 & 0x8000u);
        break;
    case kRelease:
        e.step((v.adsr2 & 0x1F) << 2, true, v.adsr2 & 0x20u);
        if (e.level <= 0) v.phase = kOff;
        break;
    default:
        break;
    }
}

std::int32_t volume(std::uint16_t reg, Envelope &e) {
    if (!(reg & 0x8000u)) return static_cast<std::int16_t>(reg << 1);
    e.step(reg & 0x7F, reg & 0x2000u, reg & 0x4000u);
    return e.level;
}

std::int16_t clamp16(std::int32_t v) { return static_cast<std::int16_t>(std::clamp(v, -32768, 32767)); }

// Where one core sends what it makes (registers VMIXL/VMIXR = dry left/right, VMIXEL/VMIXER = into the reverb, one bit per voice, and
// MMIX for the mixer as a whole: bits 9 and 8 let the voices into the reverb left and right, bits 5 and 4 do the same for the sound
// that comes in by DMA (ADMA)). The reverb is only on while bit 7 of the core's attribute register is set.
struct Routing {
    std::uint32_t dry[2] = {}, wet[2] = {};
    bool input_wet[2] = {};
    bool reverb = false;
};

Routing routing(const Core &k) {
    const auto pair = [&k](std::uint32_t off) { return static_cast<std::uint32_t>(k.regs[off >> 1]) | static_cast<std::uint32_t>(k.regs[(off + 2) >> 1] & 0xFFu) << 16; };
    const std::uint16_t mmix = k.regs[0x198 >> 1];
    Routing r;
    r.reverb = (k.attr & 0x80u) != 0 && !g_reverb_off;
    r.dry[0] = pair(0x188);
    r.dry[1] = pair(0x190);
    if (r.reverb) {
        r.wet[0] = (mmix & 0x200u) ? pair(0x18C) : 0;
        r.wet[1] = (mmix & 0x100u) ? pair(0x194) : 0;
        r.input_wet[0] = (mmix & 0x20u) != 0;
        r.input_wet[1] = (mmix & 0x10u) != 0;
    }
    return r;
}

void render_voice(Voice &v, unsigned voice, const Routing &route, std::int32_t (*dry)[2], std::int32_t (*wet)[2], std::int16_t *raw) {
    if (v.key_on) key_on(v);
    const std::uint32_t bit = 1u << voice;
    const std::uint32_t step = std::min<std::uint32_t>(v.pitch, 0x3FFFu);
    const bool sweep_l = v.voll & 0x8000u, sweep_r = v.volr & 0x8000u;
    const std::int32_t fixed_l = static_cast<std::int16_t>(v.voll << 1), fixed_r = static_cast<std::int16_t>(v.volr << 1);
    std::uint32_t position = v.position;
    for (unsigned n = 0; n < kBatch; ++n) {
        if (v.phase == kOff) break;
        const std::uint32_t index = position >> 12, frac = position & 0xFFFu;
        const std::int32_t sample = (v.buffer[index] * static_cast<std::int32_t>(0x1000 - frac) + v.buffer[index + 1] * static_cast<std::int32_t>(frac)) >> 12;
        position += step;
        while ((position >> 12) >= 28) {
            position -= 28u << 12;
            std::memmove(v.buffer, v.buffer + 28, 28 * sizeof(std::int16_t));
            if (block_end(v)[0]) {
                v.end = true;
                if (!((g_ram[v.block[0] & kRamMask] >> 8) & 2u)) {
                    v.phase = kRelease;
                    v.env.level = 0;
                }
            }
            v.block[0] = v.block[1];
            block_end(v)[0] = block_end(v)[1];
            v.position = position;
            check_irq(v.block[0], 8);
            decode_block(v, v.buffer + 28);
        }
        update_envelope(v);
        const std::int32_t out = sample * v.env.level >> 15;
        if (raw) raw[n] = clamp16(out);
        // the volume sweeps step once per sample whatever the voice is sent to
        const std::int32_t l = out * (sweep_l ? volume(v.voll, v.vol[0]) : fixed_l) >> 15;
        const std::int32_t r = out * (sweep_r ? volume(v.volr, v.vol[1]) : fixed_r) >> 15;
        if (route.dry[0] & bit) dry[n][0] += l;
        if (route.dry[1] & bit) dry[n][1] += r;
        if (route.wet[0] & bit) wet[n][0] += l;
        if (route.wet[1] & bit) wet[n][1] += r;
    }
    v.position = position;
}

// The input frames (ADMA) of one tick: the tick takes them out of the ring of the core before the render (TickInput), the
// render reads the copy. Thus feed_input can fill the ring for the next tick while the render runs.
struct TickInput {
    unsigned count = 0;
    unsigned slot[kBatch] = {};
    std::int16_t frame[kBatch][2] = {};
};

void render_input(int core, const TickInput &in, unsigned n, const Routing &route, std::int32_t *dry, std::int32_t *wet, std::int16_t &raw_l, std::int16_t &raw_r) {
    const Core &k = g_cores[core];
    if (n >= in.count) return;
    check_irq(kInputBase[core] + in.slot[n], 1);
    raw_l = in.frame[n][0];
    raw_r = in.frame[n][1];
    const std::int32_t l = in.frame[n][0] * static_cast<std::int16_t>(k.bvol[0]) >> 15, r = in.frame[n][1] * static_cast<std::int16_t>(k.bvol[1]) >> 15;
    dry[0] += l;
    dry[1] += r;
    if (route.input_wet[0]) wet[0] += l;
    if (route.input_wet[1]) wet[1] += r;
}

std::int32_t master(std::uint16_t reg) { return reg & 0x8000u ? 0x7FFF : static_cast<std::int16_t>(reg << 1); }

// The reverb. The chip's reverb is the one of the first PlayStation's sound chip, written about in the public PlayStation hardware
// documentation (nocash's psx-spx, "SPU Reverb"): a short ring of memory (from ESA to the end given by EEA), two same-side and two
// cross-side reflections with a damping filter, four early echoes (combs) and two all-pass filters, once for the left and once for the
// right side. This version runs one step for every two output samples (24000 steps a second; the register values of the game are
// those of the first chip, counted in 16-bit words) and reads the sum of everything sent to it (the wet side of the mixer). Where
// each register sits (the 22 addresses from 0x2E4, the 10 volumes in the master block from 0x10) is read from what libsd writes:
// the values of its "Studio Large" preset (dAPF1 0x38C = 0xE3 * 4, volumes 6F60 4FA8 BCE0 4510 BEF0 A680 5680 52C0 8000 8000, which sit
// in the master block at 0x14 to 0x26 of each core; 0x10 and 0x12 are two more words nobody here uses).
// The master block from 0x10 on is kept in the unused end of the core's register array (0x3E0 on), so a saved state needs nothing new
// (a state saved before this existed has no volumes in it: its reverb stays silent until the game sets the reverb again).
enum { kRevAddress = 0x2E4, kRevVolume = 0x3E4 };
enum { kApf1Size, kApf2Size, kSameLDst, kSameRDst, kComb1L, kComb1R, kComb2L, kComb2R, kSameLSrc, kSameRSrc, kDiffLDst, kDiffRDst, kComb3L, kComb3R,
       kComb4L, kComb4R, kDiffLSrc, kDiffRSrc, kApf1LDst, kApf1RDst, kApf2LDst, kApf2RDst };
enum { kVolIir, kVolComb1, kVolComb2, kVolComb3, kVolComb4, kVolWall, kVolApf1, kVolApf2, kVolInL, kVolInR };

std::int32_t mul15(std::int32_t sample, std::uint16_t volume) { return sample * static_cast<std::int16_t>(volume) >> 15; }

// The 'out' of 32 samples for the 32 samples of the wet side 'in'. step_base counts the reverb steps from the start of the run.
void run_reverb(Core &k, std::uint64_t step_base, const std::int32_t (*in)[2], std::int32_t (*out)[2], std::int32_t (&last)[2]) {
    const auto reg32 = [&k](std::uint32_t off) { return static_cast<std::uint32_t>(k.regs[off >> 1]) << 16 | k.regs[(off + 2) >> 1]; };
    const std::uint32_t start = reg32(0x2E0) & kRamMask, end = ((static_cast<std::uint32_t>(k.regs[0x33C >> 1]) << 16) | 0xFFFFu) & kRamMask;
    const std::uint64_t size = end >= start ? end - start + 1u : 0u;
    if (size < 64) {
        for (unsigned n = 0; n < kBatch; ++n) out[n][0] = out[n][1] = 0;
        return;
    }
    std::uint32_t address[22];
    for (unsigned i = 0; i < 22; ++i) address[i] = reg32(kRevAddress + i * 4);
    const std::uint16_t *vol = &k.regs[kRevVolume >> 1];
    for (unsigned t = 0; t < kBatch / 2; ++t) {
        const std::uint64_t at = (step_base + t) % size;
        // a cell of the ring, 'offset' words away from where this step is (a step further on, the same cell is one nearer to the writer)
        const auto cell = [&](std::uint32_t offset, int adjust = 0) -> std::uint16_t & { return g_ram[start + (at + offset + size + adjust) % size]; };
        const std::int32_t in_l = mul15((in[t * 2][0] + in[t * 2 + 1][0]) / 2, vol[kVolInL]), in_r = mul15((in[t * 2][1] + in[t * 2 + 1][1]) / 2, vol[kVolInR]);
        const auto reflect = [&](std::int32_t input, std::uint32_t source, std::uint32_t target) {
            const std::int32_t before = static_cast<std::int16_t>(cell(target, -1));
            const std::int32_t sum = input + mul15(static_cast<std::int16_t>(cell(source)), vol[kVolWall]) - before;
            cell(target) = static_cast<std::uint16_t>(clamp16(mul15(sum, vol[kVolIir]) + before));
        };
        reflect(in_l, address[kSameLSrc], address[kSameLDst]);
        reflect(in_r, address[kSameRSrc], address[kSameRDst]);
        reflect(in_l, address[kDiffRSrc], address[kDiffLDst]);
        reflect(in_r, address[kDiffLSrc], address[kDiffRDst]);
        const auto side = [&](unsigned c1, unsigned c2, unsigned c3, unsigned c4, unsigned apf1, unsigned apf2) {
            std::int32_t o = mul15(static_cast<std::int16_t>(cell(address[c1])), vol[kVolComb1]) + mul15(static_cast<std::int16_t>(cell(address[c2])), vol[kVolComb2]) +
                             mul15(static_cast<std::int16_t>(cell(address[c3])), vol[kVolComb3]) + mul15(static_cast<std::int16_t>(cell(address[c4])), vol[kVolComb4]);
            o = clamp16(o);
            const std::uint32_t back1 = address[kApf1Size], back2 = address[kApf2Size];
            const std::int32_t d1 = static_cast<std::int16_t>(cell(address[apf1] + size - back1 % size));
            o = clamp16(o - mul15(d1, vol[kVolApf1]));
            cell(address[apf1]) = static_cast<std::uint16_t>(o);
            o = clamp16(mul15(o, vol[kVolApf1]) + d1);
            const std::int32_t d2 = static_cast<std::int16_t>(cell(address[apf2] + size - back2 % size));
            o = clamp16(o - mul15(d2, vol[kVolApf2]));
            cell(address[apf2]) = static_cast<std::uint16_t>(o);
            return clamp16(mul15(o, vol[kVolApf2]) + d2);
        };
        const std::int32_t left = side(kComb1L, kComb2L, kComb3L, kComb4L, kApf1LDst, kApf2LDst);
        const std::int32_t right = side(kComb1R, kComb2R, kComb3R, kComb4R, kApf1RDst, kApf2RDst);
        // two output samples for one step: halfway from the last step's result, then the new one
        out[t * 2][0] = (last[0] + left) / 2;
        out[t * 2][1] = (last[1] + right) / 2;
        out[t * 2 + 1][0] = left;
        out[t * 2 + 1][1] = right;
        last[0] = left;
        last[1] = right;
    }
}

// Each core streams every sample into fixed rings in SPU RAM, per core c at c*0x800: input L/R (core 1's input is core 0's
// output), voice 1, voice 3; at 0x1000+c*0x800: dry L/R, wet L/R. Those writes trip IRQA, and some games (Burnout 3:
// IRQA 0x400) use that as their audio clock. One range check per ring per batch keeps it cheap.
void write_rings(int core, const std::int16_t (*rings)[kBatch], std::uint64_t next_tick) {
    const auto pos = static_cast<std::uint32_t>(next_tick / (kBatch * kCyclesPerSample) % (kRingWords / kBatch) * kBatch);
    for (std::uint32_t r = 0; r < 8; ++r) {
        const std::uint32_t at = (r < 4 ? 0u : 0x1000u) + core * 0x800u + (r & 3u) * kRingWords + pos;
        for (unsigned n = 0; n < kBatch; ++n) g_ram[at + n] = static_cast<std::uint16_t>(rings[r][n]);
        check_irq(at, kBatch);
    }
}

// The work of one tick that does not need the tick time: the voices, the input frames, the reverb, the rings in the SPU2
// RAM and the output samples.
struct TickJob {
    std::uint64_t next_tick = 0;
    TickInput input[2];
    std::vector<std::pair<std::uint32_t, std::uint16_t>> ram;  // deferred writes of feed_input (worker only)
    std::int16_t out[kBatch * 2] = {};
};

void render_tick(TickJob &job) {
    std::int32_t sum[2][kBatch][2] = {}, wet[2][kBatch][2] = {}, echo[2][kBatch][2] = {};
    std::int16_t rings[2][8][kBatch] = {};
    static std::int32_t last_echo[2][2] = {};
    static const bool count = std::getenv("PS2_SPU2_COUNT") != nullptr;
    static std::uint64_t ticks = 0, active = 0, phases[5] = {};
    for (int c = 0; c < 2; ++c) {
        const Routing route = routing(g_cores[c]);
        for (int i = 0; i < 24; ++i) {
            Voice &v = g_cores[c].voices[i];
            if (!v.key_on && v.phase == kOff) continue;
            if (count) {
                ++active;
                ++phases[v.phase];
            }
            render_voice(v, static_cast<unsigned>(i), route, sum[c], wet[c], i == 1 ? rings[c][2] : i == 3 ? rings[c][3] : nullptr);
        }
        for (unsigned n = 0; n < kBatch; ++n) {
            rings[c][4][n] = clamp16(sum[c][n][0]);
            rings[c][5][n] = clamp16(sum[c][n][1]);
        }
        std::int16_t unused[2];
        for (unsigned n = 0; n < kBatch; ++n)
            render_input(c, job.input[c], n, route, sum[c][n], wet[c][n], c ? unused[0] : rings[0][0][n], c ? unused[1] : rings[0][1][n]);
        if (route.reverb) {
            run_reverb(g_cores[c], job.next_tick / (2 * kCyclesPerSample), wet[c], echo[c], last_echo[c]);
            for (unsigned n = 0; n < kBatch; ++n) {
                rings[c][6][n] = clamp16(wet[c][n][0]);
                rings[c][7][n] = clamp16(wet[c][n][1]);
                sum[c][n][0] += echo[c][n][0] * master(g_cores[c].evol[0]) >> 15;
                sum[c][n][1] += echo[c][n][1] * master(g_cores[c].evol[1]) >> 15;
            }
        }
    }
    for (unsigned n = 0; n < kBatch; ++n) {
        std::int32_t mix[2] = {};
        for (int c = 0; c < 2; ++c) {
            const std::int32_t l = sum[c][n][0] * master(g_cores[c].mvol[0]) >> 15, r = sum[c][n][1] * master(g_cores[c].mvol[1]) >> 15;
            if (!c) {
                rings[1][0][n] = clamp16(l);
                rings[1][1][n] = clamp16(r);
            }
            mix[0] += l;
            mix[1] += r;
        }
        job.out[n * 2] = clamp16(mix[0]);
        job.out[n * 2 + 1] = clamp16(mix[1]);
    }
    write_rings(0, rings[0], job.next_tick);
    write_rings(1, rings[1], job.next_tick);
    if (count && ++ticks % 15000 == 0)
        std::fprintf(stderr, "[spu2] %.1f voices per batch (attack %.1f decay %.1f sustain %.1f release %.1f)\n", static_cast<double>(active) / ticks,
                     static_cast<double>(phases[1]) / ticks, static_cast<double>(phases[2]) / ticks, static_cast<double>(phases[3]) / ticks, static_cast<double>(phases[4]) / ticks);
    for (const auto &[at, value] : job.ram) g_ram[at] = value;
}}
}

namespace now = ps2::iop::spu2_new;

namespace {

// The IRQ hits of each side in their order (the core of each hit). With clear_on_hit the test clears the flag of the core after
// each hit, thus every check_irq call that hits the address is in the list, not only the first one.
struct Hits {
    std::vector<int> list;
    bool seen[2] = {};
};
Hits g_hits_new, g_hits_ref;
bool g_clear_on_hit = false;

}

void ps2::iop::spu2_test_hw::raise_interrupt(unsigned line) {
    if (line != 9) std::fprintf(stderr, "FAIL: interrupt line %u\n", line);
    for (int c = 0; c < 2; ++c) {
        if (!now::g_cores[c].irq || g_hits_new.seen[c]) continue;
        g_hits_new.list.push_back(c);
        g_hits_new.seen[c] = true;
        if (g_clear_on_hit) now::g_cores[c].irq = g_hits_new.seen[c] = false;
        return;
    }
    std::fprintf(stderr, "FAIL: an interrupt without a new IRQ flag\n");
}

namespace ref {
namespace {
void hit(int c) {
    g_hits_ref.list.push_back(c);
    g_hits_ref.seen[c] = true;
    if (g_clear_on_hit) g_cores[c].irq = g_hits_ref.seen[c] = false;
}
}
}

namespace {

constexpr std::uint32_t kWords = 1u << 20;

int failed = 0;

struct Rng {
    std::mt19937_64 gen;
    explicit Rng(std::uint64_t seed) : gen(seed) {}
    std::uint32_t u32() { return static_cast<std::uint32_t>(gen()); }
    std::uint32_t below(std::uint32_t n) { return n ? u32() % n : 0; }
    bool chance(unsigned percent) { return below(100) < percent; }
};

// A block header: shift, filter (5 to 15 are invalid, the chip uses 4) and the flags (bit 0 end, bit 1 loop, bit 2 loop start)
std::uint16_t header(Rng &r) {
    const unsigned shift = r.chance(80) ? r.below(13) : r.below(16), filter = r.chance(85) ? r.below(5) : r.below(16);
    unsigned flags = 0;
    if (r.chance(8)) flags |= 1u;
    if (r.chance(50)) flags |= 2u;
    if (r.chance(8)) flags |= 4u;
    if (r.chance(3)) flags |= r.below(256);
    return static_cast<std::uint16_t>(shift | filter << 4 | flags << 8);
}

std::uint32_t block_address(Rng &r) { return r.chance(95) ? (0x3000u + r.below(0x8000)) * 8u : r.u32(); }

std::uint16_t pitch(Rng &r) {
    switch (r.below(6)) {
    case 0: case 1: return 0x1000;
    case 2: return static_cast<std::uint16_t>(r.below(0x4000));
    case 3: return static_cast<std::uint16_t>(0x0400 + r.below(0x2000));
    case 4: return static_cast<std::uint16_t>(r.below(0x10000));
    default: return static_cast<std::uint16_t>(r.chance(50) ? 0 : 0x3FFF + r.below(3));
    }
}

std::uint16_t adsr1(Rng &r) { return r.chance(40) ? static_cast<std::uint16_t>(r.below(0x10000)) : static_cast<std::uint16_t>((r.below(0x20) << 8) | (r.below(16) << 4) | r.below(16) | (r.chance(50) ? 0x8000u : 0u)); }
std::uint16_t adsr2(Rng &r) {
    if (r.chance(40)) return static_cast<std::uint16_t>(r.below(0x10000));
    // the usual: a slow or no change in the sustain phase, a fast release
    const unsigned sustain = r.chance(50) ? 0x7Fu : 0x40u + r.below(0x40);
    return static_cast<std::uint16_t>(r.below(4) << 14 | sustain << 6 | (r.chance(50) ? 0x20u : 0u) | r.below(0x20));
}

std::uint16_t voice_volume(Rng &r) {
    if (r.chance(75)) return static_cast<std::uint16_t>(r.below(0x8000));
    return static_cast<std::uint16_t>(0x8000u | r.below(0x8000));
}

std::int32_t level(Rng &r) {
    if (r.chance(3)) return static_cast<std::int16_t>(r.u32());  // ENVX written with bit 15 set
    if (r.chance(10)) return r.chance(50) ? 0 : 0x7FFF;
    return static_cast<std::int32_t>(r.below(0x8000));
}

int counter(Rng &r) { return r.chance(70) ? static_cast<int>(r.below(4)) : static_cast<int>(r.below(1u << 23)); }

// a level at the end of the decay phase (its sustain level), one below or one above
template <class Voice> std::int32_t edge_level(const Voice &v, Rng &r) {
    return std::min<std::int32_t>(0x7FFF, static_cast<std::int32_t>(((v.adsr1 & 0xF) + 1) * 0x800 + r.below(3)) - 1);
}

template <class Voice> void random_voice(Voice &v, Rng &r, const std::vector<std::uint16_t> &ram, bool *ends) {
    v.voll = voice_volume(r);
    v.volr = voice_volume(r);
    v.pitch = pitch(r);
    v.adsr1 = adsr1(r);
    v.adsr2 = adsr2(r);
    for (auto &e : v.vol) {
        e.counter = counter(r);
        e.level = level(r);
    }
    v.ssa = block_address(r);
    v.lsax = block_address(r);
    v.next = block_address(r);
    v.block[0] = block_address(r);
    v.block[1] = block_address(r);
    for (int i = 0; i < 2; ++i) ends[i] = (ram[v.block[i] & (kWords - 1)] >> 8) & 1u;
    v.lsax_written = r.chance(30);
    v.key_on = r.chance(30);
    v.end = r.chance(20);
    v.phase = static_cast<decltype(v.phase)>(r.below(5));
    v.env.counter = counter(r);
    v.env.level = level(r);
    if (r.chance(30)) v.env.level = edge_level(v, r);
    for (auto &s : v.buffer) s = static_cast<std::int16_t>(r.u32());
    v.s1 = static_cast<std::int16_t>(r.u32());
    v.s2 = static_cast<std::int16_t>(r.u32());
    v.position = r.below(28u << 12);
}

void reg32(std::uint16_t *regs, std::uint32_t off, std::uint32_t value) {
    regs[off >> 1] = static_cast<std::uint16_t>(value >> 16);
    regs[(off + 2) >> 1] = static_cast<std::uint16_t>(value);
}

template <class Core> void random_reverb(Core &k, Rng &r) {
    const std::uint32_t start = r.chance(90) ? 0xE0000u + r.below(0x10000) : r.u32();
    reg32(k.regs, 0x2E0, start);
    k.regs[0x33C >> 1] = static_cast<std::uint16_t>(r.chance(90) ? 0xF : r.below(0x10000));
    for (unsigned i = 0; i < 22; ++i) reg32(k.regs, 0x2E4 + i * 4, r.chance(90) ? r.below(0x10000) : r.u32());
    for (unsigned i = 0; i < 10; ++i) k.regs[(0x3E4 >> 1) + i] = static_cast<std::uint16_t>(r.u32());
}

template <class Core> void random_routing(Core &k, Rng &r) {
    for (std::uint32_t off : {0x188u, 0x18Cu, 0x190u, 0x194u}) {
        const std::uint32_t mask = r.chance(30) ? 0xFFFFFFu : r.chance(20) ? 0u : r.u32();
        k.regs[off >> 1] = static_cast<std::uint16_t>(mask);
        k.regs[(off + 2) >> 1] = static_cast<std::uint16_t>(mask >> 16);  // bits 8 to 15 must not count
    }
    k.regs[0x198 >> 1] = static_cast<std::uint16_t>(r.u32());
}

std::uint16_t master_volume(Rng &r) { return static_cast<std::uint16_t>(r.chance(20) ? 0x8000u | r.below(0x8000) : r.below(0x10000)); }

template <class Core> void random_core(Core &k, Rng &r, const std::vector<std::uint16_t> &ram, bool (*ends)[2]) {
    for (int i = 0; i < 24; ++i) random_voice(k.voices[i], r, ram, ends[i]);
    k.attr = static_cast<std::uint16_t>(0x8000u | (r.chance(70) ? 0x80u : 0u) | (r.chance(60) ? 0x40u : 0u));
    k.irqa = block_address(r) & (kWords - 1);
    k.irq = false;
    random_routing(k, r);
    random_reverb(k, r);
    for (int s = 0; s < 2; ++s) {
        k.mvol[s] = master_volume(r);
        k.bvol[s] = master_volume(r);
        k.evol[s] = master_volume(r);
    }
}

template <class Core> void random_state(Core (&cores)[2], std::vector<std::uint16_t> &ram, bool (&ends)[2][24][2], Rng &r) {
    for (std::uint32_t b = 0; b < kWords; b += 8) {
        ram[b] = header(r);
        for (std::uint32_t i = 1; i < 8; ++i) ram[b + i] = static_cast<std::uint16_t>(r.u32());
    }
    for (int c = 0; c < 2; ++c) {
        cores[c] = Core{};
        random_core(cores[c], r, ram, ends[c]);
    }
}

// What the game does between two ticks (the effects of write_voice, key and write_core)
template <class Core> void mutate(Core (&cores)[2], std::vector<std::uint16_t> &ram, bool (&ends)[2][24][2], Rng &r) {
    for (int c = 0; c < 2; ++c) {
        Core &k = cores[c];
        if (r.chance(10)) {  // key on
            const unsigned n = 1 + r.below(3);
            for (unsigned i = 0; i < n; ++i) {
                auto &v = k.voices[r.below(24)];
                v.key_on = true;
                if (r.chance(50)) v.ssa = block_address(r);
            }
        }
        if (r.chance(8)) {  // key off
            const unsigned n = 1 + r.below(3);
            for (unsigned i = 0; i < n; ++i) {
                auto &v = k.voices[r.below(24)];
                if (v.key_on) v.key_on = false;
                else if (v.phase != decltype(v.phase){}) v.phase = static_cast<decltype(v.phase)>(4);
            }
        }
        if (r.chance(10)) {  // a voice register
            auto &v = k.voices[r.below(24)];
            switch (r.below(7)) {
            case 0: v.pitch = pitch(r); break;
            case 1: v.adsr1 = adsr1(r); break;
            case 2: v.adsr2 = adsr2(r); break;
            case 3: v.env.level = r.chance(30) ? edge_level(v, r) : static_cast<std::int16_t>(r.chance(70) ? r.below(0x8000) : r.u32()); break;
            case 4:
            case 5: {
                const std::uint16_t value = voice_volume(r);
                auto &reg = r.chance(50) ? v.voll : v.volr;
                reg = value;
                if (!(value & 0x8000u)) (&reg == &v.voll ? v.vol[0] : v.vol[1]).level = static_cast<std::int16_t>(value << 1);
                break;
            }
            default:
                if (r.chance(50)) {
                    v.lsax = block_address(r) & (kWords - 1);
                    v.lsax_written = true;
                } else v.next = block_address(r) & (kWords - 1);
                break;
            }
        }
        if (r.chance(5)) random_routing(k, r);
        if (r.chance(3)) k.attr = static_cast<std::uint16_t>(k.attr ^ (r.chance(50) ? 0x80u : 0x40u));
        if (r.chance(3)) random_reverb(k, r);
        if (r.chance(4)) {
            k.mvol[r.below(2)] = master_volume(r);
            k.evol[r.below(2)] = master_volume(r);
            k.bvol[r.below(2)] = master_volume(r);
        }
        if (r.chance(25)) {  // an IRQ address that the voices or the rings reach
            const auto &v = k.voices[r.below(24)];
            switch (r.below(5)) {
            case 0: k.irqa = v.block[0] & (kWords - 1); break;
            case 1: k.irqa = v.block[1] & (kWords - 1); break;
            case 2: k.irqa = v.next & (kWords - 1); break;
            case 3: k.irqa = r.below(0x2800); break;
            default: k.irqa = r.below(kWords); break;
            }
        }
        if (r.chance(30)) k.irq = false;
    }
    if (r.chance(5)) {  // new sample data
        const std::uint32_t b = (0x3000u + r.below(0x8000)) * 8u;
        ram[b] = header(r);
        for (std::uint32_t i = 1; i < 8; ++i) ram[b + i] = static_cast<std::uint16_t>(r.u32());
    }
    (void)ends;
}

template <class Job> void random_input(Job &job, Rng &r, std::uint64_t next_tick) {
    job.next_tick = next_tick;
    for (int c = 0; c < 2; ++c) {
        auto &in = job.input[c];
        in.count = r.chance(50) ? 0 : r.chance(50) ? 32 : r.below(33);
        for (unsigned n = 0; n < 32; ++n) {
            in.slot[n] = r.below(512);
            in.frame[n][0] = static_cast<std::int16_t>(r.u32());
            in.frame[n][1] = static_cast<std::int16_t>(r.u32());
        }
    }
}

std::string where;
bool same_flag = true;
template <class T> void expect(const T &a, const T &b, const char *what, int index = -1) {
    if (a == b || !same_flag) return;
    same_flag = false;
    std::fprintf(stderr, "FAIL: %s %s", where.c_str(), what);
    if (index >= 0) std::fprintf(stderr, "[%d]", index);
    std::fprintf(stderr, ": %lld (new) %lld (reference)\n", static_cast<long long>(a), static_cast<long long>(b));
}

template <class A, class B> void compare_voice(const A &a, const B &b) {
    expect(a.voll, b.voll, "voll");
    expect(a.volr, b.volr, "volr");
    expect(a.pitch, b.pitch, "pitch");
    expect(a.adsr1, b.adsr1, "adsr1");
    expect(a.adsr2, b.adsr2, "adsr2");
    for (int i = 0; i < 2; ++i) {
        expect(a.vol[i].counter, b.vol[i].counter, "vol.counter", i);
        expect(a.vol[i].level, b.vol[i].level, "vol.level", i);
    }
    expect(a.ssa, b.ssa, "ssa");
    expect(a.lsax, b.lsax, "lsax");
    expect(a.next, b.next, "next");
    expect(a.block[0], b.block[0], "block", 0);
    expect(a.block[1], b.block[1], "block", 1);
    expect(a.lsax_written, b.lsax_written, "lsax_written");
    expect(a.key_on, b.key_on, "key_on");
    expect(a.end, b.end, "end");
    expect(static_cast<int>(a.phase), static_cast<int>(b.phase), "phase");
    expect(a.env.counter, b.env.counter, "env.counter");
    expect(a.env.level, b.env.level, "env.level");
    for (int i = 0; i < 56; ++i) expect(a.buffer[i], b.buffer[i], "buffer", i);
    expect(a.s1, b.s1, "s1");
    expect(a.s2, b.s2, "s2");
    expect(a.position, b.position, "position");
}

bool compare_all(const now::TickJob &job_new, const ref::TickJob &job_ref) {
    same_flag = true;
    const std::string base = where;
    for (int c = 0; c < 2 && same_flag; ++c) {
        const auto &a = now::g_cores[c];
        const auto &b = ref::g_cores[c];
        for (int i = 0; i < 24 && same_flag; ++i) {
            where = base + " core " + std::to_string(c) + " voice " + std::to_string(i);
            compare_voice(a.voices[i], b.voices[i]);
            expect(now::g_block_end[c][i][0], ref::g_block_end[c][i][0], "block end", 0);
            expect(now::g_block_end[c][i][1], ref::g_block_end[c][i][1], "block end", 1);
        }
        where = base + " core " + std::to_string(c);
        expect(a.irq, b.irq, "irq");
        expect(a.attr, b.attr, "attr");
        expect(a.irqa, b.irqa, "irqa");
    }
    where = base;
    for (unsigned n = 0; n < 64 && same_flag; ++n) expect(job_new.out[n], job_ref.out[n], "out", static_cast<int>(n));
    expect(g_hits_new.list.size(), g_hits_ref.list.size(), "number of IRQ hits");
    for (std::size_t i = 0; i < g_hits_new.list.size() && same_flag; ++i) expect(g_hits_new.list[i], g_hits_ref.list[i], "IRQ hit", static_cast<int>(i));
    if (same_flag && std::memcmp(now::g_ram.data(), ref::g_ram.data(), kWords * 2) != 0) {
        for (std::uint32_t i = 0; i < kWords; ++i)
            if (now::g_ram[i] != ref::g_ram[i]) {
                expect(now::g_ram[i], ref::g_ram[i], "SPU2 RAM", static_cast<int>(i));
                break;
            }
    }
    where = base;
    return same_flag;
}

void start_hits() {
    for (int c = 0; c < 2; ++c) {
        g_hits_new.seen[c] = now::g_cores[c].irq;
        g_hits_ref.seen[c] = ref::g_cores[c].irq;
    }
    g_hits_new.list.clear();
    g_hits_ref.list.clear();
}

std::uint64_t g_ticks = 0, g_samples = 0, g_hit_count = 0;

void run_seed(std::uint64_t seed, unsigned ticks) {
    Rng setup(seed), setup_ref(seed);
    random_state(now::g_cores, now::g_ram, now::g_block_end, setup);
    random_state(ref::g_cores, ref::g_ram, ref::g_block_end, setup_ref);
    static now::TickJob job_new;
    static ref::TickJob job_ref;
    Rng events(seed * 7919 + 1);
    std::uint64_t next_tick = 0;
    g_clear_on_hit = seed & 1;
    for (unsigned t = 0; t < ticks; ++t) {
        Rng events_ref = events;
        mutate(now::g_cores, now::g_ram, now::g_block_end, events);
        mutate(ref::g_cores, ref::g_ram, ref::g_block_end, events_ref);
        if (t % 4096 == 4095) {  // a new start now and then: all voices new
            Rng again(seed + t), again_ref(seed + t);
            for (int c = 0; c < 2; ++c) {
                random_core(now::g_cores[c], again, now::g_ram, now::g_block_end[c]);
                random_core(ref::g_cores[c], again_ref, ref::g_ram, ref::g_block_end[c]);
            }
        }
        Rng input_ref = events;
        random_input(job_new, events, next_tick);
        random_input(job_ref, input_ref, next_tick);
        start_hits();
        now::render_tick(job_new);
        ref::render_tick(job_ref);
        where = "seed " + std::to_string(seed) + " tick " + std::to_string(t);
        ++g_ticks;
        for (const auto &k : ref::g_cores)
            for (const auto &v : k.voices) g_samples += v.phase != ref::kOff;
        g_hit_count += g_hits_ref.list.size();
        if (!compare_all(job_new, job_ref)) {
            ++failed;
            return;
        }
        next_tick += 32 * 768;
    }
}

// The typical state of a game: 48 voices, 30 of them in the sustain phase with fixed volumes, 4 with volume sweeps, the
// others off. Long sounds that loop. Reverb on core 0.
template <class Core> void typical_state(Core (&cores)[2], std::vector<std::uint16_t> &ram, bool (&ends)[2][24][2]) {
    Rng r(12345);
    for (std::uint32_t b = 0; b < kWords; b += 8) {
        ram[b] = static_cast<std::uint16_t>(r.below(12) | r.below(5) << 4 | 0x200);
        for (std::uint32_t i = 1; i < 8; ++i) ram[b + i] = static_cast<std::uint16_t>(r.u32());
    }
    for (int c = 0; c < 2; ++c) {
        Core &k = cores[c];
        k = Core{};
        k.attr = static_cast<std::uint16_t>(c == 0 ? 0x8080 : 0x8000);
        reg32(k.regs, 0x188, 0xFFFFFF);
        reg32(k.regs, 0x190, 0xFFFFFF);
        reg32(k.regs, 0x18C, 0x00FFFF);
        reg32(k.regs, 0x194, 0x00FFFF);
        k.regs[0x198 >> 1] = 0x0FF0;
        random_reverb(k, r);
        reg32(k.regs, 0x2E0, 0xE0000);
        k.regs[0x33C >> 1] = 0xF;
        for (int i = 0; i < 24; ++i) {
            auto &v = k.voices[i];
            const int index = c * 24 + i;
            if (index >= 34) continue;
            // a sample of 64 blocks that loops back to its start
            const std::uint32_t ssa = 0x10000u + static_cast<std::uint32_t>(index) * 64 * 8;
            ram[ssa] = static_cast<std::uint16_t>((ram[ssa] & 0xFF) | 0x600);
            ram[ssa + 63 * 8] = static_cast<std::uint16_t>((ram[ssa + 63 * 8] & 0xFF) | 0x300);
            v.ssa = ssa;
            v.pitch = static_cast<std::uint16_t>(index % 3 == 0 ? 0x1000 : 0x0800 + r.below(0x1800));
            v.adsr1 = 0x000F;  // fast attack and decay, sustain level 0xF
            v.adsr2 = static_cast<std::uint16_t>(index % 2 ? 0x1FC0 | 0x0A : 0xD7C0 | 0x0A);  // sustain: no change, or a slow exponential decrease
            v.voll = static_cast<std::uint16_t>(0x1000 + r.below(0x2000));
            v.volr = static_cast<std::uint16_t>(0x1000 + r.below(0x2000));
            if (index >= 30) {
                v.voll = 0xC07F - 0x20;  // an exponential increase
                v.volr = 0x8000 | 0x2000 | 0x50;  // a linear decrease
            }
            v.key_on = true;
        }
    }
    std::memset(ends, 0, sizeof ends);
}

template <class Job, class Render> double time_ticks(Job &job, Render render, unsigned ticks) {
    job.next_tick = 0;
    for (unsigned t = 0; t < 64; ++t, job.next_tick += 32 * 768) render(job);  // to the sustain phase
    const auto t0 = std::chrono::steady_clock::now();
    for (unsigned t = 0; t < ticks; ++t, job.next_tick += 32 * 768) render(job);
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / ticks;
}

// which: "ref" or "new" runs one side only, once (for a count of instructions with an emulator), else both sides five times
int bench(unsigned ticks, const std::string &which) {
    static now::TickJob job_new;
    static ref::TickJob job_ref;
    double best_new = 1e9, best_ref = 1e9;
    for (int round = 0; round < (which.empty() ? 5 : 1); ++round) {
        if (which != "new") {
            typical_state(ref::g_cores, ref::g_ram, ref::g_block_end);
            best_ref = std::min(best_ref, time_ticks(job_ref, [](ref::TickJob &j) { ref::render_tick(j); }, ticks));
        }
        if (which != "ref") {
            typical_state(now::g_cores, now::g_ram, now::g_block_end);
            best_new = std::min(best_new, time_ticks(job_new, [](now::TickJob &j) { now::render_tick(j); }, ticks));
        }
    }
    int active = 0, sustain = 0;
    for (const auto &k : now::g_cores)
        for (const auto &v : k.voices) {
            active += v.phase != now::kOff;
            sustain += v.phase == now::kSustain;
        }
    std::printf("spu2 render bench: %d voices on (%d in sustain), %u ticks: reference %.2f us/tick, new %.2f us/tick, %.2fx\n", active, sustain, ticks, best_ref,
                best_new, best_ref / best_new);
    return 0;
}

}

int main(int argc, char **argv) {
    if (argc > 1 && std::string(argv[1]) == "bench") return bench(argc > 2 ? static_cast<unsigned>(std::atoi(argv[2])) : 20000, argc > 3 ? argv[3] : "");
    const unsigned ticks = argc > 1 ? static_cast<unsigned>(std::atoi(argv[1])) : 20000;
    const unsigned seeds = argc > 2 ? static_cast<unsigned>(std::atoi(argv[2])) : 6;
    for (unsigned s = 1; s <= seeds; ++s) run_seed(s, ticks);
    std::printf("spu2 render: %llu ticks, %llu voice batches, %llu IRQ hits compared, %d failed\n", static_cast<unsigned long long>(g_ticks),
                static_cast<unsigned long long>(g_samples), static_cast<unsigned long long>(g_hit_count), failed);
    return failed ? 1 : 0;
}
