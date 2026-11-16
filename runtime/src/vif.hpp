#pragma once

#include <cstdint>

namespace ps2::state {
class Stream;
}

namespace ps2::vif {

void state(ps2::state::Stream &s);

void reset();
void reset_vu_side();
// The ITOP VU0 sees (XITOP): the one VIF0 latched at its last MSCAL. VU0 has its own, apart from VU1's TOP and ITOP.
std::uint32_t itop(int unit);
void stats();
void transfer(int unit, const std::uint8_t *data, std::uint32_t qwc);
void transfer_words(int unit, const std::uint32_t *words, std::uint32_t count);
// The emulation thread collects the VIF1 words of a DMA in one message to the vector unit thread. This sends it.
void publish();
// True while a DMA of VIF1 runs (dmac.cpp, PublishVif1): the source data in the EE memory does not change until publish(), thus
// the copy into the ring can run on the copy thread (PS2_VIF_COPY=1, gs::queue::Ring::start_copier).
extern bool g_dma_stable;
bool stalled(int unit);
std::uint32_t read(int unit, std::uint32_t reg);
void write(int unit, std::uint32_t reg, std::uint32_t value);
// The vector unit thread applies the results of the VIF thread (PS2_VIF_THREAD=1, gs::queue kVuData, kVuCode, kVuRun).
void apply_data(std::uint32_t arg0, std::uint32_t arg1, const std::uint8_t *qwords);
void apply_code(std::uint32_t address, std::uint32_t count, const std::uint8_t *pairs);
void apply_run(std::uint32_t arg0, std::uint32_t arg1);

}
