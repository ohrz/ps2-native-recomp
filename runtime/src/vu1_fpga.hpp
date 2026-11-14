// ----------------------------------------------------------------------------------
//  Title      : VU1 in the FPGA: the VIF1 work as commands in the GIF stream
//  File       : vu1_fpga.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-12
// ----------------------------------------------------------------------------------
//  Description: PS2_VU1_FPGA=1: VU1 is in the FPGA (vu1_port.vhd of fpga-recomp). The VIF1 does not
//               write the memories of VU1 and does not run a program. It sends commands to the
//               GS backend, in the order of the GIF data:
//                 CODE  an MPG upload (pairs of the micro memory)
//                 DATA  an UNPACK (quadwords, with the write cycle, the skip and the lane mask)
//                 RUN   MSCAL, MSCALF, MSCNT and the start from the EE (pc, TOP, ITOP)
//               A command is a GIF tag with FLG = 2 (IMAGE), the value kMagic in the bits 47 .. 16
//               and NLOOP quadwords of payload. The FPGA takes it out of the stream. The XGKICK
//               packets (PATH1) then come from the FPGA, not from the CPU.
//               PS2_VU1_FPGA=model: a model of the FPGA unit on the CPU executes the commands
//               (the interpreter or the compiled programs run on a memory that only the commands
//               change). Use it to check the commands on a PC: the pictures must be the same as
//               without the variable.
//               sync: a DATA command after FLUSH, FLUSHE or FLUSHA (until the next RUN) has the bit 121 of the tag
//               (bit 57 of the high word). The unit (DOVL of vu1_port.vhd) then writes only after the end of the program.
//               A DATA command without the bit can write while the program runs, as VIF1 UNPACK on the PS2.
//               Limit: a direct write of the EE into the memories of VU1 (0x11008000,
//               0x1100C000) does not go to the FPGA. The model has the same limit.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

#include <cstdint>

namespace ps2::vu1fpga {

constexpr std::uint32_t kMagic = 0x56553143u;  // "VU1C"

bool enabled();
// The data memory as the VIF1 sees it (16 KiB). An UNPACK writes here. The memory of the unit is not on the CPU.
std::uint8_t *view();
// MPG: count pairs from the pair index first (the data is in g_vu1_code).
void code(std::uint32_t first, std::uint32_t count);
// UNPACK: num quadwords from the qword addr. After each wl quadwords the address goes forward by skip more. Bit 4 * row + lane
// of wmask = 1: the write changes that lane (row = the number of the quadword in its cycle, a maximum of 3). The data is in view().
void data(std::uint32_t addr, std::uint32_t num, std::uint32_t wl, std::uint32_t skip, std::uint32_t wmask);
// FLUSH, FLUSHE, FLUSHA of VIF1: the next DATA commands wait for the end of the program (until the next RUN).
void flush();
// Start of a program at the byte address pc, or after the last program (cont, MSCNT).
void run(std::uint32_t pc, std::uint32_t top, std::uint32_t itop, bool cont);
// Start from the EE (ctc2 to CMSAR1): TOP and ITOP keep the values of the last start.
void start(std::uint32_t pc);
// After a saved state was loaded: the micro memory and the data memory of the state go to the unit as CODE and DATA commands.
// The registers of VU1 (VF, VI, flags) do not go to the unit.
void resync();
void stats();

}
