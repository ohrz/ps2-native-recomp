// ----------------------------------------------------------------------------------
//  Title      : evdev input for programs without a window (fpga-recomp)
//  File       : evdev_pad.hpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: start_evdev_pad() starts one thread that reads the keyboards and game
//               controllers of /dev/input and sets pad 1 (evdev_pad.cpp). Linux only,
//               an empty function on other systems.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------
#pragma once

namespace ps2::evdev {

void start_evdev_pad();

}
