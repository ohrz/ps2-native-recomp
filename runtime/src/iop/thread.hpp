#pragma once
// PS2_IOP_THREAD=1 (fpga-recomp PLAN_PERFORMANCE H20): the IOP runs on its own host thread, one time slice behind the EE.
//
// At each border of an EE time slice (sync_iop and run_due_events in system.cpp) the emulation thread waits for the IOP job of
// the slice before (join), runs the EE events, and then starts the IOP job for the time from the last border to now (launch).
// The IOP job runs while the EE runs its next slice. Thus the IOP sees the EE inputs of a slice at the start of its own run of
// that slice, and the EE sees the IOP outputs at its first join after the IOP job, one slice later than without the thread.
//
// Rules that keep the result the same in each run (deterministic) and free of data races:
// - Each EE access to the state of the IOP side (SIF, IOP memory, the IOP kernel, the pads, the cards, the SPU2) calls join()
//   first. join() waits until the IOP job is complete. The EE code position of a join is the same in each run, thus the IOP
//   state that the EE sees is the same.
// - The IOP thread does not write EE memory. ee_write() keeps the write in a list, and join() applies the list on the EE thread.
// - The IOP thread does not read EE state. on_ee() stops the IOP job until the EE thread comes to its next join, which runs the
//   function there. The first join after a launch always waits for the end of the job, thus it serves all requests of the job.
// - The IOP thread does not send SIF packets to the EE (sif::pump). The packets wait in the SIF queue until the EE pumps.
// Without PS2_IOP_THREAD=1 nothing of this runs: enabled() is false, on_iop_thread() is false, and ee_write() and on_ee()
// do their work at once, as before.
#include <cstdint>
#include <functional>
#include <vector>

namespace ps2::iop::async {

// true when PS2_IOP_THREAD=1 (read one time at the start)
bool enabled();
// true on the IOP thread
bool on_iop_thread();
// EE thread: start a job that runs the IOP for ee_cycles (iop::run). Call join() before.
void launch(std::uint64_t ee_cycles);
// EE thread: run the IOP for ee_cycles on the EE thread, with the rules of the IOP thread. The result is the same as
// launch() followed directly by join(). Use it when the EE has no work (idle): then a launch only adds two handovers.
void run_inline(std::uint64_t ee_cycles);
// EE thread: wait for the IOP job, serve its requests, then apply the EE writes that wait. Quick when there is no job.
// `access` is true for a join at an EE access between two borders (for the statistics only).
void join(bool access = false);
// Write n bytes into EE memory at `at` (an offset in g_ram that the caller cut to fit). On the IOP thread the bytes go into
// the list that join() applies. On other threads: memcpy and watch_span at once. via == nullptr: no watch_span.
void ee_write(std::uint32_t at, const void *data, std::uint32_t n, const char *via);
// Run fn on the EE thread. On the IOP thread: wait until the EE thread runs it at its next join. On other threads: at once.
void on_ee(const std::function<void()> &fn);
// statistics at the end of a run (only when enabled)
void report();

}
