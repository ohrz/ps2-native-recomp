# IOP code compiled ahead of time

The IOP interpreter (`runtime/src/iop/cpu.cpp`) needs about 40 host cycles for each IOP instruction on a Cortex-A53. The sound driver of a game executes most of the IOP instructions in a small number of blocks. `scripts/iop_aot.py` compiles these blocks to C++ functions. The interpreter runs a function in place of the instructions of its block.

## Rules of a compiled block

- A block starts at an entry of the profile. It continues through branches that are not taken, and it stops at the first taken branch. It has a maximum of 64 instructions.
- A block does not contain a syscall, a break, an HLE call, a COP0 instruction or an unknown word. The interpreter runs these instructions.
- Each instruction does the same operation as the switch of the interpreter, in the same order. Loads and stores use the same functions (`ps2/iop_aot.hpp`).
- The interpreter runs a block only if all of these conditions are true:
  1. The entry is not a delay slot (`npc` is `pc + 4`).
  2. The budget is equal to or more than the length of the block.
  3. The words in memory are equal to the words of the profile. The block function compares them itself, 8 bytes at a time, before its first instruction. If they differ, it returns `kStale`, and the interpreter runs the instructions.
- After a load or a store that reaches hardware, the block examines the thread switch, as the interpreter does. If a switch is pending, the block stops after this instruction.

Thus a block executes the same instructions with the same budget as the interpreter. The IOP timing and the state of the machine do not change.

## Code protection

The comparison of rule 3 costs loads of the IOP memory at each run of a block. On a host with 4 KiB pages and `mprotect` (Linux, macOS) the runtime makes it rare:

- At each vblank start the runtime makes the pages with compiled blocks read-only (`aot::protect_code` in `runtime/src/iop/cpu.cpp`).
- A write into such a page, from any place (an IOP store, DMA, SIF, the EE side, another thread), stops at a fault. The handler makes the epoch of the page odd and makes the page writable. Then the write continues.
- A block that is in one page compares its words only when the epoch of its page is not the epoch of its last good comparison. With an odd epoch it compares at each run.
- A page that is written again after its protection stays writable for 2^n - 1 vblanks after the n-th write (n is a maximum of 10). Each such write costs a signal and two `mprotect` calls.
- A fault outside these pages goes to the signal handler that was there before.

`PS2_IOP_PROTECT=0` disables the protection. A program with a PGO profile of a run with the protection is slower without it.

## Procedure

1. Run the game to the part that you want to make faster. Set `PS2_IOP_DUMP=<file>`. The run uses only the interpreter. At the exit, it writes the IOP memory and the counts of the block entries.
2. Compile the blocks into the folder of the generated game code:

       python3 scripts/iop_aot.py <file> generated/<game> [--cover 0.995] [--max-len 64]

3. Build the game again. The output has the line `[iop] N compiled blocks`.

`PS2_IOP_AOT_OFF=1` disables the blocks of a build. Use it for a comparison with the same program.

The file `iop_blocks.cpp` contains code of the game. Do not put it into the repository.

## Tests

- `python3 scripts/test_iop_aot.py <libps2runtime.a>` makes random IOP programs and compiles a block at each word. Each trial runs the program from the same start state with the interpreter and with the blocks. The trials use small budgets, stores with a watch range (`g_watch_hi`, the slow path), loads from the scratchpad, a pending thread switch and a changed word of the code (a stale block). The test compares the registers, `pc`, `npc`, the budget and the memory. The runtime library must not contain WebGPU, for example a build with `-DPS2_WGPU_DIR=/nonexistent`.
- `tests/iop_protect.cpp` (build it with the same runtime library) examines the epochs, the fault of a host write, `kStale` after the write, the back-off of a page that is written again, and the signal handler from before.
- A game run with and without `PS2_IOP_AOT_OFF=1` and `--save-state <frame>:<file>` gives two states. The two files must be equal.
