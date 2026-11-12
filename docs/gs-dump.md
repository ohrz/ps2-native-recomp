# GS dump (PS2_GS_DUMP)

A GS dump is the input stream of the GS of one run: GIF transfers, reads of GS memory, resets and vertical blanks.
The dump has no EE code, no IOP code and no game files. A replay gives the same pictures as the run.
The dump format is for tests of other GS backends, for example a GS in an FPGA (fpga-recomp, PLAN M5).

## Write and replay a dump

1. Run a game with the environment value `PS2_GS_DUMP`:

       PS2_GS=cpu PS2_GS_DUMP=game.gsd build/native-<game>/ps2run --disc <disc> --game-dir games/<game> \
           --frames 600 --frames-dir shots --frame-at 15

2. Build the replay program (no game is necessary):

       ninja -C <build directory> ps2gsreplay

3. Replay the dump with the same picture options:

       ps2gsreplay game.gsd --frames-dir replay --frame-at 15

4. Compare the files `shots/frame_*.ppm` and `replay/frame_*.ppm`. They must be the same.

`ps2gsreplay` uses the CPU GS, also in a build with WebGPU, if `PS2_GS` is not set. `PS2_GS_DUMP` has no effect in a
replay. To write the stream again, use `--redump FILE` (a file that is not the input).

## Interface

`runtime/src/gs/tap.hpp` defines `ps2::gs::tap::Backend`. The runtime sends the stream to the attached backend
before its own GS uses the data. The dump writer is one backend. A GS in an FPGA can be the next backend.

| Event | Where the runtime sends it |
|---|---|
| GIF data of path 1, 2 or 3 | `gif::render` (render side, the order of the GS) |
| Read of GS memory (TRXDIR 1) | `gs::render_read_image` |
| Reset (GS, CSR soft reset, GIF) | `gs::render_reset`, `gs::soft_reset`, `gif::render_reset` |
| Vertical blank with the display registers | `gs::vblank`. With the render thread, the message `kVblank` carries the values |

Optional events: a backend with `wants_registers()` true also gets `reg(reg, value)` for each GS register write after
the GIF unpack and `image(data, qwords)` for the data of an IMAGE transfer. PACKED data comes as the register value of
the GS: RGBAQ with the Q of the last ST, UV, XYZF2 or XYZF3 (ADC), FOG. The runtime then uses its slower PACKED path.
These events are the reference for a GIF unpack in hardware. They are not in the dump file.

The model for this interface is `GSInterface` of paraLLEl-GS (LGPL-3.0, read only, no code copied).

## File format (version 1)

All numbers are little endian. The file starts with a header of 16 bytes:

| Offset | Size | Content |
|---|---|---|
| 0 | 8 | `FRGSDUMP` |
| 8 | 4 | Version (1) |
| 12 | 4 | Flags (0) |

Records follow the header. Each record has a header of 8 bytes and a payload:

| Offset | Size | Content |
|---|---|---|
| 0 | 1 | Type |
| 1 | 1 | Argument |
| 2 | 2 | Zero |
| 4 | 4 | Length of the payload in bytes |
| 8 | Length | Payload |

| Type | Name | Argument | Payload |
|---|---|---|---|
| 1 | GIF | Path (1, 2 or 3) | GIF data, a multiple of 16 bytes |
| 2 | READ | 0 | Number of quadwords (32 bits) |
| 3 | RESET | 0 GS, 1 soft (CSR), 2 GIF | None |
| 4 | VSYNC | 0 | 64 bytes: frame (64 bits), PMODE, SMODE2, DISPFB1, DISPFB2, DISPLAY1, DISPLAY2 (64 bits each), mode of SetGsCrt (32 bits), PAL (32 bits) |
| 5 | STATE LOADED | 0 | None. Dumps of earlier versions: the run loaded a saved state here. A replay stops with an error |

A reader steps over a record with an unknown type. The length gives the start of the next record.
A reader refuses a record with a wrong length for its type and a length past the end of the file.
The runtime calls `fflush` at each VSYNC record. Thus a dump of a run that stops is complete up to the last VSYNC record.
If the file ends inside a record, `ps2gsreplay` gives a warning and replays the records before it.

## Limits

- To save a state does not change the dump. To load a state (`--load-state`, quick load) writes a GIF record of PATH3
  with the loaded state: GS memory as one IMAGE transfer (PSMCT32, 1024 x 1024 pixels at block 0) and a packet with the
  registers. Thus a dump of a run that starts with `--load-state` is complete, and a replay gives the pictures of the run.
- The state record does not have the CLUT buffer and an open GIF tag or vertex queue of the state. The CLUT buffer comes
  back with the next CLUT load.
- The pictures of the replay are byte for byte the same as the pictures of `ps2run --frames-dir` without the render
  thread. With the render thread (window, `PS2_THREADS`), the live picture reads the SetGsCrt mode and the PAL flag
  when it is drawn, but the dump has the values of the vertical blank. The last frame before the end of a run can also
  be missing in the dump.
- The format is not the `.gs` format of PCSX2. The events are the same (transfer, vertical blank, registers),
  thus a converter is possible.
