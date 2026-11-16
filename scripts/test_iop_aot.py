#!/usr/bin/env python3
"""Random IOP programs: the blocks of scripts/iop_aot.py against the interpreter (no game data, docs/iop-aot.md).

    test_iop_aot.py RUNTIME_LIB [--programs 6] [--trials 3000] [--seed 1]

RUNTIME_LIB is a libps2runtime.a of this tree (for example build/runtime-native-<key>/libps2runtime.a). CXX selects the
compiler (default clang++). For each program the script writes a memory image and a dump with an entry at each word, compiles
the blocks with iop_aot.py, links them with tests/iop_aot.cpp and runs the trials. Exit code 1 if a trial fails.
"""

import argparse
import os
import random
import shlex
import struct
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAM = 2 << 20
CODE = 0x00010000
WORDS = 512
DATA = 0x00080000
DEST = list(range(1, 27)) + [30]   # r27 (scratchpad base), r28 and r29 (data bases) and r31 (code address) keep their values


def program(rng):
    def dest():
        return 0 if rng.random() < 0.03 else rng.choice(DEST)

    def src():
        return rng.randrange(32)

    def rel(pc):
        t = CODE + 4 * rng.randrange(WORDS)
        return ((t - (pc + 4)) >> 2) & 0xFFFF

    def r_type(f, rs=0, rt=0, rd=0, sa=0):
        return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | f

    def i_type(op, rs, rt, imm):
        return (op << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF)

    words = []
    for i in range(WORDS):
        pc = CODE + 4 * i
        k = rng.random()
        if k < 0.30:
            f = rng.choice([0x00, 0x02, 0x03, 0x04, 0x06, 0x07, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2A, 0x2B])
            w = r_type(f, src(), src(), dest(), rng.randrange(32))
        elif k < 0.36:
            f = rng.choice([0x10, 0x12, 0x11, 0x13, 0x18, 0x19, 0x1A, 0x1B, 0x0F])
            w = r_type(f, src(), src(), dest() if f in (0x10, 0x12) else 0)
        elif k < 0.54:
            op = rng.choice([0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F])
            imm = rng.choice([0, 1, 2, 3, 7, 8, 9, 0x7FFF, 0x8000, 0xFFFF]) if rng.random() < 0.5 else rng.randrange(0x10000)
            w = i_type(op, src() if op != 0x0F else 0, dest(), imm)
        elif k < 0.68:
            op = rng.choice([0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26])
            if rng.random() < 0.15:
                w = i_type(op, 27, dest(), rng.randrange(0x400))      # scratchpad: the slow path of a load
            else:
                w = i_type(op, rng.choice([28, 29]), dest(), rng.randrange(-0x800, 0x800))
        elif k < 0.78:
            op = rng.choice([0x28, 0x29, 0x2A, 0x2B, 0x2E])
            w = i_type(op, rng.choice([28, 29]), src(), rng.randrange(-0x800, 0x800))
        elif k < 0.95:
            b = rng.random()
            if b < 0.45:
                w = i_type(rng.choice([0x04, 0x05, 0x06, 0x07]), src(), src(), rel(pc))
            elif b < 0.65:
                w = i_type(0x01, src(), rng.choice([0x00, 0x01, 0x10, 0x11, rng.randrange(32)]), rel(pc))
            elif b < 0.85:
                t = CODE + 4 * rng.randrange(WORDS)
                w = (rng.choice([0x02, 0x03]) << 26) | ((t >> 2) & 0x03FFFFFF)
            elif b < 0.93:
                w = r_type(0x08, 31)
            else:
                w = r_type(0x09, 31, 0, rng.choice([31] + DEST))
        elif k < 0.97:
            w = 0x40000000 | (dest() << 16) | (12 << 11)     # MFC0 status: the interpreter runs it (a stop of the blocks)
        else:
            w = rng.choice([0x00000000, 0xBC000000 | (28 << 21)])  # NOP, CACHE
        words.append(w & 0xFFFFFFFF)
    return words


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('runtime')
    ap.add_argument('--programs', type=int, default=6)
    ap.add_argument('--trials', type=int, default=3000)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    cxx = shlex.split(os.environ.get('CXX', 'clang++'))
    failed = 0
    with tempfile.TemporaryDirectory() as tmp:
        for p in range(a.programs):
            rng = random.Random(a.seed * 1000 + p)
            ram = bytearray(rng.randbytes(RAM))
            # after the program: pairs of J CODE and a NOP, for a run past the end and a return address after the last word
            pad = [(0x02 << 26) | (CODE >> 2), 0] * 8
            for i, w in enumerate(program(rng) + pad):
                struct.pack_into('<I', ram, CODE + 4 * i, w)
            image = os.path.join(tmp, 'ram.bin')
            open(image, 'wb').write(ram)
            dump = os.path.join(tmp, 'iop.dump')
            with open(dump, 'wb') as f:
                f.write(struct.pack('<III', 0x44504F49, RAM, WORDS))
                f.write(ram)
                for i in range(WORDS):
                    f.write(struct.pack('<QQ', CODE + 4 * i, 1))
            subprocess.run([sys.executable, os.path.join(ROOT, 'scripts', 'iop_aot.py'), dump, tmp, '--cover', '1.0'],
                           check=True, stdout=subprocess.DEVNULL)
            exe = os.path.join(tmp, 'ps2iopaottest')
            subprocess.run(cxx + ['-O1', '-std=gnu++20', '-Wno-tautological-compare', '-I', os.path.join(ROOT, 'runtime', 'src'), '-I', os.path.join(ROOT, 'runtime', 'include'),
                                  os.path.join(ROOT, 'tests', 'iop_aot.cpp'), os.path.join(tmp, 'iop_blocks.cpp'), a.runtime,
                                  '-lpthread', '-ldl', '-o', exe], check=True)
            r = subprocess.run([exe, image, hex(CODE), str(WORDS), hex(DATA), str(a.trials), str(a.seed * 1000 + p)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            fails = [ln for ln in r.stderr.splitlines() if ln.startswith('FAIL') or ln.startswith('  r')]
            print(f'program {p}: {r.stdout.strip()}')
            for ln in fails[:20]:
                print(ln)
            failed += r.returncode != 0
    print(f'test_iop_aot: {a.programs} programs, {failed} failed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
