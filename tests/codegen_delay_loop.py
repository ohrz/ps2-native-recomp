#!/usr/bin/env python3
"""Regression: the compiler runs the passes of a delay loop at once.

A delay loop is "L: addiu r, r, -1; nop ...; bne r, zero, L; nop". The compiler writes one extra line in front of the
branch: it runs all passes that the budget permits. A loop with one more instruction does not get the line.
No game data is used by this fixture.
"""
from pathlib import Path
import argparse
import shutil
import struct
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--recompiler', type=Path, default=root / 'build/tools/eerecomp')
args = parser.parse_args()
# clang only, like scripts/cxx.sh: the runtime headers use clang builtins that GCC lacks
compiler = shutil.which('clang++')
if not compiler:
    raise SystemExit('clang++ required (the runtime headers use clang builtins; GCC cannot compile them)')
code = [
    0x240207D0,  # 100000: addiu v0, zero, 2000
    0x2442FFFF,  # 100004: addiu v0, v0, -1      (delay loop)
    0x00000000,  # 100008: nop
    0x1440FFFD,  # 10000C: bne v0, zero, 100004
    0x00000000,  # 100010: nop
    0x2442FFFF,  # 100014: addiu v0, v0, -1      (not a delay loop: v1 changes too)
    0x24630001,  # 100018: addiu v1, v1, 1
    0x1440FFFD,  # 10001C: bne v0, zero, 100014
    0x00000000,  # 100020: nop
    0x0000000D,  # 100024: break
]
with tempfile.TemporaryDirectory(prefix='ps2-codegen-test-') as temp:
    work = Path(temp)
    size = 4 * len(code)
    data = bytearray(0x100 + size)
    data[:7] = b'\x7fELF\x01\x01\x01'
    struct.pack_into('<HHIIIIIHHHHHH', data, 16, 2, 8, 1, 0x100000, 52, 0, 0, 52, 32, 1, 40, 0, 0)
    struct.pack_into('<8I', data, 52, 1, 0x100, 0x100000, 0, size, size, 5, 4)
    struct.pack_into('<%dI' % len(code), data, 0x100, *code)
    (work / 'input.elf').write_bytes(data)
    (work / 'entries.txt').write_text('100000\n')
    subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                    '--out', str(work / 'generated')], check=True, capture_output=True, text=True)
    text = ''.join(p.read_text() for p in (work / 'generated').glob('unit_*.cpp'))
    count = text.count('const std::uint32_t v = c.r[2].w[0];')
    assert count == 1, f'{count} delay loops found, 1 expected'
    subprocess.run([compiler, '-std=c++20', '-fsyntax-only', '-I' + str(root / 'runtime/include'),
                    '-I' + str(work / 'generated'), *map(str, (work / 'generated').glob('*.cpp'))], check=True)
print('Delay loop regression passed')
