#!/usr/bin/env python3
"""Regression: eerecomp --long-groups keeps integer lines in a group of VU0 macro operations (one FPCR mode switch).

Two macro operations with an FPU move (mtc1) and a guest load between them. Without the option the move ends the group:
each operation sets the mode itself. With the option one group (vu::fpcr_on) holds the two operations in the _rz form,
the move and the load with PS2_HOT_RZ (the old FPCR before the exit). The slow function does not change.
No game data is used by this fixture.
"""
from pathlib import Path
import argparse
import re
import shutil
import struct
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--recompiler', type=Path, default=root / 'build/tools/eerecomp')
args = parser.parse_args()
compiler = shutil.which('clang++')
if not compiler:
    raise SystemExit('clang++ required (the runtime headers use clang builtins; GCC cannot compile them)')
code = [
    0x4BE208E8,  # 100000: vadd.xyzw vf3, vf1, vf2
    0x44840800,  # 100004: mtc1 a0, f1
    0x8C850000,  # 100008: lw a1, 0(a0)
    0x4BE2192A,  # 10000C: vmul.xyzw vf4, vf3, vf2
    0x03E00008,  # 100010: jr ra
    0x00000000,  # 100014: nop
]


def translate(work, out, *options):
    result = subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                             '--hot-split', '--defer-high', *options, '--out', str(work / out)], check=True, capture_output=True, text=True)
    text = (work / out / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth) {')
    end = text.index('slow_exit:', at)
    return text, text[at:end], text[text.index('static void unit_0000_slow(', end):]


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

    text, hot, slow = translate(work, 'base')
    assert 'fpcr_on' not in hot, 'without the option the move between the operations does not end the group'
    assert re.search(r'^    vu::add\(c\.vu0, ', hot, re.M) and re.search(r'^    vu::mul\(c\.vu0, ', hot, re.M), \
        'without the option each operation does not set the mode itself'

    text_l, hot_l, slow_l = translate(work, 'long', '--long-groups')
    assert hot_l.count('vu::fpcr_on()') == 1 and hot_l.count('vu::fpcr_off(fpcr_old)') == 1, 'no single group with the option'
    group = hot_l[hot_l.index('vu::fpcr_on()'):hot_l.index('vu::fpcr_off(fpcr_old)')]
    for part in ('vu::add_rz(c.vu0, ', 'c.f[1] = c.r[4].w[0];', 'PS2_HOT_RZ(', 'vu::mul_rz(c.vu0, '):
        assert part in group, 'the group does not have ' + part
    assert 'PS2_HOT(' not in group, 'an access in the group has no restore of the FPCR'
    assert '_rzd(' not in group, 'a segment with a Mid line in it uses the deferred form'
    assert slow_l == slow, 'the option changed the slow function'

    for out in ('base', 'long'):
        subprocess.run([compiler, '-std=c++20', '-fsyntax-only', '-Werror', '-I' + str(root / 'runtime/include'),
                        '-I' + str(work / out), *map(str, (work / out).glob('*.cpp'))], check=True)
print('Long groups regression passed')
