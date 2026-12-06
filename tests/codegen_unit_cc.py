#!/usr/bin/env python3
"""Regression: eerecomp --unit-cc puts the macro PS2_UNIT_CC on each unit function (also _slow, _pre and the leaf functions).

The program of tests/codegen_leaf_functions.py is translated with --hot-split --local-budget --preempt-exit
--leaf-functions 40 and --unit-cc. Each function head of the unit and of units.hpp must have the macro. The units must
compile with the default clang++ (the macro is empty). With a clang++ of version 19 or later (--cc19, or PS2_CLANG19 in
the environment) the units must also compile with PS2_PRESERVE_NONE (the calling convention preserve_none), and the
units without the option must not compile with it. Without such a compiler that part is NOT RUN. No game data is used by this fixture.
"""
from pathlib import Path
import argparse
import os
import re
import shutil
import struct
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--recompiler', type=Path, default=root / 'build/tools/eerecomp')
parser.add_argument('--cc19', default=os.environ.get('PS2_CLANG19', ''))
args = parser.parse_args()
compiler = shutil.which('clang++')
if not compiler:
    raise SystemExit('clang++ required (the runtime headers use clang builtins; GCC cannot compile them)')
code = [
    0x27BDFFF0,  # 100000: addiu sp, sp, -16
    0xAFBF0000,  # 100004: sw ra, 0(sp)
    0x0C04000A,  # 100008: jal 100028 (the leaf)
    0x00000000,  # 10000C: nop
    0x0C04000D,  # 100010: jal 100034 (the function with a loop)
    0x00000000,  # 100014: nop
    0x8FBF0000,  # 100018: lw ra, 0(sp)
    0x03E00008,  # 10001C: jr ra
    0x27BD0010,  # 100020: addiu sp, sp, 16
    0x00000000,  # 100024: nop
    0x8C820000,  # 100028: lw v0, 0(a0)
    0x03E00008,  # 10002C: jr ra
    0x24420001,  # 100030: addiu v0, v0, 1
    0x2484FFFF,  # 100034: addiu a0, a0, -1
    0x1480FFFE,  # 100038: bne a0, zero, 100034
    0x00000000,  # 10003C: nop
    0x03E00008,  # 100040: jr ra
    0x00000000,  # 100044: nop
]




def translate(work, out, *options):
    subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                    '--hot-split', '--local-budget', '--preempt-exit', '--leaf-functions', '40', *options, '--out', str(work / out)],
                   check=True, capture_output=True, text=True)
    return (work / out / 'unit_0000.cpp').read_text(), (work / out / 'units.hpp').read_text()


def compile_units(cxx, out, *defines):
    subprocess.run([cxx, '-std=c++20', '-fsyntax-only', '-Werror', '-Wno-unused-label', *defines, '-I' + str(root / 'runtime/include'),
                    '-I' + str(out), *map(str, out.glob('*.cpp'))], check=True)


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

    base, base_header = translate(work, 'base')
    assert 'PS2_UNIT_CC' not in base + base_header, 'PS2_UNIT_CC without the option'
    unit, header = translate(work, 'cc', '--unit-cc')
    heads = re.findall(r'^[^ /\n][^\n]*\bvoid unit_0000\w*\(PS2_NE [^\n]*$', unit + '\n' + header, re.M)
    names = {re.search(r'void (unit_0000\w*)\(', h).group(1) for h in heads}
    assert {'unit_0000', 'unit_0000_slow'} <= names and any(re.fullmatch(r'unit_0000_l\d+', n) for n in names), f'heads {names}'
    missing = [h for h in heads if 'PS2_UNIT_CC void ' not in h]
    assert not missing, f'heads without PS2_UNIT_CC: {missing}'
    # the same text as without the option, apart from the macro
    assert unit.replace('PS2_UNIT_CC ', '') == base and header.replace('PS2_UNIT_CC ', '') == base_header, 'more than the macro changed'

    compile_units(compiler, work / 'cc')
    if args.cc19:
        compile_units(args.cc19, work / 'cc', '-DPS2_PRESERVE_NONE')
        # units without the option and a runtime with preserve_none: the compiler must refuse the mix (UnitFn, musttail)
        mixed = subprocess.run([args.cc19, '-std=c++20', '-fsyntax-only', '-DPS2_PRESERVE_NONE', '-I' + str(root / 'runtime/include'),
                                '-I' + str(work / 'base'), *map(str, (work / 'base').glob('*.cpp'))], capture_output=True, text=True)
        assert mixed.returncode != 0, 'units without --unit-cc compile with PS2_PRESERVE_NONE'
        print('preserve_none compile: PASS')
    else:
        print('preserve_none compile: NOT RUN (no clang++ 19 or later, give --cc19 or PS2_CLANG19)')
print('Unit calling convention regression passed')
