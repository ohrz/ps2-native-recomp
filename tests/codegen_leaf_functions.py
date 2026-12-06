#!/usr/bin/env python3
"""Regression: eerecomp --leaf-functions gives a small leaf function its own host function, and the direct calls go to it.

The program calls two functions: a leaf (a load and a return through ra) and a function with a loop. With the option
the leaf gets the function unit_0000_l<entry> with the prototype of the unit function. The two calls of the main function
(hot and slow) go to it, and its guard leaves to the slow function of the unit. The function with the loop keeps the
call of the unit function. Without the option nothing changes. No game data is used by this fixture.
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
                    '--hot-split', '--local-budget', *options, '--out', str(work / out)], check=True, capture_output=True, text=True)
    return (work / out / 'unit_0000.cpp').read_text(), (work / out / 'units.hpp').read_text()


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
    assert not re.search(r'unit_0000_l\d+', base + base_header), 'a leaf function without the option'
    calls = re.findall(r'unit_0000\(c, (\d+)u, depth \+ 1u\)', base)
    assert len(calls) == 4 and len(set(calls)) == 2, f'4 direct calls of 2 entries expected, found {calls}'

    leaf, header = translate(work, 'leaf', '--leaf-functions', '40')
    functions = re.findall(r'^void (unit_0000_l(\d+))\(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth\) \{$', leaf, re.M)
    assert len(functions) == 1, f'one leaf function expected, found {functions}'
    name, entry = functions[0]
    body = leaf[leaf.index(f'void {name}('):]
    body = body[:body.index('\n}\n')]
    assert 'L_00100028:' in body, 'the leaf function is not the function at 100028'
    assert 'PS2_HOT(' in body and 'c.r[31].w[0]' in body, 'the leaf function has no guard or no return through ra'
    assert f'[[clang::musttail]] return unit_0000_slow(c, entry, depth);' in body, 'a guard of the leaf does not go to the slow function'
    assert leaf.count(f'{name}(c, 0u, depth + 1u)') == 2, 'the hot and the slow call of the leaf do not go to the leaf function'
    other = [c for c in set(calls) if c != entry]
    assert len(other) == 1 and leaf.count(f'unit_0000(c, {other[0]}u, depth + 1u)') == 2, 'the call of the function with the loop changed'
    assert f'void {name}(PS2_NE ps2::Cpu &c, std::uint32_t entry, std::uint32_t depth);' in header, 'no declaration of the leaf function'
    assert leaf.count('case ' + entry + 'u: goto L_00100028;') == 1, 'the unit function lost the entry of the leaf'

    for out in ('base', 'leaf'):
        subprocess.run([compiler, '-std=c++20', '-fsyntax-only', '-Werror', '-Wno-unused-label', '-I' + str(root / 'runtime/include'),
                        '-I' + str(work / out), *map(str, (work / out).glob('*.cpp'))], check=True)
print('Leaf functions regression passed')
