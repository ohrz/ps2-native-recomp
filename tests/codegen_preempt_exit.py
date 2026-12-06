#!/usr/bin/env python3
"""Regression: eerecomp --preempt-exit moves the preemption check of a back edge out of the loop of a hot function.

Without the option the back edge of the loop has "if (c.budget < 0 && preempt(c)) ...": a call that gets the Cpu, thus
the compiler loads the registers again in each pass. With the option the check leaves the hot function with a tail call
to unit_0000_pre, which calls preempt and goes back to the hot function at the entry of the label. The slow function
does not change. With --local-budget the exit gives the budget to the Cpu first.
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
    0x8C820000,  # 100000: lw v0, 0(a0)
    0x24840004,  # 100004: addiu a0, a0, 4
    0x1440FFFD,  # 100008: bne v0, zero, 100000   (back edge)
    0x00000000,  # 10000C: nop
    0x03E00008,  # 100010: jr ra
    0x00000000,  # 100014: nop
]


def translate(work, out, *options):
    result = subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                             '--hot-split', *options, '--out', str(work / out)], check=True, capture_output=True, text=True)
    text = (work / out / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth) {')
    end = text.index('slow_exit:', at)
    return result.stdout, text, text[at:end], text[text.index('static void unit_0000_slow(', end):]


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

    report, text, hot, slow = translate(work, 'split')
    assert 'preempt exit' not in report, report
    assert 'if (c.budget < 0 && preempt(c)) { c.pc = 0x00100000u | kUnwind; return; } goto L_00100000;' in hot, \
        'the hot function without the option has no check on the back edge'
    assert '_pre(' not in text, 'the output without the option has a preemption exit'

    report_x, text_x, hot_x, slow_x = translate(work, 'exit', '--preempt-exit')
    found = re.search(r'preempt exit: (\d+) back edges leave the hot function', report_x)
    assert found and int(found.group(1)) == 1, report_x
    entry = re.search(r'case (\d+)u: goto L_00100000;', hot_x)
    assert entry, 'the label of the loop has no entry in the hot function'
    exit_line = ('if (c.budget < 0) [[unlikely]] { unit_0000_pc = 0x00100000u; [[clang::musttail]] return unit_0000_pre(c, %su, depth); }'
                 ' goto L_00100000;' % entry.group(1))
    assert exit_line in hot_x, 'the back edge does not leave the hot function'
    assert 'preempt(' not in hot_x, 'the hot function still calls preempt'
    assert slow_x == slow, 'the option changed the slow function'
    assert hot_x.replace(exit_line, 'if (c.budget < 0 && preempt(c)) { c.pc = 0x00100000u | kUnwind; return; } goto L_00100000;') == hot, \
        'the option changed more than the back edge'
    helper = ('static std::uint32_t unit_0000_pc;\n'
              '[[gnu::noinline]] static void unit_0000_pre(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth) {\n'
              '    if (preempt(c)) { c.pc = unit_0000_pc | kUnwind; return; }\n'
              '    [[clang::musttail]] return unit_0000(c, entry, depth);\n'
              '}\n')
    assert helper in text_x, 'no function unit_0000_pre'

    report_b, text_b, hot_b, slow_b = translate(work, 'budget', '--local-budget', '--preempt-exit')
    assert ('if (bud < 0) [[unlikely]] { unit_0000_pc = 0x00100000u; { c.budget = bud; [[clang::musttail]] return unit_0000_pre(c, %su, depth); } }'
            % entry.group(1)) in hot_b, 'the exit with --local-budget does not give the budget to the Cpu'

    for out in ('split', 'exit', 'budget'):
        subprocess.run([compiler, '-std=c++20', '-fsyntax-only', '-Werror', '-I' + str(root / 'runtime/include'),
                        '-I' + str(work / out), *map(str, (work / out).glob('*.cpp'))], check=True)
print('Preempt exit regression passed')
