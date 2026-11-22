#!/usr/bin/env python3
"""Regression: eerecomp --hot-split makes a hot function and a slow function for each unit.

The hot function has a guard at each memory access and no call of a slow path. It leaves with a tail call to the slow
function, which starts again at the access. Without the option the output does not change.
With --guard-groups, the accesses of a straight sequence that have the same base register get one guard.
With --group-base, the other accesses of a group use the 64-bit host address of the group (tests/hot_group_base.py
runs these guards).
With --local-budget, the hot function keeps the budget in a local variable and gives it to the Cpu at each exit and call.
With --hot-inline, the VU0 macro operations and the FPU operations of the listed hot segments get PS2_HOT_INLINE.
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
# clang only, like scripts/cxx.sh: the runtime headers use clang builtins that GCC lacks
compiler = shutil.which('clang++')
if not compiler:
    raise SystemExit('clang++ required (the runtime headers use clang builtins; GCC cannot compile them)')
code = [
    0x8C820000,  # 100000: lw v0, 0(a0)
    0xAC820004,  # 100004: sw v0, 4(a0)
    0x80830008,  # 100008: lb v1, 8(a0)
    0xA0830009,  # 10000C: sb v1, 9(a0)
    0x9485000A,  # 100010: lhu a1, 10(a0)
    0xA485000C,  # 100014: sh a1, 12(a0)
    0xDC860010,  # 100018: ld a2, 16(a0)
    0xFC860018,  # 10001C: sd a2, 24(a0)
    0x78870020,  # 100020: lq a3, 32(a0)
    0x7C870030,  # 100024: sq a3, 48(a0)
    0x88880043,  # 100028: lwl t0, 67(a0)
    0x98880040,  # 10002C: lwr t0, 64(a0)
    0xA8880047,  # 100030: swl t0, 71(a0)
    0xB8880044,  # 100034: swr t0, 68(a0)
    0x6889004F,  # 100038: ldl t1, 79(a0)
    0x6C890048,  # 10003C: ldr t1, 72(a0)
    0xB0890057,  # 100040: sdl t1, 87(a0)
    0xB4890050,  # 100044: sdr t1, 80(a0)
    0x10400002,  # 100048: beq v0, zero, 100054
    0xAC820058,  # 10004C: sw v0, 88(a0)        (store in a delay slot)
    0x8C82005C,  # 100050: lw v0, 92(a0)
    0x0C040019,  # 100054: jal 100064
    0xAC820060,  # 100058: sw v0, 96(a0)        (store in the delay slot of a call)
    0x03E00008,  # 10005C: jr ra
    0x8C820064,  # 100060: lw v0, 100(a0)       (load in the delay slot of a return)
    0x03E00008,  # 100064: jr ra
    0x00000000,  # 100068: nop
    0x46020800,  # 10006C: add.s f0, f1, f2
    0x460208C2,  # 100070: mul.s f3, f1, f2
    0x4BE31068,  # 100074: vadd.xyzw vf1, vf2, vf3
    0x4BE2092A,  # 100078: vmul.xyzw vf4, vf1, vf2
    0x03E00008,  # 10007C: jr ra
    0x00000000,  # 100080: nop
]
ACCESS = r'\b(ld8|ld16|ld32|ld64|ld128|st8|st16|st32|st64|st128|lwl|lwr|ldl|ldr|swl|swr|sdl|sdr)\('


def translate(work, out, *options):
    result = subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                             *options, '--out', str(work / out)], check=True, capture_output=True, text=True)
    return result.stdout


with tempfile.TemporaryDirectory(prefix='ps2-codegen-test-') as temp:
    work = Path(temp)
    size = 4 * len(code)
    data = bytearray(0x100 + size)
    data[:7] = b'\x7fELF\x01\x01\x01'
    struct.pack_into('<HHIIIIIHHHHHH', data, 16, 2, 8, 1, 0x100000, 52, 0, 0, 52, 32, 1, 40, 0, 0)
    struct.pack_into('<8I', data, 52, 1, 0x100, 0x100000, 0, size, size, 5, 4)
    struct.pack_into('<%dI' % len(code), data, 0x100, *code)
    (work / 'input.elf').write_bytes(data)
    (work / 'entries.txt').write_text('100000\n100064\n10006C\n')
    plain = translate(work, 'plain')
    assert 'hot split' not in plain, plain
    plain_text = (work / 'plain' / 'unit_0000.cpp').read_text()
    assert 'PS2_HOT' not in plain_text and '_slow' not in plain_text, 'the output without the option has parts of the split'
    accesses = len(re.findall(ACCESS, plain_text))
    assert accesses == 22, f'{accesses} accesses in the plain unit, 22 expected'

    report = translate(work, 'split', '--hot-split')
    found = re.search(r'hot split: (\d+) accesses with a guard, (\d+) lines that leave the hot function', report)
    assert found, report
    guards, exits = int(found.group(1)), int(found.group(2))
    text = (work / 'split' / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
    end = text.index('slow_exit:', at)
    hot, slow = text[at:end], text[text.index('static void unit_0000_slow(', end):]
    assert guards + exits == accesses, f'{guards} guards and {exits} exits for {accesses} accesses'
    assert exits == 0, f'{exits} lines leave the hot function'
    assert hot.count('PS2_HOT') == guards, f'{hot.count("PS2_HOT")} guards in the hot function, {guards} in the report'
    assert not re.search(ACCESS, hot), 'the hot function has an access with a slow path'
    assert len(re.findall(ACCESS, slow)) == accesses, 'the slow function does not have all accesses'
    assert 'PS2_HOT' not in slow, 'the slow function has a guard'
    for number in range(1, guards + 1):
        assert f', {number}u)' in hot and f'case {number}u: goto S_{number};' in slow, f'access {number} has no slow entry'
    assert '[[clang::musttail]] return unit_0000_slow(c, entry, depth);' in text, 'no tail call to the slow function'
    # one guard for a group of accesses: the accesses through a0 from 100000 to the delay slot of the branch at 100048
    report = translate(work, 'groups', '--hot-split', '--guard-groups')
    found = re.search(r'guard groups: (\d+) accesses without an own guard', report)
    assert found, report
    grouped = int(found.group(1))
    text = (work / 'groups' / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
    end = text.index('slow_exit:', at)
    hot_groups, slow_groups = text[at:end], text[text.index('static void unit_0000_slow(', end):]
    assert grouped == 10, f'{grouped} accesses in groups, 10 expected'
    assert len(re.findall(r'PS2_HOT(_ST)?_N\(', hot_groups)) == grouped, 'the report and the hot function do not agree'
    assert len(re.findall(r'PS2_HOT(_ST)?_G\(', hot_groups)) == 1, 'one group expected'
    # the range of the group: 0(a0) to the last byte of the store at 88(a0)
    assert 'hld32(PS2_HOT_G((c.r[4].w[0]), 0u, 91u, 1u))' in hot_groups, 'the first access does not have the range of the group'
    assert hot_groups.count('PS2_HOT') == guards, 'the group pass changed the number of the accesses'
    assert slow_groups == slow, 'the group pass changed the slow function'
    # the base form of the group: the same group, the other accesses use the variable ps2_gb4 and a constant
    report = translate(work, 'base', '--hot-split', '--guard-groups', '--group-base')
    found = re.search(r'group base: (\d+) accesses with the 64-bit address of the group', report)
    assert found and int(found.group(1)) == grouped, report
    text = (work / 'base' / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
    end = text.index('slow_exit:', at)
    hot_base, slow_base = text[at:end], text[text.index('static void unit_0000_slow(', end):]
    assert slow_base == slow, 'the base form changed the slow function'
    assert '\n    std::uintptr_t ps2_gb4 = 0;\n' in hot_base, 'the hot function does not declare the variable of the group'
    assert 'hld32(PS2_HOT_GB((c.r[4].w[0]), 0u, 91u, 1u, ps2_gb4, (c.r[4].w[0]), ps2_gb4))' in hot_base, 'the first access of the group'
    assert len(re.findall(r'PS2_HOT(_ST)?_NB\(', hot_base)) == grouped, 'the other accesses of the group'
    assert 'hld128(PS2_HOT_NB(((ps2_gb4 & ps2::kHotLine) + 32u), ' in hot_base, 'the aligned access at 32(a0)'
    assert hot_base.count('PS2_HOT') == guards, 'the base form changed the number of the accesses'
    assert 'ps2_gb' not in (work / 'groups' / 'unit_0000.cpp').read_text(), 'the groups without --group-base changed'
    # the budget in a local variable of the hot function: the Cpu gets it before each return and each call with the Cpu
    report = translate(work, 'budget', '--hot-split', '--guard-groups', '--local-budget')
    found = re.search(r'local budget: (\d+) hot functions, (\d+) calls with a copy of the budget', report)
    assert found and int(found.group(1)) == 1, report
    copied = int(found.group(2))
    text = (work / 'budget' / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
    end = text.index('slow_exit:', at)
    hot_budget, slow_budget = text[at:end], text[text.index('static void unit_0000_slow(', end):]
    assert 'std::int32_t bud = c.budget;\ndispatch_entry:' in hot_budget, 'the hot function does not load the budget'
    assert 'c.budget -=' not in hot_budget and 'bud -= ' in hot_budget, 'the hot function changes the budget in the Cpu'
    assert 'slow_exit:\n    c.budget = bud;\n    [[clang::musttail]] return unit_0000_slow(' in text, 'the slow function gets an old budget'
    for found in re.finditer(r'(\[\[clang::musttail\]\] )?return\b', hot_budget):
        before = hot_budget[:found.start()]
        assert before.endswith('{ c.budget = bud; '), 'a return of the hot function does not store the budget'
    calls = re.findall(r'\b(unit_[0-9A-F]{4}|preempt|call|dispatch|bad_entry)\(c[,)]', hot_budget)
    copies = re.findall(r'\(\{ c\.budget = bud; (?:const auto ps2_r = )?(unit_[0-9A-F]{4}|preempt|call|dispatch|bad_entry)\(c[,)]', hot_budget)
    returns = re.findall(r'return (unit_[0-9A-F]{4}|dispatch)\(c[,)]', hot_budget)
    assert len(calls) == len(copies) + len(returns) and len(copies) == copied > 0, \
        f'{len(calls)} calls with the Cpu, {len(copies)} with a copy of the budget, {len(returns)} tail calls, report {copied}'
    assert slow_budget == slow_groups, 'the budget pass changed the slow function'
    assert hot_budget.count('PS2_HOT') == guards, 'the budget pass changed the accesses'
    # PS2_HOT_INLINE before the operations of the listed segments of the hot function, not in the slow function
    def inline(out, *options):
        report = translate(work, out, '--hot-split', '--guard-groups', '--local-budget', *options)
        found = re.search(r'hot inline: (\d+) operations with PS2_HOT_INLINE', report)
        assert found, report
        text = (work / out / 'unit_0000.cpp').read_text()
        at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
        end = text.index('slow_exit:', at)
        hot_inline, slow_inline = text[at:end], text[text.index('static void unit_0000_slow(', end):]
        assert hot_inline.count('PS2_HOT_INLINE ') == int(found.group(1)), 'the report and the hot function do not agree'
        assert slow_inline == slow_budget, 'the inline pass changed the slow function'
        assert hot_inline.replace('PS2_HOT_INLINE ', '') == hot_budget, 'the inline pass changed more than the marks'
        return hot_inline
    hot_all = inline('inline_all', '--hot-inline', 'all')
    assert '#define PS2_HOT_INLINE_HELPERS 1' in (work / 'inline_all' / 'units.hpp').read_text(), 'units.hpp has no helper switch'
    assert 'PS2_HOT_INLINE_HELPERS' not in (work / 'budget' / 'units.hpp').read_text(), 'units.hpp without the option changed'
    for op in ('c.f[0] = fp::ee::add(', 'c.f[3] = fp::ee::mul(', 'vu::add_rz(c.vu0, ', 'vu::mul_rz(c.vu0, '):
        assert 'PS2_HOT_INLINE ' + op in hot_all, f'{op} has no mark'
    assert hot_all.count('PS2_HOT_INLINE ') == 4, 'only the four operations get a mark'
    (work / 'hot.txt').write_text('# list\nL_0010006C 0\n')
    assert inline('inline_list', '--hot-inline', str(work / 'hot.txt')) == hot_all, 'the list does not mark the segment'
    (work / 'cold.txt').write_text('L_0010006C 1\nL_00100000 0\n')
    assert 'PS2_HOT_INLINE' not in inline('inline_cold', '--hot-inline', str(work / 'cold.txt')), 'a segment without a key has a mark'
    for out in ('plain', 'split', 'groups', 'base', 'budget', 'inline_all'):
        subprocess.run([compiler, '-std=c++20', '-fsyntax-only', '-Werror', '-I' + str(root / 'runtime/include'),
                        '-I' + str(work / out), *map(str, (work / out).glob('*.cpp'))], check=True)
print(f'Hot split regression passed ({guards} guards)')
