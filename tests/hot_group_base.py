#!/usr/bin/env python3
"""Regression: the base form of the guard groups (eerecomp --group-base) gives the same host addresses as one guard for
each access, also at the ends of the RAM and of the scratchpad window.

The test translates a small program two times: with --hot-split (one guard PS2_HOT for each access) and with
--hot-split --guard-groups --group-base. It takes the guard macros of the two hot functions and compiles them into one
test program. The program runs the two lists of guards for many values of the base registers. The values are near
the start and the end of the RAM, near the two ends of the scratchpad window, at the overflow at 2^32, and with low
address bits that are not 0. For each value, each access that the group form does before it leaves must have the same
host address as in the list with one guard for each access, and that list must not leave at or before this access.
The group form can leave earlier (the slow function then does the accesses). Some values must not leave (an address
in the RAM or in the scratchpad window), and some values must leave (a group across the end of the RAM or of the
window).

The test program is compiled two times: with PS2_RAM_HOST=0 (the host address is the guest address, as on the board)
and without it (arrays for the RAM and the scratchpad). No game data is used.

  python3 tests/hot_group_base.py [--recompiler build/tools/eerecomp] [--cxx clang++]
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
parser.add_argument('--cxx', default=shutil.which('clang++') or 'clang++')
args = parser.parse_args()


def mem(op, rt, off, base):
    return (op << 26) | (base << 21) | (rt << 16) | (off & 0xFFFF)


LW, LHU, SB, SW, LD, SD, LQ, SQ = 0x23, 0x25, 0x28, 0x2B, 0x37, 0x3F, 0x1E, 0x1F
T0, T1, SP = 8, 9, 29
code = [
    # group of t0: the lowest offset is 3, thus the aligned accesses at 32 and 48 have a distance that is not a multiple of 16
    mem(LW, 2, 4, T0),
    mem(LQ, 7, 32, T0),
    mem(SQ, 7, 48, T0),
    mem(SB, 3, 3, T0),
    mem(LHU, 5, 100, T0),
    # t1: an access with a negative offset has its own guard (group_guards takes only offsets that are not negative)
    mem(LW, 2, -8, T1),
    # group of t1: the first access does not have the lowest offset, and the range is near the limit of the group
    mem(LW, 2, 40, T1),
    mem(LD, 6, 8, T1),
    mem(SD, 6, 16, T1),
    mem(SW, 2, 2000, T1),
    # group of sp: aligned accesses with distances that are multiples of 16
    mem(LQ, 7, 112, SP),
    mem(LQ, 10, 96, SP),
    mem(SQ, 11, 16, SP),
    mem(LD, 12, 0, SP),
    0x03E00008,  # jr ra
    0x00000000,  # nop
]
BASES = (T0, T1, SP)
RAM, SPR, WINDOW = 32 << 20, 0x70000000, 16 << 10


def translate(work, out, *options):
    subprocess.run([str(args.recompiler.resolve()), str(work / 'input.elf'), '--entries', str(work / 'entries.txt'),
                    *options, '--out', str(work / out)], check=True, capture_output=True, text=True)
    text = (work / out / 'unit_0000.cpp').read_text()
    at = text.index('\nvoid unit_0000(PS2_NE Cpu &__restrict c, ')
    return text[at:text.index('slow_exit:', at)]


def macros(hot):
    """The guard macros of a hot function in the order of the text: (name, text, arguments)."""
    found = []
    for m in re.finditer(r'\bPS2_HOT\w*\(', hot):
        name = m.group(0)[:-1]
        if name in ('PS2_HOT_INLINE',):
            continue
        depth, i, parts, start = 0, m.end(), [], m.end()
        while True:
            ch = hot[i]
            if ch == '(':
                depth += 1
            elif ch == ')':
                if depth == 0:
                    parts.append(hot[start:i].strip())
                    break
                depth -= 1
            elif ch == ',' and depth == 0:
                parts.append(hot[start:i].strip())
                start = i + 1
            i += 1
        found.append((name, hot[m.start():i + 1], parts))
    return found


def number(name, parts):
    index = {'PS2_HOT': 1, 'PS2_HOT_ST': 1, 'PS2_HOT_GB': 3, 'PS2_HOT_ST_GB': 3, 'PS2_HOT_NB': 1, 'PS2_HOT_ST_NB': 1}[name]
    return int(parts[index].rstrip('u'))


with tempfile.TemporaryDirectory(prefix='ps2-group-base-') as temp:
    work = Path(temp)
    size = 4 * len(code)
    data = bytearray(0x100 + size)
    data[:7] = b'\x7fELF\x01\x01\x01'
    struct.pack_into('<HHIIIIIHHHHHH', data, 16, 2, 8, 1, 0x100000, 52, 0, 0, 52, 32, 1, 40, 0, 0)
    struct.pack_into('<8I', data, 52, 1, 0x100, 0x100000, 0, size, size, 5, 4)
    struct.pack_into('<%dI' % len(code), data, 0x100, *code)
    (work / 'input.elf').write_bytes(data)
    (work / 'entries.txt').write_text('100000\n')
    ref = macros(translate(work, 'split', '--hot-split'))
    new = macros(translate(work, 'base', '--hot-split', '--guard-groups', '--group-base'))
    assert len(ref) == len(new) == 14, f'{len(ref)} and {len(new)} guards, 14 expected'
    assert all(name in ('PS2_HOT', 'PS2_HOT_ST') for name, _, _ in ref), 'the split output has an unknown guard'
    heads = [number(n, p) for n, _, p in new if n.endswith('_GB')]
    assert len(heads) == 3, f'{len(heads)} groups, 3 expected'
    assert sum(n.endswith('_NB') for n, _, _ in new) == 10, 'the group form must have 10 accesses without a guard'
    # the two forms of an aligned access: the distance is a multiple of 16 or not
    hot = ''.join(t for _, t, _ in new)
    assert '((ps2_gb8 + 29u) & ps2::kHotLine)' in hot, 'no aligned access with a distance that is not a multiple of 16'
    assert '((ps2_gb29 & ps2::kHotLine) + 112u)' in hot, 'no aligned access with a distance that is a multiple of 16'
    assert '(c.r[9].w[0] + 8u), ps2_gb9 + 32u)' in hot, 'the reference address of the group of t1 is not the lowest offset'
    assert 'PS2_HOT((c.r[9].w[0] - 8u), 6u)' in hot, 'the access with a negative offset does not have its own guard'

    order = [number(n, p) for n, _, p in ref]
    assert order == [number(n, p) for n, _, p in new], 'the two forms have the accesses in a different order'
    count = max(order) + 1

    def body(items):
        return ''.join(f'    p[{number(n, p)}] = ptr({t});\n' for n, t, p in items)

    variables = ', '.join(f'ps2_gb{r} = 0' for r in BASES)
    program = f'''#include "ps2/memory.hpp"
#include <cstdio>
#include <cstdint>
#include <cstdlib>

namespace ps2 {{
#ifndef PS2_RAM_HOST
std::uint8_t g_ram[kRamSize + 64];
std::uint8_t g_spr[kScratchpadSize];
#endif
bool g_watch_on = false;
std::uint32_t g_watch_base = 0, g_watch_end = 0;
}}
using namespace ps2;
static std::uintptr_t ptr(const std::uint8_t *p) {{ return reinterpret_cast<std::uintptr_t>(p); }}
static Cpu c;

__attribute__((noinline)) static std::uint32_t run_ref(std::uintptr_t *p) {{
    std::uint32_t entry = 0;
{body(ref)}    return 0;
slow_exit:
    return entry;
}}

__attribute__((noinline)) static std::uint32_t run_new(std::uintptr_t *p) {{
    std::uint32_t entry = 0;
    std::uintptr_t {variables};
{body(new)}    return 0;
slow_exit:
    return entry;
}}

static const std::uint32_t kOrder[] = {{{', '.join(map(str, order))}}};
static const int kRegs[] = {{{', '.join(map(str, BASES))}}};

static int position(std::uint32_t k) {{
    if (k == 0) return {len(order)};
    for (int i = 0; i < {len(order)}; ++i)
        if (kOrder[i] == k) return i;
    return -1;
}}

int main(int argc, char **argv) {{
    // argv: values of the base register, then "/" and the values that must not leave, then "/" and the values that must leave
    int fails = 0, runs = 0, early = 0, part = 0;
    for (int a = 1; a < argc; ++a) {{
        if (argv[a][0] == '/') {{ ++part; continue; }}
        const std::uint32_t value = static_cast<std::uint32_t>(std::strtoul(argv[a], nullptr, 0));
        for (const int reg : kRegs) {{
            for (const int r : kRegs) c.r[r].d[0] = 0x1000;
            c.r[reg].d[0] = value;
            std::uintptr_t pr[{count}] = {{}}, pn[{count}] = {{}};
            const std::uint32_t er = run_ref(pr), en = run_new(pn);
            const int at_r = position(er), at_n = position(en);
            ++runs;
            for (int i = 0; i < at_n; ++i) {{
                const std::uint32_t k = kOrder[i];
                if (i >= at_r || pr[k] != pn[k]) {{
                    std::printf("FAIL r%d=0x%08x access %u: reference 0x%lx (leaves at %u), group form 0x%lx (leaves at %u)\\n",
                                reg, value, k, (unsigned long)pr[k], er, (unsigned long)pn[k], en);
                    ++fails;
                    break;
                }}
            }}
            if (en != er) ++early;
            if (part == 1 && en != 0) {{ std::printf("FAIL r%d=0x%08x: the group form leaves at %u\\n", reg, value, en); ++fails; }}
            if (part == 2 && en == 0) {{ std::printf("FAIL r%d=0x%08x: the group form does not leave\\n", reg, value); ++fails; }}
        }}
    }}
    std::printf("%d runs, %d with an earlier exit of the group form, %d FAIL\\n", runs, early, fails);
    return fails != 0;
}}
'''
    (work / 'test.cpp').write_text(program)
    values = set()
    for edge in (0, RAM, SPR, SPR + WINDOW, 1 << 32):
        values.update(v % (1 << 32) for v in range(edge - 2200, edge + 2200))
    values.update(range(0, 1 << 32, 0x01000003))
    inside = [0x40, 0x1003, 0x100F, RAM - 4096, SPR + 0x100, SPR + 0x107, SPR + 0x1234]
    outside = [RAM - 8, RAM + 40, SPR - 0x10, SPR + WINDOW - 0x10, SPR + WINDOW + 0x28, 0xFFFFFFF0]
    argv = [hex(v) for v in sorted(values)] + ['/'] + [hex(v) for v in inside] + ['/'] + [hex(v) for v in outside]
    for name, defines in (('PS2_RAM_HOST=0', ['-DPS2_RAM_HOST=0ull', '-fno-delete-null-pointer-checks']), ('arrays', [])):
        exe = work / ('test_' + ('host' if defines else 'arrays'))
        subprocess.run([args.cxx, '-std=gnu++20', '-O2', '-Werror', '-Wall', '-Wno-unused-label', '-DPS2_NO_WATCH=1',
                        *defines, '-I' + str(root / 'runtime/include'), str(work / 'test.cpp'), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe), *argv], capture_output=True, text=True)
        print(f'{name}: {result.stdout.strip().splitlines()[-1]}')
        assert result.returncode == 0, result.stdout[-3000:]
print('Group base regression passed')
