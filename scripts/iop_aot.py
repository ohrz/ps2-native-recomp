#!/usr/bin/env python3
"""Compile the hot blocks of the IOP code to C++ (runtime/include/ps2/iop_aot.hpp, docs/iop-aot.md).

    iop_aot.py DUMP OUT_DIR [--cover 0.995] [--max-len 64]

DUMP is the file of a run with PS2_IOP_DUMP=<file> (the IOP memory at the end of the run and the counts of the block entries).
The script writes OUT_DIR/iop_blocks.cpp with one function for each hot entry and register_generated_iop(). OUT_DIR is the folder
of the generated game code (PS2_GENERATED): the code comes from the game, it never goes into this repository.

A block starts at an entry and runs to the first taken branch (a side exit), up to --max-len instructions. It stops before a
syscall, a break, an HLE call, a COP0 instruction and a word that the interpreter does not know: the interpreter runs those.
Each instruction does what the switch of runtime/src/iop/cpu.cpp does, in the same order.
"""

import argparse
import struct
import sys


def simm(w):
    v = w & 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def u32(v):
    return v & 0xFFFFFFFF


class Gen:
    def __init__(self, ram, max_len):
        self.ram = ram
        self.max_len = max_len

    def word(self, pc):
        p = pc & 0x1FFFFFFF
        if p >= 0x00800000:
            return None
        p &= len(self.ram) - 1
        return struct.unpack_from('<I', self.ram, p)[0]

    @staticmethod
    def kind(w):
        """'stop', 'branch' or 'plain'."""
        if w is None:
            return 'stop'
        op = w >> 26
        if op == 0x00:
            f = w & 63
            if f in (0x08, 0x09):
                return 'branch'
            if f in (0x00, 0x02, 0x03, 0x04, 0x06, 0x07, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x18, 0x19, 0x1A, 0x1B,
                     0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2A, 0x2B):
                return 'plain'
            return 'stop'
        if op in (0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07):
            return 'branch'
        if op in (0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
                  0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x28, 0x29, 0x2A, 0x2B, 0x2E, 0x2F):
            return 'plain'
        return 'stop'

    @staticmethod
    def is_mem(w):
        return (w >> 26) in (0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x28, 0x29, 0x2A, 0x2B, 0x2E)

    @staticmethod
    def rd_(n):
        return '0u' if n == 0 else f'r[{n}]'

    def plain(self, w, pc):
        """C++ statements of a plain instruction (the switch of cpu.cpp)."""
        R = self.rd_
        rs, rt, rd, sa = (w >> 21) & 31, (w >> 16) & 31, (w >> 11) & 31, (w >> 6) & 31
        op = w >> 26
        si = simm(w)
        addr = f'{R(rs)} + 0x{u32(si):08X}u'

        def set_(n, expr):
            return '' if n == 0 else f'r[{n}] = {expr};'
        if op == 0x00:
            f = w & 63
            S = 'static_cast<std::int32_t>'
            t = {
                0x00: lambda: set_(rd, f'{R(rt)} << {sa}u'),
                0x02: lambda: set_(rd, f'{R(rt)} >> {sa}u'),
                0x03: lambda: set_(rd, f'static_cast<std::uint32_t>({S}({R(rt)}) >> {sa}u)'),
                0x04: lambda: set_(rd, f'{R(rt)} << ({R(rs)} & 31u)'),
                0x06: lambda: set_(rd, f'{R(rt)} >> ({R(rs)} & 31u)'),
                0x07: lambda: set_(rd, f'static_cast<std::uint32_t>({S}({R(rt)}) >> ({R(rs)} & 31u))'),
                0x0F: lambda: '',
                0x10: lambda: set_(rd, 'c.hi'),
                0x11: lambda: f'c.hi = {R(rs)};',
                0x12: lambda: set_(rd, 'c.lo'),
                0x13: lambda: f'c.lo = {R(rs)};',
                0x18: lambda: (f'{{ const std::int64_t p = static_cast<std::int64_t>({S}({R(rs)})) * {S}({R(rt)}); '
                               'c.lo = static_cast<std::uint32_t>(p); '
                               'c.hi = static_cast<std::uint32_t>(static_cast<std::uint64_t>(p) >> 32); }'),
                0x19: lambda: (f'{{ const std::uint64_t p = static_cast<std::uint64_t>({R(rs)}) * {R(rt)}; '
                               'c.lo = static_cast<std::uint32_t>(p); c.hi = static_cast<std::uint32_t>(p >> 32); }'),
                0x1A: lambda: (f'{{ const auto n = {S}({R(rs)}), d = {S}({R(rt)}); '
                               'if (d == 0) { c.lo = n < 0 ? 1u : 0xFFFFFFFFu; c.hi = static_cast<std::uint32_t>(n); } '
                               'else if (n == INT32_MIN && d == -1) { c.lo = static_cast<std::uint32_t>(INT32_MIN); c.hi = 0; } '
                               'else { c.lo = static_cast<std::uint32_t>(n / d); c.hi = static_cast<std::uint32_t>(n % d); } }'),
                0x1B: lambda: (f'{{ const std::uint32_t n = {R(rs)}, d = {R(rt)}; '
                               'if (d == 0) { c.lo = 0xFFFFFFFFu; c.hi = n; } else { c.lo = n / d; c.hi = n % d; } }'),
                0x20: lambda: set_(rd, f'{R(rs)} + {R(rt)}'),
                0x21: lambda: set_(rd, f'{R(rs)} + {R(rt)}'),
                0x22: lambda: set_(rd, f'{R(rs)} - {R(rt)}'),
                0x23: lambda: set_(rd, f'{R(rs)} - {R(rt)}'),
                0x24: lambda: set_(rd, f'{R(rs)} & {R(rt)}'),
                0x25: lambda: set_(rd, f'{R(rs)} | {R(rt)}'),
                0x26: lambda: set_(rd, f'{R(rs)} ^ {R(rt)}'),
                0x27: lambda: set_(rd, f'~({R(rs)} | {R(rt)})'),
                0x2A: lambda: set_(rd, f'static_cast<std::uint32_t>({S}({R(rs)}) < {S}({R(rt)}))'),
                0x2B: lambda: set_(rd, f'static_cast<std::uint32_t>({R(rs)} < {R(rt)})'),
            }
            return t[f]()
        S = 'static_cast<std::int32_t>'
        if op in (0x08, 0x09):
            return set_(rt, f'{R(rs)} + 0x{u32(si):08X}u')
        if op == 0x0A:
            return set_(rt, f'static_cast<std::uint32_t>({S}({R(rs)}) < {si})')
        if op == 0x0B:
            return set_(rt, f'static_cast<std::uint32_t>({R(rs)} < 0x{u32(si):08X}u)')
        if op == 0x0C:
            return set_(rt, f'{R(rs)} & 0x{w & 0xFFFF:04X}u')
        if op == 0x0D:
            return set_(rt, f'{R(rs)} | 0x{w & 0xFFFF:04X}u')
        if op == 0x0E:
            return set_(rt, f'{R(rs)} ^ 0x{w & 0xFFFF:04X}u')
        if op == 0x0F:
            return set_(rt, f'0x{u32(w << 16):08X}u')
        if op == 0x2F:
            return ''
        # loads: the load always runs (it can reach hardware), the result goes to rt when rt is not r0
        if op == 0x20:
            return f'{{ const std::uint32_t v = static_cast<std::uint32_t>(static_cast<std::int8_t>(load<std::uint8_t>({addr}, slow))); {set_(rt, "v")} }}'
        if op == 0x21:
            return f'{{ const std::uint32_t v = static_cast<std::uint32_t>(static_cast<std::int16_t>(load<std::uint16_t>({addr}, slow))); {set_(rt, "v")} }}'
        if op == 0x23:
            return f'{{ const std::uint32_t v = load<std::uint32_t>({addr}, slow); {set_(rt, "v")} }}'
        if op == 0x24:
            return f'{{ const std::uint32_t v = load<std::uint8_t>({addr}, slow); {set_(rt, "v")} }}'
        if op == 0x25:
            return f'{{ const std::uint32_t v = load<std::uint16_t>({addr}, slow); {set_(rt, "v")} }}'
        if op == 0x22:
            return (f'{{ const std::uint32_t a = {addr}, shift = (3u - (a & 3u)) * 8u; '
                    'const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow); '
                    f'const std::uint32_t v = (mem << shift) | (shift ? ({R(rt)} & ((1u << shift) - 1u)) : 0u); {set_(rt, "v")} }}')
        if op == 0x26:
            return (f'{{ const std::uint32_t a = {addr}, shift = (a & 3u) * 8u; '
                    'const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow); '
                    f'const std::uint32_t v = (mem >> shift) | (shift ? ({R(rt)} & ~(0xFFFFFFFFu >> shift)) : 0u); {set_(rt, "v")} }}')
        if op == 0x28:
            return f'store<std::uint8_t>({addr}, static_cast<std::uint8_t>({R(rt)}), slow);'
        if op == 0x29:
            return f'store<std::uint16_t>({addr}, static_cast<std::uint16_t>({R(rt)}), slow);'
        if op == 0x2B:
            return f'store<std::uint32_t>({addr}, {R(rt)}, slow);'
        if op == 0x2A:
            return (f'{{ const std::uint32_t a = {addr}, shift = (3u - (a & 3u)) * 8u; '
                    'const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow); '
                    f'store<std::uint32_t>(a & ~3u, ({R(rt)} >> shift) | (shift ? (mem & ~(0xFFFFFFFFu >> shift)) : 0u), slow); }}')
        if op == 0x2E:
            return (f'{{ const std::uint32_t a = {addr}, shift = (a & 3u) * 8u; '
                    'const std::uint32_t mem = load<std::uint32_t>(a & ~3u, slow); '
                    f'store<std::uint32_t>(a & ~3u, ({R(rt)} << shift) | (shift ? (mem & ((1u << shift) - 1u)) : 0u), slow); }}')
        raise ValueError(f'not plain: {w:08X}')

    def branch(self, w, pc):
        """(statements, condition, target): the statements run before the delay slot (link register, operands)."""
        R = self.rd_
        rs, rt, rd = (w >> 21) & 31, (w >> 16) & 31, (w >> 11) & 31
        op = w >> 26
        S = 'static_cast<std::int32_t>'
        rel = f'0x{u32(pc + 4 + (simm(w) << 2)):08X}u'
        if op == 0x00:
            f = w & 63
            if f == 0x08:
                return f'const std::uint32_t tgt = {R(rs)};', 'true', 'tgt'
            link = '' if rd == 0 else f'r[{rd}] = 0x{u32(pc + 8):08X}u;'
            return f'const std::uint32_t tgt = {R(rs)}; {link}', 'true', 'tgt'
        if op == 0x01:
            cond = f'{S}({R(rs)}) >= 0' if rt & 1 else f'{S}({R(rs)}) < 0'
            link = f' r[31] = 0x{u32(pc + 8):08X}u;' if (rt & 0x1E) == 0x10 else ''
            return f'const bool tk = {cond};{link}', 'tk', rel
        if op in (0x02, 0x03):
            tgt = f'0x{(pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2):08X}u'
            link = f'r[31] = 0x{u32(pc + 8):08X}u;' if op == 0x03 else ''
            return link, 'true', tgt
        if op in (0x04, 0x05) and rs == rt:
            return '', 'true' if op == 0x04 else 'false', rel
        conds = {
            0x04: f'{R(rs)} == {R(rt)}',
            0x05: f'{R(rs)} != {R(rt)}',
            0x06: f'{S}({R(rs)}) <= 0',
            0x07: f'{S}({R(rs)}) > 0',
        }
        return f'const bool tk = {conds[op]};', 'tk', rel

    def block(self, entry):
        """C++ body and length of the block at entry, or None."""
        lines = []
        n = 0
        pc = entry

        def slow_check(k, cur_expr):
            return (f'if (slow) [[unlikely]] {{ slow = false; if (switch_pending()) {{ e.budget -= {k}; '
                    f'e.cur = {cur_expr}; e.nxt = e.cur + 4u; return kStop; }} }}')

        while True:
            w = self.word(pc)
            k = self.kind(w)
            if k == 'stop' or n >= self.max_len:
                if n == 0:
                    return None
                lines.append(f'e.budget -= {n}; e.cur = 0x{pc:08X}u; e.nxt = 0x{u32(pc + 4):08X}u; return kDone;')
                break
            if k == 'plain':
                lines.append(f'// {pc:08X} {w:08X}')
                lines.append(self.plain(w, pc))
                n += 1
                if self.is_mem(w):
                    lines.append(slow_check(n, f'0x{u32(pc + 4):08X}u'))
                pc = u32(pc + 4)
                continue
            # a branch: it needs its delay slot in the block
            d = self.word(u32(pc + 4))
            if self.kind(d) != 'plain' or n + 2 > self.max_len:
                if n == 0:
                    return None
                lines.append(f'e.budget -= {n}; e.cur = 0x{pc:08X}u; e.nxt = 0x{u32(pc + 4):08X}u; return kDone;')
                break
            pre, cond, tgt = self.branch(w, pc)
            fall = f'0x{u32(pc + 8):08X}u'
            lines.append(f'// {pc:08X} {w:08X}')
            lines.append('{')
            lines.append(pre)
            lines.append(f'// {u32(pc + 4):08X} {d:08X} (delay slot)')
            lines.append(self.plain(d, u32(pc + 4)))
            n += 2
            after = fall if cond == 'false' else (tgt if cond == 'true' else f'({cond} ? {tgt} : {fall})')
            if self.is_mem(d):
                lines.append(slow_check(n, after))
            if cond == 'true':
                lines.append(f'e.budget -= {n}; e.cur = {tgt}; e.nxt = e.cur + 4u; return kDone;')
                lines.append('}')
                break
            lines.append(f'if ({cond}) {{ e.budget -= {n}; e.cur = {tgt}; e.nxt = e.cur + 4u; return kDone; }}')
            lines.append('}')
            pc = u32(pc + 8)
        return lines, n


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('dump')
    ap.add_argument('out_dir')
    ap.add_argument('--cover', type=float, default=0.995, help='part of all block entries that the compiled blocks cover')
    ap.add_argument('--max-len', type=int, default=64)
    a = ap.parse_args()

    data = open(a.dump, 'rb').read()
    magic, ram_size, count = struct.unpack_from('<III', data, 0)
    if magic != 0x44504F49:
        sys.exit(f'{a.dump}: not an IOP dump')
    ram = data[12:12 + ram_size]
    counts = [struct.unpack_from('<QQ', data, 12 + ram_size + 16 * i) for i in range(count)]
    counts.sort(key=lambda x: -x[1])
    total = sum(n for _, n in counts)

    g = Gen(ram, a.max_len)
    blocks = []
    covered = 0
    for pc, n in counts:
        if covered >= a.cover * total:
            break
        covered += n
        b = g.block(pc)
        if b and ((pc & 0x1FFFFFFF) & (len(ram) - 1)) + 4 * b[1] > len(ram):
            b = None   # the code check reads the words in one piece of RAM
        if b:
            blocks.append((pc, b[0], b[1]))
    blocks.sort()

    out = [
        '// Generated by scripts/iop_aot.py from an IOP dump of the game. Do not put it into the repository.',
        '#include "ps2/iop_aot.hpp"',
        '',
        '#include <climits>',
        '#include <cstdint>',
        '',
        'namespace {',
        '',
        'using namespace ps2::iop::aot;',
        '',
    ]
    for pc, lines, n in blocks:
        out.append(f'int b_{pc:08X}(Regs &c, Exec &e) {{')
        # the code check: the words in memory against the words of the profile, 8 bytes at a time
        base = (pc & 0x1FFFFFFF) & (len(ram) - 1)
        terms = []
        for i in range(0, n - 1, 2):
            v = g.word(u32(pc + 4 * i)) | (g.word(u32(pc + 4 * i + 4)) << 32)
            terms.append(f'(code64(m + {4 * i}) ^ 0x{v:016X}ull)')
        if n % 2:
            terms.append(f'(code32(m + {4 * (n - 1)}) ^ 0x{g.word(u32(pc + 4 * (n - 1))):08X}u)')
        out.append(f'    const std::uint8_t *m = ps2::iop::g_ram + 0x{base:06X}u;')
        check = '(' + ' | '.join(terms) + ')'
        if base >> 12 == (base + 4 * n - 1) >> 12:
            # a block in one page checks its code only when its page changed (PS2_IOP_PROTECT, iop_aot.hpp)
            out.append('    static std::uint32_t seen = kUnseen;')
            out.append(f'    if (const std::uint32_t epoch = code_epoch(0x{base >> 12:03X}u); epoch != seen) [[unlikely]] {{')
            out.append(f'        if {check} return kStale;')
            out.append('        if (!(epoch & 1u)) seen = epoch;')
            out.append('    }')
        else:
            out.append(f'    if {check} return kStale;')
        out.append('    std::uint32_t *r = c.r;')
        out.append('    bool slow = false;')
        out.append('    (void)slow;')
        for ln in lines:
            if ln:
                out.append('    ' + ln)
        out.append('}')
        out.append('')
    out.append('const Block kBlocks[] = {')
    for pc, _, n in blocks:
        out.append(f'    {{0x{pc:08X}u, {n}u, &b_{pc:08X}}},')
    out.append('};')
    out.append('')
    out.append('}')
    out.append('')
    out.append(f'void register_generated_iop() {{ ps2::iop::aot::register_blocks(kBlocks, {len(blocks)}u); }}')
    open(f'{a.out_dir}/iop_blocks.cpp', 'w').write('\n'.join(out) + '\n')
    lens = [n for _, _, n in blocks]
    print(f'iop_aot: {len(blocks)} blocks, {covered / total * 100:.2f} % of {total} block entries, '
          f'{sum(lens) / max(1, len(lens)):.1f} words for each block')


if __name__ == '__main__':
    main()
