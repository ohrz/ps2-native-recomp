#!/usr/bin/env python3
"""Make the list of hot segments for eerecomp --hot-inline from a PGO profile.

  python3 scripts/hot_inline.py --units generated/game --profile game.profdata --out hot_inline.txt \\
      [--share 0.999] [--cxx clang++-18] [--llvm-cov llvm-cov-18] [--flags "--target=... -D..."] [--jobs 8]

The units must come from eerecomp with --hot-split (and the same other options as the build of the profile). The
script compiles each unit with coverage mapping (-O0) and reads the line counts of the profile with llvm-cov. The
function hash of a hot unit function must agree with the profile, else its counts are 0.

A segment of a hot function starts at a label and after each line with a branch (codegen.cpp, hot_inline). The script
finds the VU0 macro operations and the FPU operations of each segment. It writes the keys "<label> <segment>" of the
most frequent segments until they have the share --share of all executions of these operations.

Use the same compiler flags as the build of the profile (--flags): a macro with a branch changes the function hash.
The list is data of one game and one profile. Do not put it into the repository.
"""
import argparse
import bisect
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

# The same operations as hot_inline in recomp/codegen.cpp
OP = re.compile(r'(?:^    |\{ |; )(?:PS2_HOT_INLINE )?(?:vu::(?:add|addbc|sub|subbc|mul|mulbc|madd|maddbc|msub|msubbc|adda|addabc|'
                r'suba|subabc|mula|mulabc|madda|maddabc|msuba|msubabc|opmula|opmsub)(?:_rz)?\(c\.vu0, |'
                r'(?:c\.f\[\d+\]|c\.facc) = fp::(?:ee::add|ee::sub|ee::mul|ee::madd|ee::msub|ee::div|cvt_s_w|cvt_w_s)\()')
LABEL = re.compile(r'^([A-Za-z_][A-Za-z0-9_]*):$')
BRANCH = re.compile(r'\bgoto (?!slow_exit\b)|\breturn\b')


def segments(lines, unit):
    """Yield (line number, key, operations) for each line of the hot text of the hot function."""
    head = next((i for i, l in enumerate(lines) if l.startswith('void %s(PS2_NE Cpu &__restrict c' % unit)), None)
    if head is None:
        return
    d = next(i for i in range(head, len(lines)) if lines[i] == 'dispatch_entry:')
    start = next(i for i in range(d, len(lines)) if lines[i] == '    }') + 1
    label, seg = '-', 0
    for i in range(start, len(lines)):
        l = lines[i]
        if l == 'slow_exit:':
            break
        m = LABEL.match(l)
        if m:
            label, seg = m.group(1), 0
            continue
        n = len(OP.findall(l))
        if n:
            yield i + 1, '%s %d' % (label, seg), n
        if BRANCH.search(l):
            seg += 1


def counts(args, tmp, path):
    """Line counts of one unit file: a function (line, column) -> count."""
    obj = os.path.join(tmp, os.path.basename(path) + '.o')
    here = os.path.dirname(os.path.abspath(__file__))
    cmd = [args.cxx, '-O0', '-fprofile-instr-generate', '-fcoverage-mapping', '-std=gnu++20', '-w',
           '-I' + args.units, '-I' + os.path.join(here, '..', 'runtime', 'include')] + shlex.split(args.flags) + ['-c', path, '-o', obj]
    subprocess.run(cmd, check=True)
    out = subprocess.run([args.llvm_cov, 'export', '-instr-profile=' + args.profile, obj, '-skip-expansions', '-skip-functions'],
                         capture_output=True, text=True, check=True).stdout
    os.unlink(obj)
    segs = []
    for f in json.loads(out)['data'][0]['files']:
        if os.path.basename(f['filename']) == os.path.basename(path):
            segs = [(s[0], s[1], s[2], s[3] and not s[5]) for s in f['segments']]
    keys = [(s[0], s[1]) for s in segs]

    def count(line, col):
        i = bisect.bisect_right(keys, (line, col)) - 1
        while i >= 0 and not segs[i][3]:
            i -= 1
        return segs[i][2] if i >= 0 else 0
    return count


def main():
    p = argparse.ArgumentParser(description='List of hot segments for eerecomp --hot-inline')
    p.add_argument('--units', required=True, help='folder of the generated units (eerecomp --hot-split)')
    p.add_argument('--profile', required=True, help='indexed PGO profile (.profdata)')
    p.add_argument('--out', required=True, help='list file to write')
    p.add_argument('--share', type=float, default=0.999, help='share of the operation executions in the list')
    p.add_argument('--cxx', default='clang++-18')
    p.add_argument('--llvm-cov', default='llvm-cov-18')
    p.add_argument('--flags', default='', help='more compiler flags (target, sysroot, macros of the profile build)')
    p.add_argument('--jobs', type=int, default=4)
    args = p.parse_args()

    files = sorted(f for f in os.listdir(args.units) if re.fullmatch(r'(m_.*_)?unit_[0-9A-F]{4}\.cpp', f))
    tmp = tempfile.mkdtemp()

    def one(name):
        path = os.path.join(args.units, name)
        lines = open(path).read().split('\n')
        rows = list(segments(lines, name[:-4]))
        if not rows:
            return []
        count = counts(args, tmp, path)
        return [(key, count(ln, len(lines[ln - 1]) - len(lines[ln - 1].lstrip()) + 1), n) for ln, key, n in rows]

    with ThreadPoolExecutor(args.jobs) as ex:
        rows = [r for rs in ex.map(one, files) for r in rs]
    os.rmdir(tmp)
    seg = {}
    for key, c, n in rows:
        hit, ops = seg.get(key, (0, 0))
        seg[key] = (max(hit, c), ops + n * c)
    total = sum(v[1] for v in seg.values())
    if not total:
        sys.exit('hot_inline.py: the profile gives no count (other function hash?)')
    chosen, acc = [], 0
    for key, (hit, ops) in sorted(seg.items(), key=lambda kv: (-kv[1][0], kv[0])):
        if acc >= args.share * total or not hit:
            break
        chosen.append(key)
        acc += ops
    with open(args.out, 'w') as f:
        f.write('# eerecomp --hot-inline: %d segments, %.4f of %d operation executions\n' % (len(chosen), acc / total, total))
        for key in sorted(chosen):
            f.write(key + '\n')
    print('%d operation sites in %d segments, %d segments in the list (%.4f of the executions)' %
          (len(rows), len(seg), len(chosen), acc / total))


if __name__ == '__main__':
    main()
