#include "codegen.hpp"

#include "ps2/os.hpp"

#include <bit>
#include <cctype>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace recomp {

namespace {

namespace fs = std::filesystem;
using enum Op;

std::string hex(std::uint32_t v) { return std::format("0x{:08X}u", v); }
std::string label(std::uint32_t v) { return std::format("L_{:08X}", v); }
std::string w(std::uint32_t r) { return r ? std::format("c.r[{}].w[0]", r) : "0u"; }
std::string d(std::uint32_t r) { return r ? std::format("c.r[{}].d[0]", r) : "0ull"; }
std::string sd(std::uint32_t r) { return r ? std::format("c.r[{}].sd[0]", r) : "0ll"; }
std::string reg(std::uint32_t r) { return std::format("c.r[{}]", r); }
std::string f(std::uint32_t r) { return std::format("c.f[{}]", r); }
std::string vf(std::uint32_t r) { return std::format("c.vu0.vf[{}]", r); }
std::string vi(std::uint32_t r) { return std::format("c.vu0.vi[{}]", r); }

std::string offset(std::int32_t imm) {
    if (imm < 0) return std::format(" - {}u", -static_cast<std::int64_t>(imm));
    if (imm > 0) return std::format(" + {}u", imm);
    return "";
}

class Layout {
public:
    Layout(const Program &p, std::uint32_t bits) : bits_(bits) {
        origin_ = p.base & ~(size() - 1);
        count_ = ((p.end - origin_) + size() - 1) >> bits;
    }

    std::uint32_t size() const { return 1u << bits_; }
    std::uint32_t origin() const { return origin_; }
    std::uint32_t count() const { return count_; }
    std::uint32_t unit_of(std::uint32_t a) const { return (a - origin_) >> bits_; }
    std::uint32_t base_of(std::uint32_t u) const { return origin_ + (u << bits_); }

private:
    std::uint32_t bits_;
    std::uint32_t origin_{};
    std::uint32_t count_{};
};

void write_if_changed(const fs::path &path, const std::string &text) {
    std::ifstream in(path, std::ios::binary);
    if (in) {
        std::string old((std::istreambuf_iterator<char>(in)), {});
        if (old == text) return;
    }
    std::ofstream(path, std::ios::binary) << text;
}

// Groups of VU0 macro instructions. Each add and mul of a macro instruction sets the FPCR to the mode of the console and
// back (runtime/include/ps2/vu.hpp). Two MSR instructions take about 60 % of the time of an instruction on the A53. This
// pass finds lines with two or more macro instructions and only integer lines between them. The group sets the mode one
// time (vu::fpcr_on, vu::fpcr_off) and calls the operations without the switch (suffix _rz). The memory lines change to
// ld128_rz and st128_rz, which give the old FPCR to the slow path. A label, a branch or a call ends a group.
// long (CodegenOptions::long_groups, eerecomp --long-groups): more integer lines stay in a group (kind Mid). Reason: a
// group that ends at such a line and a group after it set the mode two times, and one MSR pair costs about 10 ns on
// the A53 (KNOWLEDGE K309 of fpga-recomp). Mid lines: copies and constants of the FPU registers, the EE FPU operations
// that use only integer arithmetic (fp::ee add, sub, mul, div, madd, msub, fp::max, fp::min, fp::cvt_w_s), the MMI
// operations with only GPR operands and the guest accesses of 8 to 64 bits. The mode changes only the float operations
// of the host, thus these lines give the same result. An access changes to PS2_HOT_RZ or PS2_HOT_ST_RZ, which set the
// old FPCR before they leave. A Mid line ends a deferred segment as a memory line does, thus a redo does not run it again.
//
// defer (CodegenOptions::defer_high, eerecomp --defer-high): each _rz operation checks its result for a high exponent
// (254 or 255) and has a branch to the exact form. The check moves a vector value to an integer register, and the A53
// waits for it at each operation. With defer, a segment of two or more operations between the memory lines of a group
// uses the _rzd forms: they collect the high lanes of dest in ps2_hi and have no branch. The segment keeps a copy of
// each register that it writes. At its end vu::redo checks ps2_hi (and the flags) one time. If it is true, the segment
// sets the copies again and runs again with the _rz forms. A segment has no memory access, no call and no branch,
// thus it can run two times.
std::string group_macro_ops(const std::string &text, bool defer, bool long_groups = false) {
    static const std::regex op(R"(^    vu::(add|addbc|sub|subbc|mul|mulbc|madd|maddbc|msub|msubbc|adda|addabc|suba|subabc|mula|mulabc|madda|maddabc|msuba|msubabc|opmula|opmsub)\(c\.vu0, (.*)$)");
    static const std::regex mem(R"(^    (ld128|st128)\((.*)$)");
    // an access of a hot function (split_hot_slow): it has no slow path, only its guard changes
    static const std::regex hmem(R"(^    (hld128|hst128)\(PS2_HOT(_ST)?\((.*)$)");
    static const std::regex plain(
        R"(^    (c\.vu0\.vf\[\d+\] = c\.r\[\d+\];|c\.r\[\d+\] = c\.vu0\.vf\[\d+\];|vu::move\(c\.vu0, \d+u, \d+u, \d+u\);|)"
        R"(c\.r\[\d+\]\.s?d\[0\] = [^;(]*;|c\.r\[\d+\]\.sd\[0\] = static_cast<std::int\d+_t>\(0x[0-9A-F]+u\);|set32\(c\.r\[\d+\], [^;(]*\);)$)");
    // the Mid lines of long_groups (see above)
    static const std::regex fmid(
        R"(^    (c\.f\[\d+\]|c\.facc) = (c\.r\[\d+\]\.w\[0\]|c\.f\[\d+\]|c\.f\[\d+\] \^ fp::kSign|c\.f\[\d+\] & fp::kAbs|\d+u|0x[0-9A-F]+u|)"
        R"(fp::ee::(add|sub|mul|div|madd|msub)\(c\.fcr31(, (c\.f\[\d+\]|c\.facc))+\)|fp::(max|min)\(c\.f\[\d+\], c\.f\[\d+\]\)|fp::cvt_w_s\(c\.f\[\d+\]\));$)");
    static const std::regex gmid(R"(^    (set32\(c\.r\[\d+\], c\.f\[\d+\]\);|mmi::\w+\(c\.r\[\d+\](, c\.r\[\d+\])*\);)$)");
    static const std::regex amid(
        R"(^    (c\.(r\[\d+\]\.s?d\[0\]|f\[\d+\]) = (static_cast<std::int(8|16|32)_t>\()?hld(8|16|32|64)\(PS2_HOT\(|)"
        R"(set32\(c\.r\[\d+\], hld32\(PS2_HOT\(|hst(8|16|32|64)\(PS2_HOT_ST\().*\);$)");
    const auto mid_access = [&](const std::string &l) {
        if (!std::regex_match(l, amid)) return false;
        const std::size_t first = l.find("PS2_HOT");
        return l.find("PS2_HOT", first + 1) == std::string::npos && l.find("(c,") == std::string::npos && l.find("(c)") == std::string::npos;
    };
    std::vector<std::string> lines;
    for (std::size_t a = 0; a < text.size();) {
        std::size_t b = text.find('\n', a);
        if (b == std::string::npos) b = text.size();
        lines.push_back(text.substr(a, b - a));
        a = b + 1;
    }
    enum Kind { Other, Op, Mem, Plain, HotMem, Mid };
    std::vector<Kind> kind(lines.size(), Other);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        if (std::regex_match(lines[i], op)) kind[i] = Op;
        else if (std::regex_match(lines[i], mem)) kind[i] = Mem;
        else if (std::regex_match(lines[i], hmem)) kind[i] = HotMem;
        else if (std::regex_match(lines[i], plain)) kind[i] = Plain;
        else if (long_groups && (std::regex_match(lines[i], fmid) || std::regex_match(lines[i], gmid) || mid_access(lines[i]))) kind[i] = Mid;
    }
    // The register that a line of a segment writes (for the copy of a deferred segment)
    static const std::regex acc_op(R"(^    vu::(adda|addabc|suba|subabc|mula|mulabc|madda|maddabc|msuba|msubabc|opmula)\(c\.vu0, )");
    static const std::regex fd_op(R"(^    vu::\w+\(c\.vu0, (\d+)u, (\d+)u, )");
    static const std::regex opmsub_op(R"(^    vu::opmsub\(c\.vu0, (\d+)u, )");
    static const std::regex w_vf(R"(^    c\.vu0\.vf\[(\d+)\] = )");
    static const std::regex w_r(R"(^    (?:set32\()?c\.r\[(\d+)\])");
    static const std::regex w_move(R"(^    vu::move\(c\.vu0, \d+u, (\d+)u, )");
    const auto written = [&](const std::string &l) -> std::string {
        std::smatch w;
        if (std::regex_search(l, w, acc_op)) return "c.vu0.acc";
        if (std::regex_search(l, w, opmsub_op)) return std::format("c.vu0.vf[{}]", w[1].str());
        if (std::regex_search(l, w, w_move)) return std::format("c.vu0.vf[{}]", w[1].str());
        if (std::regex_search(l, w, fd_op)) return std::format("c.vu0.vf[{}]", w[2].str());
        if (std::regex_search(l, w, w_vf)) return std::format("c.vu0.vf[{}]", w[1].str());
        if (std::regex_search(l, w, w_r)) return std::format("c.r[{}]", w[1].str());
        return {};
    };
    const auto rz_line = [&](const std::string &l) {
        std::smatch o;
        return std::regex_match(l, o, op) ? std::format("    vu::{}_rz(c.vu0, {}", o[1].str(), o[2].str()) : l;
    };
    // a segment of a group: the lines [a, b) with only Op and Plain lines
    std::string out;
    const auto segment = [&](std::size_t a, std::size_t b) {
        std::size_t ops = 0;
        std::vector<std::string> regs;
        bool known = true;
        for (std::size_t j = a; j < b; ++j) {
            if (kind[j] == Op) ++ops;
            const std::string r = written(lines[j]);
            if (r.empty()) known = false;
            else if (std::find(regs.begin(), regs.end(), r) == regs.end()) regs.push_back(r);
        }
        if (!defer || ops < 2 || !known) {
            for (std::size_t j = a; j < b; ++j) out += rz_line(lines[j]) + '\n';
            return;
        }
        std::string copy, restore;
        for (std::size_t k = 0; k < regs.size(); ++k) {
            copy += std::format("{}ps2_s{} = {}", k ? ", " : "", k, regs[k]);
            restore += std::format(" {} = ps2_s{};", regs[k], k);
        }
        out += std::format("    {{ vu::Hi ps2_hi{{}}; const auto {};\n", copy);
        std::smatch o;
        for (std::size_t j = a; j < b; ++j)
            out += (kind[j] == Op && std::regex_match(lines[j], o, op) ? std::format("    vu::{}_rzd(ps2_hi, c.vu0, {}", o[1].str(), o[2].str()) : lines[j]) + '\n';
        out += std::format("    if (vu::redo(ps2_hi)) [[unlikely]] {{{}\n", restore);
        for (std::size_t j = a; j < b; ++j) out += rz_line(lines[j]) + '\n';
        out += "    } }\n";
    };
    std::smatch m;
    for (std::size_t i = 0; i < lines.size();) {
        if (kind[i] != Op) {
            out += lines[i] + '\n';
            ++i;
            continue;
        }
        std::size_t last = i, ops = 0;
        for (std::size_t j = i; j < lines.size() && kind[j] != Other; ++j)
            if (kind[j] == Op) last = j, ++ops;
        if (ops < 2) {
            out += lines[i] + '\n';
            ++i;
            continue;
        }
        out += "    { const std::uint64_t fpcr_old = vu::fpcr_on();\n";
        std::size_t from = i;
        for (std::size_t j = i; j <= last; ++j) {
            if (kind[j] != Mem && kind[j] != HotMem && kind[j] != Mid) continue;
            segment(from, j);
            from = j + 1;
            if (kind[j] == Mem && std::regex_match(lines[j], m, mem)) out += std::format("    vu::{}_rz(fpcr_old, {}\n", m[1].str(), m[2].str());
            else if (kind[j] == HotMem && std::regex_match(lines[j], m, hmem)) out += std::format("    {}(PS2_HOT{}_RZ({}\n", m[1].str(), m[2].str(), m[3].str());
            else if (kind[j] == Mid && lines[j].find("PS2_HOT_ST(") != std::string::npos) {
                std::string l = lines[j];
                out += l.replace(l.find("PS2_HOT_ST("), 11, "PS2_HOT_ST_RZ(") + '\n';
            } else if (kind[j] == Mid && lines[j].find("PS2_HOT(") != std::string::npos) {
                std::string l = lines[j];
                out += l.replace(l.find("PS2_HOT("), 8, "PS2_HOT_RZ(") + '\n';
            } else out += lines[j] + '\n';
        }
        segment(from, last + 1);
        out += "    vu::fpcr_off(fpcr_old); }\n";
        i = last + 1;
    }
    if (!text.empty() && text.back() != '\n') out.pop_back();
    return out;
}

// Hot and slow split of a unit (CodegenOptions::hot_split, option --hot-split of eerecomp).
// Reason: each memory access of the compiled code has a fast path (RAM, scratchpad) and a call of a slow path
// (hardware registers). The slow path comes back into the unit, thus the compiler must expect that the call changed
// each register of the Cpu, and the code of the call is between the hot instructions. On a processor with small
// caches the hot code of a game then does not stay in the caches.
// The pass makes two functions from the text of a unit:
//   Hot (the name of the unit): each access has a guard (PS2_HOT and others, runtime/include/ps2/memory.hpp). If the
//     address is not in the RAM or the scratchpad, the function leaves with a tail call to the slow function. The
//     entry number is the number of the access. The hot function has no call of a slow path, thus its Cpu reference
//     is __restrict.
//   Slow (suffix _slow, static, cold): the text of the unit without the macro groups, with one entry before each line
//     that has an access. At each label that has an entry number it goes back to the hot function.
// The slow function starts at the start of the line of the access. Thus the part of the line before the access runs
// two times: one time in the hot function and one time in the slow function. The pass allows only parts that give
// the same result the second time (a condition without a call, a link register that gets a constant). For each other
// line the hot function leaves before the line.
struct SplitCount {
    std::size_t guards = 0, exits = 0, grouped = 0, based = 0;
    std::size_t budget_units = 0, budget_calls = 0;
    std::size_t inlined = 0;
    std::size_t preempt_exits = 0;
};

namespace {

bool no_call(const std::string &s) {
    static const std::regex call(R"([A-Za-z_][A-Za-z0-9_:]*\s*\()");
    return !std::regex_search(s, call);
}

std::size_t arg_end(const std::string &line, std::size_t at) {
    int depth = 0;
    for (; at < line.size(); ++at) {
        const char ch = line[at];
        if (ch == '(') ++depth;
        else if (ch == ')') {
            if (depth == 0) return at;
            --depth;
        } else if (ch == ',' && depth == 0) return at;
    }
    return std::string::npos;
}

// The hot form of a line with one access, or an empty text if the line is not safe.
std::string hot_line(const std::string &line, std::size_t number) {
    static const std::regex tok(R"((^|[^A-Za-z0-9_:])(ld8|ld16|ld32|ld64|ld128|st8|st16|st32|st64|st128|lwl|lwr|ldl|ldr|swl|swr|sdl|sdr)\()");
    static const std::regex safe(
        R"(^    (\{ )?(const (bool|std::uint32_t) t = ([^;]*); )?(c\.r\[(\d+)\]\.sd\[0\] = static_cast<std::int32_t>\(0x[0-9A-Fa-f]+u\); )?(if \((.*)\) \{ )?([^;{}]*)$)");
    static const std::regex wrap(R"((^|[^A-Za-z0-9_:])(set32|set64|if)\s*\()");
    std::sregex_iterator it(line.begin(), line.end(), tok), end;
    if (it == end || std::next(it) != end) return {};
    const std::smatch &m = *it;
    const std::string name = m[2].str();
    const std::string prefix = line.substr(0, static_cast<std::size_t>(m.position(2)));
    std::smatch p;
    if (!std::regex_match(prefix, p, safe)) return {};
    if (!no_call(p[4].str()) || !no_call(p[8].str()) || !no_call(std::regex_replace(p[9].str(), wrap, "$1"))) return {};
    if (p[2].matched && p[5].matched && p[4].str().find("c.r[" + p[6].str() + "]") != std::string::npos) return {};
    std::size_t a0 = static_cast<std::size_t>(m.position(0) + m.length(0));
    const bool unaligned = name.back() == 'l' || name.back() == 'r';  // lwl, lwr, ldl, ldr, swl, swr, sdl, sdr
    if (unaligned) {
        const std::size_t comma = arg_end(line, a0);
        if (comma == std::string::npos || line[comma] != ',') return {};
        a0 = comma + 1;
        while (a0 < line.size() && line[a0] == ' ') ++a0;
    }
    const std::size_t a1 = arg_end(line, a0);
    if (a1 == std::string::npos) return {};
    const bool store = name[0] == 's';
    std::string macro = unaligned ? (store ? "PS2_HOT_UST" : "PS2_HOT_U") : (store ? "PS2_HOT_ST" : "PS2_HOT");
    std::string mask = unaligned ? std::format(", {}u", name[1] == 'w' ? 3 : 7) : std::string();
    // the access of the hot function has the letter h before its name and gets the host address from the guard
    const std::size_t at = static_cast<std::size_t>(m.position(2));
    return line.substr(0, at) + "h" + line.substr(at, a0 - at) + std::format("{}({}{}, {}u)", macro, line.substr(a0, a1 - a0), mask, number) +
           line.substr(a1);
}

bool has_access(const std::string &line) {
    static const std::regex tok(R"((^|[^A-Za-z0-9_:])(ld8|ld16|ld32|ld64|ld128|st8|st16|st32|st64|st128|lwl|lwr|ldl|ldr|swl|swr|sdl|sdr)\()");
    return std::regex_search(line, tok);
}


// One guard for a group of accesses (CodegenOptions::guard_groups, option --guard-groups of eerecomp).
// Reason: a function of a game reads and writes many fields through the same pointer. Each access of the hot function
// has its own guard, thus about one of ten instructions of the hot code is a guard.
// A group is a sequence of accesses that have the same base register and constant offsets. Between the first and the
// last access of a group there is no label, no branch, no call that gets the Cpu and no write of the base register.
// Thus all accesses of the group run if the first access runs. The first access (PS2_HOT_G, PS2_HOT_ST_G) has the
// guard for the address range of the group. The other accesses (PS2_HOT_N, PS2_HOT_ST_N) have no guard.
// If one address of the group is not in the RAM or the scratchpad, the hot function leaves at the first access. The
// slow function then does all accesses of the group, thus the result is the same.
// With base (CodegenOptions::group_base, option --group-base) the first access (PS2_HOT_GB, PS2_HOT_ST_GB) also writes
// the host address of the reference address to the local variable ps2_gb<register>. The reference address is the base
// register plus the lowest offset of the group. The other accesses (PS2_HOT_NB, PS2_HOT_ST_NB) use this variable plus
// a constant that is not negative. Reason: each guest address is 32 bits, thus without the variable each access needs
// its own 32-bit add before the host access. The guard of the group passes only if all addresses of the group are in
// the RAM or in one window of the scratchpad, without an overflow at 2^32. There the host address is linear (host() in
// memory.hpp). An aligned access (& ~15u) uses the variable with the low 4 bits set to 0, if the distance to the
// reference address is a multiple of 16. The RAM and the scratchpad start at a multiple of 16 on the host.
// The registers of the variables go to "bases". split_hot_slow declares the variables at the start of the hot function.
std::string group_guards(const std::string &hot, SplitCount &count, bool base, std::set<int> &bases) {
    struct Access {
        std::size_t line, pos, len, stmt;
        long lo, hi, off;
        bool store, mask;
        std::string addr, number;
    };
    static const std::regex acc(
        R"(\b(hld|hst)(8|16|32|64|128)\((PS2_HOT|PS2_HOT_ST)\((\(c\.r\[(\d+)\]\.w\[0\](?: \+ (\d+)u)?\)( & ~15u)?), (\d+)u\))");
    static const std::regex write(R"(c\.r\[(\d+)\](?:\.\w+\[\d\])? (?:[-+|&^]|<<|>>)?= |c\.r\[(\d+)\](?=[,);]))");
    static const std::regex cpu_call(R"(\(c[,)])");
    constexpr long kMaxSpan = 4000;  // much less than the scratchpad (16 KiB): the guard tests the two ends of the range

    std::vector<std::string> lines;
    for (std::size_t a = 0; a < hot.size();) {
        std::size_t b = hot.find('\n', a);
        if (b == std::string::npos) b = hot.size();
        lines.push_back(hot.substr(a, b - a));
        a = b + 1;
    }
    std::map<int, std::vector<Access>> open;
    std::vector<std::vector<std::pair<Access, std::string>>> edits(lines.size());
    const auto span = [](const std::vector<Access> &g) {
        long lo = g[0].lo, hi = g[0].hi;
        for (const Access &a : g) lo = std::min(lo, a.lo), hi = std::max(hi, a.hi);
        // the head gives the address after its mask: this can be 15 bytes below the address of the base and the offset
        return std::pair<long, long>(lo, hi - lo + (g[0].mask ? 15 : 0));
    };
    const auto close = [&](int base_reg) {
        const auto it = open.find(base_reg);
        if (it == open.end()) return;
        const std::vector<Access> &g = it->second;
        if (g.size() > 1) {
            const auto [lo, size] = span(g);
            // the base form needs the first access in a statement before the other accesses (order of evaluation)
            bool based = base;
            for (std::size_t i = 1; i < g.size(); ++i) based = based && (g[i].line != g[0].line || g[i].stmt != g[0].stmt);
            long ref = g[0].off;
            for (const Access &a : g) ref = std::min(ref, a.off);
            const std::string var = std::format("ps2_gb{}", base_reg);
            const auto pointer = [&](const Access &a) {
                const long delta = a.off - ref;
                const std::string plus = delta ? std::format(" + {}u", delta) : "";
                if (!a.mask) return var + plus;
                if (delta % 16 == 0) return std::format("(({} & ps2::kHotLine){})", var, plus);
                return std::format("(({}{}) & ps2::kHotLine)", var, plus);
            };
            for (std::size_t i = 0; i < g.size(); ++i) {
                const Access &a = g[i];
                const std::string name = a.store ? "PS2_HOT_ST" : "PS2_HOT";
                const std::string d = std::format("{}u", static_cast<std::uint32_t>(lo - a.off));
                std::string text;
                if (!based)
                    text = i == 0 ? std::format("{}_G({}, {}, {}u, {}u)", name, a.addr, d, size, a.number)
                                  : std::format("{}_N({}, {}u)", name, a.addr, a.number);
                else if (i == 0)
                    text = std::format("{}_GB({}, {}, {}u, {}u, {}, (c.r[{}].w[0]{}), {})", name, a.addr, d, size, a.number, var,
                                       base_reg, ref ? std::format(" + {}u", static_cast<std::uint32_t>(ref)) : "", pointer(a));
                else
                    text = std::format("{}_NB({}, {}u)", name, pointer(a), a.number);
                edits[a.line].push_back({a, text});
            }
            count.grouped += g.size() - 1;
            if (based) {
                count.based += g.size() - 1;
                bases.insert(base_reg);
            }
        }
        open.erase(it);
    };
    const auto close_all = [&] {
        while (!open.empty()) close(open.begin()->first);
    };
    for (std::size_t n = 0; n < lines.size(); ++n) {
        const std::string &l = lines[n];
        if (!l.starts_with("    ") || l.find("_RZ(") != std::string::npos || l.find("fpcr") != std::string::npos) {
            close_all();
            continue;
        }
        std::size_t cut = std::string::npos;
        for (const char *word : {"if (", "goto ", "return", "while (", "for (", "do {", "switch ("}) cut = std::min(cut, l.find(word));
        const std::size_t end = std::min(cut, l.size());
        for (std::size_t s0 = 0; s0 < end;) {
            const std::size_t s1 = std::min(l.find(';', s0), end);
            const auto first = l.begin() + static_cast<std::ptrdiff_t>(s0), last = l.begin() + static_cast<std::ptrdiff_t>(s1);
            bool store = false;
            for (std::sregex_iterator it(first, last, acc), none; it != none; ++it) {
                const std::smatch &m = *it;
                Access a;
                a.line = n;
                a.stmt = s0;
                a.pos = s0 + static_cast<std::size_t>(m.position(3));
                a.len = static_cast<std::size_t>(m.position(0) + m.length(0) - m.position(3));
                a.store = m[1].str() == "hst";
                a.mask = m[7].matched;
                a.addr = m[4].str();
                a.number = m[8].str();
                const std::uint32_t raw = m[6].matched ? static_cast<std::uint32_t>(std::stoul(m[6].str())) : 0u;
                a.off = static_cast<std::int32_t>(raw);
                const long bytes = std::stol(m[2].str()) / 8;
                a.lo = a.mask ? a.off - 15 : a.off;
                a.hi = a.mask ? a.off + 15 : a.off + bytes - 1;
                store = store || a.store;
                const int reg = std::stoi(m[5].str());
                if (const auto g = open.find(reg); g != open.end()) {
                    std::vector<Access> test = g->second;
                    test.push_back(a);
                    if (span(test).second > kMaxSpan) close(reg);
                }
                open[reg].push_back(a);
            }
            // a store gives its register as a value. Each other statement can write a register that it names.
            if (!store)
                for (std::sregex_iterator it(first, last, write), none; it != none; ++it)
                    close(std::stoi((*it)[1].matched ? (*it)[1].str() : (*it)[2].str()));
            if (std::regex_search(first, last, cpu_call)) close_all();
            s0 = s1 + 1;
        }
        if (cut != std::string::npos) close_all();
    }
    close_all();
    std::string out;
    for (std::size_t n = 0; n < lines.size(); ++n) {
        std::string l = lines[n];
        std::sort(edits[n].begin(), edits[n].end(), [](const auto &a, const auto &b) { return a.first.pos > b.first.pos; });
        for (const auto &[a, text] : edits[n]) l.replace(a.pos, a.len, text);
        out += l + '\n';
    }
    return out;
}

// The preemption check of a back edge leaves the hot function (CodegenOptions::preempt_exit, option --preempt-exit of
// eerecomp). Reason: a back edge of a hot function had the check "if (c.budget < 0 && preempt(c)) { ... }" in the loop.
// preempt gets the Cpu, thus the compiler must expect that it changed each register. It loaded the registers that the
// loop does not change again in each pass, and it did not keep them in host registers (KNOWLEDGE K307 of fpga-recomp).
// With the pass the check leaves the hot function with a tail call to <unit>_pre. That function calls preempt and goes
// back to the hot function at the entry of the label. Then the loop has no call. Only a label with an entry number of
// the hot function gets the change. The address for kUnwind goes to the static variable <unit>_pc, not to c.pc: the
// pc of the Cpu stays as before for preempt. The result is the same: preempt runs at the same point, and the code
// continues at the same label.
std::string preempt_exits(const std::string &hot, const std::string &fn, const std::map<std::string, std::string> &ids,
                          std::size_t &count) {
    static const std::string head = "if (c.budget < 0 && preempt(c)) { c.pc = ";
    static const std::string mid = " | kUnwind; return; } goto ";
    std::string out;
    std::size_t a = 0;
    for (std::size_t p; (p = hot.find(head, a)) != std::string::npos;) {
        const std::size_t pc_at = p + head.size();
        const std::size_t m = hot.find(mid, pc_at);
        const std::size_t semi = m == std::string::npos ? m : hot.find(';', m + mid.size());
        if (semi == std::string::npos || hot.find('\n', pc_at) < semi) {
            out += hot.substr(a, pc_at - a);
            a = pc_at;
            continue;
        }
        const std::string pc = hot.substr(pc_at, m - pc_at), label = hot.substr(m + mid.size(), semi - m - mid.size());
        const auto id = ids.find(label);
        if (id == ids.end()) {
            out += hot.substr(a, semi + 1 - a);
            a = semi + 1;
            continue;
        }
        out += hot.substr(a, p - a);
        out += std::format("if (c.budget < 0) [[unlikely]] {{ {}_pc = {}; [[clang::musttail]] return {}_pre(c, {}u, depth); }} goto {};", fn, pc,
                           fn, id->second, label);
        a = semi + 1;
        ++count;
    }
    out += hot.substr(a);
    return out;
}

// The budget of a hot function in a local variable (CodegenOptions::local_budget, option --local-budget of eerecomp).
// Reason: each block of a hot function loads c.budget, subtracts its cost and stores the result. The compiler must keep
// the store, because each guard can leave the function. The next block loads the value again.
// With the pass the hot function uses the local variable "bud". The compiler keeps it in a register. The value goes to
// the Cpu before each return and before each call that gets the Cpu (statement expressions), and it comes back after
// the call. The tail call to the slow function at slow_exit gets it from split_hot_slow. The slow function does not
// change. The arithmetic does not change, thus the result is the same.
// The inline helpers fpu_compare and mmi:: get the Cpu, but they do not use the budget: they need no copy.
// The pass returns false for a call with the Cpu that it does not know. Then the caller keeps the old text.
bool local_budget(std::string &text, std::size_t &calls) {
    static const std::set<std::string> plain = {"call", "breakpoint", "bad_entry", "dispatch", "syscall", "trap", "stop",
                                                 "probe", "set_interrupts", "mtc0", "ctc1", "ctc2", "vcallms", "vu0_wait",
                                                 "mtperf"};
    static const std::set<std::string> value = {"preempt", "mfc0", "cfc1", "cfc2", "eret", "cpcond0", "vu0_busy", "mfperf"};
    static const std::regex unit_fn(R"((.*_)?unit_[0-9A-F]{4})");
    static const std::regex cpu_call(R"(([A-Za-z_][A-Za-z0-9_:]*)\(c[,)])");
    const auto word = [](char ch) { return std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == ':' || ch == '.'; };
    std::string out;
    for (std::size_t a = 0; a < text.size();) {
        std::size_t b = text.find('\n', a);
        if (b == std::string::npos) b = text.size();
        std::string l = text.substr(a, b - a);
        a = b + 1;
        for (std::size_t p = 0; (p = l.find("c.budget", p)) != std::string::npos;) {
            if (p > 0 && word(l[p - 1])) { p += 8; continue; }
            l.replace(p, 8, "bud");
            p += 3;
        }
        // each return (also a tail call) gives the value to the Cpu first
        for (std::size_t p = 0; (p = l.find("return", p)) != std::string::npos;) {
            const std::size_t e = p + 6;
            if ((p > 0 && word(l[p - 1])) || (e < l.size() && word(l[e]))) { p = e; continue; }
            std::size_t start = p;
            static const std::string tail = "[[clang::musttail]] ";
            if (start >= tail.size() && l.compare(start - tail.size(), tail.size(), tail) == 0) start -= tail.size();
            int depth = 0;
            std::size_t end = e;
            for (; end < l.size(); ++end) {
                if (l[end] == '(') ++depth;
                else if (l[end] == ')') --depth;
                else if (l[end] == ';' && depth == 0) break;
            }
            if (end == l.size()) return false;
            const std::string wrapped = "{ c.budget = bud; " + l.substr(start, end + 1 - start) + " }";
            l.replace(start, end + 1 - start, wrapped);
            p = start + wrapped.size();
        }
        // each call that gets the Cpu: the value goes to the Cpu before the call and comes back after it
        for (std::size_t p = 0;;) {
            std::smatch m;
            const std::string rest = l.substr(p);
            if (!std::regex_search(rest, m, cpu_call)) break;
            const std::size_t at = p + static_cast<std::size_t>(m.position(0));
            const std::string name = m[1].str();
            const std::size_t open = at + name.size();
            if ((at > 0 && word(l[at - 1])) || name == "c" || name.starts_with("mmi::") || name == "fpu_compare" ||
                (at >= 7 && l.compare(at - 7, 7, "return ") == 0)) {
                p = open + 1;
                continue;
            }
            const bool is_value = value.contains(name);
            if (!is_value && !plain.contains(name) && !std::regex_match(name, unit_fn)) return false;
            int depth = 0;
            std::size_t close = open;
            for (; close < l.size(); ++close) {
                if (l[close] == '(') ++depth;
                else if (l[close] == ')' && --depth == 0) break;
            }
            if (close == l.size()) return false;
            const std::string expr = l.substr(at, close + 1 - at);
            const std::string wrapped = is_value ? "({ c.budget = bud; const auto ps2_r = " + expr + "; bud = c.budget; ps2_r; })"
                                                 : "({ c.budget = bud; " + expr + "; bud = c.budget; })";
            l.replace(at, close + 1 - at, wrapped);
            p = at + wrapped.size();
            ++calls;
        }
        out += l;
        if (b < text.size()) out += '\n';
    }
    text = out;
    return true;
}

// Inline operations of the hot segments (CodegenOptions::hot_inline, option --hot-inline of eerecomp).
// Reason: clang with PGO inlines the VU0 macro operations and the FPU operations at the calls that its estimate of the
// block frequencies shows as hot. In a hot unit function this estimate is not stable: a small change of the control
// flow (for example --local-budget) moves many hot operations out of line again.
// A segment starts at a label of the hot function and after each line with a branch (goto to a label, return). The key
// of a segment is "<label> <number>": the last label before it and the count of segments after that label (0 is the
// segment that starts at the label). A line that leaves to the slow function does not end a segment.
// In each marked segment the pass puts PS2_HOT_INLINE (runtime/include/ps2/attr.hpp) before each statement with one
// of the operations below. scripts/hot_inline.py makes the list of hot segments from a PGO profile. The slow function
// does not change, and the arithmetic does not change.
std::string hot_inline(const std::string &hot, const std::set<std::string> &keys, bool all, std::size_t &count) {
    static const std::regex op(
        R"((^    |\{ |; )(vu::(add|addbc|sub|subbc|mul|mulbc|madd|maddbc|msub|msubbc|adda|addabc|suba|subabc|mula|mulabc|)"
        R"(madda|maddabc|msuba|msubabc|opmula|opmsub)(_rz\(|_rzd\(ps2_hi, |\()c\.vu0, |(c\.f\[\d+\]|c\.facc) = fp::(ee::add|ee::sub|ee::mul|)"
        R"(ee::madd|ee::msub|ee::div|cvt_s_w|cvt_w_s)\())");
    static const std::regex label_line(R"(^([A-Za-z_][A-Za-z0-9_]*):$)");
    static const std::regex branch(R"(\bgoto (?!slow_exit\b)|\breturn\b)");
    std::string out, label = "-";
    std::size_t segment = 0;
    std::smatch m;
    for (std::size_t a = 0; a < hot.size();) {
        std::size_t b = hot.find('\n', a);
        if (b == std::string::npos) b = hot.size();
        std::string l = hot.substr(a, b - a);
        a = b + 1;
        if (std::regex_match(l, m, label_line)) {
            label = m[1].str();
            segment = 0;
        } else if (all || keys.contains(std::format("{} {}", label, segment))) {
            std::string marked;
            std::size_t from = 0;
            for (std::sregex_iterator it(l.begin(), l.end(), op), none; it != none; ++it) {
                const std::size_t at = static_cast<std::size_t>(it->position(2));
                marked += l.substr(from, at - from) + "PS2_HOT_INLINE ";
                from = at;
                ++count;
            }
            l = marked + l.substr(from);
        }
        if (std::regex_search(l, branch)) ++segment;
        out += l;
        if (b < hot.size()) out += '\n';
    }
    return out;
}

}

// eerecomp --unit-cc: the unit functions (also _slow, _pre and the leaf functions) get the macro PS2_UNIT_CC (ps2/attr.hpp).
// With PS2_PRESERVE_NONE (cmake option of the runtime, clang 19 or later) it is the calling convention preserve_none.
const char *unit_cc(const CodegenOptions &options) { return options.unit_cc ? "PS2_UNIT_CC " : ""; }

std::string split_hot_slow(const std::string &text, const std::string &fn, SplitCount &count, const CodegenOptions &options) {
    const bool groups = options.guard_groups, budget = options.local_budget;
    const char *const cc = unit_cc(options);
    std::vector<std::string> lines;
    for (std::size_t a = 0; a < text.size();) {
        std::size_t b = text.find('\n', a);
        if (b == std::string::npos) b = text.size();
        lines.push_back(text.substr(a, b - a));
        a = b + 1;
    }
    const std::string head = std::format("{}void {}(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth) {{", cc, fn);
    const auto fail = [&] { return group_macro_ops(text, false); };
    std::size_t h = 0;
    while (h < lines.size() && lines[h] != head) ++h;
    if (h == lines.size()) return fail();
    // the end of the function: the line "}" before the line "}" of the namespace
    std::size_t ns = lines.size();
    while (ns > h && lines[ns - 1] != "}") --ns;
    if (ns <= h + 1) return fail();
    std::size_t fend = ns - 1;
    while (fend > h && lines[fend - 1] != "}") --fend;
    if (fend <= h + 1) return fail();
    --fend;  // index of the line "}" of the function
    std::size_t d = h + 1;
    while (d < fend && lines[d] != "dispatch_entry:") ++d;
    std::size_t s_end = d;
    while (s_end < fend && lines[s_end] != "    }") ++s_end;
    if (d == fend || s_end == fend) return fail();

    static const std::regex entry_case(R"(^    case (\d+)u: goto ([A-Za-z_][A-Za-z0-9_]*);$)");
    static const std::regex label_line(R"(^([A-Za-z_][A-Za-z0-9_]*):$)");
    std::map<std::string, std::string> ids;
    std::string fallback;
    std::smatch m;
    for (std::size_t i = d; i <= s_end; ++i) {
        if (std::regex_match(lines[i], m, entry_case)) ids[m[2].str()] = m[1].str();
        else if (lines[i].starts_with("    default:")) fallback = lines[i];
    }
    if (fallback.empty()) return fail();

    std::string hot, slow;
    std::size_t number = 0;
    for (std::size_t i = s_end + 1; i < fend; ++i) {
        const std::string &l = lines[i];
        if (std::regex_match(l, m, label_line)) {
            hot += l + '\n';
            slow += l + '\n';
            if (const auto id = ids.find(m[1].str()); id != ids.end())
                slow += std::format("    [[clang::musttail]] return {}(c, {}u, depth);\n", fn, id->second);
            continue;
        }
        if (!has_access(l)) {
            hot += l + '\n';
            slow += l + '\n';
            continue;
        }
        ++number;
        const std::string guarded = hot_line(l, number);
        if (guarded.empty()) {
            hot += std::format("    {{ entry = {}u; goto slow_exit; }}\n", number);
            ++count.exits;
        } else {
            hot += guarded + '\n';
            ++count.guards;
        }
        slow += std::format("S_{}:\n", number) + l + '\n';
    }
    if (number == 0) return fail();

    // the macro groups of the hot function: the guard of an access in a group sets the old FPCR before it leaves
    hot = group_macro_ops(hot, options.defer_high, options.long_groups);
    std::set<int> bases;
    if (groups) hot = group_guards(hot, count, options.group_base, bases);
    if (options.hot_inline_all || !options.hot_inline.empty()) hot = hot_inline(hot, options.hot_inline, options.hot_inline_all, count.inlined);
    std::size_t exits = 0;
    if (options.preempt_exit) hot = preempt_exits(hot, fn, ids, exits);
    count.preempt_exits += exits;

    std::string out;
    for (std::size_t i = 0; i < h; ++i) out += lines[i] + '\n';
    out += std::format("__attribute__((cold, noinline)) static {}void {}_slow(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth);\n\n", cc, fn);
    if (exits) {
        out.pop_back();
        out += std::format("\n{1}void {0}(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth);\n"
                           "static std::uint32_t {0}_pc;\n"
                           "[[gnu::noinline]] static {1}void {0}_pre(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth) {{\n"
                           "    if (preempt(c)) {{ c.pc = {0}_pc | kUnwind; return; }}\n"
                           "    [[clang::musttail]] return {0}(c, entry, depth);\n"
                           "}}\n\n",
                           fn, cc);
    }
    out += std::format("{}void {}(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth) {{\n", cc, fn);
    if (!bases.empty()) {
        std::string list;
        for (const int r : bases) list += std::format("{}ps2_gb{} = 0", list.empty() ? "" : ", ", r);
        out += "    std::uintptr_t " + list + ";\n";
    }
    std::string body;
    for (std::size_t i = h + 1; i <= s_end; ++i) body += lines[i] + '\n';
    body += hot + "    return;\n";
    std::size_t calls = 0;
    if (budget && local_budget(body, calls)) {
        ++count.budget_units;
        count.budget_calls += calls;
        out += "    std::int32_t bud = c.budget;\n" + body;
        out += std::format("slow_exit:\n    c.budget = bud;\n    [[clang::musttail]] return {}_slow(c, entry, depth);\n}}\n\n", fn);
    } else {
        out += body;
        out += std::format("slow_exit:\n    [[clang::musttail]] return {}_slow(c, entry, depth);\n}}\n\n", fn);
    }
    out += std::format("static {}void {}_slow(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth) {{\n", cc, fn);
    for (std::size_t i = h + 1; i < d; ++i) out += lines[i] + '\n';
    out += "    switch (entry) {\n";
    for (std::size_t k = 1; k <= number; ++k) out += std::format("    case {}u: goto S_{};\n", k, k);
    out += fallback + "\n    }\n";
    out += std::format("dispatch_entry:\n    [[clang::musttail]] return {}(c, entry, depth);\n", fn);
    out += slow;
    for (std::size_t i = fend; i < lines.size(); ++i) out += lines[i] + (i + 1 < lines.size() ? "\n" : "");
    if (!text.empty() && text.back() == '\n' && (out.empty() || out.back() != '\n')) out += '\n';
    return out;
}

// Leaf functions (CodegenOptions::leaf_lines, option --leaf-functions of eerecomp). A hot unit function saves many
// registers and goes to an entry through a jump table. A small leaf function pays this cost at each call. This pass runs
// after all units of the main program are written. For each target of a direct call (unit_X(c, N, depth + 1u)) it looks
// at the region of the hot function from the label of the entry to the first return through r31. The region becomes a
// copy in its own function unit_X_lN when it has:
//  - no call, no tail call, no preemption check, no back edge and no goto out of the region,
//  - at most leaf_lines lines and balanced braces (a group of VU0 macro operations ends in the region),
//  - the guard of each group base (PS2_HOT_GB) in the region before the accesses of the group (PS2_HOT_NB).
// The function has the prototype of the unit function. A guard that fails goes to the slow function of the unit with its
// key, as in the unit function. The direct calls go to the leaf function. The unit function keeps the region for its
// entry switch, the hand-backs of the slow function and the indirect calls. Needs the local budget: the region must end
// with the store of the budget.
namespace leaf {

constexpr std::string_view kEnd = "c.pc = t; { c.budget = bud; return; } }";

std::size_t count_of(const std::string &s, std::string_view what) {
    std::size_t n = 0;
    for (std::size_t at = s.find(what); at != std::string::npos; at = s.find(what, at + what.size())) ++n;
    return n;
}

// Calls "unit_XXXX(c, N, depth + 1u)" of the main program in a text: f(start, end, unit name, entry).
template <typename F>
void for_each_call(const std::string &text, F &&f) {
    static constexpr std::string_view tail = "u, depth + 1u)";
    for (std::size_t at = text.find("unit_"); at != std::string::npos; at = text.find("unit_", at + 1)) {
        if (at > 0 && (std::isalnum(static_cast<unsigned char>(text[at - 1])) || text[at - 1] == '_')) continue;
        if (at + 13 > text.size()) break;
        bool hex4 = true;
        for (std::size_t k = at + 5; k < at + 9; ++k) hex4 = hex4 && (std::isdigit(static_cast<unsigned char>(text[k])) || (text[k] >= 'A' && text[k] <= 'F'));
        if (!hex4 || text.compare(at + 9, 4, "(c, ") != 0) continue;
        std::size_t q = at + 13;
        while (q < text.size() && std::isdigit(static_cast<unsigned char>(text[q]))) ++q;
        if (q == at + 13 || q - (at + 13) > 6 || text.compare(q, tail.size(), tail) != 0) continue;
        f(at, q + tail.size(), text.substr(at, 9), static_cast<std::uint32_t>(std::stoul(text.substr(at + 13, q - (at + 13)))));
    }
}

std::optional<std::string> region(const std::string &body, const std::string &label, std::size_t max_lines) {
    const std::size_t at = body.find("\n" + label + ":\n");
    if (at == std::string::npos) return std::nullopt;
    const std::size_t end = body.find(kEnd, at);
    const std::size_t stop = end == std::string::npos ? end : body.find('\n', end);
    if (stop == std::string::npos) return std::nullopt;
    const std::string part = body.substr(at + 1, stop - at);
    if (count_of(part, "\n") > max_lines) return std::nullopt;
    for (const std::string_view bad : {"depth + 1u", "musttail", "dispatch_entry", "kUnwind", "preempt", "call(c", "dispatch(c"})
        if (part.find(bad) != std::string::npos) return std::nullopt;
    std::map<std::string, std::size_t> labels;
    static const std::regex label_line(R"(^([A-Za-z_][A-Za-z0-9_]*):$)");
    std::smatch m;
    for (std::size_t a = 0; a < part.size();) {
        const std::size_t b = part.find('\n', a);
        const std::string l = part.substr(a, b - a);
        if (std::regex_match(l, m, label_line)) labels[m[1].str()] = a;
        a = b + 1;
    }
    for (std::size_t g = part.find("goto "); g != std::string::npos; g = part.find("goto ", g + 5)) {
        const std::size_t e = part.find(';', g);
        const std::string target = part.substr(g + 5, e - g - 5);
        if (target == "slow_exit") continue;
        const auto it = labels.find(target);
        if (it == labels.end() || it->second < g) return std::nullopt;  // out of the region, or a back edge
    }
    if (count_of(part, "{") != count_of(part, "}")) return std::nullopt;
    if (count_of(part, "vu::fpcr_on") != count_of(part, "vu::fpcr_off(fpcr_old); }")) return std::nullopt;
    for (std::size_t n = part.find("_NB(ps2_gb"); n != std::string::npos; n = part.find("_NB(ps2_gb", n + 1)) {
        std::size_t e = n + 10;  // "ps2_gb" and the number of the register
        while (e < part.size() && std::isdigit(static_cast<unsigned char>(part[e]))) ++e;
        const std::string base = part.substr(n + 4, e - n - 4);
        bool set = false;
        for (std::size_t g = part.find("_GB("); g != std::string::npos && g < n && !set; g = part.find("_GB(", g + 1)) {
            const std::size_t semicolon = part.find(';', g), b = part.find(", " + base + ", ", g);
            set = b < n && b < semicolon;
        }
        if (!set) return std::nullopt;
    }
    const std::size_t ra = part.rfind("c.r[31].w[0]");
    if (ra == std::string::npos || part.size() - ra > 300) return std::nullopt;
    return part;
}

}  // namespace leaf

struct LeafCount {
    std::size_t functions = 0, sites = 0;
};

LeafCount leaf_functions(const fs::path &dir, const std::vector<std::string> &names, std::size_t max_lines, const char *cc,
                         std::ostringstream &header) {
    LeafCount count;
    std::map<std::string, std::string> text;
    for (const std::string &n : names) {
        if (!n.starts_with("unit_")) continue;
        std::ifstream in(dir / (n + ".cpp"), std::ios::binary);
        text[n] = std::string((std::istreambuf_iterator<char>(in)), {});
    }
    std::set<std::pair<std::string, std::uint32_t>> targets;
    for (const auto &[n, t] : text)
        leaf::for_each_call(t, [&](std::size_t, std::size_t, const std::string &unit, std::uint32_t entry) { targets.insert({unit, entry}); });
    std::map<std::pair<std::string, std::uint32_t>, std::string> leaves;
    static const std::regex entry_case(R"(^    case (\d+)u: goto ([A-Za-z_][A-Za-z0-9_]*);$)");
    std::smatch m;
    for (auto &[n, t] : text) {
        const std::size_t h0 = t.find(std::format("\n{}void {}(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth) {{\n", cc, n));
        const std::size_t h1 = h0 == std::string::npos ? h0 : t.find("\nslow_exit:\n", h0);
        if (h1 == std::string::npos) continue;
        const std::string body = t.substr(h0, h1 - h0);
        std::string decl;
        std::map<std::uint32_t, std::string> cases;
        for (std::size_t a = 1; a < body.size();) {
            const std::size_t b = body.find('\n', a);
            const std::string l = body.substr(a, b - a);
            if (l.starts_with("    std::uintptr_t ps2_gb")) decl = "    [[maybe_unused]] " + l.substr(4) + '\n';
            else if (std::regex_match(l, m, entry_case)) cases[static_cast<std::uint32_t>(std::stoul(m[1].str()))] = m[2].str();
            else if (l.starts_with("    default:")) break;
            a = b + 1;
        }
        std::string functions;
        for (auto it = targets.lower_bound({n, 0}); it != targets.end() && it->first == n; ++it) {
            const auto c = cases.find(it->second);
            if (c == cases.end()) continue;
            const std::optional<std::string> part = leaf::region(body, c->second, max_lines);
            if (!part) continue;
            const std::string fn = std::format("{}_l{}", n, it->second);
            leaves[*it] = fn;
            functions += std::format("\n// The leaf function of the entry {} ({}): a copy of its region in {} (--leaf-functions).\n"
                                     "{}void {}(PS2_NE Cpu &__restrict c, std::uint32_t entry, std::uint32_t depth) {{\n{}"
                                     "    std::int32_t bud = c.budget;\n{}slow_exit:\n    c.budget = bud;\n"
                                     "    [[clang::musttail]] return {}_slow(c, entry, depth);\n}}\n",
                                     it->second, c->second, n, cc, fn, decl, *part, n);
        }
        if (functions.empty()) continue;
        const std::size_t end = t.find("\n}\n", h1);
        if (end == std::string::npos) throw std::runtime_error("leaf functions: no end of the hot function of " + n);
        t.insert(end + 3, functions);
    }
    for (auto &[n, t] : text) {
        std::string out;
        std::size_t last = 0;
        leaf::for_each_call(t, [&](std::size_t at, std::size_t end, const std::string &unit, std::uint32_t entry) {
            const auto l = leaves.find({unit, entry});
            if (l == leaves.end()) return;
            out.append(t, last, at - last);
            out += l->second + "(c, 0u, depth + 1u)";
            last = end;
            ++count.sites;
        });
        out.append(t, last);
        write_if_changed(dir / (n + ".cpp"), out);
    }
    for (const auto &[key, fn] : leaves) header << cc << "void " << fn << "(PS2_NE ps2::Cpu &c, std::uint32_t entry, std::uint32_t depth);\n";
    count.functions = leaves.size();
    return count;
}

struct UnitRow {
    std::uint32_t base;
    std::uint32_t size;
    std::string function;
    std::string table;
};

constexpr unsigned kMaxNesting = 8;

class Generator {
public:
    Generator(const Translation &t, const CodegenOptions &options)
        : image_(*t.image), p_(*t.program), links_(t.links), prefix_(t.prefix), relocatable_(t.relocatable), options_(options),
          layout_(*t.program, options.unit_bits) {}

    const SplitCount &split() const { return split_; }

    std::vector<UnitRow> run() {
        add_required_entries();
        assign_ids();
        std::vector<UnitRow> rows;
        for (std::uint32_t u = 0; u < layout_.count(); ++u)
            if (has_code_[u]) {
                write_unit(u);
                rows.push_back({layout_.base_of(u), layout_.size(), unit_name(u), table_name(u)});
            }
        if (unserved_ && !options_.quiet)
            std::fprintf(stderr, "eerecomp: note: %zu branch targets of %s had no label in their unit and leave through the dispatcher\n", unserved_,
                         prefix_.empty() ? "the program" : prefix_.c_str());
        return rows;
    }

private:
    std::string unit_name(std::uint32_t u) const { return std::format("{}unit_{:04X}", prefix_, u); }
    std::string table_name(std::uint32_t u) const { return std::format("{}entries_{:04X}", prefix_, u); }
    std::string pc(std::uint32_t a) const { return relocatable_ ? std::format("(B + {})", hex(a)) : hex(a); }
    std::string rebase() const { return relocatable_ ? "c.base = B; " : ""; }

    const Link *link_at(std::uint32_t a) const {
        if (!links_) return nullptr;
        const auto it = links_->find(a);
        return it == links_->end() ? nullptr : &it->second;
    }

    bool dynamic_jump(std::uint32_t a) const {
        const Link *l = link_at(a);
        return l && l->kind == Fix::Jump && (l->external || !relocatable_);
    }

    std::optional<std::string> field(const Insn &i) const {
        const Link *l = link_at(i.pc);
        if (!l || (l->kind != Fix::High && l->kind != Fix::Low)) return std::nullopt;
        if (l->external || !relocatable_) return std::format("static_cast<std::uint32_t>(ld16({}))", pc(i.pc));
        if (l->kind == Fix::High) return std::format("((B + {}) >> 16)", hex(l->value + 0x8000u));
        return std::format("(B + {})", hex(i.uimm()));
    }

    std::string imm(const Insn &i) const {
        if (const auto e = field(i)) return " + static_cast<std::uint32_t>(static_cast<std::int16_t>(" + *e + "))";
        return offset(i.simm());
    }

    std::string address(const Insn &i) const { return "(" + w(i.rs()) + imm(i) + ")"; }

    std::string uimm(const Insn &i) const {
        if (const auto e = field(i)) return "(static_cast<std::uint64_t>(" + *e + ") & 0xFFFFull)";
        return std::format("{}ull", i.uimm());
    }

    Insn at(std::uint32_t a) const { return decode(*image_.word(a), a); }

    // The instruction at a that is executed there even if analysis never walked it: a branch in a delay slot sends
    // the fetch to the target of the branch before it, which can be the first instruction of unwalked code.
    Insn fetch(std::uint32_t a) const {
        if (p_.is_code(a)) return at(a);
        if ((a & 3u) == 0 && a >= p_.base && a < p_.end)
            if (const auto word = image_.word(a)) return decode(*word, a);
        return Insn{a, 0, Invalid};
    }

    void add_required_entries() {
        for (std::uint32_t a = p_.base; a < p_.end; a += 4) {
            if (!p_.is_code(a)) continue;
            const Insn i = at(a);
            const Flow fl = flow(i.op);
            if ((fl == Flow::Branch || fl == Flow::BranchLikely || fl == Flow::Jump || i.op == Jal) && !dynamic_jump(a)) {
                const std::uint32_t t = i.branch_target_of();
                if (p_.is_code(t) && layout_.unit_of(t) != layout_.unit_of(a)) p_.entries.insert(t);
            }
            const std::uint32_t next = a + 4;
            if (layout_.unit_of(next) != layout_.unit_of(a) && p_.is_code(next)) p_.entries.insert(next);
            if (has_delay_slot(i.op) && layout_.unit_of(a + 8) != layout_.unit_of(a) && p_.is_code(a + 8))
                p_.entries.insert(a + 8);
            if (has_delay_slot(i.op) && p_.is_code(a + 4) && complex_slot(at(a + 4))) {
                reach_of(i);
                for (const std::uint32_t t : reached_)
                    if (p_.is_code(t) && layout_.unit_of(t) != layout_.unit_of(a)) p_.entries.insert(t);
                for (const std::uint32_t t : called_)
                    if (p_.is_code(t)) p_.entries.insert(t);
                for (const std::uint32_t t : resumes_)
                    if (p_.is_code(t)) p_.entries.insert(t);
            }
        }
    }

    void assign_ids() {
        ids_.assign(layout_.count(), {});
        has_code_.assign(layout_.count(), false);
        for (std::uint32_t a = p_.base; a < p_.end; a += 4)
            if (p_.is_code(a)) has_code_[layout_.unit_of(a)] = true;
        for (std::uint32_t a : p_.entries) {
            if (!p_.is_code(a)) continue;
            auto &unit = ids_[layout_.unit_of(a)];
            const auto id = static_cast<std::uint16_t>(unit.size() + 1);
            unit.emplace(a, id);
        }
    }

    std::uint16_t id_of(std::uint32_t a) const {
        const auto &unit = ids_[layout_.unit_of(a)];
        const auto it = unit.find(a);
        if (it == unit.end()) throw std::runtime_error(std::format("no entry for {:08X}", a));
        return it->second;
    }

    bool in_unit(std::uint32_t a) const { return a >= base_ && a < base_ + layout_.size(); }

    void write_unit(std::uint32_t u) {
        base_ = layout_.base_of(u);
        labels_.clear();
        for (const auto &[a, id] : ids_[u]) labels_.insert(a);
        const std::uint32_t end = base_ + layout_.size();
        for (std::uint32_t a = base_; a < end; a += 4) {
            if (!p_.is_code(a)) continue;
            const Insn i = at(a);
            const Flow fl = flow(i.op);
            if ((fl == Flow::Branch || fl == Flow::BranchLikely || fl == Flow::Jump) && !dynamic_jump(a)) {
                const std::uint32_t t = i.branch_target_of();
                if (in_unit(t) && p_.is_code(t)) labels_.insert(t);
            }
            if (has_delay_slot(i.op) && p_.is_code(a + 4) && complex_slot(at(a + 4))) {
                reach_of(i);
                for (const std::uint32_t t : reached_)
                    if (in_unit(t) && p_.is_code(t)) labels_.insert(t);
            }
            if (has_delay_slot(i.op) && labels_.count(a + 4) && in_unit(a + 8)) labels_.insert(a + 8);
        }
        label_after_slots();

        out_.str({});
        out_ << "#include \"units.hpp\"\n\nnamespace gen {\n\nusing namespace ps2;\n\n";
        out_ << "const std::uint16_t " << table_name(u) << "[" << (layout_.size() / 4) << "] = {";
        std::vector<std::uint16_t> dense(layout_.size() / 4, 0);
        for (const auto &[a, id] : ids_[u]) dense[(a - base_) >> 2] = id;
        for (std::size_t k = 0; k < dense.size(); ++k) out_ << (k % 32 ? " " : "\n    ") << dense[k] << ",";
        out_ << "\n};\n\n";
        out_ << unit_cc(options_) << "void " << unit_name(u) << "(PS2_NE Cpu &c, std::uint32_t entry, std::uint32_t depth) {\n";
        if (relocatable_) out_ << "    [[maybe_unused]] const std::uint32_t B = c.base;\n";
        out_ << "dispatch_entry:\n    switch (entry) {\n";
        for (const auto &[a, id] : ids_[u]) out_ << "    case " << id << "u: goto " << label(a) << ";\n";
        out_ << "    default: bad_entry(c, " << pc(base_) << "); return;\n    }\n";

        pending_ = 0;
        bool falls = false, skip = false;
        for (std::uint32_t a = base_; a < end; a += 4) {
            if (!p_.is_code(a)) {
                if (falls) exit_to(a);
                falls = skip = false;
                continue;
            }
            const bool labelled = labels_.count(a) != 0;
            if (skip && !labelled) {
                skip = false;
                continue;
            }
            skip = false;
            if (labelled) {
                flush();
                out_ << label(a) << ":\n";
            }
            if (options_.probes.count(a)) line(std::format("probe(c, {});", pc(a)));
            const Insn i = at(a);
            const Flow fl = flow(i.op);
            if (fl == Flow::None) {
                if (const auto t = options_.toggles.find(a); t != options_.toggles.end()) toggled(i, t->second);
                else simple(i);
                ++pending_;
                falls = true;
            } else if (i.op == Eret) {
                flush();
                line("{ const std::uint32_t t = eret(c); c.pc = t; [[clang::musttail]] return dispatch(c, 0u, depth); }");
                falls = false;
            } else if (fl == Flow::Stop) {
                flush();
                line(std::format("stop(c, {}, \"{}\"); return;", pc(a), name(i.op)));
                falls = false;
            } else {
                const Insn ds = p_.is_code(a + 4) ? at(a + 4) : Insn{a + 4, 0, Invalid};
                control(i, ds);
                falls = !complex_slot(ds) && fl != Flow::Jump && fl != Flow::JumpRegister;
                skip = true;
                if (falls && (labels_.count(a + 4) || !in_unit(a + 4))) {
                    if (in_unit(a + 8) && p_.is_code(a + 8) && have_label(a + 8)) line("goto " + label(a + 8) + ";");
                    else if (in_unit(a + 8) && p_.is_code(a + 8)) leave_by_dispatch(a + 8);
                    else exit_to(a + 8);
                    falls = false;
                }
            }
        }
        if (falls) exit_to(end);
        out_ << "}\n\n}\n";
        write_if_changed(ps2::os::path(options_.output) / std::format("{}.cpp", unit_name(u)),
                         options_.hot_split ? split_hot_slow(out_.str(), unit_name(u), split_, options_) : group_macro_ops(out_.str(), false));
    }

    // A labelled delay slot is something the code can be entered at, so the branch in front of it skips it with a goto to the
    // instruction after it (see write_unit). That instruction needs its label even when the slot only got its label later in the
    // scan, from a branch further down that goes back to the slot: the first pass over the unit has passed the branch by then.
    // A label that is new here can be the label of another delay slot, so the pass runs until nothing is added.
    void label_after_slots() {
        const std::uint32_t end = base_ + layout_.size();
        for (bool added = true; added;) {
            added = false;
            for (std::uint32_t a = base_; a < end; a += 4) {
                if (!p_.is_code(a) || !p_.is_code(a + 4) || !labels_.count(a + 4) || labels_.count(a + 8) || !in_unit(a + 8) || !p_.is_code(a + 8)) continue;
                const Insn i = at(a);
                const Flow fl = flow(i.op);
                if (!has_delay_slot(i.op) || fl == Flow::Jump || fl == Flow::JumpRegister || complex_slot(at(a + 4))) continue;
                labels_.insert(a + 8);
                added = true;
            }
        }
    }

    // Both versions of a switched instruction, chosen by the game variable when it runs. Only plain instructions can be
    // switched (no branch, no delay slot).
    void toggled(const Insn &i, const Toggle &t) {
        const Insn alt = decode(t.word, i.pc);
        if (flow(alt.op) != Flow::None || alt.op == Invalid) throw std::runtime_error(std::format("toggle at {:08X}: the other version is not a plain instruction", i.pc));
        line(std::format("if (ld16({}) == {}u) {{", hex(t.cond_addr), t.value));
        simple(alt);
        line("} else {");
        simple(i);
        line("}");
    }

    void line(const std::string &text) {
        if (collecting_) return;
        if (capture_) *capture_ += text + " ";
        else out_ << "    " << text << "\n";
    }

    void flush() {
        if (pending_) line(std::format("c.budget -= {};", pending_));
        pending_ = 0;
    }

    void exit_to(std::uint32_t a) {
        flush();
        if (p_.is_code(a)) {
            line(std::format("{}[[clang::musttail]] return {}(c, {}u, depth);", rebase(), unit_name(layout_.unit_of(a)), id_of(a)));
        } else {
            line(std::format("c.pc = {}; [[clang::musttail]] return dispatch(c, 0u, depth);", pc(a)));
        }
    }

    // The last line of defence against a goto to a label that the unit does not have, which the C++ compiler rejects and so
    // stops the build of the whole game (issue #55): code of this unit that no scan of write_unit labelled leaves through the
    // dispatcher, like any address the translation does not serve. Which one does shows in the note generate() prints.
    bool have_label(std::uint32_t a) const { return labels_.count(a) != 0; }

    std::string unserved(std::uint32_t t) {
        ++unserved_;
        return std::format("c.pc = {}; [[clang::musttail]] return dispatch(c, 0u, depth);", pc(t));
    }

    void leave_by_dispatch(std::uint32_t t) {
        flush();
        line(unserved(t));
    }

    std::string jump(std::uint32_t t, std::uint32_t from) {
        std::string check = t <= from ? std::format("if (c.budget < 0 && preempt(c)) {{ c.pc = {} | kUnwind; return; }} ", pc(t)) : "";
        if (in_unit(t) && p_.is_code(t)) {
            if (have_label(t)) return check + "goto " + label(t) + ";";
            return check + unserved(t);
        }
        if (p_.is_code(t))
            return check + std::format("{}[[clang::musttail]] return {}(c, {}u, depth);", rebase(), unit_name(layout_.unit_of(t)), id_of(t));
        return std::format("c.pc = {}; [[clang::musttail]] return dispatch(c, 0u, depth);", pc(t));
    }

    std::string call_to(std::uint32_t t, std::uint32_t ret) {
        std::string invoke;
        if (p_.is_code(t))
            invoke = relocatable_ ? std::format("if (depth < kMaxDepth) {{ c.base = B; {}(c, {}u, depth + 1u); }} else {{ c.pc = {}; return; }}",
                                                unit_name(layout_.unit_of(t)), id_of(t), pc(t))
                                  : std::format("if (depth < kMaxDepth) {}(c, {}u, depth + 1u); else {{ c.pc = {}; return; }}",
                                                unit_name(layout_.unit_of(t)), id_of(t), pc(t));
        else
            invoke = std::format("call(c, {}, depth + 1u);", pc(t));
        return invoke + std::format(" if (c.pc != {}) [[unlikely]] return;", pc(ret));
    }

    std::string condition(const Insn &i) {
        switch (i.op) {
        case Beq: case Beql: return d(i.rs()) + " == " + d(i.rt());
        case Bne: case Bnel: return d(i.rs()) + " != " + d(i.rt());
        case Blez: case Blezl: return sd(i.rs()) + " <= 0";
        case Bgtz: case Bgtzl: return sd(i.rs()) + " > 0";
        case Bltz: case Bltzl: case Bltzal: case Bltzall: return sd(i.rs()) + " < 0";
        case Bgez: case Bgezl: case Bgezal: case Bgezall: return sd(i.rs()) + " >= 0";
        case Bc0f: case Bc0fl: return "!cpcond0(c)";
        case Bc0t: case Bc0tl: return "cpcond0(c)";
        case Bc1f: case Bc1fl: return "!(c.fcr31 & kFpuCondition)";
        case Bc1t: case Bc1tl: return "(c.fcr31 & kFpuCondition) != 0";
        case Bc2f: case Bc2fl: return "!vu0_busy(c)";
        case Bc2t: case Bc2tl: return "vu0_busy(c)";
        default: throw std::runtime_error(std::string("no condition for ") + name(i.op));
        }
    }

    std::string delay(const Insn &ds) {
        if (ds.op == Invalid) return std::format("stop(c, {}, \"unsupported delay slot\"); return;", pc(ds.pc));
        std::string text;
        capture_ = &text;
        simple(ds);
        capture_ = nullptr;
        return text;
    }

    // A branch or a syscall in a delay slot. The slot is not one instruction that can be pasted before the transfer
    // any more: what follows depends on the branch outcome, so slot_flow() writes the code of every path.
    static bool complex_slot(const Insn &ds) { return has_delay_slot(ds.op) || ds.op == Syscall; }

    // Where the flow of control goes once the instruction in hand has run.
    struct Next {
        enum Kind { Jump, Call, Return, Indirect, IndirectCall };
        Kind kind;
        std::uint32_t pc;   // Jump, Call: the target
        std::uint32_t ret;  // Call, IndirectCall: where the callee returns to
        std::string var;    // Return, Indirect, IndirectCall: the variable that holds the target
        bool known() const { return kind == Jump || kind == Call; }
    };

    std::string where(const Next &n) const { return n.known() ? pc(n.pc) : n.var; }

    // Collects the addresses slot_flow() reaches from a branch with a complex slot: labels and entries to provide.
    void reach_of(const Insn &branch) {
        collecting_ = true;
        reached_.clear();
        called_.clear();
        resumes_.clear();
        slot_flow(branch.pc, Next{Next::Jump, branch.pc + 4, 0, {}}, 0);
        collecting_ = false;
    }

    void transfer(const Next &n, std::uint32_t from) {
        if (collecting_) {
            if (n.known()) reached_.insert(n.pc);
            if (n.kind == Next::Call) called_.insert(n.pc);
            if (n.kind == Next::Call || n.kind == Next::IndirectCall) reached_.insert(n.ret);
            return;
        }
        switch (n.kind) {
        case Next::Jump:
            line(jump(n.pc, from));
            break;
        case Next::Call:
            line(call_to(n.pc, n.ret));
            line(jump(n.ret, from));
            break;
        case Next::Return:
            line(std::format("c.pc = {}; return;", n.var));
            break;
        case Next::Indirect:
            line(std::format("c.pc = {0}; if ({0} - {1} < {2}u) {{ entry = {3}[({0} - {1}) >> 2]; if (entry) goto dispatch_entry; }} [[clang::musttail]] return dispatch(c, 0u, depth);",
                             n.var, pc(base_), layout_.size(), table_name(layout_.unit_of(base_))));
            break;
        case Next::IndirectCall:
            line(std::format("c.pc = {0}; call(c, {0}, depth + 1u); if (c.pc != {1}) [[unlikely]] return;", n.var, pc(n.ret)));
            line(jump(n.ret, from));
            break;
        }
    }

    // Runs the instruction at p as the delay slot of the pending transfer `next`, then makes the transfer. A branch
    // there does what ps2autotests recorded on a console: the first branch has already sent the fetch to its target,
    // so the instruction at that target becomes the delay slot of the second branch, which then goes to its own
    // target ("beq: delay branch"). A branch-likely that is not taken drops that instruction instead. BC1T and BC1F
    // are the exception in the recording ("bc1t: delay branch"): the result is that of the last branch of the chain,
    // as if each one replaced the earlier target and took the instruction after it in memory as its delay slot.
    // A syscall in a delay slot resumes at the destination of the branch.
    void slot_flow(std::uint32_t p, const Next &next, unsigned depth) {
        const std::string unsupported = std::format("stop(c, {}, \"unsupported delay slot\"); return;", pc(p));
        const Insn x = fetch(p);
        if (x.op == Invalid || depth > kMaxNesting || dynamic_jump(p)) {
            line(unsupported);
            return;
        }
        if (!has_delay_slot(x.op)) {
            if (x.op != Syscall) {
                if (!collecting_) simple(x);
            } else if (collecting_) {
                if (next.known()) resumes_.insert(next.pc);
            } else {
                line(std::format("c.pc = {0}; syscall(c, {1}); if (c.pc != {0}) return;", where(next), pc(p)));
            }
            transfer(next, p);
            return;
        }

        const std::uint32_t ret = p + 8, target = x.branch_target_of();
        const std::string go = std::format("go{}", depth), dst = std::format("dst{}", depth);
        const std::string link = std::format("c.r[31].sd[0] = static_cast<std::int32_t>({});", pc(ret));
        const bool likely = flow(x.op) == Flow::BranchLikely || x.op == Bltzall || x.op == Bgezall;
        std::string cond, head;
        Next to{Next::Jump, target, 0, {}};
        switch (x.op) {
        case J:
            break;
        case Jal:
            head = link;
            to = Next{Next::Call, target, ret, {}};
            break;
        case Jr:
            head = std::format("const std::uint32_t {} = {};", dst, w(x.rs()));
            to = Next{x.rs() == 31 ? Next::Return : Next::Indirect, 0, 0, dst};
            break;
        case Jalr:
            head = std::format("const std::uint32_t {} = {};", dst, w(x.rs()));
            if (x.rd()) head += std::format(" c.r[{}].sd[0] = static_cast<std::int32_t>({});", x.rd(), pc(ret));
            to = Next{Next::IndirectCall, 0, ret, dst};
            break;
        case Bltzal: case Bgezal: case Bltzall: case Bgezall:
            cond = condition(x);
            head = link;
            to = Next{Next::Call, target, ret, {}};
            break;
        default:
            cond = condition(x);
            break;
        }

        line("{");
        if (!cond.empty()) line(std::format("const bool {} = {};", go, cond));
        if (!head.empty()) line(head);
        if (!cond.empty()) line(std::format("if ({}) {{", go));
        if (x.op == Bc1f || x.op == Bc1t) slot_flow(p + 4, to, depth + 1);
        else if (next.known()) slot_flow(next.pc, to, depth + 1);
        else line(unsupported);
        if (!cond.empty()) {
            line("} else {");
            if (!likely) {
                transfer(next, p);
            } else if (next.known()) {
                Next skipped = next;
                skipped.pc += 4;
                transfer(skipped, p);
            } else {
                line(unsupported);
            }
            line("}");
        }
        line("}");
    }

    // A delay loop: "L: addiu r, r, -1; nop ...; bne r, zero, L; nop". The loop has no effect other than r and the
    // budget. delay_loop() gives the register, or 0 when the branch at a is not such a loop.
    std::uint32_t delay_loop(const Insn &i, const Insn &ds) const {
        if (i.op != Bne || ds.word != 0 || options_.toggles.count(ds.pc)) return 0;
        const std::uint32_t a = i.pc, t = i.branch_target_of();
        const std::uint32_t r = i.rt() == 0 ? i.rs() : i.rs() == 0 ? i.rt() : 0;
        if (r == 0 || t >= a || a - t > 64 || !in_unit(t) || !have_label(t) || labels_.count(a + 4)) return 0;
        unsigned counters = 0;
        for (std::uint32_t p = t; p < a; p += 4) {
            if (!p_.is_code(p) || (p != t && labels_.count(p)) || options_.toggles.count(p)) return 0;
            const Insn x = at(p);
            if (x.word == 0) continue;
            if (x.op != Addiu || x.rs() != r || x.rt() != r || x.simm() != -1 || field(x)) return 0;
            ++counters;
        }
        if (labels_.count(a) || counters != 1) return 0;
        return r;
    }

    void control(const Insn &i, const Insn &ds) {
        const std::uint32_t a = i.pc, ret = a + 8;
        // Run all loop passes that the budget permits at once (KNOWLEDGE K198). Each pass costs the same budget k, and
        // at least one pass stays for the normal branch, so the counter, the budget and the preemption point are the same
        // as with single passes.
        if (const std::uint32_t r = delay_loop(i, ds); r != 0) {
            const std::uint32_t k = pending_ + 2;
            line(std::format("{{ const std::uint32_t v = {}; if (v > 1u && c.budget >= {}) {{ const std::uint32_t m = std::min<std::uint32_t>(v - 1u, static_cast<std::uint32_t>(c.budget) / {}u); set32(c.r[{}], v - m); c.budget -= static_cast<std::int32_t>(m * {}u); }} }}",
                             w(r), k, k, r, k));
        }
        line(std::format("c.budget -= {};", pending_ + 2));
        pending_ = 0;
        if (complex_slot(ds)) {
            slot_flow(a, Next{Next::Jump, a + 4, 0, {}}, 0);
            return;
        }
        const std::string slot = delay(ds);
        const std::string link = std::format("c.r[31].sd[0] = static_cast<std::int32_t>({});", pc(ret));
        const std::uint32_t t = i.branch_target_of();
        if (dynamic_jump(a)) {
            const std::string target = std::format("const std::uint32_t t = (({} + 4u) & 0xF0000000u) | ((ld32({}) & 0x03FFFFFFu) << 2);", pc(a), pc(a));
            if (i.op == Jal)
                line(std::format("{{ {} {} {} call(c, t, depth + 1u); if (c.pc != {}) [[unlikely]] return; }}", target, link, slot, pc(ret)));
            else
                line(std::format("{{ {} {} c.pc = t; [[clang::musttail]] return dispatch(c, 0u, depth); }}", target, slot));
            return;
        }
        switch (i.op) {
        case Jal:
            line(std::format("{{ {} {} {} }}", link, slot, call_to(t, ret)));
            return;
        case Bltzal: case Bgezal:
            line(std::format("{{ const bool t = {}; {} {} if (t) {{ {} }} }}", condition(i), link, slot, call_to(t, ret)));
            return;
        case Bltzall: case Bgezall:
            line(std::format("{{ const bool t = {}; {} if (t) {{ {} {} }} }}", condition(i), link, slot, call_to(t, ret)));
            return;
        default:
            break;
        }
        switch (flow(i.op)) {
        case Flow::Branch:
            line(std::format("{{ const bool t = {}; {} if (t) {{ {} }} }}", condition(i), slot, jump(t, a)));
            break;
        case Flow::BranchLikely:
            line(std::format("if ({}) {{ {} {} }}", condition(i), slot, jump(t, a)));
            break;
        case Flow::Jump:
            line(std::format("{{ {} {} }}", slot, jump(t, a)));
            break;
        case Flow::JumpRegister:
            if (i.rs() == 31) {
                line(std::format("{{ const std::uint32_t t = {}; {} c.pc = t; return; }}", w(31), slot));
            } else {
                line(std::format("{{ const std::uint32_t t = {}; {} c.pc = t; if (t - {} < {}u) {{ entry = {}[(t - {}) >> 2]; if (entry) goto dispatch_entry; }} [[clang::musttail]] return dispatch(c, 0u, depth); }}",
                                 w(i.rs()), slot, pc(base_), layout_.size(), table_name(layout_.unit_of(base_)), pc(base_)));
            }
            break;
        case Flow::CallRegister: {
            const std::string set = i.rd() ? std::format("c.r[{}].sd[0] = static_cast<std::int32_t>({});", i.rd(), pc(ret)) : "";
            line(std::format("{{ const std::uint32_t t = {}; {} {} c.pc = t; call(c, t, depth + 1u); if (c.pc != {}) [[unlikely]] return; }}",
                             w(i.rs()), set, slot, pc(ret)));
            break;
        }
        default:
            throw std::runtime_error("unexpected control flow");
        }
    }

    void set_d(std::uint32_t r, const std::string &value) {
        if (r) line(std::format("c.r[{}].d[0] = {};", r, value));
    }

    void set_w(std::uint32_t r, const std::string &value) {
        if (r) line(std::format("set32(c.r[{}], {});", r, value));
    }

    void mmi3(const char *op, const Insn &i) {
        if (i.rd()) line(std::format("mmi::{}({}, {}, {});", op, reg(i.rd()), reg(i.rs()), reg(i.rt())));
    }

    void mmi2(const char *op, const Insn &i) {
        if (i.rd()) line(std::format("mmi::{}({}, {});", op, reg(i.rd()), reg(i.rt())));
    }

    std::string dest_reg(const Insn &i) { return i.rd() ? reg(i.rd()) : "scratch"; }

    void vec(const char *op, const Insn &i) {
        line(std::format("vu::{}(c.vu0, {}u, {}u, {}u, {}u);", op, i.dest(), i.fd(), i.fs(), i.ft()));
    }

    void vecbc(const char *op, const Insn &i, const std::string &t) {
        line(std::format("vu::{}(c.vu0, {}u, {}u, {}u, {});", op, i.dest(), i.fd(), i.fs(), t));
    }

    void vacc(const char *op, const Insn &i) {
        line(std::format("vu::{}(c.vu0, {}u, {}u, {}u);", op, i.dest(), i.fs(), i.ft()));
    }

    void vaccbc(const char *op, const Insn &i, const std::string &t) {
        line(std::format("vu::{}(c.vu0, {}u, {}u, {});", op, i.dest(), i.fs(), t));
    }

    std::string bcv(const Insn &i) { return std::format("{}.w[{}]", vf(i.ft()), i.bc()); }

    void simple(const Insn &i) {
        const std::uint32_t rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
        const std::uint32_t fsf = (i.word >> 21) & 3u, ftf = (i.word >> 23) & 3u;
        switch (i.op) {
        case Sll: if (i.word) set_w(rd, std::format("{} << {}", w(rt), sa)); break;
        case Srl: set_w(rd, std::format("{} >> {}", w(rt), sa)); break;
        case Sra: set_w(rd, std::format("static_cast<std::uint32_t>(static_cast<std::int32_t>({}) >> {})", w(rt), sa)); break;
        case Sllv: set_w(rd, std::format("{} << ({} & 31u)", w(rt), w(rs))); break;
        case Srlv: set_w(rd, std::format("{} >> ({} & 31u)", w(rt), w(rs))); break;
        case Srav: set_w(rd, std::format("static_cast<std::uint32_t>(static_cast<std::int32_t>({}) >> ({} & 31u))", w(rt), w(rs))); break;
        case Movz: if (rd) line(std::format("if ({} == 0) c.r[{}].d[0] = {};", d(rt), rd, d(rs))); break;
        case Movn: if (rd) line(std::format("if ({} != 0) c.r[{}].d[0] = {};", d(rt), rd, d(rs))); break;
        case Syscall:
            flush();
            line(std::format("c.pc = {}; syscall(c, {}); if (c.pc != {}) return;", pc(i.pc + 4), pc(i.pc), pc(i.pc + 4)));
            break;
        case Break: line(std::format("breakpoint(c, {});", pc(i.pc))); break;
        case Sync: case Cache: case Pref: break;
        case Mfhi: set_d(rd, "c.hi.d[0]"); break;
        case Mflo: set_d(rd, "c.lo.d[0]"); break;
        case Mfhi1: set_d(rd, "c.hi.d[1]"); break;
        case Mflo1: set_d(rd, "c.lo.d[1]"); break;
        case Mthi: line("c.hi.d[0] = " + d(rs) + ";"); break;
        case Mtlo: line("c.lo.d[0] = " + d(rs) + ";"); break;
        case Mthi1: line("c.hi.d[1] = " + d(rs) + ";"); break;
        case Mtlo1: line("c.lo.d[1] = " + d(rs) + ";"); break;
        case Dsllv: set_d(rd, std::format("{} << ({} & 63u)", d(rt), w(rs))); break;
        case Dsrlv: set_d(rd, std::format("{} >> ({} & 63u)", d(rt), w(rs))); break;
        case Dsrav: set_d(rd, std::format("static_cast<std::uint64_t>({} >> ({} & 63u))", sd(rt), w(rs))); break;
        case Mult: case Multu: case Mult1: case Multu1: case Madd: case Maddu: case Madd1: case Maddu1: {
            const bool one = i.op == Mult1 || i.op == Multu1 || i.op == Madd1 || i.op == Maddu1;
            const char *fn = (i.op == Mult || i.op == Mult1) ? "mult" : (i.op == Multu || i.op == Multu1) ? "multu"
                           : (i.op == Madd || i.op == Madd1) ? "madd" : "maddu";
            line(std::format("mmi::{}(c, {}, {}, {});", fn, one ? 1 : 0, w(rs), w(rt)));
            set_d(rd, std::format("c.lo.d[{}]", one ? 1 : 0));
            break;
        }
        case Div: line(std::format("mmi::div(c, 0, {}, {});", w(rs), w(rt))); break;
        case Divu: line(std::format("mmi::divu(c, 0, {}, {});", w(rs), w(rt))); break;
        case Div1: line(std::format("mmi::div(c, 1, {}, {});", w(rs), w(rt))); break;
        case Divu1: line(std::format("mmi::divu(c, 1, {}, {});", w(rs), w(rt))); break;
        case Add: case Addu: set_w(rd, w(rs) + " + " + w(rt)); break;
        case Sub: case Subu: set_w(rd, w(rs) + " - " + w(rt)); break;
        case And: set_d(rd, d(rs) + " & " + d(rt)); break;
        case Or: set_d(rd, d(rs) + " | " + d(rt)); break;
        case Xor: set_d(rd, d(rs) + " ^ " + d(rt)); break;
        case Nor: set_d(rd, "~(" + d(rs) + " | " + d(rt) + ")"); break;
        case Mfsa: set_d(rd, "c.sa"); break;
        case Mtsa: line(std::format("c.sa = {} & 15u;", w(rs))); break;
        case Mtsab: line(std::format("c.sa = ({} ^ {}u) & 15u;", w(rs), i.uimm())); break;
        case Mtsah: line(std::format("c.sa = (({} ^ {}u) & 7u) * 2u;", w(rs), i.uimm())); break;
        case Slt: set_d(rd, std::format("{} < {} ? 1ull : 0ull", sd(rs), sd(rt))); break;
        case Sltu: set_d(rd, std::format("{} < {} ? 1ull : 0ull", d(rs), d(rt))); break;
        case Dadd: case Daddu: set_d(rd, d(rs) + " + " + d(rt)); break;
        case Dsub: case Dsubu: set_d(rd, d(rs) + " - " + d(rt)); break;
        case Tge: line(std::format("if ({} >= {}) trap(c, {});", sd(rs), sd(rt), pc(i.pc))); break;
        case Tgeu: line(std::format("if ({} >= {}) trap(c, {});", d(rs), d(rt), pc(i.pc))); break;
        case Tlt: line(std::format("if ({} < {}) trap(c, {});", sd(rs), sd(rt), pc(i.pc))); break;
        case Tltu: line(std::format("if ({} < {}) trap(c, {});", d(rs), d(rt), pc(i.pc))); break;
        case Teq: line(std::format("if ({} == {}) trap(c, {});", d(rs), d(rt), pc(i.pc))); break;
        case Tne: line(std::format("if ({} != {}) trap(c, {});", d(rs), d(rt), pc(i.pc))); break;
        case Tgei: line(std::format("if ({} >= {}ll) trap(c, {});", sd(rs), i.simm(), pc(i.pc))); break;
        case Tgeiu: line(std::format("if ({} >= static_cast<std::uint64_t>({}ll)) trap(c, {});", d(rs), i.simm(), pc(i.pc))); break;
        case Tlti: line(std::format("if ({} < {}ll) trap(c, {});", sd(rs), i.simm(), pc(i.pc))); break;
        case Tltiu: line(std::format("if ({} < static_cast<std::uint64_t>({}ll)) trap(c, {});", d(rs), i.simm(), pc(i.pc))); break;
        case Teqi: line(std::format("if ({} == {}ll) trap(c, {});", sd(rs), i.simm(), pc(i.pc))); break;
        case Tnei: line(std::format("if ({} != {}ll) trap(c, {});", sd(rs), i.simm(), pc(i.pc))); break;
        case Dsll: set_d(rd, std::format("{} << {}", d(rt), sa)); break;
        case Dsrl: set_d(rd, std::format("{} >> {}", d(rt), sa)); break;
        case Dsra: set_d(rd, std::format("static_cast<std::uint64_t>({} >> {})", sd(rt), sa)); break;
        case Dsll32: set_d(rd, std::format("{} << {}", d(rt), sa + 32)); break;
        case Dsrl32: set_d(rd, std::format("{} >> {}", d(rt), sa + 32)); break;
        case Dsra32: set_d(rd, std::format("static_cast<std::uint64_t>({} >> {})", sd(rt), sa + 32)); break;
        case Addi: case Addiu: set_w(rt, w(rs) + imm(i)); break;
        case Slti: set_d(rt, std::format("{} < {}ll ? 1ull : 0ull", sd(rs), i.simm())); break;
        case Sltiu: set_d(rt, std::format("{} < static_cast<std::uint64_t>({}ll) ? 1ull : 0ull", d(rs), i.simm())); break;
        case Andi: set_d(rt, std::format("{} & {}", d(rs), uimm(i))); break;
        case Ori: set_d(rt, std::format("{} | {}", d(rs), uimm(i))); break;
        case Xori: set_d(rt, std::format("{} ^ {}", d(rs), uimm(i))); break;
        case Lui:
            if (!rt) break;
            if (const auto e = field(i)) line(std::format("c.r[{}].sd[0] = static_cast<std::int32_t>({} << 16);", rt, *e));
            else line(std::format("c.r[{}].sd[0] = static_cast<std::int32_t>({});", rt, hex(i.uimm() << 16)));
            break;
        case Daddi: case Daddiu:
            if (const auto e = field(i)) set_d(rt, std::format("{} + static_cast<std::uint64_t>(static_cast<std::int64_t>(static_cast<std::int16_t>({})))", d(rs), *e));
            else set_d(rt, std::format("{} + static_cast<std::uint64_t>({}ll)", d(rs), i.simm()));
            break;
        case Ldl: if (rt) line(std::format("ldl({}, {});", reg(rt), address(i))); break;
        case Ldr: if (rt) line(std::format("ldr({}, {});", reg(rt), address(i))); break;
        case Lwl: if (rt) line(std::format("lwl({}, {});", reg(rt), address(i))); break;
        case Lwr: if (rt) line(std::format("lwr({}, {});", reg(rt), address(i))); break;
        case Sdl: line(std::format("sdl({}, {});", reg(rt), address(i))); break;
        case Sdr: line(std::format("sdr({}, {});", reg(rt), address(i))); break;
        case Swl: line(std::format("swl({}, {});", reg(rt), address(i))); break;
        case Swr: line(std::format("swr({}, {});", reg(rt), address(i))); break;
        case Lq:
            if (rt) line(std::format("ld128({} & ~15u, {});", address(i), reg(rt)));
            else line(std::format("{{ Reg128 scratch; ld128({} & ~15u, scratch); }}", address(i)));
            break;
        case Sq: line(std::format("st128({} & ~15u, {});", address(i), reg(rt))); break;
        case Lb: if (rt) line(std::format("c.r[{}].sd[0] = static_cast<std::int8_t>(ld8({}));", rt, address(i))); else line(std::format("(void)ld8({});", address(i))); break;
        case Lbu: if (rt) line(std::format("c.r[{}].d[0] = ld8({});", rt, address(i))); else line(std::format("(void)ld8({});", address(i))); break;
        case Lh: if (rt) line(std::format("c.r[{}].sd[0] = static_cast<std::int16_t>(ld16({}));", rt, address(i))); else line(std::format("(void)ld16({});", address(i))); break;
        case Lhu: if (rt) line(std::format("c.r[{}].d[0] = ld16({});", rt, address(i))); else line(std::format("(void)ld16({});", address(i))); break;
        case Lw: if (rt) line(std::format("set32(c.r[{}], ld32({}));", rt, address(i))); else line(std::format("(void)ld32({});", address(i))); break;
        case Lwu: if (rt) line(std::format("c.r[{}].d[0] = ld32({});", rt, address(i))); else line(std::format("(void)ld32({});", address(i))); break;
        case Ld: if (rt) line(std::format("c.r[{}].d[0] = ld64({});", rt, address(i))); else line(std::format("(void)ld64({});", address(i))); break;
        case Sb: line(std::format("st8({}, static_cast<std::uint8_t>({}));", address(i), w(rt))); break;
        case Sh: line(std::format("st16({}, static_cast<std::uint16_t>({}));", address(i), w(rt))); break;
        case Sw: line(std::format("st32({}, {});", address(i), w(rt))); break;
        case Sd: line(std::format("st64({}, {});", address(i), d(rt))); break;
        case Lwc1: line(std::format("{} = ld32({});", f(i.ft()), address(i))); break;
        case Swc1: line(std::format("st32({}, {});", address(i), f(i.ft()))); break;
        case Lqc2:
            if (i.ft()) line(std::format("ld128({} & ~15u, {});", address(i), vf(i.ft())));
            else line(std::format("{{ Reg128 scratch; ld128({} & ~15u, scratch); }}", address(i)));
            break;
        case Sqc2: line(std::format("st128({} & ~15u, {});", address(i), vf(i.ft()))); break;

        case Plzcw: if (rd) line(std::format("mmi::plzcw({}, {});", reg(rd), reg(rs))); break;
        case Pmfhl: if (rd) line(std::format("mmi::pmfhl(c, {}, {}u);", reg(rd), sa)); break;
        case Pmthl: line(std::format("mmi::pmthl(c, {});", reg(rs))); break;
        case Psllh: if (rd) line(std::format("mmi::psllh({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Psrlh: if (rd) line(std::format("mmi::psrlh({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Psrah: if (rd) line(std::format("mmi::psrah({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Psllw: if (rd) line(std::format("mmi::psllw({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Psrlw: if (rd) line(std::format("mmi::psrlw({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Psraw: if (rd) line(std::format("mmi::psraw({}, {}, {}u);", reg(rd), reg(rt), sa)); break;
        case Paddw: mmi3("paddw", i); break;
        case Psubw: mmi3("psubw", i); break;
        case Pcgtw: mmi3("pcgtw", i); break;
        case Pmaxw: mmi3("pmaxw", i); break;
        case Paddh: mmi3("paddh", i); break;
        case Psubh: mmi3("psubh", i); break;
        case Pcgth: mmi3("pcgth", i); break;
        case Pmaxh: mmi3("pmaxh", i); break;
        case Paddb: mmi3("paddb", i); break;
        case Psubb: mmi3("psubb", i); break;
        case Pcgtb: mmi3("pcgtb", i); break;
        case Paddsw: mmi3("paddsw", i); break;
        case Psubsw: mmi3("psubsw", i); break;
        case Pextlw: mmi3("pextlw", i); break;
        case Ppacw: mmi3("ppacw", i); break;
        case Paddsh: mmi3("paddsh", i); break;
        case Psubsh: mmi3("psubsh", i); break;
        case Pextlh: mmi3("pextlh", i); break;
        case Ppach: mmi3("ppach", i); break;
        case Paddsb: mmi3("paddsb", i); break;
        case Psubsb: mmi3("psubsb", i); break;
        case Pextlb: mmi3("pextlb", i); break;
        case Ppacb: mmi3("ppacb", i); break;
        case Pext5: mmi2("pext5", i); break;
        case Ppac5: mmi2("ppac5", i); break;
        case Pabsw: mmi2("pabsw", i); break;
        case Pceqw: mmi3("pceqw", i); break;
        case Pminw: mmi3("pminw", i); break;
        case Padsbh: mmi3("padsbh", i); break;
        case Pabsh: mmi2("pabsh", i); break;
        case Pceqh: mmi3("pceqh", i); break;
        case Pminh: mmi3("pminh", i); break;
        case Pceqb: mmi3("pceqb", i); break;
        case Padduw: mmi3("padduw", i); break;
        case Psubuw: mmi3("psubuw", i); break;
        case Pextuw: mmi3("pextuw", i); break;
        case Padduh: mmi3("padduh", i); break;
        case Psubuh: mmi3("psubuh", i); break;
        case Pextuh: mmi3("pextuh", i); break;
        case Paddub: mmi3("paddub", i); break;
        case Psubub: mmi3("psubub", i); break;
        case Pextub: mmi3("pextub", i); break;
        case Qfsrv: if (rd) line(std::format("mmi::qfsrv({}, {}, {}, c.sa);", reg(rd), reg(rs), reg(rt))); break;
        case Psllvw: mmi3("psllvw", i); break;
        case Psrlvw: mmi3("psrlvw", i); break;
        case Psravw: mmi3("psravw", i); break;
        case Pmaddw: case Pmsubw:
            line(std::format("{{ Reg128 scratch; mmi::pmaddw(c, {}, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt), i.op == Pmsubw ? "true" : "false"));
            break;
        case Pmadduw: line(std::format("{{ Reg128 scratch; mmi::pmadduw(c, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt))); break;
        case Pmultw: line(std::format("{{ Reg128 scratch; mmi::pmultw(c, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt))); break;
        case Pmultuw: line(std::format("{{ Reg128 scratch; mmi::pmultuw(c, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt))); break;
        case Pmulth: case Pmaddh: case Pmsubh:
            line(std::format("{{ Reg128 scratch; mmi::pmulth(c, {}, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt), i.op == Pmulth ? 0 : i.op == Pmaddh ? 1 : 2));
            break;
        case Phmadh: case Phmsbh:
            line(std::format("{{ Reg128 scratch; mmi::phmadh(c, {}, {}, {}, {}); }}", dest_reg(i), reg(rs), reg(rt), i.op == Phmsbh ? "true" : "false"));
            break;
        case Pdivw: line(std::format("mmi::pdivw(c, {}, {});", reg(rs), reg(rt))); break;
        case Pdivuw: line(std::format("mmi::pdivuw(c, {}, {});", reg(rs), reg(rt))); break;
        case Pdivbw: line(std::format("mmi::pdivbw(c, {}, {});", reg(rs), reg(rt))); break;
        case Pmfhi: if (rd) line(std::format("{} = c.hi;", reg(rd))); break;
        case Pmflo: if (rd) line(std::format("{} = c.lo;", reg(rd))); break;
        case Pmthi: line(std::format("c.hi = {};", reg(rs))); break;
        case Pmtlo: line(std::format("c.lo = {};", reg(rs))); break;
        case Pinth: mmi3("pinth", i); break;
        case Pinteh: mmi3("pinteh", i); break;
        case Pcpyld: mmi3("pcpyld", i); break;
        case Pcpyud: mmi3("pcpyud", i); break;
        case Pand: mmi3("pand", i); break;
        case Pxor: mmi3("pxor", i); break;
        case Por: mmi3("por", i); break;
        case Pnor: mmi3("pnor", i); break;
        case Pexeh: mmi2("pexeh", i); break;
        case Prevh: mmi2("prevh", i); break;
        case Pexew: mmi2("pexew", i); break;
        case Prot3w: mmi2("prot3w", i); break;
        case Pexch: mmi2("pexch", i); break;
        case Pcpyh: mmi2("pcpyh", i); break;
        case Pexcw: mmi2("pexcw", i); break;

        case Mfc0:
            if (rd == 25) flush();
            set_w(rt, rd == 25 ? std::format("mfperf(c, {}u)", i.word & 63u) : std::format("mfc0(c, {}u, {}u)", rd, i.word & 7u));
            break;
        case Mtc0:
            if (rd == 25) flush();
            line(rd == 25 ? std::format("mtperf(c, {}u, {});", i.word & 63u, w(rt)) : std::format("mtc0(c, {}u, {});", rd, w(rt)));
            break;
        case Ei: line("set_interrupts(c, true);"); break;
        case Di: line("set_interrupts(c, false);"); break;
        case Tlbr: case Tlbwi: case Tlbwr: case Tlbp:
            line(std::format("stop(c, {}, \"{}\");", pc(i.pc), name(i.op)));
            break;

        case Mfc1: set_w(rt, f(i.fs())); break;
        case Mtc1: line(std::format("{} = {};", f(i.fs()), w(rt))); break;
        case Cfc1: set_w(rt, std::format("cfc1(c, {}u)", i.fs())); break;
        case Ctc1: line(std::format("ctc1(c, {}u, {});", i.fs(), w(rt))); break;
        case AddS: line(std::format("{} = fp::ee::add(c.fcr31, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case SubS: line(std::format("{} = fp::ee::sub(c.fcr31, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case MulS: line(std::format("{} = fp::ee::mul(c.fcr31, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case DivS: line(std::format("{} = fp::ee::div(c.fcr31, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case SqrtS: line(std::format("{} = fp::ee::sqrt(c.fcr31, {});", f(i.fd()), f(i.ft()))); break;
        case AbsS: line(std::format("{} = {} & fp::kAbs;", f(i.fd()), f(i.fs()))); break;
        case MovS: line(std::format("{} = {};", f(i.fd()), f(i.fs()))); break;
        case NegS: line(std::format("{} = {} ^ fp::kSign;", f(i.fd()), f(i.fs()))); break;
        case RsqrtS: line(std::format("{} = fp::ee::rsqrt(c.fcr31, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case AddaS: line(std::format("c.facc = fp::ee::add(c.fcr31, {}, {});", f(i.fs()), f(i.ft()))); break;
        case SubaS: line(std::format("c.facc = fp::ee::sub(c.fcr31, {}, {});", f(i.fs()), f(i.ft()))); break;
        case MulaS: line(std::format("c.facc = fp::ee::mul(c.fcr31, {}, {});", f(i.fs()), f(i.ft()))); break;
        case MaddS: line(std::format("{} = fp::ee::madd(c.fcr31, c.facc, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case MsubS: line(std::format("{} = fp::ee::msub(c.fcr31, c.facc, {}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case MaddaS: line(std::format("c.facc = fp::ee::madd(c.fcr31, c.facc, {}, {});", f(i.fs()), f(i.ft()))); break;
        case MsubaS: line(std::format("c.facc = fp::ee::msub(c.fcr31, c.facc, {}, {});", f(i.fs()), f(i.ft()))); break;
        case CvtWS: line(std::format("{} = fp::cvt_w_s({});", f(i.fd()), f(i.fs()))); break;
        case CvtSW: line(std::format("{} = fp::cvt_s_w({});", f(i.fd()), f(i.fs()))); break;
        case MaxS: line(std::format("{} = fp::max({}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case MinS: line(std::format("{} = fp::min({}, {});", f(i.fd()), f(i.fs()), f(i.ft()))); break;
        case CF: line("fpu_compare(c, false);"); break;
        case CEq: line(std::format("fpu_compare(c, fp::key({}) == fp::key({}));", f(i.fs()), f(i.ft()))); break;
        case CLt: line(std::format("fpu_compare(c, fp::key({}) < fp::key({}));", f(i.fs()), f(i.ft()))); break;
        case CLe: line(std::format("fpu_compare(c, fp::key({}) <= fp::key({}));", f(i.fs()), f(i.ft()))); break;

        case Qmfc2:
            if (i.word & 1u) line("vu0_wait(c);");
            if (rt) line(std::format("{} = {};", reg(rt), vf(i.fs())));
            break;
        case Qmtc2:
            if (i.word & 1u) line("vu0_wait(c);");
            if (i.fs()) line(std::format("{} = {};", vf(i.fs()), reg(rt)));
            break;
        case Cfc2:
            if (i.fs() < 16) set_w(rt, vi(i.fs()));
            else set_w(rt, std::format("cfc2(c, {}u)", i.fs()));
            break;
        case Ctc2:
            if (i.fs() < 16) line(std::format("vu::set_vi(c.vu0, {}u, {});", i.fs(), w(rt)));
            else line(std::format("ctc2(c, {}u, {});", i.fs(), w(rt)));
            break;
        case Vaddbc: vecbc("addbc", i, bcv(i)); break;
        case Vsubbc: vecbc("subbc", i, bcv(i)); break;
        case Vmaddbc: vecbc("maddbc", i, bcv(i)); break;
        case Vmsubbc: vecbc("msubbc", i, bcv(i)); break;
        case Vmaxbc: vecbc("maxbc", i, bcv(i)); break;
        case Vminibc: vecbc("minibc", i, bcv(i)); break;
        case Vmulbc: vecbc("mulbc", i, bcv(i)); break;
        case Vmulq: vecbc("mulbc", i, "c.vu0.q"); break;
        case Vmaxi: vecbc("maxbc", i, "c.vu0.i"); break;
        case Vmuli: vecbc("mulbc", i, "c.vu0.i"); break;
        case Vminii: vecbc("minibc", i, "c.vu0.i"); break;
        case Vaddq: vecbc("addbc", i, "c.vu0.q"); break;
        case Vmaddq: vecbc("maddbc", i, "c.vu0.q"); break;
        case Vaddi: vecbc("addbc", i, "c.vu0.i"); break;
        case Vmaddi: vecbc("maddbc", i, "c.vu0.i"); break;
        case Vsubq: vecbc("subbc", i, "c.vu0.q"); break;
        case Vmsubq: vecbc("msubbc", i, "c.vu0.q"); break;
        case Vsubi: vecbc("subbc", i, "c.vu0.i"); break;
        case Vmsubi: vecbc("msubbc", i, "c.vu0.i"); break;
        case Vadd: vec("add", i); break;
        case Vmadd: vec("madd", i); break;
        case Vmul: vec("mul", i); break;
        case Vmax: vec("max", i); break;
        case Vsub: vec("sub", i); break;
        case Vmsub: vec("msub", i); break;
        case Vmini: vec("mini", i); break;
        case Vopmsub: line(std::format("vu::opmsub(c.vu0, {}u, {}u, {}u);", i.fd(), i.fs(), i.ft())); break;
        case Viadd: line(std::format("vu::set_vi(c.vu0, {}u, {} + {});", i.fd(), vi(i.fs()), vi(i.ft()))); break;
        case Visub: line(std::format("vu::set_vi(c.vu0, {}u, {} - {});", i.fd(), vi(i.fs()), vi(i.ft()))); break;
        case Viaddi: line(std::format("vu::set_vi(c.vu0, {}u, {} + {});", i.ft(), vi(i.fs()), i.imm5())); break;
        case Viand: line(std::format("vu::set_vi(c.vu0, {}u, {} & {});", i.fd(), vi(i.fs()), vi(i.ft()))); break;
        case Vior: line(std::format("vu::set_vi(c.vu0, {}u, {} | {});", i.fd(), vi(i.fs()), vi(i.ft()))); break;
        case Vcallms: line(std::format("vcallms(c, {}u);", i.imm15() * 8u)); break;
        case Vcallmsr: line("vcallms(c, c.vu0.cmsar0 * 8u);"); break;
        case Vaddabc: vaccbc("addabc", i, bcv(i)); break;
        case Vsubabc: vaccbc("subabc", i, bcv(i)); break;
        case Vmaddabc: vaccbc("maddabc", i, bcv(i)); break;
        case Vmsubabc: vaccbc("msubabc", i, bcv(i)); break;
        case Vmulabc: vaccbc("mulabc", i, bcv(i)); break;
        case Vmulaq: vaccbc("mulabc", i, "c.vu0.q"); break;
        case Vmulai: vaccbc("mulabc", i, "c.vu0.i"); break;
        case Vaddaq: vaccbc("addabc", i, "c.vu0.q"); break;
        case Vmaddaq: vaccbc("maddabc", i, "c.vu0.q"); break;
        case Vaddai: vaccbc("addabc", i, "c.vu0.i"); break;
        case Vmaddai: vaccbc("maddabc", i, "c.vu0.i"); break;
        case Vsubaq: vaccbc("subabc", i, "c.vu0.q"); break;
        case Vmsubaq: vaccbc("msubabc", i, "c.vu0.q"); break;
        case Vsubai: vaccbc("subabc", i, "c.vu0.i"); break;
        case Vmsubai: vaccbc("msubabc", i, "c.vu0.i"); break;
        case Vadda: vacc("adda", i); break;
        case Vmadda: vacc("madda", i); break;
        case Vmula: vacc("mula", i); break;
        case Vsuba: vacc("suba", i); break;
        case Vmsuba: vacc("msuba", i); break;
        case Vopmula: line(std::format("vu::opmula(c.vu0, {}u, {}u);", i.fs(), i.ft())); break;
        case Vitof0: case Vitof4: case Vitof12: case Vitof15: {
            const int frac = i.op == Vitof0 ? 0 : i.op == Vitof4 ? 4 : i.op == Vitof12 ? 12 : 15;
            line(std::format("vu::itof(c.vu0, {}u, {}u, {}u, {});", i.dest(), i.ft(), i.fs(), frac));
            break;
        }
        case Vftoi0: case Vftoi4: case Vftoi12: case Vftoi15: {
            const int frac = i.op == Vftoi0 ? 0 : i.op == Vftoi4 ? 4 : i.op == Vftoi12 ? 12 : 15;
            line(std::format("vu::ftoi(c.vu0, {}u, {}u, {}u, {});", i.dest(), i.ft(), i.fs(), frac));
            break;
        }
        case Vabs: line(std::format("vu::abs(c.vu0, {}u, {}u, {}u);", i.dest(), i.ft(), i.fs())); break;
        case Vmove: line(std::format("vu::move(c.vu0, {}u, {}u, {}u);", i.dest(), i.ft(), i.fs())); break;
        case Vmr32: line(std::format("vu::mr32(c.vu0, {}u, {}u, {}u);", i.dest(), i.ft(), i.fs())); break;
        case Vclip: line(std::format("vu::clip(c.vu0, {}u, {}u);", i.fs(), i.ft())); break;
        case Vnop: case Vwaitq: break;
        case Vlqi: line(std::format("lqc2_vu(c, {}u, {}u, {}); vu::set_vi(c.vu0, {}u, {} + 1u);", i.dest(), i.ft(), vi(i.fs()), i.fs(), vi(i.fs()))); break;
        case Vsqi: line(std::format("sqc2_vu(c, {}u, {}u, {}); vu::set_vi(c.vu0, {}u, {} + 1u);", i.dest(), i.fs(), vi(i.ft()), i.ft(), vi(i.ft()))); break;
        case Vlqd: line(std::format("vu::set_vi(c.vu0, {}u, {} - 1u); lqc2_vu(c, {}u, {}u, {});", i.fs(), vi(i.fs()), i.dest(), i.ft(), vi(i.fs()))); break;
        case Vsqd: line(std::format("vu::set_vi(c.vu0, {}u, {} - 1u); sqc2_vu(c, {}u, {}u, {});", i.ft(), vi(i.ft()), i.dest(), i.fs(), vi(i.ft()))); break;
        case Vdiv: line(std::format("vu::div(c.vu0, {}.w[{}], {}.w[{}]);", vf(i.fs()), fsf, vf(i.ft()), ftf)); break;
        case Vsqrt: line(std::format("vu::sqrt(c.vu0, {}.w[{}]);", vf(i.ft()), ftf)); break;
        case Vrsqrt: line(std::format("vu::rsqrt(c.vu0, {}.w[{}], {}.w[{}]);", vf(i.fs()), fsf, vf(i.ft()), ftf)); break;
        case Vmtir: line(std::format("vu::set_vi(c.vu0, {}u, {}.w[{}]);", i.ft(), vf(i.fs()), fsf)); break;
        case Vmfir: line(std::format("vu::mfir(c.vu0, {}u, {}u, {}u);", i.dest(), i.ft(), i.fs())); break;
        case Vilwr:
            line(std::format("{{ std::uint16_t v; __builtin_memcpy(&v, vu0_data() + vu0_addr({}) + 4u * {}u, 2); vu::set_vi(c.vu0, {}u, v); }}",
                             vi(i.fs()), std::countl_zero(i.dest() << 28), i.ft()));
            break;
        case Viswr:
            line(std::format("for (int k = 0; k < 4; ++k) if (vu::lane({}u, k)) {{ const std::uint32_t v = {}; __builtin_memcpy(vu0_data() + vu0_addr({}) + 4u * k, &v, 4); }}",
                             i.dest(), vi(i.ft()), vi(i.fs())));
            break;
        case Vrnext:
            line(std::format("c.vu0.r = vu::rand_next(c.vu0.r); vu::apply(c.vu0, {}u, {}u, [&](int) {{ return c.vu0.r | fp::kOne; }});", i.dest(), i.ft()));
            break;
        case Vrget: line(std::format("vu::apply(c.vu0, {}u, {}u, [&](int) {{ return c.vu0.r | fp::kOne; }});", i.dest(), i.ft())); break;
        case Vrinit: line(std::format("c.vu0.r = {}.w[{}] & 0x7FFFFFu;", vf(i.fs()), fsf)); break;
        case Vrxor: line(std::format("c.vu0.r = (c.vu0.r ^ {}.w[{}]) & 0x7FFFFFu;", vf(i.fs()), fsf)); break;

        default:
            line(std::format("stop(c, {}, \"{}\"); return;", pc(i.pc), name(i.op)));
            break;
        }
    }

    const Image &image_;
    Program &p_;
    const Links *links_;
    std::string prefix_;
    bool relocatable_;
    const CodegenOptions &options_;
    Layout layout_;
    std::vector<std::map<std::uint32_t, std::uint16_t>> ids_;
    std::vector<bool> has_code_;
    std::uint32_t base_{};
    std::set<std::uint32_t> labels_;
    std::size_t unserved_{};  // branch targets without a label that left through the dispatcher (see unserved())
    std::string *capture_{};
    SplitCount split_;
    bool collecting_{};
    std::set<std::uint32_t> reached_, called_, resumes_;
    std::uint32_t pending_{};
    std::ostringstream out_;
};

}

void generate(const std::vector<Translation> &translations, const CodegenOptions &options) {
    fs::create_directories(ps2::os::path(options.output));
    std::ostringstream header, table, modules, soft_cases;
    // A live library (options.live_stamp, runtime/src/ee_live.cpp) is compiled against the live variant of the runtime headers: the
    // runner's functions are reached through a table (ps2/ee_live_abi.hpp), defined once in table.cpp.
    const bool live = options.live_stamp != 0;
    // --hot-inline: the helpers of the inline operations get always_inline in the units only (PS2_INLINE_HELPER, attr.hpp)
    const bool hot_inline = options.hot_split && (options.hot_inline_all || !options.hot_inline.empty());
    header << "#pragma once\n\n" << (live ? "#define PS2_LIVE_EE 1\n" : "") << (hot_inline ? "#define PS2_HOT_INLINE_HELPERS 1\n" : "")
           << "#include \"ps2/generated.hpp\"\n\nnamespace gen {\n";
    if (live) table << "#define PS2_LIVE_EE 1\n#define PS2_LIVE_EE_DEFINE 1\n#include \"ps2/ee_live_abi.hpp\"\n";
    table << "#include \"units.hpp\"\n\nnamespace gen {\n\n";
    std::size_t written = 0, main_units = 0, module_count = 0;
    SplitCount split;
    std::vector<std::string> unit_names;
    for (const Translation &t : translations) {
        Generator generator(t, options);
        const std::vector<UnitRow> rows = generator.run();
        written += rows.size();
        split.guards += generator.split().guards;
        split.exits += generator.split().exits;
        split.grouped += generator.split().grouped;
        split.based += generator.split().based;
        split.budget_units += generator.split().budget_units;
        split.budget_calls += generator.split().budget_calls;
        split.inlined += generator.split().inlined;
        split.preempt_exits += generator.split().preempt_exits;
        for (const UnitRow &r : rows) {
            unit_names.push_back(r.function);
            header << unit_cc(options) << "void " << r.function << "(PS2_NE ps2::Cpu &c, std::uint32_t entry, std::uint32_t depth);\n";
            header << "extern const std::uint16_t " << r.table << "[];\n";
        }
        table << "const ps2::UnitInfo " << (t.relocatable || t.fixed_module ? t.prefix + "units" : "kUnits") << "[] = {\n";
        for (const UnitRow &r : rows)
            table << std::format("    {{{}, {}u, &{}, {}}},\n", hex(t.fixed_module ? r.base - t.fixed_base : r.base), r.size, r.function, r.table);
        table << "};\n\n";
        if (!t.relocatable && !t.fixed_module) {
            main_units = rows.size();
            continue;
        }
        table << "const std::uint32_t " << t.prefix << "checks[] = {";
        for (const auto &[at, value] : t.checks) table << std::format("{}, {}, ", hex(at), hex(value));
        table << "};\n\n";
        modules << std::format("    {{\"{}\", {}, {}, {}checks, {}u, {}units, {}u}},\n", t.name, hex(t.fixed_base), hex(t.size), t.prefix, t.checks.size(), t.prefix, rows.size());
        if (live && !t.soft.empty()) {
            table << "const std::uint32_t " << t.prefix << "soft[] = {";
            for (const std::uint32_t word : t.soft) table << hex(word) << ", ";
            table << "};\n\n";
            soft_cases << std::format("    case {}u: *count = {}u; return gen::{}soft;\n", module_count, t.soft.size(), t.prefix);
        }
        ++module_count;
    }
    LeafCount leaves;
    if (options.hot_split && options.local_budget && options.leaf_lines)
        leaves = leaf_functions(ps2::os::path(options.output), unit_names, options.leaf_lines, unit_cc(options), header);
    header << "}\n";
    if (module_count) table << "const ps2::ModuleInfo kModules[] = {\n" << modules.str() << "};\n\n";
    if (live) {
        table << "}\n\n";
        table << "#if defined(_WIN32)\n#define PS2_LIVE_EXPORT extern \"C\" __declspec(dllexport)\n#else\n"
                 "#define PS2_LIVE_EXPORT extern \"C\" __attribute__((visibility(\"default\")))\n#endif\n\n";
        table << std::format("PS2_LIVE_EXPORT std::uint64_t ps2_ee_live_stamp() {{ return 0x{:016X}ull; }}\n\n", options.live_stamp);
        table << "PS2_LIVE_EXPORT const ps2::ModuleInfo *ps2_ee_live_init(const ps2::EeLiveHost *host, std::uint32_t *count) {\n"
                 "    *count = 0;\n"
                 "    if (host->layout != (static_cast<std::uint64_t>(sizeof(ps2::Cpu)) | (static_cast<std::uint64_t>(sizeof(ps2::EeLiveHost)) << 32) | (PS2_UNIT_CC_ID << 63))) return nullptr;\n"
                 "    ps2::g_ee_host = host;\n"
                 "    ps2::g_live_ram = host->ram;\n"
                 "    ps2::g_live_spr = host->spr;\n"
                 "    ps2::g_watch_on = host->watch_on;\n"
                 "    ps2::g_watch_base = host->watch_base;\n"
                 "    ps2::g_watch_end = host->watch_end;\n";
        table << "    *count = " << module_count << "u;\n    return gen::kModules;\n}\n\n";
        table << "PS2_LIVE_EXPORT const std::uint32_t *ps2_ee_live_soft(std::uint32_t module, std::uint32_t *count) {\n    *count = 0;\n    switch (module) {\n"
              << soft_cases.str() << "    default: break;\n    }\n    return nullptr;\n}\n";
    } else {
        table << "}\n\nvoid register_generated_code() { ps2::register_units(gen::kUnits, " << main_units << "u);";
        if (module_count) table << " ps2::register_modules(gen::kModules, " << module_count << "u);";
        table << " }\n";
    }
    write_if_changed(ps2::os::path(options.output) / "units.hpp", header.str());
    write_if_changed(ps2::os::path(options.output) / "table.cpp", table.str());
    // Units of an earlier translation that this one no longer has (a module
    // regrouped under a new name, a smaller image) would still be built.
    std::set<std::string> kept;
    for (const std::string &name : unit_names) kept.insert(name + ".cpp");
    static const std::regex unit_file("(m_.*_)?unit_[0-9A-F]{4}\\.cpp");
    for (const auto &entry : fs::directory_iterator(ps2::os::path(options.output))) {
        const std::string file = entry.path().filename().string();
        if (std::regex_match(file, unit_file) && !kept.contains(file)) fs::remove(entry.path());
    }
    if (!options.quiet && options.hot_split)
        std::printf("hot split: %zu accesses with a guard, %zu lines that leave the hot function\n", split.guards, split.exits);
    if (!options.quiet && options.guard_groups) std::printf("guard groups: %zu accesses without an own guard\n", split.grouped);
    if (!options.quiet && options.group_base) std::printf("group base: %zu accesses with the 64-bit address of the group\n", split.based);
    if (!options.quiet && options.local_budget)
        std::printf("local budget: %zu hot functions, %zu calls with a copy of the budget\n", split.budget_units, split.budget_calls);
    if (!options.quiet && (options.hot_inline_all || !options.hot_inline.empty()))
        std::printf("hot inline: %zu operations with PS2_HOT_INLINE\n", split.inlined);
    if (!options.quiet && options.preempt_exit) std::printf("preempt exit: %zu back edges leave the hot function\n", split.preempt_exits);
    if (!options.quiet && options.leaf_lines)
        std::printf("leaf functions: %zu functions, %zu direct calls\n", leaves.functions, leaves.sites);
    if (!options.quiet) std::printf("%zu units written to %s\n", written, options.output.c_str());
}

}
