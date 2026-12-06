#pragma once

#include "analysis.hpp"
#include "elf.hpp"
#include "snr2.hpp"

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace recomp {

// An instruction the game's patch file (PCSX2 .pnach) switches at run time: the translation holds both versions, and the one
// that runs depends on a 16-bit game variable (see scripts/pnach.py, "toggle"). `word` is the version used while the
// variable at `cond_addr` equals `value`; the other version is the instruction in the ELF.
struct Toggle {
    std::uint32_t word{};
    std::uint32_t cond_addr{};
    std::uint16_t value{};
};

struct CodegenOptions {
    std::string output;
    std::uint32_t unit_bits = 14;
    std::set<std::uint32_t> probes;
    std::map<std::uint32_t, Toggle> toggles;
    // Not 0: the translation becomes a loadable library of the runner (runtime/src/ee_live.cpp) and table.cpp exports its
    // ps2_ee_live_stamp() and ps2_ee_live_init() instead of register_generated_code().
    std::uint64_t live_stamp = 0;
    bool quiet = false;  // no line on stdout
    // Each unit becomes a hot function and a slow function (eerecomp --hot-split, see split_hot_slow in codegen.cpp).
    // Needs clang or gcc (statement expressions).
    bool hot_split = false;
    // The accesses of a hot function that have the same base register get one guard (eerecomp --guard-groups, see
    // group_guards in codegen.cpp). Needs hot_split.
    bool guard_groups = false;
    // The guard of a group also gives a 64-bit host address of the group. The other accesses of the group use this
    // address and a constant offset (eerecomp --group-base, see group_guards in codegen.cpp). Needs guard_groups.
    bool group_base = false;
    // The budget of a hot function is a local variable, not a field of the Cpu (eerecomp --local-budget, see
    // local_budget in codegen.cpp). Needs hot_split.
    bool local_budget = false;
    // Clang inlines the VU0 macro operations and the FPU operations of the hot segments (eerecomp --hot-inline, see
    // hot_inline in codegen.cpp). A key is "<label> <segment>". hot_inline_all marks all segments. Needs hot_split.
    std::set<std::string> hot_inline;
    bool hot_inline_all = false;
    // A segment of VU0 macro operations checks the high results one time, not at each operation (eerecomp --defer-high,
    // see group_macro_ops in codegen.cpp). Needs hot_split.
    bool defer_high = false;
    // The preemption check of a back edge in a hot function leaves the hot function (eerecomp --preempt-exit, see
    // preempt_exits in codegen.cpp). Needs hot_split.
    bool preempt_exit = false;
    // More integer lines stay in a group of VU0 macro operations, which sets the FPCR mode one time (eerecomp --long-groups,
    // see group_macro_ops in codegen.cpp). Needs hot_split.
    bool long_groups = false;
    // A small leaf function that a direct call reaches gets its own host function, and the direct calls go to it
    // (eerecomp --leaf-functions N, see leaf_functions in codegen.cpp). N is the maximum number of lines of the leaf.
    // 0: off. Needs hot_split and local_budget.
    std::size_t leaf_lines = 0;
    // The unit functions get the macro PS2_UNIT_CC (eerecomp --unit-cc, ps2/attr.hpp). With the runtime option
    // PS2_PRESERVE_NONE it is the calling convention preserve_none: a unit function saves no register at its entry.
    bool unit_cc = false;
};

struct Translation {
    const Image *image{};
    Program *program{};
    const Links *links{};
    std::string prefix;
    bool relocatable{};
    std::string name;
    std::uint32_t size{};
    std::vector<std::pair<std::uint32_t, std::uint32_t>> checks;
    // A translation of a code window the game itself rewrites. It is emitted
    // into the module table like a relocatable module's, but its addresses are
    // absolute: every image of that window is precompiled for the one base it
    // occupies.
    bool fixed_module{};
    std::uint32_t fixed_base{};
    // Live libraries only: checks of the entries that only a guess made (Program::weak). They do not decide whether the module is in
    // place; the runner looks at the ones of an entry when that entry is called, and a changed one only takes that entry out. Groups of
    // {entry offset, n, n * {offset, word}} (runtime/src/dispatch.cpp, ps2_ee_live_soft).
    std::vector<std::uint32_t> soft;
};

void generate(const std::vector<Translation> &translations, const CodegenOptions &options);

}
