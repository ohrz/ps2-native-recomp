#pragma once

// PS2_NE before a reference parameter: the function does not keep the address after it returns (Clang: noescape).
// The unit functions give their Cpu only to such functions. Thus the compiler knows that a guest store (its address
// comes from an integer) does not change the Cpu, and it keeps the guest registers in host registers across the store.
//
// Rules:
// - Put PS2_NE on each reference parameter of a function that a unit function calls with its Cpu or with a part of it.
//   The declaration and the definition must have it. One function without it stops the effect in all its callers.
// - Clang follows only 100 users of a pointer. A unit function has thousands of users of its Cpu. Compile the units
//   with -mllvm -capture-tracking-max-uses-to-explore=1000000.
// - A hot unit function must not call a function that changes the Cpu through the global object, if that function
//   does not get the Cpu as a parameter. The compiler does not see such a change.
// - An inline asm without a pointer operand does not stop the move of a value that the compiler has in a register.
//   Tie the operands of a float operation to the FPCR window (simd::add4 in vu.hpp).
#if defined(__clang__)
#define PS2_NE [[clang::noescape]]
#else
#define PS2_NE
#endif

// PS2_UNIT_CC: the calling convention of the unit functions, of dispatch and of call (eerecomp --unit-cc puts it on the
// unit functions). With PS2_PRESERVE_NONE (clang 19 or later, AArch64 and x86-64) such a function saves no register at
// its entry. The caller keeps only the values that it needs after the call. All the code of one program must have the
// same setting: PS2_UNIT_CC_ID is a part of the layout word of the code that is translated while the game runs
// (ee_live_abi.hpp), thus a library with a different setting is refused.
#if defined(PS2_PRESERVE_NONE)
#define PS2_UNIT_CC __attribute__((preserve_none))
#define PS2_UNIT_CC_ID 1ull
#else
#define PS2_UNIT_CC
#define PS2_UNIT_CC_ID 0ull
#endif

// PS2_HOT_INLINE before a statement: Clang inlines each call of the statement (statement attribute always_inline,
// Clang 16 and later). eerecomp --hot-inline puts it before the VU0 macro operations and the FPU operations of a hot
// unit function. Then the PGO estimate of the block frequencies does not decide the inlining of these operations.
// Clang inlines such a call before it optimizes the callee. Thus a helper in the body of an operation must have
// PS2_INLINE_HELPER. Without it, the helper stays a call in the unit function.
// PS2_INLINE_HELPER is always_inline only if units.hpp of eerecomp --hot-inline defines PS2_HOT_INLINE_HELPERS. Thus the
// runtime and the units without the option have the same machine code as before. The out-of-line copies of a helper
// then have different inline decisions in different files. They give the same values, thus the linker can use each one.
// Without PS2_VU_MACRO_INLINE the VU0 operations are noinline (vu.hpp). The statement attribute then wins, and Clang
// gives the warning -Wignored-attributes for each call. The pragma stops this warning from the first mark to the end of
// the generated unit.
#if defined(__clang__) && __clang_major__ >= 16
#define PS2_HOT_INLINE _Pragma("clang diagnostic ignored \"-Wignored-attributes\"") [[clang::always_inline]]
#else
#define PS2_HOT_INLINE
#endif
#if defined(PS2_HOT_INLINE_HELPERS) && (defined(__clang__) || defined(__GNUC__))
#define PS2_INLINE_HELPER inline __attribute__((always_inline))
#else
#define PS2_INLINE_HELPER inline
#endif
