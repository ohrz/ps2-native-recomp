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
