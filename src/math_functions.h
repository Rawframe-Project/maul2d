// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The engine's own angle functions, for code already inside the
// floating-point environment: the public m2MakeRot, m2Atan2,
// m2NormalizeRot and m2MulRot enter it around these, and the solver's
// passes call them directly instead of entering again. m2UnwindAngleWork
// maps an angle into [-pi, pi] for the joints and the target transform.

#ifndef MAUL2D_SRC_MATH_FUNCTIONS_H
#define MAUL2D_SRC_MATH_FUNCTIONS_H

#include "fpenv.h"

#include "maul2d/core_math.h"

M2_NOINLINE float m2UnwindAngleWork(float radians);
M2_NOINLINE m2Rot m2MakeRotWork(float radians);
M2_NOINLINE float m2Atan2Work(float y, float x);
M2_NOINLINE m2Rot m2NormalizeRotWork(m2Rot q);
M2_NOINLINE m2Rot m2MulRotWork(m2Rot q, m2Rot r);

// A caller's rotation, near unit length (m2UnitRot), at unit length: half a
// thousandth off would put a corner 100 m out five centimeters away. One
// that is off by a rounding alone keeps its bits, so that what a getter
// gives sets the same rotation again.
static inline m2Rot m2TakeRot(m2Rot q)
{
    float off = q.c * q.c + q.s * q.s - 1.0f;
    return off > -5.0e-7f && off < 5.0e-7f ? q : m2NormalizeRotWork(q);
}

#endif // MAUL2D_SRC_MATH_FUNCTIONS_H
