// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullet continuous collision.

#ifndef MAUL2D_SRC_CCD_H
#define MAUL2D_SRC_CCD_H

#include "world_internal.h"

// Sweeps the bullets among bodies [begin, end) against the shapes of bodies
// that stand, and one on a joint against those that move too, after a substep's position
// integration: the last pass of the substep that moves transforms. A bullet never stops another, so
// ranges may run in parallel.
void m2SolveContinuous(m2World* world, int32_t begin, int32_t end);

// Marks the bullets that the step took deeper into a shape that stands and
// has a contact with them, on the calling thread, for the sweep below.
void m2MarkPressedBullets(m2World* world);

// Sweeps the fast bodies among bodies [begin, end), once per step after
// the solve: every dynamic body that is no bullet, or a marked one, and that
// moved more than half its thinnest extent stops where it would pass into a
// static shape.
// A body never stops another, so ranges may run in parallel. The solver's
// state is left with the way it really went.
void m2SweepFastBodies(m2World* world, int32_t begin, int32_t end);

#endif // MAUL2D_SRC_CCD_H
