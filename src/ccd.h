// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullet continuous collision.

#ifndef MAUL2D_SRC_CCD_H
#define MAUL2D_SRC_CCD_H

#include "world_internal.h"

// Sweeps bullets against non-bullets after each substep.
// Sweeps the bullets among bodies [begin, end), after a substep's position
// integration: the last pass of the substep that moves transforms. A
// bullet never stops another, so ranges may run in parallel. The way that a
// sweep cuts off is kept in solver.heldBack.
void m2SolveContinuous(m2World* world, int32_t begin, int32_t end);

// Sweeps the fast bodies among bodies [begin, end), once per step after
// the solve: every dynamic body that is not a bullet and moved more than
// half its thinnest extent stops where it would pass into a static shape.
// A body never stops another, so ranges may run in parallel. The solver's
// state is left with the way it really went.
void m2SweepFastBodies(m2World* world, int32_t begin, int32_t end);

#endif // MAUL2D_SRC_CCD_H
