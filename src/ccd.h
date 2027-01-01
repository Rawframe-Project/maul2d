// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision: bullets in the substeps (ccd.c), and the other fast
// bodies once a step (fast_sweep.c).

#ifndef MAUL2D_SRC_CCD_H
#define MAUL2D_SRC_CCD_H

#include "world_internal.h"

// A body whose contacts left it more of its speed than this is not being stopped.
#define M2_STOPPED_KEEPS 0.95f

// Sweeps the bullets among bodies [begin, end), after a substep's position
// integration: the last pass of the substep that moves transforms. A
// bullet never stops another, so ranges may run in parallel. The way that a
// sweep cuts off is kept in solver.heldBack.
void m2SolveContinuous(m2World* world, int32_t begin, int32_t end);

// Sweeps the fast bodies among bodies [begin, end), once per step after
// the solve: every dynamic body that is not a bullet and moved more than
// half its thinnest extent stops where it would pass into a static shape.
// A body never stops another, so ranges may run in parallel. The solver's
// state is left with the way it really went. Lets go of the bullets that hang.
void m2SweepFastBodies(m2World* world, int32_t begin, int32_t end);

// Once the step is solved: a bullet that its sweeps held in its place though no
// contact took its speed loses what leads it into the shape, and slides along.
void m2LetBulletGo(m2World* world, int32_t body);

#endif // MAUL2D_SRC_CCD_H
