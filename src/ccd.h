// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision: bullets in the substeps (ccd.c), and the other fast
// bodies once a step (fast_sweep.c).

#ifndef MAUL2D_SRC_CCD_H
#define MAUL2D_SRC_CCD_H

#include "world_internal.h"

// Whether contacts or joints took at least a twentieth of a body's speed in the step,
// beside what forces, gravity and damping did to it. Asked once the step is solved.
M2_NODISCARD bool m2IsBeingStopped(const m2World* world, int32_t body);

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

// Lets go of the bullets among bodies [begin, end) that hang: one that its sweeps held
// in its place though no contact took its speed loses what leads it into the shape, and
// slides along. Reads the bodies around it, so it runs once the fast ones have swept and
// nothing but bullets moves; a bullet reads no other, so ranges may run in parallel.
void m2LetBulletsGo(m2World* world, int32_t begin, int32_t end);

// What a body gives up of a way or a speed `own` for each unit of `in`, what leads it into a
// shape (negative), as the shape sees it: the way out n, for a body without locks. One that
// is locked against an axis gives up only what goes along the other.
m2Vec2 m2WayOff(const m2World* world, int32_t body, m2Vec2 n, m2Vec2 own, float in);

// Takes the speed that leads a bullet's center into a shape, as the shape's body
// sees it. Returns the way out of the shape.
m2Vec2 m2LoseSpeedInto(m2World* world, int32_t body, int32_t shape);

#endif // MAUL2D_SRC_CCD_H
