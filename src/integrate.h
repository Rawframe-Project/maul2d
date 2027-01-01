// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The integrator's two stages, over places [begin, end) of the moving
// list (solver.movingBodies). A body's result does not depend on the
// range it is in, so ranges may run at once.

#ifndef MAUL2D_SRC_INTEGRATE_H
#define MAUL2D_SRC_INTEGRATE_H

#include "world_internal.h"

#include <stdbool.h>
#include <stdint.h>

// Forces, gravity and damping for one substep; the first substep of a
// step works out what they add in each.
void m2IntegrateVelocities(m2World* world, int32_t begin, int32_t end, float h, bool first);

// Moves the bodies by their velocities.
void m2IntegratePositions(m2World* world, int32_t begin, int32_t end, float h, float invH);

// The velocity a body would have at the end of the step had only its forces, gravity and
// damping changed it: no contact, no joint. Asked once the step is solved.
m2Vec2 m2FreeVelocity(const m2World* world, int32_t body);

#endif // MAUL2D_SRC_INTEGRATE_H
