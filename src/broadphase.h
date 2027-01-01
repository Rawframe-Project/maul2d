// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal declarations for broadphase.c.

#ifndef MAUL2D_SRC_BROADPHASE_H
#define MAUL2D_SRC_BROADPHASE_H

#include "world_internal.h"

void m2RefilterJointedBodies(m2World* world, int32_t bodyA, int32_t bodyB);
// Whether an update would find the pairs as they are: no shape moved out of its box, and none
// has a dropped pair to look for.
M2_NODISCARD bool m2PairsStand(const m2World* world);

void m2UpdatePairs(m2World* world, float dt);

// For a pair of shapes that begins to touch: one that had no room in the table before may
// have left its bodies asleep in each other, and wakes them.
void m2WakeIfFoundAgain(m2World* world, int32_t a, int32_t b);

// Empties the moved list. The step calls it after the contact update,
// which reads the moved flags to tell which frozen pairs moved.
void m2ClearMoved(m2World* world);
void m2PrunePairsOfShape(m2World* world, int32_t shapeIndex);

#endif // MAUL2D_SRC_BROADPHASE_H
