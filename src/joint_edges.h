// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint edges of each body: the lists that tell which joints touch a
// body and which jointed pairs may not collide.

#ifndef MAUL2D_SRC_JOINT_EDGES_H
#define MAUL2D_SRC_JOINT_EDGES_H

#include "world_internal.h"

// Adds a joint to both bodies' edge lists, and removes it.
void m2LinkJoint(m2World* world, int32_t joint);
void m2UnlinkJoint(m2World* world, int32_t joint);

// The two halves of a restore's rebuild. The first empties every edge list
// while the world still holds the joints and bodies the lists were made of;
// the second links the live joints once the new ones have landed.
void m2ClearJointEdges(m2World* world);
void m2LinkJoints(m2World* world);

// Whether a joint between the two bodies forbids their collision.
M2_NODISCARD bool m2JointsForbidPair(const m2World* world, int32_t bodyA, int32_t bodyB);

// For a body that is disabled or enabled: its joints rest or go on, so they
// carry nothing until a step solves them, and what they hold is woken.
void m2RestartJoints(m2World* world, int32_t body);

// For a body that changed its type: a joint without a dynamic end to move
// carries nothing.
void m2RestIdleJoints(m2World* world, int32_t body);

#endif // MAUL2D_SRC_JOINT_EDGES_H
