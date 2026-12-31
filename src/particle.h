// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Particles: the step's neighbor pairs, body contacts and solve, and
// the destroy a lifetime expiry uses.

#ifndef MAUL2D_SRC_PARTICLE_H
#define MAUL2D_SRC_PARTICLE_H

#include "world_internal.h"

#include "maul2d/particle.h"

#define M2_PARTICLE_COOKIE (M2_COOKIE ^ ((int32_t)sizeof(m2ParticleDef) << 8) ^ 18)

// The particle step: neighbor pairs and body contacts from positions,
// then the solve.
void m2UpdateParticlePairs(m2World* world);
void m2UpdateParticleContacts(m2World* world);
void m2SolveParticles(m2World* world, float dt);

// Destroys a live particle slot with its springs and triads, without
// journaling: a lifetime expiry inside the step comes through here.
void m2DestroyParticleInternal(m2World* world, int32_t index);

// So many particles in a row ask the trees together, for up to so many shapes. With
// more shapes near them each asks by itself.
#define M2_NEAR_GROUP    32
#define M2_NEAR_CAPACITY 16

// The non-sensor shapes whose boxes in the trees meet the box of a group of particles,
// with those boxes, in no order that means anything. A shape that meets the box of one
// of them is among these.
typedef struct m2NearShapes
{
    int32_t count; // -1 when there are more than fit, sensors among them counted
    int32_t shapes[M2_NEAR_CAPACITY];
    m2Aabb boxes[M2_NEAR_CAPACITY];
} m2NearShapes;

void m2FindNearShapes(const m2World* world, m2Aabb box, m2NearShapes* out);

#endif // MAUL2D_SRC_PARTICLE_H
