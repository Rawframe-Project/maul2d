// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts kept over steps. A contact is soft, so a column of boxes on
// contacts made anew at every step buckles: the points follow each box's
// lean, and the weight above presses further out on the side it leans to.
// So two polygons that hardly move against each other keep their contact as
// it was in the world at its last full test, its normal and its arms, and
// only the separations go on, as within a step.
//
// The contact is made anew when the shapes have moved M2_KEEP_DISTANCE
// against each other, a point has left the speculative margin or a body
// sleeps. Past a turn of M2_KEEP_TURN the normal and the separations are
// made anew at every step, while the arms, which are what lets a column
// stand, stay until their ends have turned by M2_KEEP_DISTANCE, or by
// M2_KEEP_ARMS_TURN. A contact whose points lie within M2_KEEP_DISTANCE of
// each other is not kept: what it touches can have changed before the
// distance is used up. Nor is a sensor's, which nothing solves.
//
// The idea is contact recycling, after Box2D v3.2 (docs/internals/references.md).

#ifndef MAUL2D_SRC_KEPT_CONTACT_H
#define MAUL2D_SRC_KEPT_CONTACT_H

#include "geometry.h"
#include "world_internal.h"

#include "maul2d/base.h"

#define M2_KEEP_DISTANCE  0.005f       // meters
#define M2_KEEP_TURN      0.017452406f // the sine of one degree
#define M2_KEEP_ARMS_TURN 0.17364818f  // the sine of ten

// Past every anchor and separation two shapes can give: their widths and
// their radii come to less. A restore refuses a kept contact beyond it.
#define M2_KEPT_REACH (8.0f * M2_LOCAL_LIMIT)

M2_NODISCARD static inline bool m2IsKept(const m2KeptContact* kept)
{
    return kept->rotationA.c != 0.0f || kept->rotationA.s != 0.0f;
}

// The rotations a pair's manifold is posed by: those of its last full test,
// or for a contact that is not kept, the bodies' own.
static inline m2Rot m2ContactRotationA(const m2World* world, int32_t pair, int32_t bodyA)
{
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    return m2IsKept(kept) ? kept->rotationA : world->bodies.transforms[bodyA].q;
}

static inline m2Rot m2ContactRotationB(const m2World* world, int32_t pair, int32_t bodyB)
{
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    return m2IsKept(kept) ? kept->rotationB : world->bodies.transforms[bodyB].q;
}

// The world normal of a pair's manifold, from the lower shape to the higher.
static inline m2Vec2 m2ContactNormal(const m2World* world, int32_t pair)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[pair] >> 32);
    m2Rot q = m2ContactRotationA(world, pair, world->shapes.shapeBody[shapeA]);
    m2Vec2 n = world->contacts.manifolds[pair].normal;
    return (m2Vec2){q.c * n.x - q.s * n.y, q.s * n.x + q.c * n.y};
}

// How much of a pair's last contact goes on.
typedef enum m2Keeping
{
    m2_keepNothing,
    m2_keepArms, // the normal and the separations are made anew
    m2_keepContact
} m2Keeping;

// How much of a pair's last contact, a kept one, goes on. When all
// of it does, its separations are brought up to where the bodies are now;
// when not, they may be left half changed.
M2_NODISCARD m2Keeping m2ContactGoesOn(const m2World* world, int32_t shapeA, int32_t shapeB,
                                       const m2KeptContact* kept, m2Manifold* manifold);

// Notes that the whole contact went on: its normal, arms and impulses are
// those of the last step, and its rows can be too unless a body changed.
static inline void m2MarkUnchanged(m2World* world, int32_t pair, int32_t shapeA, int32_t shapeB)
{
    const uint8_t* changed = world->contacts.changedBodies;
    const int32_t* bodies = world->shapes.shapeBody;
    world->contacts.unchangedPairs[pair] =
        changed[bodies[shapeA]] == 0 && changed[bodies[shapeB]] == 0 ? 1 : 0;
}

// Gives a contact that keeps its arms the normal and the separations of a
// full test; false when the test found other points.
M2_NODISCARD bool m2RenewNormal(const m2World* world, int32_t shapeA, int32_t shapeB,
                                const m2Manifold* fresh, m2KeptContact* kept, m2Manifold* manifold);

// What to keep of a manifold a full test has just made; all zeros when the
// contact is not one to keep.
m2KeptContact m2KeepContact(const m2World* world, int32_t shapeA, int32_t shapeB,
                            const m2Manifold* manifold);

#endif // MAUL2D_SRC_KEPT_CONTACT_H
