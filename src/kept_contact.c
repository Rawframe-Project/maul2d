// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2022 Erin Catto (Box2D)
//
// Which contacts are kept over steps, and when a kept one is tested again.
//
// Follows the contact recycling in Box2D v3.2's physics_world.c, whose
// comment asks to be cited.
// Theirs: keeping a contact while the shapes have moved and turned little
// against each other, by one sum of both, and its separation brought up
// along the old normal.
// Ours: the distance, the turns, what is kept past one degree, and which
// contacts are never kept.
// Their license is in LICENSES/MIT-box2d.txt.

#include "kept_contact.h"

#include "solver_base.h"

#include <math.h>

// The rotation from one to another.
static m2Rot Between(m2Rot from, m2Rot to)
{
    return (m2Rot){from.c * to.c + from.s * to.s, from.c * to.s - from.s * to.c};
}

static float Dot(m2Vec2 a, m2Vec2 b)
{
    return a.x * b.x + a.y * b.y;
}

static float DistanceSquared(m2Vec2 a, m2Vec2 b)
{
    m2Vec2 d = {b.x - a.x, b.y - a.y};
    return Dot(d, d);
}

// The square of the distance to a polygon's farthest vertex.
static float ReachSquared(const m2Polygon* polygon, m2Vec2 from)
{
    float most = 0.0f;
    for (int32_t i = 0; i < polygon->count; ++i)
    {
        most = m2MaxF(most, DistanceSquared(from, polygon->vertices[i]));
    }
    return most;
}

// What a kept contact is measured by: where both bodies are now, how far
// each has turned since the full test, and how far the two anchors of each
// point, one place in the world then, lie apart now.
typedef struct Drift
{
    m2Rot turnA;
    m2Rot turnB;
    m2Vec2 apart[2];
} Drift;

static Drift MeasureDrift(const m2World* world, int32_t bodyA, int32_t bodyB,
                          const m2KeptContact* kept, const m2Manifold* manifold)
{
    m2Transform xfA = world->bodies.transforms[bodyA];
    m2Transform xfB = world->bodies.transforms[bodyB];
    m2Vec2 way = {(float)(xfB.p.x - xfA.p.x), (float)(xfB.p.y - xfA.p.y)};
    Drift d;
    d.turnA = Between(kept->rotationA, xfA.q);
    d.turnB = Between(kept->rotationB, xfB.q);
    for (int32_t k = 0; k < 2; ++k)
    {
        m2Vec2 armA = m2RotateVec2(xfA.q, manifold->points[k].anchorA);
        m2Vec2 armB = m2RotateVec2(xfB.q, manifold->points[k].anchorB);
        d.apart[k] = (m2Vec2){way.x + armB.x - armA.x, way.y + armB.y - armA.y};
    }
    return d;
}

M2_NODISCARD static bool TurnedLess(const Drift* d, float sine)
{
    return d->turnA.c > 0.0f && d->turnB.c > 0.0f && m2AbsF(d->turnA.s) < sine &&
           m2AbsF(d->turnB.s) < sine;
}

// Whether the ends of a body's arms have turned less than M2_KEEP_DISTANCE.
// A static body has none.
M2_NODISCARD static bool ArmsHold(const m2World* world, int32_t body, m2Rot turn, m2Vec2 anchor0,
                                  m2Vec2 anchor1)
{
    m2Vec2 center = world->bodies.localCenters[body];
    float arm = m2MaxF(DistanceSquared(center, anchor0), DistanceSquared(center, anchor1));
    return world->bodies.types[body] == (uint8_t)m2_staticBody ||
           arm * turn.s * turn.s < M2_KEEP_DISTANCE * M2_KEEP_DISTANCE;
}

// Whether no corner of the smaller shape can have moved M2_KEEP_DISTANCE
// against the other, measured from between the points.
M2_NODISCARD static bool MovedLittle(const m2Polygon* a, const m2Polygon* b, const Drift* d,
                                     const m2ManifoldPoint* p)
{
    m2Vec2 middleA = {0.5f * (p[0].anchorA.x + p[1].anchorA.x),
                      0.5f * (p[0].anchorA.y + p[1].anchorA.y)};
    m2Vec2 middleB = {0.5f * (p[0].anchorB.x + p[1].anchorB.x),
                      0.5f * (p[0].anchorB.y + p[1].anchorB.y)};
    m2Vec2 moved = {0.5f * (d->apart[0].x + d->apart[1].x), 0.5f * (d->apart[0].y + d->apart[1].y)};
    float reach = sqrtf(m2MinF(ReachSquared(a, middleA), ReachSquared(b, middleB)));
    return sqrtf(Dot(moved, moved)) + reach * m2AbsF(Between(d->turnA, d->turnB).s) <
           M2_KEEP_DISTANCE;
}

m2Keeping m2ContactGoesOn(const m2World* world, int32_t shapeA, int32_t shapeB,
                          const m2KeptContact* kept, m2Manifold* manifold)
{
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    // A sleeper's contacts are tested before they freeze, so that a frozen
    // manifold is the one its shapes give.
    if (world->bodies.asleep[bodyA] != 0 || world->bodies.asleep[bodyB] != 0)
    {
        return m2_keepNothing;
    }
    Drift d = MeasureDrift(world, bodyA, bodyB, kept, manifold);
    m2ManifoldPoint* p = manifold->points;
    if (!TurnedLess(&d, M2_KEEP_ARMS_TURN) ||
        !MovedLittle(&world->shapes.shapeGeometry[shapeA].polygon,
                     &world->shapes.shapeGeometry[shapeB].polygon, &d, p))
    {
        return m2_keepNothing;
    }
    if (!TurnedLess(&d, M2_KEEP_TURN))
    {
        return ArmsHold(world, bodyA, d.turnA, p[0].anchorA, p[1].anchorA) &&
                       ArmsHold(world, bodyB, d.turnB, p[0].anchorB, p[1].anchorB)
                   ? m2_keepArms
                   : m2_keepNothing;
    }
    m2Vec2 normal = m2RotateVec2(kept->rotationA, manifold->normal);
    for (int32_t k = 0; k < 2; ++k)
    {
        p[k].separation = kept->separations[k] + Dot(d.apart[k], normal);
        if (p[k].separation > M2_SPECULATIVE_DISTANCE)
        {
            return m2_keepNothing;
        }
        p[k].flags |= 1; // persisted
    }
    return m2_keepContact;
}

bool m2RenewNormal(const m2World* world, int32_t shapeA, int32_t shapeB, const m2Manifold* fresh,
                   m2KeptContact* kept, m2Manifold* manifold)
{
    m2ManifoldPoint* p = manifold->points;
    if (fresh->pointCount != 2 || fresh->points[0].id != p[0].id || fresh->points[1].id != p[1].id)
    {
        return false;
    }
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    Drift d = MeasureDrift(world, bodyA, world->shapes.shapeBody[shapeB], kept, manifold);
    m2Vec2 normal = m2RotateVec2(world->bodies.transforms[bodyA].q, fresh->normal);
    float separations[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        separations[k] = fresh->points[k].separation - Dot(d.apart[k], normal);
        // Only points of a crafted snapshot lie so far apart.
        if (!(m2AbsF(separations[k]) <= M2_KEPT_REACH))
        {
            return false;
        }
    }
    m2Rot back = {kept->rotationA.c, -kept->rotationA.s};
    manifold->normal = m2RotateVec2(back, normal);
    for (int32_t k = 0; k < 2; ++k)
    {
        p[k].separation = fresh->points[k].separation;
        p[k].flags |= 1; // persisted
        kept->separations[k] = separations[k];
    }
    return true;
}

m2KeptContact m2KeepContact(const m2World* world, int32_t shapeA, int32_t shapeB,
                            const m2Manifold* manifold)
{
    m2KeptContact kept = {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}};
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    if (manifold->pointCount == 2 &&
        world->shapes.shapeGeometry[shapeA].type == (int32_t)m2_polygonShape &&
        world->shapes.shapeGeometry[shapeB].type == (int32_t)m2_polygonShape &&
        world->shapes.shapeSensor[shapeA] == 0 && world->shapes.shapeSensor[shapeB] == 0 &&
        world->bodies.asleep[bodyA] == 0 && world->bodies.asleep[bodyB] == 0 &&
        DistanceSquared(manifold->points[0].anchorA, manifold->points[1].anchorA) >
            M2_KEEP_DISTANCE * M2_KEEP_DISTANCE)
    {
        kept.rotationA = world->bodies.transforms[bodyA].q;
        kept.rotationB = world->bodies.transforms[bodyB].q;
        kept.separations[0] = manifold->points[0].separation;
        kept.separations[1] = manifold->points[1].separation;
    }
    return kept;
}
