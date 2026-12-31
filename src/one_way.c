// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// One-way shapes (one_way.h).

#include "one_way.h"

#include "distance.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>

// The cosine of 45 degrees, how far a push may lean from the direction.
#define LEAN 0.70710677f

static float Dot(m2Vec2 a, m2Vec2 b)
{
    return a.x * b.x + a.y * b.y;
}

// A sensor holds nothing, so it has no side to hold from.
m2Result m2CheckOneWay(m2Vec2 direction, float margin, bool sensor)
{
    bool solid = direction.x == 0.0f && direction.y == 0.0f;
    float length = sqrtf(direction.x * direction.x + direction.y * direction.y);
    m2Result result = m2BothChecks(m2CheckLocalVec2(direction), m2CheckLocalLength(margin));
    return m2BothChecks(result, m2CheckValid(solid || (length > 1.0e-6f && !sensor)));
}

m2OneWay m2MakeOneWay(m2Vec2 direction, float margin)
{
    float length = sqrtf(direction.x * direction.x + direction.y * direction.y);
    m2OneWay way = {{0.0f, 0.0f}, margin};
    if (length > 0.0f)
    {
        way.direction = (m2Vec2){direction.x / length, direction.y / length};
    }
    return way;
}

bool m2OneWayFaces(const m2World* world, int32_t shape, m2Rot q, m2Vec2 push)
{
    return !m2IsOneWay(world, shape) ||
           Dot(m2RotateVec2(q, world->shapes.shapeOneWay[shape].direction), push) >= LEAN;
}

bool m2OneWayPairFaces(const m2World* world, int32_t a, m2Rot qA, int32_t b, m2Rot qB, m2Vec2 push)
{
    return m2OneWayFaces(world, a, qA, push) &&
           m2OneWayFaces(world, b, qB, (m2Vec2){-push.x, -push.y});
}

float m2OneWayDepth(const m2World* world, int32_t a, int32_t b)
{
    float depth = -1.0e30f;
    if (m2IsOneWay(world, a))
    {
        depth = -world->shapes.shapeOneWay[a].margin;
    }
    if (m2IsOneWay(world, b))
    {
        depth = m2MaxF(depth, -world->shapes.shapeOneWay[b].margin);
    }
    return depth;
}

bool m2OneWayStops(const m2World* world, int32_t a, m2Rot qA, int32_t b, m2Rot qB, m2Apart apart,
                   float closing)
{
    if (!m2IsOneWay(world, a) && !m2IsOneWay(world, b))
    {
        return true;
    }
    return closing > 0.0f && apart.gap >= m2OneWayDepth(world, a, b) &&
           m2OneWayPairFaces(world, a, qA, b, qB, apart.normal);
}

bool m2OneWayHolds(const m2World* world, int32_t shape, const m2DistanceProxy* target,
                   const m2DistanceProxy* other, m2DistanceResult d)
{
    if (!m2IsOneWay(world, shape))
    {
        return true;
    }
    m2OneWay way = world->shapes.shapeOneWay[shape];
    float radii = target->radius + other->radius;
    if (d.normal.x != 0.0f || d.normal.y != 0.0f)
    {
        return Dot(way.direction, d.normal) >= LEAN && d.distance - radii >= -way.margin;
    }
    float top = Dot(way.direction, target->points[0]);
    for (int32_t i = 1; i < target->count; ++i)
    {
        top = m2MaxF(top, Dot(way.direction, target->points[i]));
    }
    float bottom = Dot(way.direction, other->points[0]);
    for (int32_t i = 1; i < other->count; ++i)
    {
        bottom = m2MinF(bottom, Dot(way.direction, other->points[i]));
    }
    return top - bottom + radii <= way.margin;
}
