// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "sweep.h"

#include "geometry.h"
#include "math_functions.h"
#include "rotation.h"
#include "solver_base.h"

m2Apart m2ApartAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                       m2Transform xfB)
{
    m2DistanceProxy moved = m2ProxyInFrame(xfA, b, xfB);
    m2DistanceResult apart = m2ShapeDistance(a, &moved);
    return (m2Apart){apart.distance - a->radius - b->radius, m2RotateVec2(xfA.q, apart.normal)};
}

int32_t m2TouchingPair(const m2World* world, int32_t a, int32_t b)
{
    uint64_t lo = (uint64_t)(a < b ? a : b);
    uint64_t hi = (uint64_t)(a < b ? b : a);
    uint64_t key = (lo << 32) | hi;
    int32_t first = 0;
    int32_t last = world->contacts.pairCount;
    while (first < last)
    {
        int32_t mid = first + (last - first) / 2;
        if (world->contacts.pairKeys[mid] < key)
        {
            first = mid + 1;
        }
        else
        {
            last = mid;
        }
    }
    if (first == world->contacts.pairCount || world->contacts.pairKeys[first] != key ||
        world->contacts.manifolds[first].pointCount == 0)
    {
        return -1;
    }
    return first;
}

bool m2BodiesTouch(const m2World* world, int32_t bodyA, int32_t bodyB)
{
    for (int32_t a = world->bodies.bodyShapeHead[bodyA]; a != -1; a = world->shapes.shapeNext[a])
    {
        for (int32_t b = world->bodies.bodyShapeHead[bodyB]; b != -1;
             b = world->shapes.shapeNext[b])
        {
            if (m2TouchingPair(world, a, b) >= 0)
            {
                return true;
            }
        }
    }
    return false;
}

float m2ChainSide(const m2ShapeGeometry* g, m2Transform xf, m2Pos2 wp)
{
    const m2ChainSegment* link = &g->chainSegment;
    m2Vec2 rel = {(float)(wp.x - xf.p.x), (float)(wp.y - xf.p.y)};
    m2Vec2 local = {xf.q.c * rel.x + xf.q.s * rel.y, -xf.q.s * rel.x + xf.q.c * rel.y};
    m2Vec2 e = {link->segment.point2.x - link->segment.point1.x,
                link->segment.point2.y - link->segment.point1.y};
    float cross =
        (local.x - link->segment.point1.x) * e.y - (local.y - link->segment.point1.y) * e.x;
    return cross / sqrtf(e.x * e.x + e.y * e.y);
}

bool m2BodyStands(const m2World* world, int32_t body)
{
    switch (world->bodies.types[body])
    {
    case m2_staticBody:
        return true;
    case m2_dynamicBody:
        return world->bodies.asleep[body] != 0;
    default:
    {
        m2Vec2 v = world->bodies.linearVelocities[body];
        return v.x == 0.0f && v.y == 0.0f && world->bodies.angularVelocities[body] == 0.0f;
    }
    }
}

void m2MeasureShapes(m2World* world, int32_t body)
{
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        world->shapes.sweepSizes[s] = m2ShapeSize(world, s);
    }
}

m2SweepSize m2ShapeSize(const m2World* world, int32_t shape)
{
    m2SweepSize size = world->shapes.sweepSizes[shape];
    return size.reach != 0.0f ? size : m2MeasureSweepSize(&world->shapes.shapeGeometry[shape]);
}

m2SweepSize m2BodySize(const m2World* world, int32_t body)
{
    m2SweepSize all = {1.0e30f, 0.0f};
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2SweepSize size = m2ShapeSize(world, s);
        all.thinnest = m2MinF(all.thinnest, size.thinnest);
        all.reach = m2MaxF(all.reach, size.reach);
    }
    m2Vec2 lc = world->bodies.localCenters[body];
    all.reach += m2AbsF(lc.x) + m2AbsF(lc.y);
    return all;
}

m2Vec2 m2SolidSide(const m2ShapeGeometry* g)
{
    const m2Segment* link = &g->chainSegment.segment;
    m2Vec2 e = {link->point2.x - link->point1.x, link->point2.y - link->point1.y};
    float length = sqrtf(e.x * e.x + e.y * e.y);
    return (m2Vec2){e.y / length, -e.x / length};
}

bool m2PassesChain(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from, m2Transform after,
                   m2Pos2 to)
{
    return g->type != m2_chainSegmentShape ||
           (m2ChainSide(g, after, to) < 0.0f && m2ChainSide(g, before, from) >= 0.0f);
}

bool m2CrossesLink(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from, m2Transform after,
                   m2Pos2 to)
{
    const m2Segment* link = &g->chainSegment.segment;
    m2Vec2 e = {link->point2.x - link->point1.x, link->point2.y - link->point1.y};
    float length = sqrtf(e.x * e.x + e.y * e.y);
    float start = m2MaxF(m2ChainSide(g, before, from), 0.0f);
    float end = m2ChainSide(g, after, to);
    float t = end < start ? start / (start - end) : 1.0f;
    float along[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Transform xf = i == 0 ? before : after;
        m2Pos2 p = i == 0 ? from : to;
        m2Vec2 rel = {(float)(p.x - xf.p.x), (float)(p.y - xf.p.y)};
        m2Vec2 local = {xf.q.c * rel.x + xf.q.s * rel.y, -xf.q.s * rel.x + xf.q.c * rel.y};
        along[i] = ((local.x - link->point1.x) * e.x + (local.y - link->point1.y) * e.y) / length;
    }
    float at = along[0] + t * (along[1] - along[0]);
    return at >= -M2_TOI_TARGET && at <= length + M2_TOI_TARGET;
}

bool m2LocksLetGo(const m2World* world, int32_t bullet, double moveX, double moveY, float turn)
{
    uint8_t locks = world->bodies.motionLocks[bullet];
    return ((locks & M2_LOCK_LINEAR_X) == 0 || (moveX == 0.0 && turn == 0.0f)) &&
           ((locks & M2_LOCK_LINEAR_Y) == 0 || (moveY == 0.0 && turn == 0.0f));
}
