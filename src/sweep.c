// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "sweep.h"

#include "geometry.h"
#include "math_functions.h"
#include "rotation.h"
#include "solver_base.h"

m2BodySweep m2StepSweep(const m2World* world, int32_t body)
{
    m2Vec2 move = world->solver.bodyStates[body].dp;
    m2Rot dq = world->solver.bodyStates[body].dq;
    m2Transform xf = world->bodies.transforms[body];
    m2BodySweep s;
    s.localCenter = world->bodies.localCenters[body];
    m2Vec2 center = m2RotateVec2(xf.q, s.localCenter);
    s.moveX = (double)move.x;
    s.moveY = (double)move.y;
    s.center0.x = xf.p.x + (double)center.x - s.moveX;
    s.center0.y = xf.p.y + (double)center.y - s.moveY;
    s.q0 = m2RotCompose(xf.q, (m2Rot){dq.c, -dq.s});
    s.turn = m2Atan2Work(dq.s, dq.c);
    return s;
}

m2Transform m2SweepPose(const m2BodySweep* s, float t)
{
    m2Rot q = m2RotCompose(s->q0, m2RotOfAngle(t * s->turn));
    m2Vec2 lc = m2RotateVec2(q, s->localCenter);
    m2Transform xf;
    xf.p.x = s->center0.x + (double)t * s->moveX - (double)lc.x;
    xf.p.y = s->center0.y + (double)t * s->moveY - (double)lc.y;
    xf.q = q;
    return xf;
}

float m2CoreReach(const m2ShapeGeometry* g, m2Vec2 c)
{
    m2DistanceProxy p = m2GeometryProxy(g);
    float reach = 0.0f;
    for (int32_t i = 0; i < p.count; ++i)
    {
        float dx = p.points[i].x - c.x;
        float dy = p.points[i].y - c.y;
        reach = m2MaxF(reach, sqrtf(dx * dx + dy * dy));
    }
    return reach;
}

m2Apart m2ApartAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                       m2Transform xfB)
{
    float dx = (float)(xfB.p.x - xfA.p.x);
    float dy = (float)(xfB.p.y - xfA.p.y);
    m2Vec2 offset = {xfA.q.c * dx + xfA.q.s * dy, -xfA.q.s * dx + xfA.q.c * dy};
    m2Rot q = {xfA.q.c * xfB.q.c + xfA.q.s * xfB.q.s, xfA.q.c * xfB.q.s - xfA.q.s * xfB.q.c};
    m2DistanceProxy moved = *b;
    for (int32_t i = 0; i < b->count; ++i)
    {
        m2Vec2 p = m2RotateVec2(q, b->points[i]);
        moved.points[i] = (m2Vec2){p.x + offset.x, p.y + offset.y};
    }
    m2DistanceResult apart = m2ShapeDistance(a, &moved);
    return (m2Apart){apart.distance - a->radius - b->radius, m2RotateVec2(xfA.q, apart.normal)};
}

float m2GapAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                   m2Transform xfB)
{
    return m2ApartAtPoses(a, xfA, b, xfB).gap;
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

// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most. Measures the shapes the first time.
m2SweepSize m2BodySize(m2World* world, int32_t body)
{
    m2SweepSize all = {1.0e30f, 0.0f};
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2SweepSize* size = &world->shapes.sweepSizes[s];
        if (size->reach == 0.0f)
        {
            *size = m2MeasureSweepSize(&world->shapes.shapeGeometry[s]);
        }
        all.thinnest = m2MinF(all.thinnest, size->thinnest);
        all.reach = m2MaxF(all.reach, size->reach);
    }
    m2Vec2 lc = world->bodies.localCenters[body];
    all.reach += m2AbsF(lc.x) + m2AbsF(lc.y);
    return all;
}
