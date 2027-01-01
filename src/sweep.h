// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A body's way over a step, and what the sweeps along it ask: poses on it,
// gaps between shapes at given poses, and the step's contacts.

#ifndef MAUL2D_SRC_SWEEP_H
#define MAUL2D_SRC_SWEEP_H

#include "distance.h"
#include "geometry.h"
#include "math_functions.h"
#include "rotation.h"
#include "solver_base.h"
#include "world_internal.h"

#define M2_TOI_ITERATIONS 20
#define M2_TOI_TARGET     0.005f // stop one slop short of the surface

// A body's way over a step: its center goes straight, and it turns evenly.
typedef struct m2BodySweep
{
    m2Pos2 center0; // where the center of mass began
    double moveX;   // the center's move
    double moveY;
    m2Rot q0;   // the rotation it began with
    float turn; // its turn, radians
    m2Vec2 localCenter;
} m2BodySweep;

// The way of a body that the solver has just moved, up to where it is, given its
// turn in radians.
static inline m2BodySweep m2SweepWithTurn(const m2World* world, int32_t body, float turn)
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
    s.turn = turn;
    return s;
}

static inline m2BodySweep m2StepSweep(const m2World* world, int32_t body)
{
    m2Rot dq = world->solver.bodyStates[body].dq;
    return m2SweepWithTurn(world, body, m2Atan2Work(dq.s, dq.c));
}

static inline m2Transform m2SweepPose(const m2BodySweep* s, float t)
{
    m2Rot q = m2RotCompose(s->q0, m2RotOfAngle(t * s->turn));
    m2Vec2 lc = m2RotateVec2(q, s->localCenter);
    m2Transform xf;
    xf.p.x = s->center0.x + (double)t * s->moveX - (double)lc.x;
    xf.p.y = s->center0.y + (double)t * s->moveY - (double)lc.y;
    xf.q = q;
    return xf;
}

// The farthest of the core points of a shape's proxy from c: a turn moves its surface
// toward anything no faster than that point, since the radius turns with
// the core.
static inline float m2CoreReach(const m2DistanceProxy* p, m2Vec2 c)
{
    float reach = 0.0f;
    for (int32_t i = 0; i < p->count; ++i)
    {
        float dx = p->points[i].x - c.x;
        float dy = p->points[i].y - c.y;
        reach = m2MaxF(reach, sqrtf(dx * dx + dy * dy));
    }
    return reach;
}

// A shape's size for a sweep, as it was kept or measured again. Keeping it is
// for whoever owns the body in that stage: other threads may read it.
m2SweepSize m2ShapeSize(const m2World* world, int32_t shape);
void m2MeasureShapes(m2World* world, int32_t body);
// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most.
m2SweepSize m2BodySize(const m2World* world, int32_t body);
// Proxy b at its pose, in the frame of a body at xfA.
static inline m2DistanceProxy m2ProxyInFrame(m2Transform xfA, const m2DistanceProxy* b,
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
    return moved;
}

// The gap with the way from the first to the second across it, in the world;
// (0, 0) when their cores overlap.
typedef struct m2Apart
{
    float gap;
    m2Vec2 normal;
} m2Apart;

m2Apart m2ApartAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                       m2Transform xfB);

// The place up to which two shapes that near each other by `closing` along
// their gap in a whole way are surely apart: a line between them, square to
// the gap, keeps them so until then. Past every way when they do not near.
static inline float m2NextPlace(float t, float gap, float closing)
{
    return closing > 0.0f ? t + (gap - 0.5f * M2_TOI_TARGET) / closing : 2.0f;
}

// The place of two shapes' pair whose contact has points this step, or -1.
int32_t m2TouchingPair(const m2World* world, int32_t a, int32_t b);

// Whether two bodies have a contact with a point.
M2_NODISCARD bool m2BodiesTouch(const m2World* world, int32_t bodyA, int32_t bodyB);
// Whether there is a way out of a shape: not once the cores overlap.
M2_NODISCARD static inline bool m2IsOutside(m2Apart apart)
{
    return apart.normal.x != 0.0f || apart.normal.y != 0.0f;
}
// How far a world point lies from the line of a chain segment whose body is
// at a pose: positive or zero on the solid side, negative on the ghost side.
float m2ChainSide(const m2ShapeGeometry* g, m2Transform xf, m2Pos2 wp);
// Whether a chain segment that goes from one pose to another can stop a body whose center
// goes from one place to another. It is one-sided, so only when the center comes from its
// solid side and ends behind it: what ends on the solid side has not passed it, and the
// contact holds it there. Not by a hair either: the next step would find no contact there
// and let it go. Any other shape can.
M2_NODISCARD bool m2PassesChain(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from,
                                m2Transform after, m2Pos2 to);
// The way out of a chain segment on its solid side, in its body's frame.
m2Vec2 m2SolidSide(const m2ShapeGeometry* g);
// Whether a center that passes a chain segment so crosses it between its ends. Beyond them
// it goes round a corner, and the next segment tells.
M2_NODISCARD bool m2CrossesLink(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from,
                                m2Transform after, m2Pos2 to);
// Whether a bullet may go along with a body that moves and turns like this: not along an
// axis it is locked against.
M2_NODISCARD bool m2LocksLetGo(const m2World* world, int32_t bullet, double moveX, double moveY,
                               float turn);
// Whether the step does not move a body: it is static, asleep, or kinematic
// without a velocity.
M2_NODISCARD bool m2BodyStands(const m2World* world, int32_t body);

#endif // MAUL2D_SRC_SWEEP_H
