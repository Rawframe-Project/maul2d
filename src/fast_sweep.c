// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Fast bodies: once per step, after the solve, every dynamic body that is
// not a bullet and moved more than a quarter of its thinnest width (half
// its thinnest extent) sweeps from where the step began against the
// static shapes, as in Box2D v3, and stops where it would pass into one.
// Shapes and their rotation sweep as they are, by conservative
// advancement over the pose at each fraction. A shape the body already
// touches where the step began lets it slide along, unless the step takes
// it deeper than the target. Then a contact that takes its speed holds it
// where the step began. One that does not, as at a corner or under a fast
// spin, would hold it there in every step: the body goes on until its
// middle meets the shape, and slides along from there. A body writes only
// its own pose and the static shapes do not move, so bodies sweep in any
// order, on any thread.

#include "ccd.h"
#include "contact.h"
#include "distance.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "one_way.h"
#include "pair_search.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>

#define M2_FAST_FRACTION 0.5f // of the thinnest extent, the move that sweeps

// A fast body's move over the step.
typedef struct FastSweep
{
    int32_t body;
    m2BodySweep way;
    float extent; // the farthest surface point from the center, for the query
    float turns;  // an upper bound on what the turn adds to a core point's move
} FastSweep;

// Chain segments are not on the list: a chain belongs to static bodies
// only as the ground a fast body meets, never to a fast body itself.
M2_NODISCARD static bool SweepsAsFast(const m2World* world, int32_t shape)
{
    return world->shapes.shapeSensor[shape] == 0 &&
           world->shapes.shapeGeometry[shape].type != m2_chainSegmentShape;
}

// Whether a body moved too little to sweep, by bounds alone: an angle below
// a quarter turn is at most pi / 2 times its sine, and no point lies further
// from the center than the center and the shape reach from the origin. The
// margins cover the rounding, so a body it lets go would not have swept.
// Measures the body's shapes the first time.
M2_NODISCARD static bool SurelySlow(m2World* world, int32_t body)
{
    float thinnest = 1.0e30f;
    float reach = 0.0f;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2SweepSize* size = &world->shapes.sweepSizes[s];
        if (size->reach == 0.0f)
        {
            *size = m2MeasureSweepSize(&world->shapes.shapeGeometry[s]);
        }
        thinnest = m2MinF(thinnest, size->thinnest);
        reach = m2MaxF(reach, size->reach);
    }
    m2Vec2 lc = world->bodies.localCenters[body];
    m2Vec2 move = world->solver.bodyStates[body].dp;
    m2Rot dq = world->solver.bodyStates[body].dq;
    float turned = 1.58f * m2AbsF(dq.s) * (reach + m2AbsF(lc.x) + m2AbsF(lc.y));
    float room = 0.998f * M2_FAST_FRACTION * thinnest - turned;
    return dq.c > 0.0f && room > 0.0f && move.x * move.x + move.y * move.y < room * room;
}

// Whether the body moved far enough this step to sweep, and its move.
M2_NODISCARD static bool MeasureFast(const m2World* world, int32_t body, FastSweep* s)
{
    m2Vec2 lc = world->bodies.localCenters[body];
    float thinnest = 1.0e30f;
    float reach = 0.0f;
    float extent = 0.0f;
    bool any = false;
    for (int32_t sh = world->bodies.bodyShapeHead[body]; sh != -1; sh = world->shapes.shapeNext[sh])
    {
        if (SweepsAsFast(world, sh))
        {
            m2DistanceProxy proxy = m2GeometryProxy(&world->shapes.shapeGeometry[sh]);
            float core = m2CoreReach(&proxy, lc);
            thinnest = m2MinF(thinnest, m2ShapeSize(world, sh).thinnest);
            reach = m2MaxF(reach, core);
            extent = m2MaxF(extent, core + proxy.radius);
            any = true;
        }
    }
    m2Vec2 move = world->solver.bodyStates[body].dp;
    m2Rot dq = world->solver.bodyStates[body].dq;
    float turn = m2Atan2Work(dq.s, dq.c);
    float turns = m2AbsF(turn) * reach;
    float speed = sqrtf(move.x * move.x + move.y * move.y) + turns;
    if (!any || speed <= M2_FAST_FRACTION * thinnest)
    {
        return false;
    }
    s->body = body;
    s->way = m2SweepWithTurn(world, body, turn);
    s->extent = extent;
    s->turns = turns;
    return true;
}

// Whether the rest of the step, from t on, takes proxy b nowhere deeper than the
// target past the line that parts it from a static proxy: it only grazes the shape,
// as a fast wheel does with the floor it rolls on, and a stop would cost it the
// rest. The center goes straight, and a turn takes no point farther past the line
// than the point is from the center.
M2_NODISCARD static bool GrazesTurning(const FastSweep* s, const m2DistanceProxy* b, float t,
                                       m2Apart apart)
{
    m2Vec2 in = {-apart.normal.x, -apart.normal.y};
    m2Rot q = m2SweepPose(&s->way, t).q;
    float ahead = -1.0e30f;
    for (int32_t i = 0; i < b->count; ++i)
    {
        m2Vec2 arm = {b->points[i].x - s->way.localCenter.x, b->points[i].y - s->way.localCenter.y};
        m2Vec2 r = m2RotateVec2(q, arm);
        ahead = m2MaxF(ahead, r.x * in.x + r.y * in.y);
    }
    float left = 1.0f - t;
    float swing = m2MinF(left * s->turns, m2CoreReach(b, s->way.localCenter) - ahead);
    float sink = left * ((float)s->way.moveX * in.x + (float)s->way.moveY * in.y);
    return t > 0.0f && m2IsOutside(apart) &&
           m2MaxF(sink, 0.0f) + m2MaxF(swing, 0.0f) <= apart.gap + M2_TOI_TARGET;
}

// Conservative advancement of proxy b on the sweep against a static proxy:
// the fraction at which they come within the target, if before minT, else
// minT. When the looks run out, it is the last that is surely free. What only
// grazes the proxy may go on, if it may graze.
static float Advance(const FastSweep* s, const m2DistanceProxy* a, m2Transform xfA,
                     const m2DistanceProxy* b, float minT, bool mayGraze)
{
    float x = (float)s->way.moveX;
    float y = (float)s->way.moveY;
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Apart apart = m2ApartAtPoses(a, xfA, b, m2SweepPose(&s->way, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return mayGraze && GrazesTurning(s, b, t, apart) ? minT : m2MinF(t, minT);
        }
        t = m2NextPlace(t, apart.gap, s->turns - x * apart.normal.x - y * apart.normal.y);
        if (t >= minT || t >= 1.0f)
        {
            return minT;
        }
    }
    return m2MinF(t, minT);
}

// How much deeper than it began the step leaves one of the fast body's
// shapes in a static shape it has a contact with: the start's deepest
// point, or the contact's resting depth if shallower, against the deepest
// point of the pair's manifold at the step's end pose.
static float FastEndDeeper(const m2World* world, const FastSweep* s, int32_t shape, int32_t target,
                           const m2Manifold* start)
{
    float before = -M2_LINEAR_SLOP;
    for (int32_t k = 0; k < start->pointCount; ++k)
    {
        before = m2MinF(before, start->points[k].separation);
    }
    const m2ShapeGeometry* geometry = world->shapes.shapeGeometry;
    m2Transform xfFast = m2SweepPose(&s->way, 1.0f);
    m2Transform xfStatic = world->bodies.transforms[world->shapes.shapeBody[target]];
    m2Manifold end = shape < target ? m2ComputeManifold(&geometry[shape], &geometry[target],
                                                        m2MakeRelativePose(xfFast, xfStatic))
                                    : m2ComputeManifold(&geometry[target], &geometry[shape],
                                                        m2MakeRelativePose(xfStatic, xfFast));
    float deeper = 0.0f;
    for (int32_t k = 0; k < end.pointCount; ++k)
    {
        deeper = m2MaxF(deeper, before - end.points[k].separation);
    }
    return deeper;
}

// A contact's normal from a body's shape into the one it touches. It lies in the body frame
// of the pair's lower shape, as the step began or, for a kept contact, at its last full
// test; the body has turned since.
static m2Vec2 NormalInto(const m2World* world, const FastSweep* s, int32_t shape, int32_t target,
                         int32_t pair)
{
    bool lower = shape < target;
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    m2Rot q = m2IsKept(kept) ? kept->rotationA
              : lower        ? s->way.q0
                             : world->bodies.transforms[world->shapes.shapeBody[target]].q;
    m2Vec2 n = m2RotateVec2(q, world->contacts.manifolds[pair].normal);
    return lower ? n : (m2Vec2){-n.x, -n.y};
}

// Whether one of the fast body's shapes has a contact with a static shape
// this step. If so, *into is how far the step takes the shape into it:
// the farthest any of the contact's points moves along its normal past the
// gap it began with, or how much deeper the shape ends than it began,
// whichever is more. A body that slides and turns along a surface moves
// its contact points along it; one that rocks lowers its raised end
// through that end's gap; one that swings its far end into the surface
// ends deeper in it.
M2_NODISCARD static bool FastContactInto(const m2World* world, const FastSweep* s, int32_t shape,
                                         int32_t target, float* into)
{
    int32_t pair = m2TouchingPair(world, shape, target);
    if (pair < 0)
    {
        return false;
    }
    const m2Manifold* manifold = &world->contacts.manifolds[pair];
    bool lower = shape < target;
    m2Vec2 n = NormalInto(world, s, shape, target, pair);
    m2Rot q1 = m2SweepPose(&s->way, 1.0f).q;
    float deepest = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        m2Vec2 anchor = lower ? manifold->points[k].anchorA : manifold->points[k].anchorB;
        m2Vec2 arm = {anchor.x - s->way.localCenter.x, anchor.y - s->way.localCenter.y};
        m2Vec2 r0 = m2RotateVec2(s->way.q0, arm);
        m2Vec2 r1 = m2RotateVec2(q1, arm);
        float dx = (float)s->way.moveX + (r1.x - r0.x);
        float dy = (float)s->way.moveY + (r1.y - r0.y);
        float along = dx * n.x + dy * n.y - m2MaxF(manifold->points[k].separation, 0.0f);
        deepest = k == 0 ? along : m2MaxF(deepest, along);
    }
    *into = m2MaxF(deepest, FastEndDeeper(world, s, shape, target, manifold));
    return true;
}

// The mean of a proxy's points.
static m2Vec2 MiddleOf(const m2DistanceProxy* b)
{
    m2Vec2 middle = {0.0f, 0.0f};
    for (int32_t i = 0; i < b->count; ++i)
    {
        middle.x += b->points[i].x / (float)b->count;
        middle.y += b->points[i].y / (float)b->count;
    }
    return middle;
}

// Whether the step carries the middle of proxy b through a static proxy. A box that a
// blow turns half around can stand behind a wall thinner than itself as it stood before
// it: its contact points have hardly moved, and no point ends deeper.
M2_NODISCARD static bool PassesThrough(const FastSweep* s, const m2DistanceProxy* a,
                                       m2Transform xfA, const m2DistanceProxy* b)
{
    m2Vec2 middle = MiddleOf(b);
    m2Transform from = m2SweepPose(&s->way, 0.0f);
    m2Transform to = m2SweepPose(&s->way, 1.0f);
    m2Vec2 r0 = m2RotateVec2(from.q, middle);
    m2Vec2 r1 = m2RotateVec2(to.q, middle);
    m2Transform start = {{from.p.x + (double)r0.x, from.p.y + (double)r0.y}, {1.0f, 0.0f}};
    m2DistanceProxy path = {.count = 1};
    m2Apart before = m2ApartAtPoses(a, xfA, &path, start);
    if (!m2IsOutside(before) || before.gap <= 0.0f)
    {
        return false; // it began in it, and may come out
    }
    path.count = 2;
    path.points[1] = (m2Vec2){(float)(to.p.x + (double)r1.x - start.p.x),
                              (float)(to.p.y + (double)r1.y - start.p.y)};
    m2Apart along = m2ApartAtPoses(a, xfA, &path, start);
    return !m2IsOutside(along) || along.gap <= 0.0f;
}

// What stops a fast body: how far it gets, and, where it does not get off at all, the way
// out of what it stands at. `byMiddle`: its middle is there, and no contact holds it.
typedef struct FastStop
{
    float t;
    int32_t shape;
    bool byMiddle;
    m2Vec2 out;
} FastStop;

// Where the middle of proxy b meets a static proxy, if before the present stop.
static FastStop MiddleImpact(const FastSweep* s, const m2DistanceProxy* a, m2Transform xfA,
                             const m2DistanceProxy* b, FastStop stop)
{
    m2DistanceProxy middle = {.count = 1};
    middle.points[0] = MiddleOf(b);
    float t = Advance(s, a, xfA, &middle, stop.t, false);
    if (t >= stop.t)
    {
        return stop;
    }
    m2Apart apart = m2ApartAtPoses(a, xfA, &middle, m2SweepPose(&s->way, t));
    return (FastStop){.t = t, .byMiddle = true, .out = apart.normal};
}

// The fraction at which one of the body's shapes meets a static shape. A body that
// already stands at the shape may go on until its middle would meet it: to hold it where
// it is would hold it there for good where its spin keeps the point it touches with from
// closing, since then no contact ever takes its speed.
static FastStop FastImpact(const m2World* world, const FastSweep* s, int32_t shape, int32_t target,
                           FastStop stop)
{
    m2Transform xfA = world->bodies.transforms[world->shapes.shapeBody[target]];
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[target]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    float t = Advance(s, &a, xfA, &b, stop.t, true);
    float into = 0.0f;
    if (t <= 0.0f && FastContactInto(world, s, shape, target, &into) && into <= M2_TOI_TARGET &&
        !PassesThrough(s, &a, xfA, &b))
    {
        return stop; // touched from the start, it slides along
    }
    if (t < stop.t && (m2IsOneWay(world, target) || m2IsOneWay(world, shape)) &&
        m2TouchingPair(world, shape, target) < 0)
    {
        m2Transform xfB = m2SweepPose(&s->way, t);
        m2Apart apart = m2ApartAtPoses(&a, xfA, &b, xfB);
        float closing =
            -((float)s->way.moveX * apart.normal.x + (float)s->way.moveY * apart.normal.y);
        if (!m2OneWayStops(world, target, xfA.q, shape, xfB.q, apart, closing))
        {
            return stop;
        }
    }
    if (t > 0.0f)
    {
        return t < stop.t ? (FastStop){.t = t} : stop;
    }
    int32_t pair = m2TouchingPair(world, shape, target);
    if (pair >= 0 && m2IsBeingStopped(world, s->body))
    {
        m2Vec2 n = NormalInto(world, s, shape, target, pair);
        return stop.t > 0.0f ? (FastStop){.out = {-n.x, -n.y}} : stop;
    }
    if (!PassesThrough(s, &a, xfA, &b))
    {
        return stop;
    }
    return MiddleImpact(s, &a, xfA, &b, stop);
}

// Whether a static shape may stop one of the fast body's shapes: they
// could pair, and on a one-sided chain the step carries the center of mass
// from the solid side to more than the target behind it, as a bullet's
// origin (see BulletMayHit).
M2_NODISCARD static bool FastMayHit(const m2World* world, const FastSweep* s, int32_t shape,
                                    int32_t target)
{
    if (world->shapes.shapeSensor[target] != 0)
    {
        return false;
    }
    m2PairSide mine = m2ShapePairSide(world, shape);
    m2PairSide theirs = m2ShapePairSide(world, target);
    if (!m2SidesMayPair(&mine, &theirs))
    {
        return false;
    }
    m2Pos2 end = {s->way.center0.x + s->way.moveX, s->way.center0.y + s->way.moveY};
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[target]];
    return m2PassesChain(&world->shapes.shapeGeometry[target], xf, s->way.center0, xf, end);
}

// What stops a body on its way among the static shapes. Of two at once the lower shape
// decides, whatever the order that the tree has them in: each is asked as if it were alone.
static FastStop FirstStop(const m2World* world, const FastSweep* s)
{
    double r = (double)(s->extent + M2_TOI_TARGET);
    double x1 = s->way.center0.x + s->way.moveX;
    double y1 = s->way.center0.y + s->way.moveY;
    m2Aabb sweep;
    sweep.lowerBound.x = (s->way.center0.x < x1 ? s->way.center0.x : x1) - r;
    sweep.lowerBound.y = (s->way.center0.y < y1 ? s->way.center0.y : y1) - r;
    sweep.upperBound.x = (s->way.center0.x > x1 ? s->way.center0.x : x1) + r;
    sweep.upperBound.y = (s->way.center0.y > y1 ? s->way.center0.y : y1) + r;
    FastStop stop = {.t = 1.0f, .shape = -1};
    int32_t tree = (int32_t)m2_staticBody;
    m2TreeCursor cursor;
    m2TreeBeginQuery(&cursor, &world->broadphase.trees[tree], world->broadphase.treeNodes[tree],
                     sweep);
    int32_t target;
    while (m2TreeNextQuery(&cursor, &target))
    {
        if (m2JointsForbidPair(world, s->body, world->shapes.shapeBody[target]))
        {
            continue;
        }
        for (int32_t sh = world->bodies.bodyShapeHead[s->body]; sh != -1;
             sh = world->shapes.shapeNext[sh])
        {
            if (SweepsAsFast(world, sh) && FastMayHit(world, s, sh, target))
            {
                FastStop within = {.t = m2MinF(stop.t + 1.0e-6f, 1.0f)};
                FastStop at = FastImpact(world, s, sh, target, within);
                if (at.t < stop.t || (at.t == stop.t && at.t < 1.0f && target < stop.shape))
                {
                    stop = at;
                    stop.shape = target;
                }
            }
        }
    }
    return stop;
}

static void SweepFastBody(m2World* world, const FastSweep* s)
{
    FastStop stop = FirstStop(world, s);
    if (stop.t >= 1.0f)
    {
        return;
    }
    FastSweep on = *s;
    bool byMiddle = stop.byMiddle;
    if (stop.t <= 0.0f)
    {
        // It does not get off, but what goes along the shape is not in the way.
        m2Vec2 n = stop.out;
        double along = s->way.moveX * (double)n.x + s->way.moveY * (double)n.y;
        double in = along < 0.0 ? along : 0.0;
        m2Vec2 own = {(float)s->way.moveX, (float)s->way.moveY};
        m2Vec2 off = m2WayOff(world, s->body, n, own, (float)in);
        on.way.moveX -= in * (double)off.x;
        on.way.moveY -= in * (double)off.y;
        on.way.turn = byMiddle ? s->way.turn : 0.0f;
        on.turns = byMiddle ? s->turns : 0.0f;
        stop = FirstStop(world, &on);
        if (byMiddle)
        {
            // The next step's contact would not resolve this speed either.
            m2Vec2* v = &world->bodies.linearVelocities[s->body];
            float speed = m2MinF(v->x * n.x + v->y * n.y, 0.0f);
            off = m2WayOff(world, s->body, n, *v, speed);
            v->x -= speed * off.x;
            v->y -= speed * off.y;
        }
    }
    // Where its middle stops it, the turn goes on.
    on.way.moveX *= (double)stop.t;
    on.way.moveY *= (double)stop.t;
    on.way.turn *= byMiddle ? 1.0f : stop.t;
    world->bodies.transforms[s->body] = m2SweepPose(&on.way, 1.0f);
    m2BodyState* state = &world->solver.bodyStates[s->body];
    state->dp = (m2Vec2){(float)on.way.moveX, (float)on.way.moveY};
    state->dq = m2RotOfAngle(on.way.turn);
}

// Out of line: inside the loop below it would cost every slow body some moves
// of registers.
M2_NOINLINE static void SweepIfFast(m2World* world, int32_t body)
{
    FastSweep s;
    if (MeasureFast(world, body, &s))
    {
        SweepFastBody(world, &s);
    }
}

void m2SweepFastBodies(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] == 0 || world->bodies.bullets[i] != 0 ||
            world->bodies.asleep[i] != 0 || world->bodies.disabled[i] != 0 ||
            world->bodies.types[i] != (uint8_t)m2_dynamicBody)
        {
            continue;
        }
        if (!SurelySlow(world, i))
        {
            SweepIfFast(world, i);
            continue;
        }
#ifndef NDEBUG
        FastSweep s;
        M2_ASSERT(!MeasureFast(world, i, &s));
#endif
    }
}
