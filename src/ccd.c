// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision: conservative advancement per substep for
// bullet-flagged bodies, and once per step for the other fast dynamic
// bodies against static shapes (the second half of this file).
// Deterministic by construction: a bullet writes only its own pose, every
// shape in its sweep is advanced against, and the earliest impact over
// them does not depend on the order the trees yield them, so bullets
// sweep in any order, on any thread. Iteration counts are capped, and
// hitting the cap is documented behavior (slight overlap next substep,
// which the speculative solver then resolves).
// A bullet sweeps here against what stands; the bodies that move it meets
// once a step, in crossing.c. One on a joint sweeps against those here too,
// where they are after the substep. Bullets do not sweep against other bullets.
// A bullet against a shape whose contact holds it slides along it; see
// ImpactOn.
//
// Simplifications: the bullet sweeps as its bounding circle (exact for
// circle shapes, conservative for the rest), and rotation during the
// sweep is ignored. Where that circle already touches a shape, each of
// the bullet's shapes is swept as itself instead.

#include "ccd.h"

#include "contact.h"
#include "distance.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "pair_search.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"
#include "world_internal.h"

#include "maul2d/base.h"

static float BulletBoundingRadius(const m2World* world, int32_t body)
{
    float radius = 0.0f;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        const m2ShapeGeometry* g = &world->shapes.shapeGeometry[s];
        switch (g->type)
        {
        case m2_circleShape:
        {
            float r = sqrtf(g->circle.center.x * g->circle.center.x +
                            g->circle.center.y * g->circle.center.y) +
                      g->circle.radius;
            radius = m2MaxF(radius, r);
            break;
        }
        case m2_capsuleShape:
        {
            float r1 = sqrtf(g->capsule.point1.x * g->capsule.point1.x +
                             g->capsule.point1.y * g->capsule.point1.y);
            float r2 = sqrtf(g->capsule.point2.x * g->capsule.point2.x +
                             g->capsule.point2.y * g->capsule.point2.y);
            radius = m2MaxF(radius, m2MaxF(r1, r2) + g->capsule.radius);
            break;
        }
        case m2_segmentShape:
        case m2_chainSegmentShape:
        {
            const m2Segment* seg =
                g->type == m2_segmentShape ? &g->segment : &g->chainSegment.segment;
            float r1 = sqrtf(seg->point1.x * seg->point1.x + seg->point1.y * seg->point1.y);
            float r2 = sqrtf(seg->point2.x * seg->point2.x + seg->point2.y * seg->point2.y);
            radius = m2MaxF(radius, m2MaxF(r1, r2));
            break;
        }
        default:
        {
            for (int32_t v = 0; v < g->polygon.count; ++v)
            {
                float r = sqrtf(g->polygon.vertices[v].x * g->polygon.vertices[v].x +
                                g->polygon.vertices[v].y * g->polygon.vertices[v].y);
                radius = m2MaxF(radius, r + g->polygon.radius);
            }
            break;
        }
        }
    }
    return radius;
}

// Half the bullet's thinnest width: the move under which a substep cannot
// carry it through anything, since a contact catches it first. A capsule
// or a thin box is far thinner than its bounding circle; a segment has no
// width, so it sweeps whenever it moves.
static float BulletThinnest(const m2World* world, int32_t body)
{
    float thinnest = 1.0e30f;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        thinnest = m2MinF(thinnest, m2ShapeThinnest(&world->shapes.shapeGeometry[s]));
    }
    return thinnest;
}

// Distance from the bullet's bounding circle (center at world point wp)
// to a target shape, in the target body's frame (single f64 crossing).
static float DistanceToShape(const m2World* world, int32_t shape, m2Pos2 wp, float bulletRadius)
{
    int32_t body = world->shapes.shapeBody[shape];
    m2Transform xf = world->bodies.transforms[body];
    float dx = (float)(wp.x - xf.p.x);
    float dy = (float)(wp.y - xf.p.y);
    m2Vec2 local = {xf.q.c * dx + xf.q.s * dy, -xf.q.s * dx + xf.q.c * dy};
    return m2PointShapeDistance(&world->shapes.shapeGeometry[shape], local) - bulletRadius;
}

// Whether the collision filters let one of the bullet's shapes hit a shape.
M2_NODISCARD static bool FiltersPass(const m2World* world, int32_t bulletShape, int32_t shape)
{
    int32_t group = world->shapes.shapeGroup[bulletShape];
    if (group != 0 && group == world->shapes.shapeGroup[shape])
    {
        return group > 0;
    }
    return (world->shapes.shapeCategory[bulletShape] & world->shapes.shapeMask[shape]) != 0 &&
           (world->shapes.shapeCategory[shape] & world->shapes.shapeMask[bulletShape]) != 0;
}

// How far a world point lies from a chain segment's line, where its body is.
static float ChainSide(const m2World* world, int32_t shape, m2Pos2 wp)
{
    return m2ChainSide(&world->shapes.shapeGeometry[shape],
                       world->bodies.transforms[world->shapes.shapeBody[shape]], wp);
}

// Whether a shape the sweep overlaps may stop the bullet body: not a
// sensor, not on the ghost side of a one-way chain, not the bullet itself
// or another bullet, allowed by the collision filters, and not of a body
// that a joint keeps from colliding with it.
M2_NODISCARD static bool BulletMayHit(const m2World* world, int32_t body, int32_t shape)
{
    if (world->shapes.shapeSensor[shape] != 0)
    {
        return false; // sensors never block a bullet
    }
    if (world->shapes.shapeGeometry[shape].type == m2_chainSegmentShape)
    {
        // A chain is one-sided: a sweep that begins on its ghost side never
        // blocks (the same sign law as the contact and ray paths), nor does
        // one that ends on its solid side or less than the target behind
        // it, since the bullet has not passed it and the contact holds it
        // there. Without the second test, a bullet sliding along a chain
        // stops at every seam, on a link it touches before the narrowphase
        // gives it a contact; the target keeps a bullet whose center lies
        // on the chain from stopping as it wavers across the line. Both
        // tests take the center of mass, as Box2D does: the origin may lie
        // far from the shapes. The sweep keeps the end rotation, so the
        // center moves with the origin.
        m2Transform xf = world->bodies.transforms[body];
        m2Vec2 lc = world->bodies.localCenters[body];
        m2Vec2 c = {xf.q.c * lc.x - xf.q.s * lc.y, xf.q.s * lc.x + xf.q.c * lc.y};
        m2Pos2 p0 = world->solver.ccdPrevPositions[body];
        m2Pos2 start = {p0.x + (double)c.x, p0.y + (double)c.y};
        m2Pos2 end = {xf.p.x + (double)c.x, xf.p.y + (double)c.y};
        if (ChainSide(world, shape, start) < 0.0f || ChainSide(world, shape, end) >= -M2_TOI_TARGET)
        {
            return false;
        }
    }
    int32_t other = world->shapes.shapeBody[shape];
    if (other == body || world->bodies.bullets[other] != 0 ||
        (!m2BodyStands(world, other) && !m2JointsHold(world, body)))
    {
        return false; // self, another bullet, or a body that crossing.c meets
    }
    // Collision filters apply to bullets too: keep the
    // candidate only if some bullet shape may hit it.
    bool mayCollide = false;
    for (int32_t bs = world->bodies.bodyShapeHead[body]; bs != -1; bs = world->shapes.shapeNext[bs])
    {
        mayCollide = mayCollide || FiltersPass(world, bs, shape);
    }
    return mayCollide && !m2JointsForbidPair(world, body, other);
}

// One bullet's move in a substep: from p0 by (mx, my), at the rotation q
// it ends the substep with.
typedef struct BulletMove
{
    int32_t body;
    m2Pos2 p0;
    m2Rot q;
    double mx;
    double my;
    float moveLen;
    float radius; // the bounding circle's
} BulletMove;

// Conservative advancement of a bullet's bounding circle against one
// shape: the time of impact if it comes before minT, else minT. A shape's
// own steps never depend on the others, so the earliest impact over a
// sweep's shapes is the same in whatever order the trees yield them.
static float EarliestImpact(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Pos2 wp = {m->p0.x + (double)t * m->mx, m->p0.y + (double)t * m->my};
        float distance = DistanceToShape(world, shape, wp, m->radius);
        if (distance < M2_TOI_TARGET)
        {
            return t < minT ? t : minT;
        }
        float advance = (distance - 0.5f * M2_TOI_TARGET) / m->moveLen;
        t += advance;
        if (t >= minT || t >= 1.0f)
        {
            return minT; // no earlier impact on this shape
        }
    }
    return minT;
}

// The gap between one of the bullet's shapes, at fraction t of the move,
// and a shape, in that shape's body frame (single f64 crossing).
static float ShapeGap(const m2World* world, const BulletMove* m, int32_t bulletShape, int32_t shape,
                      float t)
{
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shape]];
    float dx = (float)(m->p0.x + (double)t * m->mx - xf.p.x);
    float dy = (float)(m->p0.y + (double)t * m->my - xf.p.y);
    m2Vec2 offset = {xf.q.c * dx + xf.q.s * dy, -xf.q.s * dx + xf.q.c * dy};
    m2Rot q = {xf.q.c * m->q.c + xf.q.s * m->q.s, xf.q.c * m->q.s - xf.q.s * m->q.c};
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[bulletShape]);
    for (int32_t i = 0; i < b.count; ++i)
    {
        m2Vec2 p = b.points[i];
        b.points[i] = (m2Vec2){q.c * p.x - q.s * p.y + offset.x, q.s * p.x + q.c * p.y + offset.y};
    }
    return m2ShapeDistance(&a, &b).distance - a.radius - b.radius;
}

// Conservative advancement of one of the bullet's shapes, as itself,
// against a shape it is gap away from where the move begins.
static float ShapeImpact(const m2World* world, const BulletMove* m, int32_t bulletShape,
                         int32_t shape, float gap, float minT)
{
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        if (gap < M2_TOI_TARGET)
        {
            return t < minT ? t : minT;
        }
        t += (gap - 0.5f * M2_TOI_TARGET) / m->moveLen;
        if (t >= minT || t >= 1.0f)
        {
            return minT;
        }
        gap = ShapeGap(world, m, bulletShape, shape, t);
    }
    return minT;
}

// Whether one of the bullet's shapes has a contact with a shape this step.
// If so, *into is how far the move goes into the shape along the
// contact's normal.
M2_NODISCARD static bool ContactInto(const m2World* world, const BulletMove* m, int32_t bulletShape,
                                     int32_t shape, float* into)
{
    int32_t pair = m2TouchingPair(world, bulletShape, shape);
    if (pair < 0)
    {
        return false;
    }
    m2Vec2 n = m2ContactNormal(world, pair); // from the lower shape
    float along = (float)m->mx * n.x + (float)m->my * n.y;
    *into = bulletShape < shape ? along : -along;
    return true;
}

// The bullet's impact on one shape. Where its bounding circle does not
// touch the shape at the start, the circle sweeps. Where it does, each of
// the bullet's shapes that may hit the shape decides for itself:
// - one with a contact against it slides along it, held on its side by
//   the contact, unless the move goes deeper into it than the target;
// - one touching it without a contact (stopped against it earlier in this
//   step, before the narrowphase made one) cannot move;
// - any other sweeps as itself, at the bullet's end rotation.
// A shape that cannot move stops the whole bullet where it is.
static float ImpactOn(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    if (DistanceToShape(world, shape, m->p0, m->radius) >= M2_TOI_TARGET)
    {
        return EarliestImpact(world, m, shape, minT);
    }
    for (int32_t bs = world->bodies.bodyShapeHead[m->body]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (world->shapes.shapeSensor[bs] != 0 || !FiltersPass(world, bs, shape))
        {
            continue;
        }
        float into = 0.0f;
        if (ContactInto(world, m, bs, shape, &into))
        {
            if (into > M2_TOI_TARGET)
            {
                return 0.0f;
            }
            continue;
        }
        float gap = ShapeGap(world, m, bs, shape, 0.0f);
        if (gap < M2_TOI_TARGET)
        {
            return 0.0f;
        }
        minT = ShapeImpact(world, m, bs, shape, gap, minT);
    }
    return minT;
}

// Sweep one bullet from p0 toward its current position; clamp on impact.
static void SweepBullet(m2World* world, int32_t body, m2Pos2 p0)
{
    m2Pos2 p1 = world->bodies.transforms[body].p;
    BulletMove m;
    m.body = body;
    m.p0 = p0;
    m.q = world->bodies.transforms[body].q;
    m.mx = p1.x - p0.x;
    m.my = p1.y - p0.y;
    m.moveLen = sqrtf((float)(m.mx * m.mx + m.my * m.my));
    m.radius = BulletBoundingRadius(world, body);
    float bulletRadius = m.radius;
    if (bulletRadius == 0.0f || m.moveLen < 0.5f * BulletThinnest(world, body))
    {
        return; // slow enough for the speculative pipeline
    }

    // Swept AABB over the whole motion, fattened by the bounding circle.
    m2Aabb sweep;
    sweep.lowerBound.x = (p0.x < p1.x ? p0.x : p1.x) - (double)bulletRadius;
    sweep.lowerBound.y = (p0.y < p1.y ? p0.y : p1.y) - (double)bulletRadius;
    sweep.upperBound.x = (p0.x > p1.x ? p0.x : p1.x) + (double)bulletRadius;
    sweep.upperBound.y = (p0.y > p1.y ? p0.y : p1.y) + (double)bulletRadius;

    // Conservative advancement to the earliest impact across every shape
    // in the sweep that may stop the bullet.
    float minT = 1.0f;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         sweep);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            if (BulletMayHit(world, body, shape))
            {
                minT = ImpactOn(world, &m, shape, minT);
            }
        }
    }

    if (minT < 1.0f)
    {
        // Clamp position to the impact time. Velocity is left alone: the
        // next substep's speculative contact resolves the collision.
        world->bodies.transforms[body].p =
            (m2Pos2){p0.x + (double)minT * m.mx, p0.y + (double)minT * m.my};
        world->solver.bodyStates[body].dp.x -= (1.0f - minT) * (float)m.mx;
        world->solver.bodyStates[body].dp.y -= (1.0f - minT) * (float)m.my;
    }
}

void m2SolveContinuous(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] == 0 || world->bodies.bullets[i] == 0 ||
            world->bodies.asleep[i] != 0 || world->bodies.disabled[i] != 0 ||
            world->bodies.types[i] != (uint8_t)m2_dynamicBody)
        {
            continue;
        }
        SweepBullet(world, i, world->solver.ccdPrevPositions[i]);
    }
}

// Fast bodies: once per step, after the solve, every dynamic body that is
// not a bullet and moved more than a quarter of its thinnest width (half
// its thinnest extent) sweeps from where the step began against the
// static shapes, as in Box2D v3, and stops where it would pass into one.
// Shapes and their rotation sweep as they are, by conservative
// advancement over the pose at each fraction. A shape the body already
// touches where the step began is decided as a bullet's is: with a
// contact, the body slides along it unless the step takes it deeper than
// the target; without one, the body stays where the step began. A body
// writes only its own pose and the static shapes do not move, so bodies
// sweep in any order, on any thread. A bullet has the sweeps of its
// substeps, but a heavy body can press it through a thin floor by moves too
// short for those: one that ended the step deeper in a shape that stands and
// has a contact with it sweeps here too.

#define M2_FAST_FRACTION 0.5f // of the thinnest extent, the move that sweeps

// A fast body's move over the step.
typedef struct FastSweep
{
    int32_t body;
    m2BodySweep way;
    float extent; // the farthest surface point from the center, for the query
    float speed;  // an upper bound on any core point's move, per unit fraction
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
    m2SweepSize size = m2BodySize(world, body);
    m2Vec2 move = world->solver.bodyStates[body].dp;
    m2Rot dq = world->solver.bodyStates[body].dq;
    float turned = 1.58f * m2AbsF(dq.s) * size.reach;
    float room = 0.998f * M2_FAST_FRACTION * size.thinnest - turned;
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
            const m2ShapeGeometry* g = &world->shapes.shapeGeometry[sh];
            float core = m2CoreReach(g, lc);
            thinnest = m2MinF(thinnest, m2ShapeThinnest(g));
            reach = m2MaxF(reach, core);
            extent = m2MaxF(extent, core + m2GeometryProxy(g).radius);
            any = true;
        }
    }
    m2Vec2 move = world->solver.bodyStates[body].dp;
    s->way = m2StepSweep(world, body);
    float speed = sqrtf(move.x * move.x + move.y * move.y) + m2AbsF(s->way.turn) * reach;
    if (!any || speed <= M2_FAST_FRACTION * thinnest)
    {
        return false;
    }
    s->body = body;
    s->extent = extent;
    s->speed = speed;
    return true;
}

// Conservative advancement of proxy b on the sweep against a static proxy
// it is gap away from where the step began: the fraction at which they
// come within the target, if before minT, else minT.
static float Advance(const FastSweep* s, const m2DistanceProxy* a, m2Transform xfA,
                     const m2DistanceProxy* b, float gap, float minT)
{
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        if (gap < M2_TOI_TARGET)
        {
            return t < minT ? t : minT;
        }
        t += (gap - 0.5f * M2_TOI_TARGET) / s->speed;
        if (t >= minT || t >= 1.0f)
        {
            return minT;
        }
        gap = m2GapAtPoses(a, xfA, b, m2SweepPose(&s->way, t));
    }
    return minT;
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
    // The normal points from the pair's lower shape toward the higher, in
    // the lower shape's body frame, as the step began or, for a kept
    // contact, at its last full test; the anchors are in each body's frame.
    bool lower = shape < target;
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    m2Rot q = m2IsKept(kept) ? kept->rotationA
              : lower        ? s->way.q0
                             : world->bodies.transforms[world->shapes.shapeBody[target]].q;
    m2Vec2 n = m2RotateVec2(q, manifold->normal);
    if (!lower)
    {
        n = (m2Vec2){-n.x, -n.y};
    }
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

// The fraction at which one of the body's shapes meets a static shape.
static float FastImpact(const m2World* world, const FastSweep* s, int32_t shape, int32_t target,
                        float minT)
{
    m2Transform xfA = world->bodies.transforms[world->shapes.shapeBody[target]];
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[target]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    float gap = m2GapAtPoses(&a, xfA, &b, m2SweepPose(&s->way, 0.0f));
    if (gap >= M2_TOI_TARGET)
    {
        return Advance(s, &a, xfA, &b, gap, minT);
    }
    float into = 0.0f;
    if (FastContactInto(world, s, shape, target, &into) && into <= M2_TOI_TARGET)
    {
        return minT;
    }
    return 0.0f;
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
    if (world->shapes.shapeGeometry[target].type != m2_chainSegmentShape)
    {
        return true;
    }
    m2Pos2 end = {s->way.center0.x + s->way.moveX, s->way.center0.y + s->way.moveY};
    // A pressed bullet is held at the surface of a link that it touches, as at
    // any other shape: let in, it would be past the link a step later.
    bool held = world->bodies.bullets[s->body] != 0 && m2TouchingPair(world, shape, target) >= 0;
    return ChainSide(world, target, s->way.center0) >= 0.0f &&
           (held || ChainSide(world, target, end) < -M2_TOI_TARGET);
}

// The first impact of a fast body with the shapes of one tree whose bodies
// stand, if before minT.
static float SweepTree(const m2World* world, const FastSweep* s, m2Aabb sweep, int32_t tree,
                       float minT)
{
    m2TreeCursor cursor;
    m2TreeBeginQuery(&cursor, &world->broadphase.trees[tree], world->broadphase.treeNodes[tree],
                     sweep);
    int32_t target;
    while (m2TreeNextQuery(&cursor, &target))
    {
        int32_t other = world->shapes.shapeBody[target];
        if (!m2BodyStands(world, other) || world->bodies.bullets[other] != 0 ||
            m2JointsForbidPair(world, s->body, other))
        {
            continue;
        }
        for (int32_t sh = world->bodies.bodyShapeHead[s->body]; sh != -1;
             sh = world->shapes.shapeNext[sh])
        {
            if (SweepsAsFast(world, sh) && FastMayHit(world, s, sh, target))
            {
                minT = FastImpact(world, s, sh, target, minT);
            }
        }
    }
    return minT;
}

static void SweepFastBody(m2World* world, const FastSweep* s)
{
    double r = (double)(s->extent + M2_TOI_TARGET);
    double x1 = s->way.center0.x + s->way.moveX;
    double y1 = s->way.center0.y + s->way.moveY;
    m2Aabb sweep;
    sweep.lowerBound.x = (s->way.center0.x < x1 ? s->way.center0.x : x1) - r;
    sweep.lowerBound.y = (s->way.center0.y < y1 ? s->way.center0.y : y1) - r;
    sweep.upperBound.x = (s->way.center0.x > x1 ? s->way.center0.x : x1) + r;
    sweep.upperBound.y = (s->way.center0.y > y1 ? s->way.center0.y : y1) + r;
    float minT = 1.0f;
    // A bullet is here because something presses it, into whatever stands.
    minT = SweepTree(world, s, sweep, (int32_t)m2_staticBody, minT);
    if (world->bodies.bullets[s->body] != 0)
    {
        minT = SweepTree(world, s, sweep, (int32_t)m2_kinematicBody, minT);
        minT = SweepTree(world, s, sweep, (int32_t)m2_dynamicBody, minT);
    }
    if (minT < 1.0f)
    {
        // Velocity is left alone: the next step's contact resolves it.
        world->bodies.transforms[s->body] = m2SweepPose(&s->way, minT);
        m2BodyState* state = &world->solver.bodyStates[s->body];
        state->dp = (m2Vec2){minT * state->dp.x, minT * state->dp.y};
        state->dq = m2RotOfAngle(minT * s->way.turn);
    }
}

void m2MarkPressedBullets(m2World* world)
{
    memset(world->solver.bulletPressed, 0, (size_t)world->bodies.maxBodyIndex);
    for (int32_t pair = 0; pair < world->contacts.pairCount; ++pair)
    {
        const m2Manifold* manifold = &world->contacts.manifolds[pair];
        int32_t a = (int32_t)(world->contacts.pairKeys[pair] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[pair] & 0xFFFFFFFFu);
        bool lower = world->bodies.bullets[world->shapes.shapeBody[a]] != 0;
        int32_t body = world->shapes.shapeBody[lower ? a : b];
        int32_t other = world->shapes.shapeBody[lower ? b : a];
        if (world->bodies.bullets[body] == 0 || world->bodies.bullets[other] != 0 ||
            manifold->pointCount == 0 || !m2BodyStands(world, other))
        {
            continue;
        }
        m2Vec2 n = m2ContactNormal(world, pair); // from the lower shape
        const m2BodyState* state = &world->solver.bodyStates[body];
        float into = (state->dp.x * n.x + state->dp.y * n.y) * (lower ? 1.0f : -1.0f);
        float gap = manifold->points[0].separation;
        gap = manifold->pointCount == 2 ? m2MinF(gap, manifold->points[1].separation) : gap;
        // What its turn adds, by a bound: see SurelySlow.
        float turned = 1.58f * m2AbsF(state->dq.s) * m2BodySize(world, body).reach;
        if (into + 2.0f * turned > m2MaxF(gap, 0.0f) + M2_TOI_TARGET)
        {
            world->solver.bulletPressed[body] = 1;
        }
    }
}

void m2SweepFastBodies(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] == 0 ||
            (world->bodies.bullets[i] != 0 && world->solver.bulletPressed[i] == 0) ||
            world->bodies.asleep[i] != 0 || world->bodies.disabled[i] != 0 ||
            world->bodies.types[i] != (uint8_t)m2_dynamicBody)
        {
            continue;
        }
        FastSweep s;
        if (SurelySlow(world, i))
        {
#ifndef NDEBUG
            M2_ASSERT(!MeasureFast(world, i, &s));
#endif
            continue;
        }
        if (MeasureFast(world, i, &s))
        {
            SweepFastBody(world, &s);
        }
    }
}
