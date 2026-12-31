// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision: conservative advancement per substep for
// bullet-flagged bodies, and once per step for the other fast dynamic
// bodies against static shapes (the second half of this file).
// Deterministic by construction: a bullet writes only its own pose, every
// shape in its sweep is advanced against, and the earliest impact over
// them does not depend on the order the trees yield them, so bullets
// sweep in any order, on any thread. Iteration counts are capped; a sweep
// that reaches the cap stops where it is, short of the shape.
// A bullet that flies free meets the free bodies that move once a step, in
// crossing.c. Bullets do not sweep against other bullets.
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
#include "fpenv.h"
#include "graph_color.h"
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

// The most that the substep's turn moves a point of the bullet toward anything: nothing
// for a ball about its center. Below enough it may say more, up to that.
static float SurfaceTurn(const m2World* world, int32_t body, float radius, float enough)
{
    float turn = m2AbsF(world->solver.bodyStates[body].w) / world->lastInvH;
    m2Vec2 lc = world->bodies.localCenters[body];
    float most = turn * (radius + m2AbsF(lc.x) + m2AbsF(lc.y));
    if (most < enough)
    {
        return most;
    }
    float reach = 0.0f;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2DistanceProxy proxy = m2GeometryProxy(&world->shapes.shapeGeometry[s]);
        reach = m2MaxF(reach, m2CoreReach(&proxy, lc));
    }
    return turn * reach;
}

// The gap from a target shape to the bullet's bounding circle (center at
// world point wp), found in the target body's frame (single f64 crossing).
static m2Apart CircleApart(const m2World* world, int32_t shape, m2Pos2 wp, float radius)
{
    int32_t body = world->shapes.shapeBody[shape];
    m2Transform xf = world->bodies.transforms[body];
    float dx = (float)(wp.x - xf.p.x);
    float dy = (float)(wp.y - xf.p.y);
    m2Vec2 local = {xf.q.c * dx + xf.q.s * dy, -xf.q.s * dx + xf.q.c * dy};
    m2Vec2 away = {0.0f, 0.0f};
    float distance = m2PointShapeDistance(&world->shapes.shapeGeometry[shape], local, &away);
    return (m2Apart){distance - radius, m2RotateVec2(xf.q, away)};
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

// Whether a shape the sweep overlaps may stop the bullet body: not a
// sensor, not the bullet itself or another bullet, allowed by the collision
// filters, and not of a body that a joint keeps from colliding with it.
// Of a chain, GoesThrough has the last word.
M2_NODISCARD static bool BulletMayHit(const m2World* world, int32_t body, int32_t shape)
{
    if (world->shapes.shapeSensor[shape] != 0)
    {
        return false; // sensors never block a bullet
    }
    int32_t other = world->shapes.shapeBody[shape];
    if (other == body || m2IsBullet(world, other))
    {
        return false; // self or another bullet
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
    float radius; // the bounding circle's
} BulletMove;

// Whether a move, as the shape's body sees it, goes through a chain: any other shape may
// always be met. The center of mass decides, as in Box2D: the origin may lie far from the
// shapes. The sweep keeps the end rotation, so the center moves with the origin.
M2_NODISCARD static bool GoesThrough(const m2World* world, const BulletMove* m, int32_t shape)
{
    m2Vec2 c = m2RotateVec2(m->q, world->bodies.localCenters[m->body]);
    m2Pos2 from = {m->p0.x + (double)c.x, m->p0.y + (double)c.y};
    m2Pos2 to = {from.x + m->mx, from.y + m->my};
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shape]];
    return m2PassesChain(world, m->body, &world->shapes.shapeGeometry[shape], xf, from, xf, to);
}

// Whether there is a way out of the shape: not once the cores overlap.
M2_NODISCARD static bool IsOutside(m2Apart apart)
{
    return apart.normal.x != 0.0f || apart.normal.y != 0.0f;
}

// Whether a move that comes within the target of a shape at t goes on so flat that
// what is left of it does not close the gap. It then goes on, since a stop would
// cost it the rest.
M2_NODISCARD static bool Grazes(float t, m2Apart apart, float closing)
{
    return t > 0.0f && IsOutside(apart) && (1.0f - t) * closing <= apart.gap;
}

// How fast the bullet nears a shape along the gap between them.
static float Closing(const BulletMove* m, m2Vec2 normal)
{
    return -((float)m->mx * normal.x + (float)m->my * normal.y);
}

// Conservative advancement of a bullet's bounding circle against one
// shape: the time of impact if it comes before minT, else minT. A shape's
// own steps never depend on the others, so the earliest impact over a
// sweep's shapes is the same in whatever order the trees yield them. When
// the looks run out, the bullet stops at the last place that is surely free.
static float EarliestImpact(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Pos2 wp = {m->p0.x + (double)t * m->mx, m->p0.y + (double)t * m->my};
        m2Apart apart = CircleApart(world, shape, wp, m->radius);
        float closing = Closing(m, apart.normal);
        if (apart.gap < M2_TOI_TARGET)
        {
            return Grazes(t, apart, closing) ? minT : m2MinF(t, minT);
        }
        t = m2NextPlace(t, apart.gap, closing);
        if (t >= minT || t >= 1.0f)
        {
            return minT; // no earlier impact on this shape
        }
    }
    return m2MinF(t, minT);
}

// The gap between a shape and one of the bullet's, at fraction t of the move.
static m2Apart ShapeApart(const m2World* world, const BulletMove* m, int32_t bulletShape,
                          int32_t shape, float t)
{
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[bulletShape]);
    m2Transform at = {{m->p0.x + (double)t * m->mx, m->p0.y + (double)t * m->my}, m->q};
    return m2ApartAtPoses(&a, world->bodies.transforms[world->shapes.shapeBody[shape]], &b, at);
}

// The same for one of the bullet's shapes, as itself.
static float ShapeImpact(const m2World* world, const BulletMove* m, int32_t bulletShape,
                         int32_t shape, float minT)
{
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Apart apart = ShapeApart(world, m, bulletShape, shape, t);
        float closing = Closing(m, apart.normal);
        if (apart.gap < M2_TOI_TARGET)
        {
            m2Rot q = world->bodies.transforms[world->shapes.shapeBody[shape]].q;
            bool stops = !Grazes(t, apart, closing) &&
                         m2OneWayStops(world, shape, q, bulletShape, m->q, apart, closing);
            return stops ? m2MinF(t, minT) : minT;
        }
        t = m2NextPlace(t, apart.gap, closing);
        if (t >= minT || t >= 1.0f)
        {
            return minT;
        }
    }
    return m2MinF(t, minT);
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

// Whether a contact holds one of the bullet's shapes on its side of a shape that
// the move does not lead into. The bullet then goes on, wherever that shape stands
// by now: a thin body that struck it has moved on first, past the bullet, and a
// sweep would stop the bullet at its back.
M2_NODISCARD static bool HeldInFront(const m2World* world, const BulletMove* m, int32_t shape)
{
    for (int32_t bs = world->bodies.bodyShapeHead[m->body]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        float into = 0.0f;
        if (ContactInto(world, m, bs, shape, &into) && into <= M2_TOI_TARGET)
        {
            return true;
        }
    }
    return false;
}

// The bullet's move as a moving body sees it. That body has made its own move of the
// substep already, so a bullet that stood still, or flew along with it, has moved
// against it: from where the bullet would be now, had it gone along, to where it is.
M2_NOINLINE static BulletMove SeenFrom(const m2World* world, const BulletMove* m, int32_t other)
{
    const m2BodyState* moved = &world->solver.bodyStates[other];
    float h = 1.0f / world->lastInvH;
    m2Transform xf = world->bodies.transforms[other];
    m2Vec2 lc = m2RotateVec2(xf.q, world->bodies.localCenters[other]);
    m2Pos2 center = {xf.p.x + (double)lc.x, xf.p.y + (double)lc.y};
    m2Vec2 from = {(float)(m->p0.x - center.x) + h * moved->v.x,
                   (float)(m->p0.y - center.y) + h * moved->v.y};
    from = m2RotateVec2(m2RotOfAngle(h * moved->w), from);
    BulletMove seen = *m;
    seen.p0 = (m2Pos2){center.x + (double)from.x, center.y + (double)from.y};
    seen.mx = m->p0.x + m->mx - seen.p0.x;
    seen.my = m->p0.y + m->my - seen.p0.y;
    return seen;
}

// The first impact of the bullet's shapes on one shape, each as itself.
static float ShapesImpact(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    for (int32_t bs = world->bodies.bodyShapeHead[m->body]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (world->shapes.shapeSensor[bs] == 0 && FiltersPass(world, bs, shape))
        {
            minT = ShapeImpact(world, m, bs, shape, minT);
        }
    }
    return minT;
}

// Whether the shape or one of the bullet's is one-way: where they meet decides then,
// which the bounding circle does not know.
M2_NODISCARD static bool MeetsOneWay(const m2World* world, int32_t body, int32_t shape)
{
    bool found = m2IsOneWay(world, shape);
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        found = found || m2IsOneWay(world, s);
    }
    return found;
}

// The bullet's impact on one shape. Where its bounding circle does not
// touch the shape at the start, the circle sweeps, unless a contact holds the
// bullet in front of the shape; against a body that moves its shapes then sweep as
// themselves, so that one it only passes neither stops it nor takes it along. Where the
// circle does touch, or one of the two is one-way, each of the bullet's shapes that may
// hit the shape decides for itself:
// - one with a contact against it slides along it, held on its side by
//   the contact, unless the move goes deeper into it than the target;
// - one touching it without a contact (stopped against it earlier in this
//   step, before the narrowphase made one) cannot move;
// - any other sweeps as itself, at the bullet's end rotation.
// A shape that cannot move stops the whole bullet where it is.
static float ImpactOn(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    if (CircleApart(world, shape, m->p0, m->radius).gap >= M2_TOI_TARGET)
    {
        if (HeldInFront(world, m, shape))
        {
            return minT;
        }
        if (!MeetsOneWay(world, m->body, shape))
        {
            float circle = EarliestImpact(world, m, shape, minT);
            bool stands = m2BodyStands(world, world->shapes.shapeBody[shape]);
            return stands || circle >= minT ? circle : ShapesImpact(world, m, shape, minT);
        }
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
            // A chain is asked only when the center would end behind it.
            if (into > M2_TOI_TARGET ||
                world->shapes.shapeGeometry[shape].type == m2_chainSegmentShape)
            {
                return 0.0f;
            }
            continue;
        }
        minT = ShapeImpact(world, m, bs, shape, minT);
    }
    return minT;
}

// The box around a bounding circle on its way between two places.
static m2Aabb SweptBox(m2Pos2 from, m2Pos2 to, float radius)
{
    double r = (double)radius;
    m2Aabb box;
    box.lowerBound.x = (from.x < to.x ? from.x : to.x) - r;
    box.lowerBound.y = (from.y < to.y ? from.y : to.y) - r;
    box.upperBound.x = (from.x > to.x ? from.x : to.x) + r;
    box.upperBound.y = (from.y > to.y ? from.y : to.y) + r;
    return box;
}

// Where a bullet that a moving body takes along comes to: no farther than something that
// stands in between lets it.
M2_NOINLINE static m2Pos2 StopAtStanding(const m2World* world, const BulletMove* m, m2Pos2 to)
{
    BulletMove carried = *m;
    carried.mx = to.x - m->p0.x;
    carried.my = to.y - m->p0.y;
    m2Aabb sweep = SweptBox(m->p0, to, m->radius);
    float minT = 1.0f;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         sweep);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            if (m2BodyStands(world, world->shapes.shapeBody[shape]) &&
                BulletMayHit(world, m->body, shape) && GoesThrough(world, &carried, shape))
            {
                minT = ImpactOn(world, &carried, shape, minT);
            }
        }
    }
    return (m2Pos2){m->p0.x + (double)minT * carried.mx, m->p0.y + (double)minT * carried.my};
}

// Widens a box to the ones that the bullet's shapes have in the trees.
M2_NOINLINE static void ReachWhereItBegan(const m2World* world, int32_t body, m2Aabb* box)
{
    const m2TreeNode* nodes = world->broadphase.treeNodes[m2_dynamicBody];
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        int32_t proxy = world->broadphase.proxyIds[s];
        if (proxy != M2_NULL_NODE)
        {
            const m2Aabb* fat = &nodes[proxy].aabb;
            box->lowerBound.x =
                box->lowerBound.x < fat->lowerBound.x ? box->lowerBound.x : fat->lowerBound.x;
            box->lowerBound.y =
                box->lowerBound.y < fat->lowerBound.y ? box->lowerBound.y : fat->lowerBound.y;
            box->upperBound.x =
                box->upperBound.x > fat->upperBound.x ? box->upperBound.x : fat->upperBound.x;
            box->upperBound.y =
                box->upperBound.y > fat->upperBound.y ? box->upperBound.y : fat->upperBound.y;
        }
    }
}

// Whether a body that a bullet meets moves, and the bullet with it.
M2_NODISCARD static bool TakesAlong(const m2World* world, int32_t bullet, int32_t other)
{
    const m2BodyState* moved = &world->solver.bodyStates[other];
    return !m2BodyStands(world, other) &&
           m2LocksLetGo(world, bullet, (double)moved->v.x, (double)moved->v.y, moved->w);
}

// Puts a bullet where its sweep ends, the rest short of where it was. Velocity is left alone: the
// next substep's speculative contact resolves the collision.
static void HoldBack(m2World* world, int32_t body, m2Pos2 to, m2Vec2 rest)
{
    world->bodies.transforms[body].p = to;
    world->solver.bodyStates[body].dp.x -= rest.x;
    world->solver.bodyStates[body].dp.y -= rest.y;
    // The way it did not go, for the bodies it meets once a step (crossing.c).
    world->solver.heldBack[body].x += rest.x;
    world->solver.heldBack[body].y += rest.y;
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
    float moveLen = sqrtf((float)(m.mx * m.mx + m.my * m.my));
    m.radius = BulletBoundingRadius(world, body);
    float bulletRadius = m.radius;
    float slow = 0.5f * BulletThinnest(world, body);
    if (bulletRadius == 0.0f ||
        (moveLen < slow && SurfaceTurn(world, body, bulletRadius, slow - moveLen) < slow - moveLen))
    {
        return; // slow enough for the speculative pipeline
    }

    m2Aabb sweep = SweptBox(p0, p1, bulletRadius);

    // The trees have every body where the step began, and a moving one that the bullet has
    // a contact with may be far from there by now: it is found where they met.
    m2Aabb wide = sweep;
    if (m2IsColored(world, body))
    {
        ReachWhereItBegan(world, body, &wide);
    }

    // Conservative advancement to the earliest impact across every shape in the sweep
    // that may stop the bullet, each as its own body sees it. At the impact the bullet
    // stops against that body, and goes along with it for the rest of the substep. Of two
    // at once the lower shape decides.
    float minT = 1.0f;
    int32_t first = -1;
    BulletMove way = m;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         t == (int32_t)m2_staticBody ? sweep : wide);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            int32_t other = world->shapes.shapeBody[shape];
            // The bullets around it are the most of what a volley finds.
            if (m2IsBullet(world, other) || !BulletMayHit(world, body, shape))
            {
                continue;
            }
            BulletMove own;
            const BulletMove* seen = &m;
            if (!m2BodyStands(world, other))
            {
                own = SeenFrom(world, &m, other);
                seen = &own;
            }
            float within = m2MinF(minT + 1.0e-6f, 1.0f);
            float at =
                GoesThrough(world, seen, shape) ? ImpactOn(world, seen, shape, within) : 1.0f;
            if (at < minT || (at == minT && at < 1.0f && shape < first))
            {
                minT = at;
                first = shape;
                way = *seen;
            }
        }
    }
    if (minT >= 1.0f)
    {
        return;
    }
    m2Pos2 to = {p0.x + (double)minT * m.mx, p0.y + (double)minT * m.my};
    m2Vec2 rest = {(1.0f - minT) * (float)m.mx, (1.0f - minT) * (float)m.my};
    if (TakesAlong(world, body, world->shapes.shapeBody[first]))
    {
        to = (m2Pos2){way.p0.x + (double)minT * way.mx, way.p0.y + (double)minT * way.my};
        to = StopAtStanding(world, &m, to);
        rest = (m2Vec2){(float)(p1.x - to.x), (float)(p1.y - to.y)};
    }
    HoldBack(world, body, to, rest);
}

void m2SolveContinuous(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] == 0 || !m2IsBullet(world, i) || world->bodies.asleep[i] != 0 ||
            world->bodies.disabled[i] != 0)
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
// sweep in any order, on any thread.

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
    return t > 0.0f && IsOutside(apart) &&
           m2MaxF(sink, 0.0f) + m2MaxF(swing, 0.0f) <= apart.gap + M2_TOI_TARGET;
}

// Conservative advancement of proxy b on the sweep against a static proxy:
// the fraction at which they come within the target, if before minT, else
// minT. When the looks run out, it is the last that is surely free.
static float Advance(const FastSweep* s, const m2DistanceProxy* a, m2Transform xfA,
                     const m2DistanceProxy* b, float minT)
{
    float x = (float)s->way.moveX;
    float y = (float)s->way.moveY;
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Apart apart = m2ApartAtPoses(a, xfA, b, m2SweepPose(&s->way, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return GrazesTurning(s, b, t, apart) ? minT : m2MinF(t, minT);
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

// Whether the step carries the middle of proxy b through a static proxy. A box that a
// blow turns half around can stand behind a wall thinner than itself as it stood before
// it: its contact points have hardly moved, and no point ends deeper.
M2_NODISCARD static bool PassesThrough(const FastSweep* s, const m2DistanceProxy* a,
                                       m2Transform xfA, const m2DistanceProxy* b)
{
    m2Vec2 middle = {0.0f, 0.0f};
    for (int32_t i = 0; i < b->count; ++i)
    {
        middle.x += b->points[i].x / (float)b->count;
        middle.y += b->points[i].y / (float)b->count;
    }
    m2Transform from = m2SweepPose(&s->way, 0.0f);
    m2Transform to = m2SweepPose(&s->way, 1.0f);
    m2Vec2 r0 = m2RotateVec2(from.q, middle);
    m2Vec2 r1 = m2RotateVec2(to.q, middle);
    m2Transform start = {{from.p.x + (double)r0.x, from.p.y + (double)r0.y}, {1.0f, 0.0f}};
    m2DistanceProxy path = {.count = 1};
    m2Apart before = m2ApartAtPoses(a, xfA, &path, start);
    if (!IsOutside(before) || before.gap <= 0.0f)
    {
        return false; // it began in it, and may come out
    }
    path.count = 2;
    path.points[1] = (m2Vec2){(float)(to.p.x + (double)r1.x - start.p.x),
                              (float)(to.p.y + (double)r1.y - start.p.y)};
    m2Apart along = m2ApartAtPoses(a, xfA, &path, start);
    return !IsOutside(along) || along.gap <= 0.0f;
}

// The fraction at which one of the body's shapes meets a static shape.
static float FastImpact(const m2World* world, const FastSweep* s, int32_t shape, int32_t target,
                        float minT)
{
    m2Transform xfA = world->bodies.transforms[world->shapes.shapeBody[target]];
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[target]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    float t = Advance(s, &a, xfA, &b, minT);
    float into = 0.0f;
    if (t <= 0.0f && FastContactInto(world, s, shape, target, &into) && into <= M2_TOI_TARGET &&
        !PassesThrough(s, &a, xfA, &b))
    {
        return minT; // touched from the start, it slides along
    }
    if (t < minT && (m2IsOneWay(world, target) || m2IsOneWay(world, shape)) &&
        m2TouchingPair(world, shape, target) < 0)
    {
        m2Transform xfB = m2SweepPose(&s->way, t);
        m2Apart apart = m2ApartAtPoses(&a, xfA, &b, xfB);
        float closing =
            -((float)s->way.moveX * apart.normal.x + (float)s->way.moveY * apart.normal.y);
        return m2OneWayStops(world, target, xfA.q, shape, xfB.q, apart, closing) ? t : minT;
    }
    return t;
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
    return m2PassesChain(world, s->body, &world->shapes.shapeGeometry[target], xf, s->way.center0,
                         xf, end);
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
                minT = FastImpact(world, s, sh, target, minT);
            }
        }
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
