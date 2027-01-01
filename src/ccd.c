// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision: conservative advancement per substep for
// bullet-flagged bodies. The other fast bodies sweep once per step, in
// fast_sweep.c.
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
#include "integrate.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "one_way.h"
#include "pair_search.h"
#include "proxies.h"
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
    const m2BodyState* state = &world->solver.bodyStates[body];
    float flat = 1.0f - state->dq.c;
    float since = sqrtf(flat * flat + state->dq.s * state->dq.s); // how far a point 1 m out is
    float turn = m2MaxF(m2AbsF(state->w) / world->lastInvH, since);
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
    return m2PassesChain(&world->shapes.shapeGeometry[shape], xf, from, xf, to);
}

// Whether the center of a bullet that goes through a chain crosses this link itself.
M2_NODISCARD static bool CrossesLink(const m2World* world, const BulletMove* m, int32_t shape)
{
    m2Vec2 c = m2RotateVec2(m->q, world->bodies.localCenters[m->body]);
    m2Pos2 from = {m->p0.x + (double)c.x, m->p0.y + (double)c.y};
    m2Pos2 to = {from.x + m->mx, from.y + m->my};
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shape]];
    return m2CrossesLink(&world->shapes.shapeGeometry[shape], xf, from, xf, to);
}

// Whether a move that comes within the target of a shape at t goes on so flat that
// what is left of it does not close the gap. It then goes on, since a stop would
// cost it the rest.
M2_NODISCARD static bool Grazes(float t, m2Apart apart, float closing)
{
    return t > 0.0f && m2IsOutside(apart) && (1.0f - t) * closing <= apart.gap;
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

// The impact on a shape that the bounding circle does not touch at the start. Against one
// that stands the circle decides. Against one that moves it only tells whether they meet, and
// that by itself, whatever the bullet met before: a sweep stops at its first look within the
// target, and a corner's may come a hair before its circle's.
static float ApartImpact(const m2World* world, const BulletMove* m, int32_t shape, float minT)
{
    if (m2BodyStands(world, world->shapes.shapeBody[shape]))
    {
        return EarliestImpact(world, m, shape, minT);
    }
    bool meets = EarliestImpact(world, m, shape, 1.0f) < 1.0f;
    return meets ? ShapesImpact(world, m, shape, minT) : minT;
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
            return ApartImpact(world, m, shape, minT);
        }
    }
    bool isLink = world->shapes.shapeGeometry[shape].type == m2_chainSegmentShape;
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
            if (isLink ? CrossesLink(world, m, shape) : into > M2_TOI_TARGET)
            {
                return 0.0f;
            }
            continue;
        }
        float t = ShapeImpact(world, m, bs, shape, minT);
        minT = t > 0.0f || !isLink || CrossesLink(world, m, shape) ? t : minT;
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

// What a bullet's move comes to first: when, which shape, and the move as that shape's
// body sees it. Of two at once the lower shape decides.
typedef struct BulletStop
{
    float t;
    int32_t shape;
    BulletMove way;
} BulletStop;

static BulletStop FirstImpact(const m2World* world, const BulletMove* m)
{
    int32_t body = m->body;
    m2Pos2 to = {m->p0.x + m->mx, m->p0.y + m->my};
    m2Aabb sweep = SweptBox(m->p0, to, m->radius);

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
    BulletStop stop = {1.0f, -1, *m};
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
            const BulletMove* seen = m;
            if (!m2BodyStands(world, other))
            {
                own = SeenFrom(world, m, other);
                seen = &own;
            }
            float within = m2MinF(stop.t + 1.0e-6f, 1.0f);
            float at =
                GoesThrough(world, seen, shape) ? ImpactOn(world, seen, shape, within) : 1.0f;
            if (at < stop.t || (at == stop.t && at < 1.0f && shape < stop.shape))
            {
                stop = (BulletStop){at, shape, *seen};
            }
        }
    }
    return stop;
}

// What a way `own` along the one free axis gives up, for each unit of `in`. No more than
// all of it, since no shape pushes the body back here; and nothing where the axis runs
// along the shape.
static float OffAlongAxis(float own, float n, float in)
{
    if (in >= 0.0f || own * n >= 0.0f || m2AbsF(n) <= 0.01f)
    {
        return 0.0f;
    }
    float off = in / n;
    return (m2AbsF(off) < m2AbsF(own) ? off : own) / in;
}

m2Vec2 m2WayOff(const m2World* world, int32_t body, m2Vec2 n, m2Vec2 own, float in)
{
    switch (world->bodies.motionLocks[body])
    {
    case 0:
        return n;
    case M2_LOCK_LINEAR_X:
        return (m2Vec2){0.0f, OffAlongAxis(own.y, n.y, in)};
    case M2_LOCK_LINEAR_Y:
        return (m2Vec2){OffAlongAxis(own.x, n.x, in), 0.0f};
    default:
        return (m2Vec2){0.0f, 0.0f};
    }
}

// Takes out of a bullet's move what leads it through the chain segment that it lies on: the
// rest goes along the segment, and with it when it moves. Says whether it did.
M2_NODISCARD static bool SlidesAlong(const m2World* world, const BulletStop* stop, BulletMove* m)
{
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[stop->shape];
    if (g->type != m2_chainSegmentShape)
    {
        return false;
    }
    int32_t body = world->shapes.shapeBody[stop->shape];
    m2Vec2 n = m2RotateVec2(world->bodies.transforms[body].q, m2SolidSide(g));
    const BulletMove* seen = &stop->way;
    double in = seen->mx * (double)n.x + seen->my * (double)n.y;
    m2Vec2 own = {(float)m->mx, (float)m->my};
    m2Vec2 off = m2WayOff(world, m->body, n, own, (float)in);
    m->mx = seen->p0.x + seen->mx - in * (double)off.x - m->p0.x;
    m->my = seen->p0.y + seen->my - in * (double)off.y - m->p0.y;
    return true;
}

// Sweep one bullet from p0 toward its current position; clamp on impact.
static void SweepBullet(m2World* world, int32_t body, m2Pos2 p0)
{
    m2Pos2 p1 = world->bodies.transforms[body].p;
    m2Vec2 lc = world->bodies.localCenters[body];
    if (lc.x != 0.0f || lc.y != 0.0f)
    {
        // The center goes straight and the origin swings about it. At the end's rotation
        // the origin came the center's way.
        m2Vec2 v = world->solver.bodyStates[body].v;
        p0.x = p1.x - (double)(v.x / world->lastInvH);
        p0.y = p1.y - (double)(v.y / world->lastInvH);
    }
    BulletMove m;
    m.body = body;
    m.p0 = p0;
    m.q = world->bodies.transforms[body].q;
    m.mx = p1.x - p0.x;
    m.my = p1.y - p0.y;
    // How far it came since the step began, and the contacts were found.
    m2Vec2 since = world->solver.bodyStates[body].dp;
    float moveLen = m2MaxF(sqrtf((float)(m.mx * m.mx + m.my * m.my)),
                           sqrtf(since.x * since.x + since.y * since.y));
    m.radius = BulletBoundingRadius(world, body);
    float bulletRadius = m.radius;
    float slow = 0.5f * BulletThinnest(world, body);
    if (bulletRadius == 0.0f ||
        (moveLen < slow && SurfaceTurn(world, body, bulletRadius, slow - moveLen) < slow - moveLen))
    {
        return; // slow enough for the speculative pipeline
    }

    BulletStop stop = FirstImpact(world, &m);
    if (stop.t >= 1.0f)
    {
        return;
    }
    if (stop.t <= 0.0f && SlidesAlong(world, &stop, &m))
    {
        stop = FirstImpact(world, &m);
    }
    float minT = stop.t;
    m2Pos2 to = {p0.x + (double)minT * m.mx, p0.y + (double)minT * m.my};
    m2Vec2 rest = {(float)(p1.x - to.x), (float)(p1.y - to.y)};
    if (stop.shape >= 0 && TakesAlong(world, body, world->shapes.shapeBody[stop.shape]))
    {
        to = (m2Pos2){stop.way.p0.x + (double)minT * stop.way.mx,
                      stop.way.p0.y + (double)minT * stop.way.my};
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

bool m2IsBeingStopped(const m2World* world, int32_t body)
{
    m2Vec2 free = m2FreeVelocity(world, body);
    m2Vec2 v = world->bodies.linearVelocities[body];
    return v.x * free.x + v.y * free.y < 0.95f * (free.x * free.x + free.y * free.y);
}

// How far a bullet's center went in the step, seen from a body that may take it along.
static m2Vec2 WentSeenFrom(const m2World* world, int32_t body, int32_t other)
{
    m2BodySweep way = m2StepSweep(world, body);
    m2Vec2 went = {(float)way.moveX, (float)way.moveY};
    if (!m2BodyStands(world, other))
    {
        m2BodySweep by = m2StepSweep(world, other);
        m2Vec2 arm = {(float)(way.center0.x + way.moveX - by.center0.x - by.moveX),
                      (float)(way.center0.y + way.moveY - by.center0.y - by.moveY)};
        m2Vec2 before = m2RotateVec2(m2RotOfAngle(-by.turn), arm);
        went.x -= (float)by.moveX + arm.x - before.x;
        went.y -= (float)by.moveY + arm.y - before.y;
    }
    return went;
}

m2Vec2 m2LoseSpeedInto(m2World* world, int32_t body, int32_t shape)
{
    int32_t other = world->shapes.shapeBody[shape];
    m2Transform at = world->bodies.transforms[body];
    m2Transform xf = world->bodies.transforms[other];
    m2Vec2 c = m2RotateVec2(at.q, world->bodies.localCenters[body]);
    m2Pos2 center = {at.p.x + (double)c.x, at.p.y + (double)c.y};
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shape];
    m2Vec2 n = g->type == m2_chainSegmentShape ? m2RotateVec2(xf.q, m2SolidSide(g))
                                               : CircleApart(world, shape, center, 0.0f).normal;
    m2Vec2 lc = m2RotateVec2(xf.q, world->bodies.localCenters[other]);
    m2Vec2 arm = {(float)(center.x - xf.p.x) - lc.x, (float)(center.y - xf.p.y) - lc.y};
    m2Vec2 u = world->bodies.linearVelocities[other];
    float w = world->bodies.angularVelocities[other];
    m2Vec2* v = &world->bodies.linearVelocities[body];
    float in = (v->x - u.x + w * arm.y) * n.x + (v->y - u.y - w * arm.x) * n.y;
    in = m2MinF(in, 0.0f);
    m2Vec2 off = m2WayOff(world, body, n, *v, in);
    v->x -= in * off.x;
    v->y -= in * off.y;
    return n;
}

// A bullet that its sweeps held where it was for the whole step, though no contact took its
// speed, would hang there for good. It loses the speed that leads its center into what held it.
static void LetGo(m2World* world, int32_t body)
{
    m2Vec2 rest = world->solver.heldBack[body];
    if (rest.x * rest.x + rest.y * rest.y <= M2_TOI_TARGET * M2_TOI_TARGET ||
        m2IsBeingStopped(world, body))
    {
        return;
    }
    m2Transform at = world->bodies.transforms[body];
    BulletMove m = {body,           at.p,           at.q,
                    (double)rest.x, (double)rest.y, BulletBoundingRadius(world, body)};
    BulletStop stop = FirstImpact(world, &m);
    if (stop.shape < 0)
    {
        return;
    }
    m2Vec2 went = WentSeenFrom(world, body, world->shapes.shapeBody[stop.shape]);
    if (went.x * went.x + went.y * went.y > M2_TOI_TARGET * M2_TOI_TARGET)
    {
        return;
    }
    m2Vec2 n = m2LoseSpeedInto(world, body, stop.shape);
    // What is left of its way goes along that shape.
    float lost = rest.x * n.x + rest.y * n.y;
    m2Vec2 off = m2WayOff(world, body, n, rest, lost);
    m2Vec2 along = {rest.x - lost * off.x, rest.y - lost * off.y};
    m.mx = (double)along.x;
    m.my = (double)along.y;
    float t = FirstImpact(world, &m).t;
    HoldBack(world, body, (m2Pos2){at.p.x + (double)t * m.mx, at.p.y + (double)t * m.my},
             (m2Vec2){-t * along.x, -t * along.y});
    // Its boxes follow it in any case; a mark it has already stays.
    uint8_t before = world->solver.leftBoxes[body];
    m2MarkLeavers(world, body, body + 1);
    if (before != 0)
    {
        world->solver.leftBoxes[body] = before;
    }
}

void m2LetBulletsGo(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] != 0 && m2IsBullet(world, i) && world->bodies.asleep[i] == 0 &&
            world->bodies.disabled[i] == 0)
        {
            LetGo(world, i);
        }
    }
}
