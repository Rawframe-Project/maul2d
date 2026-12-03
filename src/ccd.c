// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullet continuous collision: conservative advancement per substep for
// bullet-flagged bodies. Deterministic by construction: a bullet writes
// only its own pose, every shape in its sweep is advanced against, and
// the earliest impact over them does not depend on the order the trees
// yield them, so bullets sweep in any order, on any thread. Iteration
// counts are capped, and hitting the cap is documented behavior (slight
// overlap next substep, which the speculative solver then resolves).
// Bullets do not sweep against other bullets. A bullet against a shape
// whose contact holds it slides along it; see ImpactOn.
//
// Simplifications: the bullet sweeps as its bounding circle (exact for
// circle shapes, conservative for the rest), and rotation during the
// sweep is ignored. Where that circle already touches a shape, each of
// the bullet's shapes is swept as itself instead.

#include "ccd.h"

#include "distance.h"
#include "world_internal.h"

#include "maul2d/base.h"

#define M2_TOI_ITERATIONS 20
#define M2_TOI_TARGET     0.005f // stop one slop short of the surface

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
        const m2ShapeGeometry* g = &world->shapes.shapeGeometry[s];
        float width = 0.0f;
        if (g->type == m2_circleShape)
        {
            width = g->circle.radius;
        }
        else if (g->type == m2_capsuleShape)
        {
            width = g->capsule.radius;
        }
        else if (g->type == m2_polygonShape)
        {
            m2Vec2 mid = {0.0f, 0.0f};
            for (int32_t v = 0; v < g->polygon.count; ++v)
            {
                mid.x += g->polygon.vertices[v].x / (float)g->polygon.count;
                mid.y += g->polygon.vertices[v].y / (float)g->polygon.count;
            }
            width = 1.0e30f;
            for (int32_t v = 0; v < g->polygon.count; ++v)
            {
                m2Vec2 n = g->polygon.normals[v];
                m2Vec2 d = {g->polygon.vertices[v].x - mid.x, g->polygon.vertices[v].y - mid.y};
                width = m2MinF(width, n.x * d.x + n.y * d.y);
            }
            width += g->polygon.radius;
        }
        thinnest = m2MinF(thinnest, width);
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

// How far a world point lies from a chain segment's line: positive or
// zero on the solid side, negative on the ghost side.
static float ChainSide(const m2World* world, int32_t shape, m2Pos2 wp)
{
    const m2ChainSegment* link = &world->shapes.shapeGeometry[shape].chainSegment;
    m2Transform cxf = world->bodies.transforms[world->shapes.shapeBody[shape]];
    m2Vec2 rel = {(float)(wp.x - cxf.p.x), (float)(wp.y - cxf.p.y)};
    m2Vec2 local = {cxf.q.c * rel.x + cxf.q.s * rel.y, -cxf.q.s * rel.x + cxf.q.c * rel.y};
    m2Vec2 e = {link->segment.point2.x - link->segment.point1.x,
                link->segment.point2.y - link->segment.point1.y};
    float cross =
        (local.x - link->segment.point1.x) * e.y - (local.y - link->segment.point1.y) * e.x;
    return cross / sqrtf(e.x * e.x + e.y * e.y);
}

// Whether a shape the sweep overlaps may stop the bullet body: not a
// sensor, not on the ghost side of a one-way chain, not the bullet itself
// or another bullet, and allowed by the collision filters.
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
    if (other == body || world->bodies.bullets[other] != 0)
    {
        return false; // self, or bullet-vs-bullet (excluded)
    }
    // Collision filters apply to bullets too: keep the
    // candidate only if some bullet shape may hit it.
    bool mayCollide = false;
    for (int32_t bs = world->bodies.bodyShapeHead[body]; bs != -1; bs = world->shapes.shapeNext[bs])
    {
        mayCollide = mayCollide || FiltersPass(world, bs, shape);
    }
    return mayCollide;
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

// Whether one of the bullet's shapes has a contact with a shape this step:
// their pair has manifold points. If so, *into is how far the move goes
// into the shape along the contact's normal.
M2_NODISCARD static bool ContactInto(const m2World* world, const BulletMove* m, int32_t bulletShape,
                                     int32_t shape, float* into)
{
    uint64_t lo = (uint64_t)(bulletShape < shape ? bulletShape : shape);
    uint64_t hi = (uint64_t)(bulletShape < shape ? shape : bulletShape);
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
        return false;
    }
    // The normal points from the pair's lower shape toward the higher, in
    // the lower shape's body frame.
    m2Rot q = world->bodies.transforms[world->shapes.shapeBody[(int32_t)lo]].q;
    m2Vec2 local = world->contacts.manifolds[first].normal;
    m2Vec2 n = {q.c * local.x - q.s * local.y, q.s * local.x + q.c * local.y};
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
        world->solver.deltaPositions[body].x -= (1.0f - minT) * (float)m.mx;
        world->solver.deltaPositions[body].y -= (1.0f - minT) * (float)m.my;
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
