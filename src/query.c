// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// World queries: closest ray cast and AABB
// overlap over the broadphase trees. Read-only by construction - no
// world state is touched, so a query storm between steps cannot move
// the simulation hash. Results are canonical: the ray tie-breaks equal
// fractions on the lower shape index, overlap lists sort ascending.
// The ray drops into each body's local frame through one f64->f32
// crossing, exactly like the narrowphase, so casts stay exact far from
// the origin.

#include "query.h"

#include "distance.h"
#include "fpenv.h"
#include "math_functions.h"
#include "one_way.h"
#include "ray_seam.h"
#include "tree_sweep.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

m2QueryFilter m2DefaultQueryFilter(void)
{
    m2QueryFilter filter = {1u, UINT64_MAX, false};
    return filter;
}

// Ray vs one shape in the body frame: one f64 subtraction per body is
// the only precision crossing, same law as the narrowphase.
static m2LocalHit RayCastShape(const m2World* world, int32_t shapeIndex, m2Pos2 origin, m2Vec2 d,
                               float maxFraction)
{
    int32_t body = world->shapes.shapeBody[shapeIndex];
    m2Transform xf = world->bodies.transforms[body];
    m2Vec2 rel = {(float)(origin.x - xf.p.x), (float)(origin.y - xf.p.y)};
    // Inverse-rotate into the body frame.
    m2Vec2 pLocal = {xf.q.c * rel.x + xf.q.s * rel.y, -xf.q.s * rel.x + xf.q.c * rel.y};
    m2Vec2 dLocal = {xf.q.c * d.x + xf.q.s * d.y, -xf.q.s * d.x + xf.q.c * d.y};
    m2LocalHit hit =
        m2RayCastGeometry(&world->shapes.shapeGeometry[shapeIndex], pLocal, dLocal, maxFraction);
    if (hit.hit)
    {
        // Rotate the normal back out; the point is rebuilt in f64 by
        // the caller from the fraction.
        m2Vec2 n = hit.normal;
        hit.normal = (m2Vec2){xf.q.c * n.x - xf.q.s * n.y, xf.q.s * n.x + xf.q.c * n.y};
    }
    return hit;
}

m2LocalHit m2MeetShape(const m2World* world, int32_t shapeIndex, m2Pos2 origin, m2Vec2 d,
                       m2RaySeams* seams)
{
    const m2ShapeGeometry* geometry = &world->shapes.shapeGeometry[shapeIndex];
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]];
    m2Vec2 rel = {(float)(origin.x - xf.p.x), (float)(origin.y - xf.p.y)};
    // Inverse-rotate into the body frame.
    m2Rot back = {xf.q.c, -xf.q.s};
    m2Vec2 from = m2RotateVec2(back, rel);
    m2Vec2 way = m2RotateVec2(back, d);
    m2LocalHit hit = m2RayCastGeometry(geometry, from, way, 1.0f);
    m2NearPass pass;
    if (m2PassesNear(geometry, from, way, hit, &pass))
    {
        pass.normal = m2RotateVec2(xf.q, pass.normal);
        pass.shape = shapeIndex;
        pass.isSensor = world->shapes.shapeSensor[shapeIndex] != 0;
        if (m2OneWayFaces(world, shapeIndex, xf.q, pass.normal))
        {
            m2KeepPass(seams, pass);
        }
    }
    // The point is rebuilt in f64 by the caller from the fraction.
    hit.normal = m2RotateVec2(xf.q, hit.normal);
    return hit;
}

typedef struct m2RayState
{
    m2Pos2 origin;
    m2Vec2 translation;
    m2QueryFilter filter;
    float fraction; // current best (starts at 1)
    int32_t shapeIndex;
    m2Vec2 normal;
    bool hit;
    bool initialOverlap;
    m2RaySeams seams;
} m2RayState;

// Canonical winner: strictly closer, or same fraction and a lower shape index.
M2_NODISCARD static bool TakeIfFirst(m2RayState* ray, int32_t shapeIndex, float fraction,
                                     m2Vec2 normal)
{
    if (ray->hit &&
        (fraction > ray->fraction || (fraction == ray->fraction && shapeIndex >= ray->shapeIndex)))
    {
        return false;
    }
    ray->hit = true;
    ray->fraction = fraction;
    ray->shapeIndex = shapeIndex;
    ray->normal = normal;
    ray->initialOverlap = normal.x == 0.0f && normal.y == 0.0f;
    return true;
}

static void RayCastTree(const m2World* world, int32_t treeIndex, m2RayState* ray)
{
    m2TreeSweep sweep;
    m2TreeBeginSweep(&sweep, &world->broadphase.trees[treeIndex],
                     world->broadphase.treeNodes[treeIndex], ray->origin, ray->translation, 0.0,
                     ray->fraction);
    int32_t leaf;
    while (m2TreeNextSweep(&sweep, &leaf))
    {
        int32_t shapeIndex = sweep.nodes[leaf].userData;
        if (world->shapes.shapeAlive[shapeIndex] == 0 ||
            !m2QueryBlocks(world, shapeIndex, ray->filter))
        {
            continue;
        }
        // By itself, whatever the ray has met before: TakeIfFirst compares.
        m2LocalHit hit = m2MeetShape(world, shapeIndex, ray->origin, ray->translation, &ray->seams);
        m2Rot turn = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]].q;
        if (!hit.hit || !m2OneWayFaces(world, shapeIndex, turn, hit.normal))
        {
            continue; // a ray that begins inside has no normal, so no one-way shape holds it
        }
        if (TakeIfFirst(ray, shapeIndex, hit.fraction, hit.normal))
        {
            m2TreeShortenSweep(&sweep, hit.fraction);
        }
    }
}

static m2QueryHit CastRayClosest(const m2World* world, m2Pos2 origin, m2Vec2 translation,
                                 m2QueryFilter filter)
{
    m2QueryHit result;
    result.shapeId = m2_nullShapeId;
    result.point = origin;
    result.normal = (m2Vec2){0.0f, 0.0f};
    result.fraction = 0.0f;
    result.hit = false;

    if (world == NULL || !m2FinitePos2(origin) || !m2FiniteVec2(translation))
    {
        m2Refuse(world, m2_errorInvalid);
        return result;
    }

    m2RayState ray;
    ray.origin = origin;
    ray.translation = translation;
    ray.filter = filter;
    ray.fraction = 1.0f;
    ray.shapeIndex = -1;
    ray.normal = (m2Vec2){0.0f, 0.0f};
    ray.hit = false;
    ray.initialOverlap = false;
    m2ClearSeams(&ray.seams);
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        RayCastTree(world, t, &ray);
    }
    m2NearPass seam;
    for (int32_t place = 0; m2NextSeam(&ray.seams, &place, &seam);)
    {
        (void)TakeIfFirst(&ray, seam.shape, seam.from, seam.normal);
    }
    if (!ray.hit)
    {
        return result;
    }

    result.shapeId.index1 = ray.shapeIndex + 1;
    result.shapeId.generation = world->shapes.shapeGenerations[ray.shapeIndex];
    result.fraction = ray.initialOverlap ? 0.0f : ray.fraction;
    result.point = (m2Pos2){origin.x + (double)result.fraction * (double)translation.x,
                            origin.y + (double)result.fraction * (double)translation.y};
    result.normal = ray.normal;
    result.hit = true;
    return result;
}

M2_NODISCARD static M2_NOINLINE bool WorldCastRayClosestWorker(const m2World* world, m2Pos2 origin,
                                                               m2Vec2 translation,
                                                               m2QueryFilter filter,
                                                               m2CastHit* hitOut)
{
    return m2ClearHit(world, hitOut) &&
           m2DeliverHit(world, CastRayClosest(world, origin, translation, filter), hitOut);
}

bool m2World_CastRayClosest(const m2World* world, m2Pos2 origin, m2Vec2 translation,
                            m2QueryFilter filter, m2CastHit* hitOut)
{
    uint64_t env = m2FloatEnvEnter();
    bool result = WorldCastRayClosestWorker(world, origin, translation, filter, hitOut);
    m2FloatEnvLeave(env);
    return result;
}

// Keeps the `capacity` lowest shape slots offered, ascending, in the
// caller's result array, and counts every offer. A bounded max-heap on
// the slot index while collecting, sorted in place at the end: overlap
// queries need no buffer beyond the caller's and share nothing.
typedef struct ShapeSelection
{
    m2ShapeId* ids; // NULL when the caller only counts
    int32_t capacity;
    int32_t size;
    int32_t total;
} ShapeSelection;

static void SiftDown(m2ShapeId* heap, int32_t size, int32_t i)
{
    for (;;)
    {
        int32_t largest = i;
        int32_t left = 2 * i + 1;
        int32_t right = left + 1;
        if (left < size && heap[left].index1 > heap[largest].index1)
        {
            largest = left;
        }
        if (right < size && heap[right].index1 > heap[largest].index1)
        {
            largest = right;
        }
        if (largest == i)
        {
            return;
        }
        m2ShapeId swap = heap[i];
        heap[i] = heap[largest];
        heap[largest] = swap;
        i = largest;
    }
}

static void OfferShape(ShapeSelection* sel, const m2World* world, int32_t shapeIndex)
{
    sel->total += 1;
    if (sel->ids == NULL || sel->capacity <= 0)
    {
        return;
    }
    m2ShapeId id = {(uint32_t)(shapeIndex + 1), world->shapes.shapeGenerations[shapeIndex]};
    if (sel->size < sel->capacity)
    {
        // Sift up.
        int32_t i = sel->size++;
        sel->ids[i] = id;
        while (i > 0 && sel->ids[(i - 1) / 2].index1 < sel->ids[i].index1)
        {
            m2ShapeId swap = sel->ids[i];
            sel->ids[i] = sel->ids[(i - 1) / 2];
            sel->ids[(i - 1) / 2] = swap;
            i = (i - 1) / 2;
        }
    }
    else if (id.index1 < sel->ids[0].index1)
    {
        sel->ids[0] = id;
        SiftDown(sel->ids, sel->size, 0);
    }
}

// Sorts the kept ids ascending and returns the total offered.
static int32_t FinishSelection(ShapeSelection* sel)
{
    for (int32_t end = sel->size - 1; end > 0; --end)
    {
        m2ShapeId swap = sel->ids[0];
        sel->ids[0] = sel->ids[end];
        sel->ids[end] = swap;
        SiftDown(sel->ids, end, 0);
    }
    return sel->total;
}

static M2_NOINLINE int32_t WorldOverlapAabbWorker(const m2World* world, m2WorldAabb box,
                                                  m2ShapeId* results, int32_t capacity,
                                                  m2QueryFilter filter)
{
    m2Pos2 lower = box.lowerBound;
    m2Pos2 upper = box.upperBound;
    if (world == NULL || !m2ListOutputValid(results, capacity) || !m2ValidWorldAabb(box))
    {
        return m2RefuseList(world, results, capacity, sizeof(*results));
    }

    m2Aabb aabb = {lower, upper};
    ShapeSelection sel = {results, capacity, 0, 0};
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         aabb);
        int32_t shapeIndex;
        while (m2TreeNextQuery(&cursor, &shapeIndex))
        {
            if (world->shapes.shapeAlive[shapeIndex] == 0 ||
                !m2QueryShouldSee(world, shapeIndex, filter))
            {
                continue;
            }
            // Tight filter: the fat tree AABB over-reports.
            int32_t body = world->shapes.shapeBody[shapeIndex];
            m2Aabb tight = m2ComputeShapeAabb(&world->shapes.shapeGeometry[shapeIndex],
                                              world->bodies.transforms[body]);
            if (!m2Aabb_Overlaps(tight, aabb))
            {
                continue;
            }
            OfferShape(&sel, world, shapeIndex);
        }
    }
    return FinishSelection(&sel);
}

int32_t m2World_OverlapAabb(const m2World* world, m2WorldAabb box, m2QueryFilter filter,
                            m2ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldOverlapAabbWorker(world, box, idsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

// ---------------------------------------------------------------
// Convex sweeps and overlaps. One generic
// walk serves circle, capsule and polygon: the cast geometry becomes
// a m2DistanceProxy in its own local frame, and per candidate shape
// both proxies meet in the TARGET's body-local frame (the same single
// f64 crossing as rays).

// The box that a cast shape's bounding circle sweeps, in f64: exact culling far from
// the origin.
static m2Aabb SweptBox(const m2ProxyQuery* q)
{
    double r = (double)q->boundRadius;
    double tx = (double)q->translation.x;
    double ty = (double)q->translation.y;
    m2Aabb box = {{q->pose.p.x - r, q->pose.p.y - r}, {q->pose.p.x + r, q->pose.p.y + r}};
    box.lowerBound.x += tx < 0.0 ? tx : 0.0;
    box.lowerBound.y += ty < 0.0 ? ty : 0.0;
    box.upperBound.x += tx > 0.0 ? tx : 0.0;
    box.upperBound.y += ty > 0.0 ? ty : 0.0;
    return box;
}

// How far beside its way a cast shape can hit something: its bounding circle, the
// distance at which a cast says that it touches, and the rounding of a long way.
static double SweepRoom(const m2ProxyQuery* q)
{
    double way = fabs((double)q->translation.x) + fabs((double)q->translation.y);
    return (double)q->boundRadius + 0.005 + 1.0e-6 * ((double)q->boundRadius + way);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity): one tree walk keeping the closest
static m2QueryHit CastProxyClosest(const m2World* world, const m2DistanceProxy* castLocal,
                                   m2Transform pose, m2Vec2 translation, m2QueryFilter filter)
{
    m2QueryHit result;
    result.shapeId = m2_nullShapeId;
    result.point = pose.p;
    result.normal = (m2Vec2){0.0f, 0.0f};
    result.fraction = 0.0f;
    result.hit = false;

    if (world == NULL || castLocal->count == 0 || !m2QueryMotionValid(pose, translation))
    {
        m2Refuse(world, m2_errorInvalid);
        return result;
    }
    m2ProxyQuery q = m2MakeProxyQuery(castLocal, pose, translation);

    m2Aabb swept = SweptBox(&q);
    double room = SweepRoom(&q);

    m2ShapeHit best = {.hit = false, .fraction = 1.0};
    int32_t bestShape = -1;

    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeSweep sweep;
        m2TreeBeginSweep(&sweep, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         q.pose.p, q.translation, room, (float)best.fraction);
        int32_t leaf;
        while (m2TreeNextSweep(&sweep, &leaf))
        {
            if (!m2Aabb_Overlaps(sweep.nodes[leaf].aabb, swept))
            {
                continue;
            }
            int32_t shapeIndex = sweep.nodes[leaf].userData;
            if (world->shapes.shapeAlive[shapeIndex] == 0 ||
                !m2QueryBlocks(world, shapeIndex, filter))
            {
                continue;
            }
            m2ShapeHit hit = m2CastAtShape(world, shapeIndex, &q, best.fraction);
            if (hit.hit &&
                (bestShape < 0 || hit.fraction < best.fraction ||
                 (hit.fraction == best.fraction && shapeIndex < bestShape)) &&
                m2OneWayStopsCast(world, shapeIndex, &q, &hit))
            {
                bestShape = shapeIndex;
                best = hit;
                m2TreeShortenSweep(&sweep, (float)hit.fraction);
            }
        }
    }
    if (bestShape < 0)
    {
        return result;
    }
    result.shapeId.index1 = bestShape + 1;
    result.shapeId.generation = world->shapes.shapeGenerations[bestShape];
    result.fraction = best.overlaps ? 0.0f : (float)best.fraction;
    result.hit = true;
    result.point = best.point;
    result.normal = best.normal;
    return result;
}

static int32_t OverlapProxy(const m2World* world, const m2DistanceProxy* castLocal,
                            m2Transform pose, m2ShapeId* ids, int32_t capacity,
                            m2QueryFilter filter)
{
    if (world == NULL || !m2ListOutputValid(ids, capacity) || castLocal->count == 0 ||
        !m2QueryMotionValid(pose, (m2Vec2){0.0f, 0.0f}))
    {
        return m2RefuseList(world, ids, capacity, sizeof(*ids));
    }
    m2ProxyQuery q = m2MakeProxyQuery(castLocal, pose, (m2Vec2){0.0f, 0.0f});
    m2Aabb aabb;
    aabb.lowerBound.x = q.pose.p.x - (double)q.boundRadius;
    aabb.lowerBound.y = q.pose.p.y - (double)q.boundRadius;
    aabb.upperBound.x = q.pose.p.x + (double)q.boundRadius;
    aabb.upperBound.y = q.pose.p.y + (double)q.boundRadius;

    ShapeSelection sel = {ids, capacity, 0, 0};
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         aabb);
        int32_t shapeIndex;
        while (m2TreeNextQuery(&cursor, &shapeIndex))
        {
            if (world->shapes.shapeAlive[shapeIndex] == 0 ||
                !m2QueryShouldSee(world, shapeIndex, filter))
            {
                continue;
            }
            m2DistanceProxy target;
            m2DistanceProxy cast;
            m2Vec2 translationLocal;
            m2Vec2 startLocal;
            m2ProxiesInBodyFrame(world, shapeIndex, &q, &target, &cast, &translationLocal,
                                 &startLocal);
            if (m2ChainGhostSide(world, shapeIndex, &cast))
            {
                continue;
            }
            m2DistanceResult d = m2ShapeDistance(&target, &cast);
            // Touching within the engine's linear slop skin counts as
            // overlap: the same tolerance the solver's speculative
            // margin uses, and it absorbs GJK witness noise on deeply
            // contained pairs.
            if (d.distance - target.radius - cast.radius > 0.005f)
            {
                continue;
            }
            OfferShape(&sel, world, shapeIndex);
        }
    }
    return FinishSelection(&sel);
}

static m2QueryHit CastCircleClosest(const m2World* world, const m2Circle* circle,
                                    m2Transform origin, m2Vec2 translation, m2QueryFilter filter)
{
    m2DistanceProxy p = m2CircleProxy(circle);
    return CastProxyClosest(world, &p, origin, translation, filter);
}

M2_NODISCARD static M2_NOINLINE bool
WorldCastCircleClosestWorker(const m2World* world, const m2Circle* circle, m2Transform origin,
                             m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    return m2ClearHit(world, hitOut) &&
           m2DeliverHit(world, CastCircleClosest(world, circle, origin, translation, filter),
                        hitOut);
}

bool m2World_CastCircleClosest(const m2World* world, const m2Circle* circle, m2Transform origin,
                               m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    uint64_t env = m2FloatEnvEnter();
    bool result = WorldCastCircleClosestWorker(world, circle, origin, translation, filter, hitOut);
    m2FloatEnvLeave(env);
    return result;
}

static m2QueryHit CastCapsuleClosest(const m2World* world, const m2Capsule* capsule,
                                     m2Transform origin, m2Vec2 translation, m2QueryFilter filter)
{
    m2DistanceProxy p = m2CapsuleProxy(capsule);
    return CastProxyClosest(world, &p, origin, translation, filter);
}

M2_NODISCARD static M2_NOINLINE bool
WorldCastCapsuleClosestWorker(const m2World* world, const m2Capsule* capsule, m2Transform origin,
                              m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    return m2ClearHit(world, hitOut) &&
           m2DeliverHit(world, CastCapsuleClosest(world, capsule, origin, translation, filter),
                        hitOut);
}

bool m2World_CastCapsuleClosest(const m2World* world, const m2Capsule* capsule, m2Transform origin,
                                m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    uint64_t env = m2FloatEnvEnter();
    bool result =
        WorldCastCapsuleClosestWorker(world, capsule, origin, translation, filter, hitOut);
    m2FloatEnvLeave(env);
    return result;
}

static m2QueryHit CastPolygonClosest(const m2World* world, const m2Polygon* polygon,
                                     m2Transform origin, m2Vec2 translation, m2QueryFilter filter)
{
    m2DistanceProxy p = m2PolygonProxy(polygon);
    return CastProxyClosest(world, &p, origin, translation, filter);
}

M2_NODISCARD static M2_NOINLINE bool
WorldCastPolygonClosestWorker(const m2World* world, const m2Polygon* polygon, m2Transform origin,
                              m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    return m2ClearHit(world, hitOut) &&
           m2DeliverHit(world, CastPolygonClosest(world, polygon, origin, translation, filter),
                        hitOut);
}

bool m2World_CastPolygonClosest(const m2World* world, const m2Polygon* polygon, m2Transform origin,
                                m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitOut)
{
    uint64_t env = m2FloatEnvEnter();
    bool result =
        WorldCastPolygonClosestWorker(world, polygon, origin, translation, filter, hitOut);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t WorldOverlapCircleWorker(const m2World* world, const m2Circle* circle,
                                                    m2Transform origin, m2ShapeId* ids,
                                                    int32_t capacity, m2QueryFilter filter)
{
    m2DistanceProxy p = m2CircleProxy(circle);
    return OverlapProxy(world, &p, origin, ids, capacity, filter);
}

int32_t m2World_OverlapCircle(const m2World* world, const m2Circle* circle, m2Transform origin,
                              m2QueryFilter filter, m2ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldOverlapCircleWorker(world, circle, origin, idsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t WorldOverlapCapsuleWorker(const m2World* world, const m2Capsule* capsule,
                                                     m2Transform origin, m2ShapeId* ids,
                                                     int32_t capacity, m2QueryFilter filter)
{
    m2DistanceProxy p = m2CapsuleProxy(capsule);
    return OverlapProxy(world, &p, origin, ids, capacity, filter);
}

int32_t m2World_OverlapCapsule(const m2World* world, const m2Capsule* capsule, m2Transform origin,
                               m2QueryFilter filter, m2ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldOverlapCapsuleWorker(world, capsule, origin, idsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t WorldOverlapPolygonWorker(const m2World* world, const m2Polygon* polygon,
                                                     m2Transform origin, m2ShapeId* ids,
                                                     int32_t capacity, m2QueryFilter filter)
{
    m2DistanceProxy p = m2PolygonProxy(polygon);
    return OverlapProxy(world, &p, origin, ids, capacity, filter);
}

int32_t m2World_OverlapPolygon(const m2World* world, const m2Polygon* polygon, m2Transform origin,
                               m2QueryFilter filter, m2ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldOverlapPolygonWorker(world, polygon, origin, idsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

// One shape, the world ray conventions, the one-sided chain law: the
// same RayCastShape the world walk uses, minus the walk.
static m2QueryHit ShapeCastRay(const m2World* world, m2ShapeId shapeId, m2Pos2 origin,
                               m2Vec2 translation)
{
    m2QueryHit result;
    result.shapeId = m2_nullShapeId;
    result.point = origin;
    result.normal = (m2Vec2){0.0f, 0.0f};
    result.fraction = 0.0f;
    result.hit = false;

    if (world == NULL)
    {
        m2Refuse(world, m2_errorInvalid);
        return result;
    }
    int32_t index = (int32_t)shapeId.index1 - 1;
    if (index < 0 || index >= world->shapes.shapeCapacity || world->shapes.shapeAlive[index] == 0 ||
        world->shapes.shapeGenerations[index] != shapeId.generation || !m2FinitePos2(origin) ||
        !m2FiniteVec2(translation))
    {
        m2Refuse(world, m2_errorInvalid);
        return result;
    }
    m2LocalHit hit = RayCastShape(world, index, origin, translation, 1.0f);
    if (!hit.hit)
    {
        return result;
    }
    result.shapeId = shapeId;
    result.hit = true;
    bool initialOverlap = hit.normal.x == 0.0f && hit.normal.y == 0.0f;
    result.fraction = initialOverlap ? 0.0f : hit.fraction;
    result.normal = hit.normal;
    result.point = (m2Pos2){origin.x + (double)result.fraction * (double)translation.x,
                            origin.y + (double)result.fraction * (double)translation.y};
    return result;
}

M2_NODISCARD static M2_NOINLINE bool ShapeCastRayWorker(const m2World* world, m2ShapeId shapeId,
                                                        m2Pos2 origin, m2Vec2 translation,
                                                        m2CastHit* hitOut)
{
    return m2ClearHit(world, hitOut) &&
           m2DeliverHit(world, ShapeCastRay(world, shapeId, origin, translation), hitOut);
}

bool m2Shape_CastRay(const m2World* world, m2ShapeId shapeId, m2Pos2 origin, m2Vec2 translation,
                     m2CastHit* hitOut)
{
    uint64_t env = m2FloatEnvEnter();
    bool result = ShapeCastRayWorker(world, shapeId, origin, translation, hitOut);
    m2FloatEnvLeave(env);
    return result;
}

// -------------------------------------------------------- all-hits
// Bounded keep-the-closest insertion: candidates stream in, the hits
// array holds the best `capacity` in ascending (fraction, shape slot)
// order, and the true total keeps counting past it. The slot tie-break
// reads the ids already stored, so no side buffer caps the capacity.
static int32_t InsertHitSorted(m2CastHit* hits, int32_t kept, int32_t capacity, m2CastHit candidate)
{
    int32_t at = kept;
    while (at > 0)
    {
        bool after = hits[at - 1].fraction < candidate.fraction ||
                     (hits[at - 1].fraction == candidate.fraction &&
                      hits[at - 1].shapeId.index1 < candidate.shapeId.index1);
        if (after)
        {
            break;
        }
        at -= 1;
    }
    if (at >= capacity)
    {
        return kept; // worse than everything kept
    }
    int32_t last = kept < capacity ? kept : capacity - 1;
    for (int32_t i = last; i > at; --i)
    {
        hits[i] = hits[i - 1];
    }
    hits[at] = candidate;
    return kept < capacity ? kept + 1 : kept;
}

// Takes the hit on a shape out of the list, if it is there. Returns how many are left.
static int32_t TakeOut(m2CastHit* hits, int32_t kept, int32_t shapeIndex)
{
    int32_t left = 0;
    for (int32_t i = 0; i < kept; ++i)
    {
        hits[left] = hits[i];
        left += (int32_t)hits[i].shapeId.index1 == shapeIndex + 1 ? 0 : 1;
    }
    return left;
}

// A hit on a shape as m2World_CastRayAll lists it.
static m2CastHit ListedHit(const m2World* world, int32_t shapeIndex, m2Pos2 origin,
                           m2Vec2 translation, float fraction, m2Vec2 normal)
{
    m2CastHit out;
    bool initialOverlap = normal.x == 0.0f && normal.y == 0.0f;
    out.shapeId.index1 = shapeIndex + 1;
    out.shapeId.generation = world->shapes.shapeGenerations[shapeIndex];
    out.materialId = world->shapes.shapeMaterialId[shapeIndex];
    out.isSensor = world->shapes.shapeSensor[shapeIndex] != 0;
    out.fraction = initialOverlap ? 0.0f : fraction;
    out.normal = normal;
    out.point = (m2Pos2){origin.x + (double)out.fraction * (double)translation.x,
                         origin.y + (double)out.fraction * (double)translation.y};
    return out;
}

static M2_NOINLINE int32_t WorldCastRayAllWorker(const m2World* world, m2Pos2 origin,
                                                 m2Vec2 translation, m2CastHit* hits,
                                                 int32_t capacity, m2QueryFilter filter)
{
    if (world == NULL || !m2ListOutputValid(hits, capacity) || !m2FinitePos2(origin) ||
        !m2FiniteVec2(translation))
    {
        return m2RefuseList(world, hits, capacity, sizeof(*hits));
    }
    int32_t cap = hits != NULL && capacity > 0 ? capacity : 0;
    int32_t kept = 0;
    int32_t total = 0;
    m2RaySeams seams;
    m2ClearSeams(&seams);

    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeSweep sweep;
        m2TreeBeginSweep(&sweep, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         origin, translation, 0.0, 1.0f);
        int32_t leaf;
        while (m2TreeNextSweep(&sweep, &leaf)) // the whole way: every hit counts
        {
            int32_t shapeIndex = sweep.nodes[leaf].userData;
            if (world->shapes.shapeAlive[shapeIndex] == 0 ||
                !m2QueryShouldSee(world, shapeIndex, filter))
            {
                continue;
            }
            m2LocalHit hit = m2MeetShape(world, shapeIndex, origin, translation, &seams);
            if (!hit.hit)
            {
                continue;
            }
            total += 1;
            if (cap > 0)
            {
                kept = InsertHitSorted(
                    hits, kept, cap,
                    ListedHit(world, shapeIndex, origin, translation, hit.fraction, hit.normal));
            }
        }
    }
    m2NearPass seam;
    for (int32_t place = 0; m2NextSeam(&seams, &place, &seam);)
    {
        total += seam.isHit ? 0 : 1; // counted with the hit farther on, and listed here instead
        kept = seam.isHit ? TakeOut(hits, kept, seam.shape) : kept;
        if (cap > 0)
        {
            kept = InsertHitSorted(
                hits, kept, cap,
                ListedHit(world, seam.shape, origin, translation, seam.from, seam.normal));
        }
    }
    return total;
}

int32_t m2World_CastRayAll(const m2World* world, m2Pos2 origin, m2Vec2 translation,
                           m2QueryFilter filter, m2CastHit* hitsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldCastRayAllWorker(world, origin, translation, hitsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

// One candidate of CastProxyAll: false when the shape is dead, filtered
// out, behind a chain's ghost side or missed, else the hit in world space.
M2_NODISCARD static bool ProxyHitOnShape(const m2World* world, int32_t shapeIndex,
                                         const m2ProxyQuery* q, m2QueryFilter filter,
                                         m2CastHit* out)
{
    if (world->shapes.shapeAlive[shapeIndex] == 0 || !m2QueryShouldSee(world, shapeIndex, filter))
    {
        return false;
    }
    m2ShapeHit hit = m2CastAtShape(world, shapeIndex, q, 1.0);
    if (!hit.hit)
    {
        return false;
    }
    out->shapeId.index1 = shapeIndex + 1;
    out->shapeId.generation = world->shapes.shapeGenerations[shapeIndex];
    out->materialId = world->shapes.shapeMaterialId[shapeIndex];
    out->isSensor = world->shapes.shapeSensor[shapeIndex] != 0;
    out->fraction = hit.overlaps ? 0.0f : (float)hit.fraction;
    out->normal = hit.normal;
    out->point = hit.point;
    return true;
}

static int32_t CastProxyAll(const m2World* world, const m2DistanceProxy* castLocal,
                            m2Transform pose, m2Vec2 translation, m2CastHit* hits, int32_t capacity,
                            m2QueryFilter filter)
{
    if (world == NULL || !m2ListOutputValid(hits, capacity) || castLocal->count == 0 ||
        !m2QueryMotionValid(pose, translation))
    {
        return m2RefuseList(world, hits, capacity, sizeof(*hits));
    }
    m2ProxyQuery q = m2MakeProxyQuery(castLocal, pose, translation);

    m2Aabb swept = SweptBox(&q);
    double room = SweepRoom(&q);

    int32_t cap = hits != NULL && capacity > 0 ? capacity : 0;
    int32_t kept = 0;
    int32_t total = 0;

    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeSweep sweep;
        m2TreeBeginSweep(&sweep, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         q.pose.p, q.translation, room, 1.0f);
        int32_t leaf;
        while (m2TreeNextSweep(&sweep, &leaf))
        {
            if (!m2Aabb_Overlaps(sweep.nodes[leaf].aabb, swept))
            {
                continue;
            }
            int32_t shapeIndex = sweep.nodes[leaf].userData;
            m2CastHit out;
            if (!ProxyHitOnShape(world, shapeIndex, &q, filter, &out))
            {
                continue;
            }
            total += 1;
            if (cap > 0)
            {
                kept = InsertHitSorted(hits, kept, cap, out);
            }
        }
    }
    return total;
}

static M2_NOINLINE int32_t WorldCastCircleAllWorker(const m2World* world, const m2Circle* circle,
                                                    m2Transform origin, m2Vec2 translation,
                                                    m2CastHit* hits, int32_t capacity,
                                                    m2QueryFilter filter)
{
    m2DistanceProxy p = m2CircleProxy(circle);
    return CastProxyAll(world, &p, origin, translation, hits, capacity, filter);
}

int32_t m2World_CastCircleAll(const m2World* world, const m2Circle* circle, m2Transform origin,
                              m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitsOut,
                              int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result =
        WorldCastCircleAllWorker(world, circle, origin, translation, hitsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t WorldCastCapsuleAllWorker(const m2World* world, const m2Capsule* capsule,
                                                     m2Transform origin, m2Vec2 translation,
                                                     m2CastHit* hits, int32_t capacity,
                                                     m2QueryFilter filter)
{
    m2DistanceProxy p = m2CapsuleProxy(capsule);
    return CastProxyAll(world, &p, origin, translation, hits, capacity, filter);
}

int32_t m2World_CastCapsuleAll(const m2World* world, const m2Capsule* capsule, m2Transform origin,
                               m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitsOut,
                               int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result =
        WorldCastCapsuleAllWorker(world, capsule, origin, translation, hitsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t WorldCastPolygonAllWorker(const m2World* world, const m2Polygon* polygon,
                                                     m2Transform origin, m2Vec2 translation,
                                                     m2CastHit* hits, int32_t capacity,
                                                     m2QueryFilter filter)
{
    m2DistanceProxy p = m2PolygonProxy(polygon);
    return CastProxyAll(world, &p, origin, translation, hits, capacity, filter);
}

int32_t m2World_CastPolygonAll(const m2World* world, const m2Polygon* polygon, m2Transform origin,
                               m2Vec2 translation, m2QueryFilter filter, m2CastHit* hitsOut,
                               int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result =
        WorldCastPolygonAllWorker(world, polygon, origin, translation, hitsOut, capacity, filter);
    m2FloatEnvLeave(env);
    return result;
}
