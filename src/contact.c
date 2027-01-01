// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts: manifolds for every candidate pair, warm-start carry, the
// contact and sensor event streams and contact readback.

#include "contact.h"

#include "fpenv.h"
#include "island.h"
#include "kept_contact.h"
#include "kept_lanes.h"
#include "math_functions.h"
#include "object_ids.h"
#include "one_way.h"
#include "parallel.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <string.h>

void m2EmitEnd(m2World* world, int32_t shapeA, int32_t shapeB)
{
    if (world->events.endEventCount >= world->contacts.pairCapacity)
    {
        return;
    }
    m2ContactEndEvent* e = &world->events.endEvents[world->events.endEventCount++];
    e->shapeIdA = m2MakeShapeId(world, shapeA);
    e->shapeIdB = m2MakeShapeId(world, shapeB);
    e->step = world->stepCount;
}

// Shared begin-event geometry: the manifold's world normal, the world
// hit points, and the first-point closing speed, all in body A's frame.
// Used by the solid-contact and the sensor begin streams alike, so a
// sensor overlap reports where it was entered and how fast.
static void FillBeginGeometry(m2World* world, m2ContactBeginEvent* e, int32_t pairIndex,
                              int32_t shapeA, int32_t shapeB)
{
    const m2Manifold* manifold = &world->contacts.manifolds[pairIndex];
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    m2Transform xfA = world->bodies.transforms[bodyA];
    m2Rot qA = xfA.q;
    e->normal = (m2Vec2){qA.c * manifold->normal.x - qA.s * manifold->normal.y,
                         qA.s * manifold->normal.x + qA.c * manifold->normal.y};
    e->pointCount = manifold->pointCount;
    for (int32_t k = 0; k < manifold->pointCount && k < 2; ++k)
    {
        m2Vec2 anchor = manifold->points[k].anchorA;
        e->points[k].x = xfA.p.x + (double)(qA.c * anchor.x - qA.s * anchor.y);
        e->points[k].y = xfA.p.y + (double)(qA.s * anchor.x + qA.c * anchor.y);
    }

    if (manifold->pointCount > 0)
    {
        // Closing speed at the first point: how hard the hit landed.
        m2Vec2 lcA = world->bodies.localCenters[bodyA];
        m2Vec2 lcB = world->bodies.localCenters[bodyB];
        m2Vec2 anchor = manifold->points[0].anchorA;
        m2Vec2 rA = {qA.c * (anchor.x - lcA.x) - qA.s * (anchor.y - lcA.y),
                     qA.s * (anchor.x - lcA.x) + qA.c * (anchor.y - lcA.y)};
        m2Rot qB = world->bodies.transforms[bodyB].q;
        // The same world point measured from B's center of mass.
        m2Vec2 rB = {(float)(e->points[0].x - world->bodies.transforms[bodyB].p.x) -
                         (qB.c * lcB.x - qB.s * lcB.y),
                     (float)(e->points[0].y - world->bodies.transforms[bodyB].p.y) -
                         (qB.s * lcB.x + qB.c * lcB.y)};
        m2Vec2 vA = world->bodies.linearVelocities[bodyA];
        m2Vec2 vB = world->bodies.linearVelocities[bodyB];
        float wA = world->bodies.angularVelocities[bodyA];
        float wB = world->bodies.angularVelocities[bodyB];
        m2Vec2 velA = {vA.x - wA * rA.y, vA.y + wA * rA.x};
        m2Vec2 velB = {vB.x - wB * rB.y, vB.y + wB * rB.x};
        float vn = (velB.x - velA.x) * e->normal.x + (velB.y - velA.y) * e->normal.y;
        e->approachSpeed = vn < 0.0f ? -vn : 0.0f;
    }
}

void m2EmitBegin(m2World* world, int32_t shapeA, int32_t shapeB, int32_t pairIndex)
{
    if (world->events.beginEventCount >= world->contacts.pairCapacity)
    {
        return;
    }
    m2ContactBeginEvent* e = &world->events.beginEvents[world->events.beginEventCount++];
    memset(e, 0, sizeof(*e)); // no stack garbage in observer payloads
    e->shapeIdA = m2MakeShapeId(world, shapeA);
    e->shapeIdB = m2MakeShapeId(world, shapeB);
    e->step = world->stepCount;
    e->materialIdA = world->shapes.shapeMaterialId[shapeA];
    e->materialIdB = world->shapes.shapeMaterialId[shapeB];
    FillBeginGeometry(world, e, pairIndex, shapeA, shapeB);
}

void m2EmitSensorEnd(m2World* world, int32_t shapeA, int32_t shapeB)
{
    if (world->events.sensorEndCount < world->contacts.pairCapacity)
    {
        m2SensorEndEvent* e = &world->events.sensorEndEvents[world->events.sensorEndCount++];
        m2SensorPairIds(world, shapeA, shapeB, &e->sensorShapeId, &e->visitorShapeId);
        e->step = world->stepCount;
    }
}

void m2EmitSensorBegin(m2World* world, int32_t shapeA, int32_t shapeB)
{
    if (world->events.sensorBeginCount < world->contacts.pairCapacity)
    {
        m2SensorBeginEvent* e = &world->events.sensorBeginEvents[world->events.sensorBeginCount++];
        m2SensorPairIds(world, shapeA, shapeB, &e->sensorShapeId, &e->visitorShapeId);
        e->step = world->stepCount;
    }
}

// --- Contacts -------------------------------------------------------

m2RelativePose m2MakeRelativePose(m2Transform xfA, m2Transform xfB)
{
    float dx = (float)(xfB.p.x - xfA.p.x);
    float dy = (float)(xfB.p.y - xfA.p.y);
    m2RelativePose pose;
    pose.p = (m2Vec2){xfA.q.c * dx + xfA.q.s * dy, -xfA.q.s * dx + xfA.q.c * dy};
    m2Rot rel = {xfA.q.c * xfB.q.c + xfA.q.s * xfB.q.s, xfA.q.c * xfB.q.s - xfA.q.s * xfB.q.c};
    pose.q = m2NormalizeRotWork(rel); // every composition renormalizes
    return pose;
}

// Convert a manifold computed with swapped shape roles back into the
// canonical frame (A = lower shape index).
static m2Manifold FlipManifold(m2Manifold in, m2RelativePose poseOfBInA)
{
    m2Manifold out = in;
    for (int32_t k = 0; k < in.pointCount; ++k)
    {
        out.points[k].anchorA = in.points[k].anchorB;
        out.points[k].anchorB = in.points[k].anchorA;
    }
    m2Vec2 n = {poseOfBInA.q.c * in.normal.x - poseOfBInA.q.s * in.normal.y,
                poseOfBInA.q.s * in.normal.x + poseOfBInA.q.c * in.normal.y};
    out.normal = (m2Vec2){-n.x, -n.y};
    return out;
}

static m2RelativePose InvertPose(m2RelativePose pose)
{
    m2RelativePose inv;
    inv.q = (m2Rot){pose.q.c, -pose.q.s};
    m2Vec2 r = {inv.q.c * pose.p.x - inv.q.s * pose.p.y, inv.q.s * pose.p.x + inv.q.c * pose.p.y};
    inv.p = (m2Vec2){-r.x, -r.y};
    return inv;
}

// Chain laws, applied in the chain's own frame after the ordinary SAT
// pipeline has spoken: one-sidedness and the ghost Voronoi rejection
// run as an explicit pass over the polygon manifold rather than inside
// a separate collider, so the laws sit visible and testable in one
// place. Seam behavior is held by the crossing tests.
static void ApplyChainLaws(m2Manifold* manifold, const m2ChainSegment* chain)
{
    if (manifold->pointCount == 0)
    {
        return;
    }
    m2Vec2 p1 = chain->segment.point1;
    m2Vec2 p2 = chain->segment.point2;
    m2Vec2 e = {p2.x - p1.x, p2.y - p1.y};
    m2Vec2 rightPerp = {e.y, -e.x};

    // One-sided: solid on the right of point1 -> point2 only.
    if (manifold->normal.x * rightPerp.x + manifold->normal.y * rightPerp.y <= 0.0f)
    {
        manifold->pointCount = 0;
        return;
    }

    float ee = e.x * e.x + e.y * e.y;
    // The points kept go into an empty list, so that a dropped one leaves
    // nothing behind.
    m2Manifold found = *manifold;
    memset(manifold->points, 0, sizeof(manifold->points));
    int32_t kept = 0;
    for (int32_t k = 0; k < found.pointCount; ++k)
    {
        m2Vec2 pos = found.points[k].anchorA;
        float v = e.x * (pos.x - p1.x) + e.y * (pos.y - p1.y);
        bool drop = false;
        if (v < 0.0f)
        {
            // Behind point1: the previous edge's Voronoi region owns
            // anything out here; this segment lets go.
            m2Vec2 prevEdge = {p1.x - chain->ghost1.x, p1.y - chain->ghost1.y};
            float uPrev = prevEdge.x * (pos.x - p1.x) + prevEdge.y * (pos.y - p1.y);
            drop = uPrev <= 0.0f;
        }
        else if (v > ee)
        {
            m2Vec2 nextEdge = {chain->ghost2.x - p2.x, chain->ghost2.y - p2.y};
            float vNext = nextEdge.x * (pos.x - p2.x) + nextEdge.y * (pos.y - p2.y);
            drop = vNext > 0.0f;
        }
        if (!drop)
        {
            manifold->points[kept] = found.points[k];
            kept += 1;
        }
    }
    manifold->pointCount = kept;
}

static m2Manifold ComputeManifoldRaw(const m2ShapeGeometry* ga, const m2ShapeGeometry* gb,
                                     m2RelativePose pose);

static m2Manifold TestShapes(const m2ShapeGeometry* ga, const m2ShapeGeometry* gb,
                             m2RelativePose pose)
{
    if (gb->type == m2_chainSegmentShape && ga->type != m2_chainSegmentShape)
    {
        // Canonical: the chain plays shape A so its laws apply in its
        // own frame; the manifold flips back on the way out.
        m2Manifold m = TestShapes(gb, ga, InvertPose(pose));
        return FlipManifold(m, pose);
    }
    m2Manifold m = ComputeManifoldRaw(ga, gb, pose);
    if (ga->type == m2_chainSegmentShape)
    {
        ApplyChainLaws(&m, &ga->chainSegment);
    }
    return m;
}

m2Manifold m2ComputeManifold(const m2ShapeGeometry* ga, const m2ShapeGeometry* gb,
                             m2RelativePose pose)
{
    m2Manifold m = TestShapes(ga, gb, pose);
    if (m.pointCount == 0)
    {
        // No point, no normal: a pair that does not touch leaves nothing.
        memset(&m, 0, sizeof(m));
    }
    return m;
}

static m2Manifold ComputeManifoldRaw(const m2ShapeGeometry* ga, const m2ShapeGeometry* gb,
                                     m2RelativePose pose)
{

    if (ga->type == m2_circleShape && gb->type == m2_circleShape)
    {
        return m2CollideCircles(&ga->circle, &gb->circle, pose);
    }
    if (ga->type == m2_polygonShape && gb->type == m2_circleShape)
    {
        return m2CollidePolygonAndCircle(&ga->polygon, &gb->circle, pose);
    }
    if (ga->type == m2_circleShape && gb->type == m2_polygonShape)
    {
        m2Manifold m = m2CollidePolygonAndCircle(&gb->polygon, &ga->circle, InvertPose(pose));
        return FlipManifold(m, pose);
    }

    // Capsules and segments become 2-vertex rounded polygons; every
    // remaining combination goes through the SAT+clip kernel.
    m2Polygon proxyA;
    m2Polygon proxyB;
    const m2Polygon* pa = NULL;
    const m2Polygon* pb = NULL;
    if (ga->type == m2_polygonShape)
    {
        pa = &ga->polygon;
    }
    else if (ga->type == m2_capsuleShape)
    {
        proxyA = m2MakeSegmentProxy(ga->capsule.point1, ga->capsule.point2, ga->capsule.radius);
        pa = &proxyA;
    }
    else if (ga->type == m2_segmentShape)
    {
        proxyA = m2MakeSegmentProxy(ga->segment.point1, ga->segment.point2, 0.0f);
        pa = &proxyA;
    }
    else if (ga->type == m2_chainSegmentShape)
    {
        proxyA = m2MakeSegmentProxy(ga->chainSegment.segment.point1,
                                    ga->chainSegment.segment.point2, 0.0f);
        pa = &proxyA;
    }
    if (gb->type == m2_polygonShape)
    {
        pb = &gb->polygon;
    }
    else if (gb->type == m2_capsuleShape)
    {
        proxyB = m2MakeSegmentProxy(gb->capsule.point1, gb->capsule.point2, gb->capsule.radius);
        pb = &proxyB;
    }
    else if (gb->type == m2_segmentShape)
    {
        proxyB = m2MakeSegmentProxy(gb->segment.point1, gb->segment.point2, 0.0f);
        pb = &proxyB;
    }
    else if (gb->type == m2_chainSegmentShape)
    {
        proxyB = m2MakeSegmentProxy(gb->chainSegment.segment.point1,
                                    gb->chainSegment.segment.point2, 0.0f);
        pb = &proxyB;
    }

    if (pa != NULL && gb->type == m2_circleShape)
    {
        return m2CollidePolygonAndCircle(pa, &gb->circle, pose);
    }
    if (ga->type == m2_circleShape && pb != NULL)
    {
        m2Manifold m = m2CollidePolygonAndCircle(pb, &ga->circle, InvertPose(pose));
        return FlipManifold(m, pose);
    }
    M2_ASSERT(pa != NULL && pb != NULL);
    return m2CollidePolygons(pa, pb, pose);
}

// Puts the last step's contacts aside, for m2UpdateContacts to carry over:
// it writes a contact for every pair of the new list, so the two sets of
// arrays only change places. The pair update still reads the old keys.
void m2StashContacts(m2World* world, int32_t first)
{
    m2Contacts* c = &world->contacts;
    int32_t count = c->oldPairCount;
    if (first < count / 2)
    {
        // The arrays change places, and only what stays is copied.
        m2Manifold* manifolds = c->manifolds;
        c->manifolds = c->manifoldScratch;
        c->manifoldScratch = manifolds;
        m2KeptContact* kept = c->keptContacts;
        c->keptContacts = c->keptScratch;
        c->keptScratch = kept;
        memcpy(c->manifolds, c->manifoldScratch, (size_t)first * sizeof(m2Manifold));
        memcpy(c->keptContacts, c->keptScratch, (size_t)first * sizeof(m2KeptContact));
        return;
    }
    size_t moved = (size_t)(count - first);
    memcpy(c->manifoldScratch + first, c->manifolds + first, moved * sizeof(m2Manifold));
    memcpy(c->keptScratch + first, c->keptContacts + first, moved * sizeof(m2KeptContact));
}

typedef struct m2UpdateContactsCtx
{
    m2World* world;
    float dt;
} m2UpdateContactsCtx;

// A frozen end: not moved since the last step, and static or asleep for
// two step ends, so its transform and geometry are those its manifolds
// were computed from. A kinematic end never freezes (its velocity can
// change without stepping). A host moves a static shape without waking
// the sleepers it does not touch, so a moved shape thaws its pairs, and one
// whose dropped pairs were looked for the new ones.
M2_NODISCARD static bool ShapeIsFrozen(const m2World* world, int32_t shape)
{
    int32_t body = world->shapes.shapeBody[shape];
    return world->broadphase.inMoved[shape] == 0 && world->contacts.lookedFor[shape] == 0 &&
           (world->bodies.types[body] == (uint8_t)m2_staticBody ||
            (world->bodies.types[body] == (uint8_t)m2_dynamicBody &&
             world->bodies.asleep[body] != 0 && world->bodies.sleepStreak[body] >= 2));
}

// The first of the stashed pairs whose key is not below this one.
static int32_t FirstOldPair(const m2World* world, uint64_t key)
{
    int32_t first = world->contacts.firstChanged;
    int32_t last = world->contacts.oldPairCount;
    while (first < last)
    {
        int32_t mid = first + (last - first) / 2;
        if (world->contacts.oldPairScratch[mid] < key)
        {
            first = mid + 1;
        }
        else
        {
            last = mid;
        }
    }
    return first;
}

// Carries the warm start over to the points of the same features.
static void InheritImpulses(m2Manifold* fresh, const m2Manifold* previous)
{
    fresh->rollingImpulse = fresh->pointCount > 0 ? previous->rollingImpulse : 0.0f;
    for (int32_t k = 0; k < fresh->pointCount; ++k)
    {
        for (int32_t o = 0; o < previous->pointCount; ++o)
        {
            if (previous->points[o].id == fresh->points[k].id)
            {
                fresh->points[k].normalImpulse = previous->points[o].normalImpulse;
                fresh->points[k].tangentImpulse = previous->points[o].tangentImpulse;
                fresh->points[k].flags |= 1; // persisted
                break;
            }
        }
    }
}

#ifndef NDEBUG
// Whether two shapes' contact test finds no point, and each
// one's reach box lies around it.
M2_NODISCARD static bool TestFindsNothing(const m2World* world, int32_t shapeA, int32_t shapeB)
{
    m2Transform xfA = world->bodies.transforms[world->shapes.shapeBody[shapeA]];
    m2Transform xfB = world->bodies.transforms[world->shapes.shapeBody[shapeB]];
    if (!m2ValidReach((float)(xfB.p.x - xfA.p.x)) || !m2ValidReach((float)(xfB.p.y - xfA.p.y)))
    {
        return true; // farther than any two shapes reach, and maybe than a float
    }
    const m2ShapeGeometry* a = &world->shapes.shapeGeometry[shapeA];
    const m2ShapeGeometry* b = &world->shapes.shapeGeometry[shapeB];
    m2Manifold found = m2ComputeManifold(a, b, m2MakeRelativePose(xfA, xfB));
    return found.pointCount == 0 &&
           m2Aabb_Contains(world->broadphase.reachBoxes[shapeA], m2ComputeShapeAabb(a, xfA)) &&
           m2Aabb_Contains(world->broadphase.reachBoxes[shapeB], m2ComputeShapeAabb(b, xfB));
}
#endif

// Whether pair i's shapes are too far apart to touch, which the contact test
// would find too; the pair then gets an empty contact. Not to be asked while
// a kept contact, which measures by itself, may go on.
M2_NODISCARD static inline bool TooFarApart(m2World* world, int32_t i)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    if (m2Aabb_Overlaps(world->broadphase.reachBoxes[shapeA], world->broadphase.reachBoxes[shapeB]))
    {
        return false;
    }
#ifndef NDEBUG
    M2_ASSERT(TestFindsNothing(world, shapeA, shapeB));
#endif
    // An empty contact is zeros already, its normal too: m2ComputeManifold makes it so.
    // Only one that ends is written.
    static const m2Manifold none = {0};
    // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
    M2_ASSERT(world->contacts.manifolds[i].pointCount != 0 ||
              memcmp(&world->contacts.manifolds[i], &none, sizeof(none)) == 0);
    if (world->contacts.manifolds[i].pointCount != 0)
    {
        memset(&world->contacts.manifolds[i], 0, sizeof(m2Manifold));
        memset(&world->contacts.keptContacts[i], 0, sizeof(m2KeptContact));
    }
    return true;
}

// How fast a contact's point closes: the speed of A's point toward B's along the
// normal, in the world.
static float PointCloses(const m2World* world, int32_t bodyA, int32_t bodyB, m2Vec2 normal,
                         const m2ManifoldPoint* point)
{
    const m2Bodies* b = &world->bodies;
    m2Vec2 lcA = b->localCenters[bodyA];
    m2Vec2 lcB = b->localCenters[bodyB];
    m2Vec2 armA = {point->anchorA.x - lcA.x, point->anchorA.y - lcA.y};
    m2Vec2 armB = {point->anchorB.x - lcB.x, point->anchorB.y - lcB.y};
    armA = m2RotateVec2(b->transforms[bodyA].q, armA);
    armB = m2RotateVec2(b->transforms[bodyB].q, armB);
    float wA = b->angularVelocities[bodyA];
    float wB = b->angularVelocities[bodyB];
    m2Vec2 vA = b->linearVelocities[bodyA];
    m2Vec2 vB = b->linearVelocities[bodyB];
    float x = (vA.x - wA * armA.y) - (vB.x - wB * armB.y);
    float y = (vA.y + wA * armA.x) - (vB.y + wB * armB.x);
    return x * normal.x + y * normal.y;
}

// Empties a contact that a one-way shape does not make: one that pushes to another
// side, or one that begins with a point deeper than the margin a step ago, as fast as
// the bodies close. `before` is the pair's contact of the last step.
static void ApplyOneWay(const m2World* world, int32_t shapeA, int32_t shapeB, float dt,
                        const m2Manifold* before, m2Manifold* fresh)
{
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    m2Rot qA = world->bodies.transforms[bodyA].q;
    m2Rot qB = world->bodies.transforms[bodyB].q;
    m2Vec2 normal = m2RotateVec2(qA, fresh->normal);
    bool holds = m2OneWayPairFaces(world, shapeA, qA, shapeB, qB, normal);
    float most = m2OneWayDepth(world, shapeA, shapeB);
    for (int32_t k = 0; holds && before->pointCount == 0 && k < fresh->pointCount; ++k)
    {
        const m2ManifoldPoint* p = &fresh->points[k];
        float came = dt * m2MaxF(PointCloses(world, bodyA, bodyB, normal, p), 0.0f);
        holds = p->separation + came >= most;
    }
    if (!holds)
    {
        memset(fresh, 0, sizeof(*fresh));
    }
}

// Brings pair i's contact up to date from the last step's, which is in its
// place; a new pair's is empty.
static void UpdateContact(m2World* world, int32_t i, float dt)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    // NOLINTNEXTLINE(clang-analyzer-core.NullDereference): allocated at creation
    m2Manifold* manifold = &world->contacts.manifolds[i];
    m2KeptContact* kept = &world->contacts.keptContacts[i];
    world->contacts.unchangedPairs[i] = 0;
    m2Keeping keeping = m2_keepNothing;
    if (m2IsKept(kept))
    {
        keeping = m2ContactGoesOn(world, shapeA, shapeB, kept, manifold);
        if (keeping == m2_keepContact)
        {
            m2MarkUnchanged(world, i, shapeA, shapeB);
            return;
        }
    }
    if (TooFarApart(world, i))
    {
        return;
    }
    m2RelativePose pose =
        m2MakeRelativePose(world->bodies.transforms[world->shapes.shapeBody[shapeA]],
                           world->bodies.transforms[world->shapes.shapeBody[shapeB]]);
    m2Manifold fresh = m2ComputeManifold(&world->shapes.shapeGeometry[shapeA],
                                         &world->shapes.shapeGeometry[shapeB], pose);
    if (world->shapes.mayBeOneWay && fresh.pointCount > 0 &&
        (m2IsOneWay(world, shapeA) || m2IsOneWay(world, shapeB)))
    {
        ApplyOneWay(world, shapeA, shapeB, dt, manifold, &fresh);
    }
    if (keeping == m2_keepArms && m2RenewNormal(world, shapeA, shapeB, &fresh, kept, manifold))
    {
        return;
    }
    InheritImpulses(&fresh, manifold);
    *manifold = fresh;
    *kept = m2KeepContact(world, shapeA, shapeB, manifold);
}

// Notes whether pair i, at a place in the list, began or ended its touch. A solid
// pair's flag says whether its contact had a point after the last step.
static void NoteTouch(m2World* world, int32_t place, int32_t i)
{
    uint8_t touches = world->contacts.manifolds[i].pointCount > 0 ? 1 : 0;
    world->contacts.touchChanges[place] = touches ^ world->contacts.pairTouching[i];
}

// Lets the group's contacts go on, those that do not one by one, and
// empties it. A contact that goes on keeps its points, so its touch does not change.
static void FinishKept(m2World* world, m2KeptGroup* group, const int32_t* places, float dt)
{
    bool done[M2_KEPT_LANES] = {false};
    if (group->count > 0)
    {
        m2KeptGroupGoesOn(world, group, done);
    }
    for (int32_t k = 0; k < group->count; ++k)
    {
        if (!done[k])
        {
            UpdateContact(world, group->pairs[k], dt);
            NoteTouch(world, places[k], group->pairs[k]);
        }
    }
    group->count = 0;
}

// Whether a pair that did not touch is too far apart to touch now either. Its contact is
// empty then and stays so, and is not even read: most pairs of a world in motion are
// such. Not for a sensor's pair, whose flag says nothing of its contact.
M2_NODISCARD static bool StaysApart(const m2World* world, int32_t i)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    if (world->shapes.shapeSensor[shapeA] != 0 || world->shapes.shapeSensor[shapeB] != 0 ||
        m2Aabb_Overlaps(world->broadphase.reachBoxes[shapeA], world->broadphase.reachBoxes[shapeB]))
    {
        return false;
    }
    M2_ASSERT(world->contacts.manifolds[i].pointCount == 0);
    M2_ASSERT(!m2IsKept(&world->contacts.keptContacts[i]));
#ifndef NDEBUG
    M2_ASSERT(TestFindsNothing(world, shapeA, shapeB));
#endif
    return true;
}

// Each pair writes only its own contact, so the range splits freely across
// workers without touching the arithmetic.
static void UpdateContactsRange(int32_t begin, int32_t end, void* userCtx)
{
    m2World* world = ((m2UpdateContactsCtx*)userCtx)->world;
    float dt = ((m2UpdateContactsCtx*)userCtx)->dt;
    m2KeptGroup group;
    group.count = 0;
    int32_t places[M2_KEPT_LANES] = {0};
    memset(world->contacts.touchChanges + begin, 0, (size_t)(end - begin));
    for (int32_t k = begin; k < end; ++k)
    {
        int32_t i = world->contacts.busyPairs[k];
        if (world->contacts.pairTouching[i] == 0 && StaysApart(world, i))
        {
            continue;
        }
        if (m2IsKept(&world->contacts.keptContacts[i]))
        {
            group.pairs[group.count] = i;
            places[group.count] = k;
            group.count += 1;
            if (group.count == M2_KEPT_LANES)
            {
                FinishKept(world, &group, places, dt);
            }
            continue;
        }
        if (!TooFarApart(world, i))
        {
            UpdateContact(world, i, dt);
        }
        NoteTouch(world, k, i);
    }
    FinishKept(world, &group, places, dt);
}

// Brings the contacts of the pairs [begin, end) past the first changed one to
// their new places, as many in a row at once as stay neighbors. Both lists are
// sorted by key. A new pair starts with an empty contact.
static void CarryContactsRange(int32_t begin, int32_t end, void* userCtx)
{
    m2World* world = ((m2UpdateContactsCtx*)userCtx)->world;
    m2Contacts* c = &world->contacts;
    const uint64_t* keys = c->pairKeys;
    const uint64_t* old = c->oldPairScratch;
    int32_t oldCount = c->oldPairCount;
    int32_t i = begin + c->firstChanged;
    int32_t last = end + c->firstChanged;
    int32_t from = begin < end ? FirstOldPair(world, keys[i]) : 0;
    while (i < last)
    {
        while (from < oldCount && old[from] < keys[i])
        {
            from += 1;
        }
        int32_t run = 0;
        while (i + run < last && from + run < oldCount && keys[i + run] == old[from + run])
        {
            run += 1;
        }
        if (run == 0)
        {
            memset(&c->manifolds[i], 0, sizeof(m2Manifold));
            memset(&c->keptContacts[i], 0, sizeof(m2KeptContact));
            i += 1;
            continue;
        }
        memcpy(&c->manifolds[i], &c->manifoldScratch[from], (size_t)run * sizeof(m2Manifold));
        memcpy(&c->keptContacts[i], &c->keptScratch[from], (size_t)run * sizeof(m2KeptContact));
        i += run;
        from += run;
    }
}

// A frozen pair: its contact is exactly what m2ComputeManifold would return, or empty
// where a one-way shape does not hold it, so nothing reads or writes it until an end
// thaws.
M2_NODISCARD static bool PairIsFrozen(const m2World* world, int32_t i)
{
    return ShapeIsFrozen(world, (int32_t)(world->contacts.pairKeys[i] >> 32)) &&
           ShapeIsFrozen(world, (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu));
}

// Had it been tested once more, a contact that froze since the last step would
// have matched every id against itself and set the persisted bit.
void m2SettleContacts(m2World* world)
{
    m2Contacts* c = &world->contacts;
    if (m2CountSleepers(world) == 0)
    {
        return; // two static shapes make no pair
    }
    bool known = c->busyCount >= 0;
    int32_t count = known ? c->busyCount : c->pairCount;
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t i = known ? c->busyPairs[k] : k;
        if (PairIsFrozen(world, i))
        {
            for (int32_t p = 0; p < c->manifolds[i].pointCount; ++p)
            {
                c->manifolds[i].points[p].flags |= 1;
            }
        }
    }
}

#ifndef NDEBUG
// Whether a frozen pair's contact is the one its shapes give.
M2_NODISCARD static bool FrozenHolds(const m2World* world, int32_t i)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    m2Transform xfA = world->bodies.transforms[world->shapes.shapeBody[shapeA]];
    m2Transform xfB = world->bodies.transforms[world->shapes.shapeBody[shapeB]];
    const m2Manifold* held = &world->contacts.manifolds[i];
    if (!m2Aabb_Overlaps(world->broadphase.reachBoxes[shapeA],
                         world->broadphase.reachBoxes[shapeB]))
    {
        return held->pointCount == 0;
    }
    m2Manifold found =
        m2ComputeManifold(&world->shapes.shapeGeometry[shapeA],
                          &world->shapes.shapeGeometry[shapeB], m2MakeRelativePose(xfA, xfB));
    if (held->pointCount == 0 && (m2IsOneWay(world, shapeA) || m2IsOneWay(world, shapeB)))
    {
        return true; // it does not hold what is there
    }
    bool same = held->pointCount == found.pointCount;
    for (int32_t k = 0; same && k < found.pointCount; ++k)
    {
        same = held->points[k].id == found.points[k].id &&
               held->points[k].separation == found.points[k].separation;
    }
    return same;
}
#endif

// Marks in solver.islandDisturbed, free until the islands are built, the bodies
// that stand: static, or asleep for two step ends, and no shape moved or looked for a pair.
static const uint8_t* MarkStanding(m2World* world)
{
    const uint8_t* types = world->bodies.types;
    const uint8_t* asleep = world->bodies.asleep;
    const uint8_t* streaks = world->bodies.sleepStreak;
    uint8_t* stands = world->solver.islandDisturbed;
    int32_t slots = world->bodies.maxBodyIndex;
    // One expression a body, so that the compiler does many at once.
    for (int32_t i = 0; i < slots; ++i)
    {
        bool sleeps = (types[i] == (uint8_t)m2_dynamicBody) & (asleep[i] != 0) & (streaks[i] >= 2);
        stands[i] = (uint8_t)((types[i] == (uint8_t)m2_staticBody) | sleeps);
    }
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        stands[world->shapes.shapeBody[world->broadphase.moved[m]]] = 0;
    }
    int32_t shapes = world->contacts.lookedCount > 0 ? world->shapes.maxShapeIndex : 0;
    for (int32_t s = 0; s < shapes; ++s)
    {
        stands[world->shapes.shapeBody[s]] &= (uint8_t)(world->contacts.lookedFor[s] == 0);
    }
    return stands;
}

// Lists the pairs that are not frozen. A pair counts as frozen when both of its
// bodies stand, so another shape of a moved one's body may thaw more than it must:
// to test a frozen pair again changes nothing.
static void ListBusyPairs(m2World* world)
{
    m2Contacts* c = &world->contacts;
    int32_t pairCount = c->pairCount;
    int32_t* busy = c->busyPairs;
    if (m2CountSleepers(world) == 0)
    {
        for (int32_t i = 0; i < pairCount; ++i)
        {
            busy[i] = i;
        }
        c->busyCount = pairCount;
        return;
    }
    const uint8_t* stands = MarkStanding(world);
    const int32_t* bodies = world->shapes.shapeBody;
    const uint64_t* keys = c->pairKeys;
    int32_t count = 0;
    for (int32_t i = 0; i < pairCount; ++i)
    {
        uint64_t key = keys[i];
        int32_t frozen = stands[bodies[key >> 32]] & stands[bodies[(uint32_t)key]];
#ifndef NDEBUG
        M2_ASSERT(frozen == 0 || FrozenHolds(world, i));
#endif
        busy[count] = i;
        count += frozen ^ 1;
    }
    c->busyCount = count;
}

void m2ListWokenPairs(m2World* world)
{
    m2Contacts* c = &world->contacts;
    int32_t* before = world->solver.colorOrder; // no pair has a color yet
    int32_t beforeCount = c->busyCount;
    memcpy(before, c->busyPairs, (size_t)beforeCount * sizeof(int32_t));
    int32_t count = 0;
    int32_t k = 0;
    for (int32_t i = 0; i < c->pairCount; ++i)
    {
        bool was = k < beforeCount && before[k] == i;
        k += was ? 1 : 0;
        int32_t a = world->shapes.shapeBody[(int32_t)(c->pairKeys[i] >> 32)];
        int32_t b = world->shapes.shapeBody[(int32_t)(c->pairKeys[i] & 0xFFFFFFFFu)];
        if (was || m2IsAwakeDynamic(world, a) || m2IsAwakeDynamic(world, b))
        {
            c->busyPairs[count] = i;
            count += 1;
            c->unchangedPairs[i] = was ? c->unchangedPairs[i] : 0; // it had no rows
        }
    }
    c->busyCount = count;
}

void m2UpdateContacts(m2World* world, float dt)
{
    m2UpdateContactsCtx ctx = {world, dt};
    m2RunParallel(world, CarryContactsRange, &ctx,
                  world->contacts.pairCount - world->contacts.firstChanged, 64);
    ListBusyPairs(world);
    m2RunParallel(world, UpdateContactsRange, &ctx, world->contacts.busyCount, 16);
    memset(world->contacts.changedBodies, 0, (size_t)world->bodies.maxBodyIndex);
}

static M2_NOINLINE m2ContactEvents WorldGetContactEventsWorker(const m2World* world)
{
    m2ContactEvents events = {NULL, NULL, 0, 0};
    if (world == NULL)
    {
        return events;
    }
    events.beginEvents = world->events.beginEvents;
    events.beginCount = world->events.beginEventCount;
    events.endEvents = world->events.endEvents;
    events.endCount = world->events.endEventCount;
    return events;
}

m2ContactEvents m2World_GetContactEvents(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2ContactEvents result = WorldGetContactEventsWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE m2SensorEvents WorldGetSensorEventsWorker(const m2World* world)
{
    m2SensorEvents events = {NULL, NULL, 0, 0};
    if (world == NULL)
    {
        return events;
    }
    events.beginEvents = world->events.sensorBeginEvents;
    events.beginCount = world->events.sensorBeginCount;
    events.endEvents = world->events.sensorEndEvents;
    events.endCount = world->events.sensorEndCount;
    return events;
}

m2SensorEvents m2World_GetSensorEvents(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2SensorEvents result = WorldGetSensorEventsWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE m2JointEvents WorldGetJointEventsWorker(const m2World* world)
{
    m2JointEvents events = {NULL, 0};
    if (world == NULL)
    {
        return events;
    }
    events.breakEvents = world->events.jointBreakEvents;
    events.breakCount = world->events.jointBreakEventCount;
    return events;
}

m2JointEvents m2World_GetJointEvents(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2JointEvents result = WorldGetJointEventsWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE int32_t ShapeGetSensorOverlapsWorker(const m2World* world,
                                                        m2ShapeId sensorShapeId,
                                                        m2ShapeId* overlaps, int32_t capacity)
{
    if (world == NULL || !m2ListOutputValid(overlaps, capacity))
    {
        return m2RefuseList(world, overlaps, capacity, sizeof(*overlaps));
    }
    // A stale id and a solid shape, the wrong kind, are refused alike.
    int32_t sensor = (int32_t)sensorShapeId.index1 - 1;
    if (sensor < 0 || sensor >= world->shapes.shapeCapacity ||
        world->shapes.shapeAlive[sensor] == 0 ||
        world->shapes.shapeGenerations[sensor] != sensorShapeId.generation ||
        world->shapes.shapeSensor[sensor] == 0)
    {
        return m2RefuseList(world, overlaps, capacity, sizeof(*overlaps));
    }
    int32_t total = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        if (world->contacts.pairTouching[i] == 0)
        {
            continue;
        }
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        if (a != sensor && b != sensor)
        {
            continue;
        }
        if (overlaps != NULL && total < capacity)
        {
            overlaps[total] = m2MakeShapeId(world, a == sensor ? b : a);
        }
        total += 1;
    }
    return total;
}

int32_t m2Shape_GetSensorOverlaps(const m2World* world, m2ShapeId sensorShapeId,
                                  m2ShapeId* overlapsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = ShapeGetSensorOverlapsWorker(world, sensorShapeId, overlapsOut, capacity);
    m2FloatEnvLeave(env);
    return result;
}

// Writes the public view of touching pair i: its shapes, the world
// normal, and each live point's separation and impulses.
static void FillContactData(const m2World* world, int32_t i, m2ContactData* out)
{
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    const m2Manifold* manifold = &world->contacts.manifolds[i];
    out->shapeIdA = m2MakeShapeId(world, shapeA);
    out->shapeIdB = m2MakeShapeId(world, shapeB);
    out->materialIdA = world->shapes.shapeMaterialId[shapeA];
    out->materialIdB = world->shapes.shapeMaterialId[shapeB];
    out->normal = m2ContactNormal(world, i);
    out->pointCount = manifold->pointCount;
    for (int32_t k = 0; k < 2; ++k)
    {
        bool live = k < manifold->pointCount;
        out->separations[k] = live ? manifold->points[k].separation : 0.0f;
        out->normalImpulses[k] = live ? manifold->points[k].normalImpulse : 0.0f;
        out->tangentImpulses[k] = live ? manifold->points[k].tangentImpulse : 0.0f;
    }
}

static M2_NOINLINE int32_t WorldGetContactDataWorker(const m2World* world, m2ContactData* data,
                                                     int32_t capacity)
{
    if (world == NULL || !m2ListOutputValid(data, capacity))
    {
        return m2RefuseList(world, data, capacity, sizeof(*data));
    }
    int32_t total = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        if (world->contacts.pairTouching[i] == 0)
        {
            continue;
        }
        {
            int32_t sa = (int32_t)(world->contacts.pairKeys[i] >> 32);
            int32_t sb = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
            if (world->shapes.shapeSensor[sa] != 0 || world->shapes.shapeSensor[sb] != 0)
            {
                continue; // sensors carry no physical contact
            }
        }
        if (data != NULL && total < capacity)
        {
            FillContactData(world, i, data + total);
        }
        total += 1;
    }
    return total;
}

int32_t m2World_GetContactData(const m2World* world, m2ContactData* dataOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldGetContactDataWorker(world, dataOut, capacity);
    m2FloatEnvLeave(env);
    return result;
}
