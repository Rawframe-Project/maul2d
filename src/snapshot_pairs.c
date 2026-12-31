// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The pair part of an incoming snapshot's structural check
// (snapshot_check.c): the moved list, the pairs, the manifolds of frozen
// pairs and the end events queued for the next step. Like the rest of the check, it reads the bytes
// in place and bounds every index it reads.

#include "snapshot_pairs.h"

#include "contact.h"
#include "geometry.h"
#include "kept_contact.h"
#include "pair_search.h"
#include "snapshot_read.h"
#include "sort.h"
#include "state_block.h"

#include "maul2d/base.h"

#include <stddef.h>
#include <string.h>

// The moved list holds distinct shapes, and the flags mark exactly them.
M2_NODISCARD static bool CheckMoved(m2World* world, const m2StateBlock* in)
{
    m2StateColumn moved = M2_IN(broadphase.moved);
    m2StateColumn inMoved = M2_IN(broadphase.inMoved);
    int32_t count = InlineI32(world, in, &world->broadphase.movedCount);
    int32_t shapes = Held(in, m2_extent_shape);
    M2_ASSERT(count == Held(in, m2_extent_moved)); // m2StateOpen checked it
    uint8_t* marks = world->restoreMarks;
    memset(marks, 0, (size_t)shapes);
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t s = ReadI32(moved, k);
        if (!InPool(s, shapes) || marks[s] != 0 || ReadU8(inMoved, s) == 0)
        {
            return false;
        }
        marks[s] = 1;
    }
    int32_t flagged = 0;
    for (int32_t s = 0; s < shapes; ++s)
    {
        flagged += ReadU8(inMoved, s) != 0 ? 1 : 0;
    }
    return flagged == count;
}

// What the pair checks ask of a shape, worked out once a shape and kept in
// restoreMarks, since a crowded shape is in many pairs.
enum
{
    SHAPE_PROXIED = 1, // live, and in the broadphase
    SHAPE_MOVED = 2,
    SHAPE_FROZEN = 4,
    SHAPE_SENSOR = 8,
    SHAPE_APART = 16, // on a body a joint without connected collision holds
    SHAPE_POLYGON = 32
};

// A frozen end, as the step's contact update reads one, is a shape not
// moved since the last step whose body is static or asleep for two step
// ends. A live shape's body is live and in range: CheckShapeLists ran
// first.
static void MarkShapes(m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(shapes.shapeAlive);
    m2StateColumn proxyIds = M2_IN(broadphase.proxyIds);
    m2StateColumn inMoved = M2_IN(broadphase.inMoved);
    m2StateColumn sensors = M2_IN(shapes.shapeSensor);
    m2StateColumn shapeBody = M2_IN(shapes.shapeBody);
    m2StateColumn types = M2_IN(bodies.types);
    m2StateColumn asleep = M2_IN(bodies.asleep);
    m2StateColumn sleepStreak = M2_IN(bodies.sleepStreak);
    m2StateColumn geometries = M2_IN(shapes.shapeGeometry);
    for (int32_t s = 0; s < Held(in, m2_extent_shape); ++s)
    {
        uint8_t mark = 0;
        if (ReadU8(alive, s) != 0)
        {
            int32_t body = ReadI32(shapeBody, s);
            uint8_t type = ReadU8(types, body);
            bool moved = ReadU8(inMoved, s) != 0;
            int32_t geometry; // its type, the first field
            memcpy(&geometry, m2StateCell(geometries, s, sizeof(m2ShapeGeometry)),
                   sizeof(geometry));
            bool frozen = !moved && (type == (uint8_t)m2_staticBody ||
                                     (type == (uint8_t)m2_dynamicBody &&
                                      ReadU8(asleep, body) != 0 && ReadU8(sleepStreak, body) >= 2));
            mark = (uint8_t)((ReadI32(proxyIds, s) != M2_NULL_NODE ? SHAPE_PROXIED : 0) |
                             (moved ? SHAPE_MOVED : 0) | (frozen ? SHAPE_FROZEN : 0) |
                             (ReadU8(sensors, s) != 0 ? SHAPE_SENSOR : 0) |
                             (geometry == (int32_t)m2_polygonShape ? SHAPE_POLYGON : 0));
        }
        world->restoreMarks[s] = mark;
    }
}

// Marks the shapes of one body, whose list CheckShapeLists has walked. The
// list is marked whole or not at all, so its first shape says which.
static void MarkApart(m2World* world, m2StateColumn heads, m2StateColumn nexts, int32_t body)
{
    int32_t s = ReadI32(heads, body);
    if (s != -1 && (world->restoreMarks[s] & SHAPE_APART) != 0)
    {
        return;
    }
    for (; s != -1; s = ReadI32(nexts, s))
    {
        world->restoreMarks[s] |= SHAPE_APART;
    }
}

// Pairs are in strictly increasing key order, and each joins two live
// shapes of different bodies, both in the broadphase.
M2_NODISCARD static bool CheckPairs(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn keys = M2_IN(contacts.pairKeys);
    m2StateColumn touching = M2_IN(contacts.pairTouching);
    m2StateColumn shapeBody = M2_IN(shapes.shapeBody);
    const uint8_t* marks = world->restoreMarks; // MarkShapes ran first
    int32_t shapes = Held(in, m2_extent_shape);
    int32_t count = InlineI32(world, in, &world->contacts.pairCount);
    M2_ASSERT(count == Held(in, m2_extent_pair)); // m2StateOpen checked it
    uint64_t previous = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        uint64_t key = ReadU64(keys, i);
        int32_t a = (int32_t)(key >> 32);
        int32_t b = (int32_t)(key & 0xFFFFFFFFu);
        if (a < 0 || b >= shapes || (i > 0 && key <= previous) || a >= b ||
            ReadU8(touching, i) > 1 || (marks[a] & marks[b] & SHAPE_PROXIED) == 0 ||
            ReadI32(shapeBody, a) == ReadI32(shapeBody, b))
        {
            return false;
        }
        previous = key;
    }
    return true;
}

// One shape as the pair rules read it, from the incoming bytes.
typedef struct IncomingFilters
{
    m2StateColumn categories; // uint64 per shape
    m2StateColumn masks;      // uint64 per shape
    m2StateColumn groups;     // int32 per shape
    m2StateColumn sensors;
    m2StateColumn geometries;
    m2StateColumn shapeBody;
    m2StateColumn bodyTypes;
} IncomingFilters;

// The shape is live, so its body is live and in range: CheckPairs and
// CheckShapeLists ran first.
static m2PairSide IncomingSide(const IncomingFilters* f, int32_t shape)
{
    int32_t type;
    memcpy(&type,
           m2StateCell(f->geometries, shape, sizeof(m2ShapeGeometry)) +
               offsetof(m2ShapeGeometry, type),
           sizeof(type));
    int32_t body = ReadI32(f->shapeBody, shape);
    m2PairSide side = {ReadU64(f->categories, shape),  ReadU64(f->masks, shape),
                       ReadI32(f->groups, shape),      type,
                       ReadU8(f->sensors, shape) != 0, ReadU8(f->bodyTypes, body)};
    return side;
}

static uint64_t BodyPairKey(int32_t a, int32_t b)
{
    return a < b ? ((uint64_t)(uint32_t)a << 32) | (uint32_t)b
                 : ((uint64_t)(uint32_t)b << 32) | (uint32_t)a;
}

// Whether `key`, two bodies, is among the `count` sorted keys.
M2_NODISCARD static bool HasKey(const uint64_t* keys, int32_t count, uint64_t key)
{
    int32_t lo = 0;
    int32_t hi = count - 1;
    while (lo <= hi)
    {
        int32_t mid = lo + (hi - lo) / 2;
        if (keys[mid] == key)
        {
            return true;
        }
        if (keys[mid] < key)
        {
            lo = mid + 1;
        }
        else
        {
            hi = mid - 1;
        }
    }
    return false;
}

// The pairs the next step keeps, those with no moved shape, are pairs the
// broadphase would make: their kinds, their bodies' types and their
// filters let them pair, and no joint without connected collision joins
// their bodies. A host call that changes any of these between steps marks
// the shapes moved, and the step drops their pairs before it reads one.
// The bodies of the kept pairs a joint could forbid go into pairScratch,
// sorted, for the joints to look up.
M2_NODISCARD static bool CheckKeptPairs(m2World* world, const m2StateBlock* in)
{
    const IncomingFilters filters = {M2_IN(shapes.shapeCategory), M2_IN(shapes.shapeMask),
                                     M2_IN(shapes.shapeGroup),    M2_IN(shapes.shapeSensor),
                                     M2_IN(shapes.shapeGeometry), M2_IN(shapes.shapeBody),
                                     M2_IN(bodies.types)};
    m2StateColumn keys = M2_IN(contacts.pairKeys);
    m2StateColumn jointAlive = M2_IN(joints.jointAlive);
    m2StateColumn collide = M2_IN(joints.jointCollide);
    m2StateColumn bodyA = M2_IN(joints.jointBodyA);
    m2StateColumn bodyB = M2_IN(joints.jointBodyB);
    m2StateColumn heads = M2_IN(bodies.bodyShapeHead);
    m2StateColumn nexts = M2_IN(shapes.shapeNext);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if (ReadU8(jointAlive, j) != 0 && ReadU8(collide, j) == 0)
        {
            MarkApart(world, heads, nexts, ReadI32(bodyA, j));
            MarkApart(world, heads, nexts, ReadI32(bodyB, j));
        }
    }
    const uint8_t* marks = world->restoreMarks;
    int32_t count = InlineI32(world, in, &world->contacts.pairCount);
    uint64_t* bodyPairs = world->contacts.pairScratch;
    int32_t kept = 0;
    int32_t sideShape = -1; // the shape sideA is of
    m2PairSide sideA;
    memset(&sideA, 0, sizeof(sideA));
    for (int32_t i = 0; i < count; ++i)
    {
        uint64_t key = ReadU64(keys, i);
        int32_t a = (int32_t)(key >> 32);
        int32_t b = (int32_t)(key & 0xFFFFFFFFu);
        if (((marks[a] | marks[b]) & SHAPE_MOVED) != 0)
        {
            continue;
        }
        // In key order, a shape's pairs lie together.
        if (a != sideShape)
        {
            sideA = IncomingSide(&filters, a);
            sideShape = a;
        }
        m2PairSide sideB = IncomingSide(&filters, b);
        if (!m2SidesMayPair(&sideA, &sideB))
        {
            return false;
        }
        if ((marks[a] & marks[b] & SHAPE_APART) != 0)
        {
            bodyPairs[kept] =
                BodyPairKey(ReadI32(filters.shapeBody, a), ReadI32(filters.shapeBody, b));
            kept += 1;
        }
    }
    m2SortKeys(bodyPairs, kept);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if (ReadU8(jointAlive, j) != 0 && ReadU8(collide, j) == 0 &&
            HasKey(bodyPairs, kept, BodyPairKey(ReadI32(bodyA, j), ReadI32(bodyB, j))))
        {
            return false;
        }
    }
    return true;
}

// The incoming arrays a pair's manifold is computed from.
typedef struct IncomingEnds
{
    m2StateColumn shapeBody;
    m2StateColumn geometries;
    m2StateColumn transforms;
} IncomingEnds;

// The manifold the step computes for a pair of shapes at their bodies'
// incoming poses.
static m2Manifold IncomingManifold(const IncomingEnds* e, int32_t a, int32_t b)
{
    m2ShapeGeometry ga;
    m2ShapeGeometry gb;
    ReadCell(e->geometries, a, &ga, sizeof(ga));
    ReadCell(e->geometries, b, &gb, sizeof(gb));
    m2Transform xfA;
    m2Transform xfB;
    ReadCell(e->transforms, ReadI32(e->shapeBody, a), &xfA, sizeof(xfA));
    ReadCell(e->transforms, ReadI32(e->shapeBody, b), &xfB, sizeof(xfB));
    return m2ComputeManifold(&ga, &gb, m2MakeRelativePose(xfA, xfB));
}

// Whether two floats have the same bits: -0 differs from 0, and a NaN
// matches only its own pattern.
M2_NODISCARD static bool SameBits(float x, float y)
{
    uint32_t a;
    uint32_t b;
    memcpy(&a, &x, sizeof(a));
    memcpy(&b, &y, sizeof(b));
    return a == b;
}

M2_NODISCARD static bool SameVecBits(m2Vec2 x, m2Vec2 y)
{
    return SameBits(x.x, y.x) && SameBits(x.y, y.y);
}

// Whether two manifolds hold the same contact, bit for bit: the normal and
// each point's anchors, separation and feature id. The impulses and the
// persisted bit are left out.
M2_NODISCARD static bool SameContact(const m2Manifold* x, const m2Manifold* y)
{
    if (x->pointCount != y->pointCount || !SameVecBits(x->normal, y->normal))
    {
        return false;
    }
    for (int32_t k = 0; k < x->pointCount; ++k)
    {
        const m2ManifoldPoint* p = &x->points[k];
        const m2ManifoldPoint* q = &y->points[k];
        if (!SameVecBits(p->anchorA, q->anchorA) || !SameVecBits(p->anchorB, q->anchorB) ||
            !SameBits(p->separation, q->separation) || p->id != q->id)
        {
            return false;
        }
    }
    return true;
}

// Whether no impulse of a manifold is set, a negative zero being one.
M2_NODISCARD static bool HoldsNoImpulse(const m2Manifold* m)
{
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        if (!SameBits(m->points[k].normalImpulse, 0.0f) ||
            !SameBits(m->points[k].tangentImpulse, 0.0f))
        {
            return false;
        }
    }
    return SameBits(m->rollingImpulse, 0.0f);
}

M2_NODISCARD static bool WithinReach(m2Vec2 v)
{
    return m2AbsF(v.x) <= M2_KEPT_REACH && m2AbsF(v.y) <= M2_KEPT_REACH;
}

// Whether a kept contact is one a full test can have made. The next step
// solves it as it is, so its normal must be of unit length but for the
// rounding of the rotations it went through, and its points and separations
// no further out than two shapes reach.
M2_NODISCARD static bool KeptContactValid(const m2KeptContact* kept, const m2Manifold* m)
{
    float off = m->normal.x * m->normal.x + m->normal.y * m->normal.y - 1.0f;
    if (m->pointCount != 2 || !(off > -1.0e-4f && off < 1.0e-4f))
    {
        return false;
    }
    for (int32_t k = 0; k < 2; ++k)
    {
        if (!WithinReach(m->points[k].anchorA) || !WithinReach(m->points[k].anchorB) ||
            !(m2AbsF(kept->separations[k]) <= M2_KEPT_REACH))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool ReadIsOneWay(m2StateColumn oneWays, int32_t shape)
{
    m2OneWay way;
    ReadCell(oneWays, shape, &way, sizeof(way));
    return way.direction.x != 0.0f || way.direction.y != 0.0f;
}

// Each pair's touching flag is its manifold's: the step sets every flag
// from the point count, and nothing between steps changes one without
// the other. A frozen pair holds the manifold its shapes give at their
// bodies' poses, since the step copies it forward instead of computing
// it; only its impulses, which the solver accumulates, and the persisted
// bit are the snapshot's own. Every snapshot a world writes keeps the
// rule: a host call that moves a shape wakes its sleeping body or marks
// the shape moved, and a body falling asleep computes its manifolds one
// more step before they freeze.
M2_NODISCARD static bool CheckFrozenManifolds(const m2World* world, const m2StateBlock* in)
{
    const IncomingEnds ends = {M2_IN(shapes.shapeBody), M2_IN(shapes.shapeGeometry),
                               M2_IN(bodies.transforms)};
    m2StateColumn keys = M2_IN(contacts.pairKeys);
    m2StateColumn touching = M2_IN(contacts.pairTouching);
    m2StateColumn manifolds = M2_IN(contacts.manifolds);
    m2StateColumn keptContacts = M2_IN(contacts.keptContacts);
    m2StateColumn oneWays = M2_IN(shapes.shapeOneWay);
    const uint8_t* marks = world->restoreMarks;
    int32_t count = InlineI32(world, in, &world->contacts.pairCount);
    for (int32_t i = 0; i < count; ++i)
    {
        uint64_t key = ReadU64(keys, i);
        int32_t a = (int32_t)(key >> 32);
        int32_t b = (int32_t)(key & 0xFFFFFFFFu);
        m2Manifold stored;
        ReadCell(manifolds, i, &stored, sizeof(stored));
        // Only a pair of solid polygons keeps its contact, and a frozen one
        // keeps none.
        m2KeptContact kept;
        ReadCell(keptContacts, i, &kept, sizeof(kept));
        if (m2IsKept(&kept) &&
            ((marks[a] & marks[b] & SHAPE_POLYGON) == 0 ||
             ((marks[a] | marks[b]) & SHAPE_SENSOR) != 0 ||
             (marks[a] & marks[b] & SHAPE_FROZEN) != 0 || !KeptContactValid(&kept, &stored)))
        {
            return false;
        }
        // A solid pair touches exactly when its manifold has a point. A
        // sensor pair's flag is its overlap where the last step's solve
        // left the bodies, which neither the manifold, built before the
        // solve, nor the poses, which a teleport since may have moved,
        // can confirm; CheckPairs bounds it to 0 or 1.
        bool sensor = ((marks[a] | marks[b]) & SHAPE_SENSOR) != 0;
        if (!sensor && (ReadU8(touching, i) != 0) != (stored.pointCount > 0))
        {
            return false;
        }
        // No step solves a sensor's pair, and no call makes a sensor of a
        // solid shape. Any other pair may hold impulses from a step that
        // solved it, whether the next one will or not.
        if (sensor && !HoldsNoImpulse(&stored))
        {
            return false;
        }
        if ((marks[a] & marks[b] & SHAPE_FROZEN) == 0)
        {
            continue;
        }
        // A one-way shape need not hold what touches it.
        if (stored.pointCount == 0 && (ReadIsOneWay(oneWays, a) || ReadIsOneWay(oneWays, b)))
        {
            continue;
        }
        m2Manifold fresh = IncomingManifold(&ends, a, b);
        if (!SameContact(&stored, &fresh))
        {
            return false;
        }
    }
    return true;
}

// Whether `count` queued end events, laid out as m2ContactEndEvent and
// m2SensorEndEvent both are, each carry the step count and name two shape
// slots the block holds, `shapes` of them.
M2_NODISCARD static bool QueuedEndsValid(m2StateColumn events, int32_t count, int32_t shapes,
                                         uint64_t step)
{
    uint32_t slots = (uint32_t)shapes;
    for (int32_t i = 0; i < count; ++i)
    {
        m2ContactEndEvent e;
        ReadCell(events, i, &e, sizeof(e));
        if (e.shapeIdA.index1 < 1 || e.shapeIdA.index1 > slots || e.shapeIdB.index1 < 1 ||
            e.shapeIdB.index1 > slots || e.step != step)
        {
            return false;
        }
    }
    return true;
}

// The end events a destroy or a disable queued since the last step: each
// was queued at the snapshot's step count and names two shape slots, so
// the next step hands the host no id outside its pools.
M2_NODISCARD static bool CheckQueuedEnds(const m2World* world, const m2StateBlock* in)
{
    _Static_assert(sizeof(m2ContactEndEvent) == sizeof(m2SensorEndEvent),
                   "both queues share one layout");
    uint64_t step = ReadU64(M2_IN(stepCount), 0);
    int32_t shapes = Held(in, m2_extent_shape);
    return QueuedEndsValid(M2_IN(events.pendingEndEvents), Held(in, m2_extent_contactEnd), shapes,
                           step) &&
           QueuedEndsValid(M2_IN(events.pendingSensorEnd), Held(in, m2_extent_sensorEnd), shapes,
                           step);
}

#undef M2_IN

bool m2SnapshotCheckPairs(m2World* world, const m2StateBlock* in)
{
    if (!CheckMoved(world, in))
    {
        return false;
    }
    MarkShapes(world, in);
    return CheckPairs(world, in) && CheckKeptPairs(world, in) && CheckFrozenManifolds(world, in) &&
           CheckQueuedEnds(world, in);
}
