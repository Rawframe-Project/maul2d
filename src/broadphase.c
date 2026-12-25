// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase: fat AABBs in the dynamic trees, the moved set, and the
// candidate pair list rebuilt from moved shapes each step.

#include "broadphase.h"

#include "contact.h"
#include "island.h"
#include "joint_edges.h"
#include "parallel.h"
#include "proxies.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stdlib.h>
#include <string.h>

// The filter takes effect through the normal rebuild road: wake both
// ends and push their shapes, and the pair diff emits the end events.
void m2RefilterJointedBodies(m2World* world, int32_t bodyA, int32_t bodyB)
{
    m2WakeIfDynamic(world, bodyA);
    m2WakeIfDynamic(world, bodyB);
    for (int32_t s = world->bodies.bodyShapeHead[bodyA]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2PushMoved(world, s);
    }
    for (int32_t s = world->bodies.bodyShapeHead[bodyB]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2PushMoved(world, s);
    }
}

static uint64_t PairKey(int32_t a, int32_t b)
{
    uint64_t lo = (uint64_t)(a < b ? a : b);
    uint64_t hi = (uint64_t)(a < b ? b : a);
    return (lo << 32) | hi;
}

static int CompareU64(const void* a, const void* b)
{
    uint64_t ua = *(const uint64_t*)a;
    uint64_t ub = *(const uint64_t*)b;
    return ua < ub ? -1 : (ua > ub ? 1 : 0);
}

static int CompareI32(const void* a, const void* b)
{
    int32_t ia = *(const int32_t*)a;
    int32_t ib = *(const int32_t*)b;
    return ia < ib ? -1 : (ia > ib ? 1 : 0);
}

// Below this many keys the library sort is cheaper than clearing the
// radix sort's counters.
#define M2_RADIX_MIN_KEYS 256

// Sorts count keys ascending, with temp (as long) for the passes: a radix
// sort, a byte at a time from the lowest, skipping a byte every key
// shares. Keys are plain integers, so any sort gives the same array.
static void SortKeys(uint64_t* keys, uint64_t* temp, int32_t count)
{
    if (count < M2_RADIX_MIN_KEYS)
    {
        qsort(keys, (size_t)count, sizeof(uint64_t), CompareU64);
        return;
    }
    int32_t counts[8][256];
    memset(counts, 0, sizeof(counts));
    for (int32_t i = 0; i < count; ++i)
    {
        for (int32_t d = 0; d < 8; ++d)
        {
            counts[d][(keys[i] >> (8 * d)) & 0xFFu] += 1;
        }
    }
    uint64_t* from = keys;
    uint64_t* to = temp;
    for (int32_t d = 0; d < 8; ++d)
    {
        if (counts[d][(keys[0] >> (8 * d)) & 0xFFu] == count)
        {
            continue; // every key has this byte
        }
        int32_t start = 0;
        for (int32_t b = 0; b < 256; ++b)
        {
            int32_t n = counts[d][b];
            counts[d][b] = start;
            start += n;
        }
        for (int32_t i = 0; i < count; ++i)
        {
            uint32_t b = (uint32_t)((from[i] >> (8 * d)) & 0xFFu);
            to[counts[d][b]] = from[i];
            counts[d][b] += 1;
        }
        uint64_t* swap = from;
        from = to;
        to = swap;
    }
    if (from != keys)
    {
        memcpy(keys, from, (size_t)count * sizeof(uint64_t));
    }
}

// Sorts the moved set ascending. When it covers much of the slots it
// spans, one walk of the moved flags lists it in order: the set holds
// each shape once, and exactly the flagged ones.
static void SortMoved(m2World* world)
{
    int32_t* moved = world->broadphase.moved;
    int32_t count = world->broadphase.movedCount;
    int32_t highest = 0;
    for (int32_t m = 0; m < count; ++m)
    {
        highest = moved[m] > highest ? moved[m] : highest;
    }
    if ((int64_t)count * 8 < (int64_t)highest + 1)
    {
        qsort(moved, (size_t)count, sizeof(int32_t), CompareI32);
        return;
    }
    int32_t listed = 0;
    for (int32_t s = 0; s <= highest; ++s)
    {
        if (world->broadphase.inMoved[s] != 0)
        {
            moved[listed] = s;
            listed += 1;
        }
    }
    M2_ASSERT(listed == count);
}

m2PairSide m2ShapePairSide(const m2World* world, int32_t shapeIndex)
{
    m2PairSide side = {world->shapes.shapeCategory[shapeIndex],
                       world->shapes.shapeMask[shapeIndex],
                       world->shapes.shapeGroup[shapeIndex],
                       world->shapes.shapeGeometry[shapeIndex].type,
                       world->shapes.shapeSensor[shapeIndex] != 0,
                       world->bodies.types[world->shapes.shapeBody[shapeIndex]]};
    return side;
}

// Two shapes on static bodies never pair, a sensor among them or not: a
// static mover queries only the dynamic tree. Two non-dynamic shapes pair
// only through a sensor, and two sensors never detect each other. Two
// shapes without area, a segment or a chain segment against another, never
// hold each other: two lines have no inside to push each other out of, so a
// body that meets one faster than the contact margin per step passes
// through it. A sensor among them still pairs. Then the filters: one group
// decides alone, a negative one keeping the two apart and a positive one
// pairing them; otherwise each shape's category must be in the other's
// mask.
bool m2SidesMayPair(const m2PairSide* a, const m2PairSide* b)
{
    if ((a->sensor && b->sensor) ||
        (a->bodyType == (uint8_t)m2_staticBody && b->bodyType == (uint8_t)m2_staticBody))
    {
        return false;
    }
    bool dynamic = a->bodyType == (uint8_t)m2_dynamicBody || b->bodyType == (uint8_t)m2_dynamicBody;
    bool lineA = a->type == (int32_t)m2_segmentShape || a->type == (int32_t)m2_chainSegmentShape;
    bool lineB = b->type == (int32_t)m2_segmentShape || b->type == (int32_t)m2_chainSegmentShape;
    if (!a->sensor && !b->sensor && (!dynamic || (lineA && lineB)))
    {
        return false;
    }
    if (a->group != 0 && a->group == b->group)
    {
        return a->group > 0;
    }
    return (a->category & b->mask) != 0 && (b->category & a->mask) != 0;
}

// Which trees a moved shape queries: dynamic and kinematic movers sweep
// every tree, static movers (teleports) only the dynamic one.
M2_NODISCARD static bool MoverSeesTree(const m2World* world, int32_t shapeIndex, int32_t tree)
{
    return world->bodies.types[world->shapes.shapeBody[shapeIndex]] != (uint8_t)m2_staticBody ||
           tree == (int32_t)m2_dynamicBody;
}

// Where a moving shape looks for pairs: its fat box and the trees it
// queries. Dynamic and kinematic movers sweep every tree: a kinematic
// character walking through a static trigger zone is the most ordinary
// sensor story there is. Static movers only exist via teleport and keep
// the narrow scan.
typedef struct MoverQuery
{
    m2Aabb fat;
    m2PairSide side;
    int32_t firstTree;
    int32_t lastTree;
} MoverQuery;

// False when the moved shape is gone or has no proxy to look from.
M2_NODISCARD static bool BeginMover(const m2World* world, int32_t shapeIndex, MoverQuery* q)
{
    if (world->shapes.shapeAlive[shapeIndex] == 0 ||
        world->broadphase.proxyIds[shapeIndex] == M2_NULL_NODE)
    {
        return false;
    }
    int32_t treeIndex = m2ShapeTreeIndex(world, shapeIndex);
    q->fat = world->broadphase.treeNodes[treeIndex][world->broadphase.proxyIds[shapeIndex]].aabb;
    q->side = m2ShapePairSide(world, shapeIndex);
    bool sweeps = q->side.bodyType != (uint8_t)m2_staticBody;
    q->firstTree = sweeps ? 0 : m2_dynamicBody;
    q->lastTree = sweeps ? M2_TREE_COUNT - 1 : m2_dynamicBody;
    return true;
}

// Whether a moving shape records its pair with a shape found in its fat
// box.
M2_NODISCARD static bool RecordsPair(const m2World* world, int32_t shapeIndex,
                                     const m2PairSide* moverSide, int32_t other)
{
    if (other == shapeIndex || world->shapes.shapeAlive[other] == 0)
    {
        return false;
    }
    if (world->broadphase.inMoved[other] != 0 && other < shapeIndex &&
        MoverSeesTree(world, other, m2ShapeTreeIndex(world, shapeIndex)))
    {
        return false; // both moved and both see each other: the lower slot recorded it
    }
    if (world->shapes.shapeBody[other] == world->shapes.shapeBody[shapeIndex])
    {
        return false; // same-body shapes never pair
    }
    m2PairSide otherSide = m2ShapePairSide(world, other);
    if (!m2SidesMayPair(moverSide, &otherSide))
    {
        return false; // their kinds or their filters keep them apart
    }
    // Connected without enableConnectedCollision: no pair.
    return !m2JointsForbidPair(world, world->shapes.shapeBody[shapeIndex],
                               world->shapes.shapeBody[other]);
}

// The candidates of the moved set in moved order, into pairScratch up to
// its capacity; returns how many landed and counts the rest in dropped.
static int32_t CollectSerial(m2World* world, int64_t* dropped)
{
    int32_t collected = 0;
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        int32_t shapeIndex = world->broadphase.moved[m];
        MoverQuery q;
        if (!BeginMover(world, shapeIndex, &q))
        {
            continue;
        }
        for (int32_t t = q.firstTree; t <= q.lastTree; ++t)
        {
            m2TreeCursor cursor;
            m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                             q.fat);
            int32_t other;
            while (m2TreeNextQuery(&cursor, &other))
            {
                if (!RecordsPair(world, shapeIndex, &q.side, other))
                {
                    continue;
                }
                if (collected >= world->contacts.pairCapacity)
                {
                    *dropped += 1;
                    continue;
                }
                world->contacts.pairScratch[collected] = PairKey(shapeIndex, other);
                collected += 1;
            }
        }
    }
    return collected;
}

// Below this many moved shapes the queries stay on the calling thread.
#define M2_PARALLEL_MOVERS 128
// Moved shapes in a range, and candidates a range gathers before it claims
// room for them.
#define M2_MOVER_RANGE  32
#define M2_PAIR_STAGING 64

typedef struct CollectWork
{
    m2World* world;
    volatile long cursor; // pairScratch slots claimed, past capacity once full
} CollectWork;

// Moves a range's staged candidates into slots it claims; false when the
// table is full, which ends the range: the caller then collects again.
M2_NODISCARD static bool FlushStaged(CollectWork* work, const uint64_t* staged, int32_t count)
{
    int32_t at = m2ClaimSlots(&work->cursor, count, work->world->contacts.pairCapacity);
    if (at < 0)
    {
        return false;
    }
    memcpy(work->world->contacts.pairScratch + at, staged, (size_t)count * sizeof(uint64_t));
    return true;
}

// The candidates of moved shapes [start, end), in whatever slots the
// claims give: the set is what CollectSerial finds, and the sort after
// orders it alike.
static void CollectRange(int32_t start, int32_t end, void* context)
{
    CollectWork* work = (CollectWork*)context;
    const m2World* world = work->world;
    uint64_t staged[M2_PAIR_STAGING];
    int32_t count = 0;
    for (int32_t m = start; m < end; ++m)
    {
        int32_t shapeIndex = world->broadphase.moved[m];
        MoverQuery q;
        if (!BeginMover(world, shapeIndex, &q))
        {
            continue;
        }
        for (int32_t t = q.firstTree; t <= q.lastTree; ++t)
        {
            m2TreeCursor cursor;
            m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                             q.fat);
            int32_t other;
            while (m2TreeNextQuery(&cursor, &other))
            {
                if (!RecordsPair(world, shapeIndex, &q.side, other))
                {
                    continue;
                }
                staged[count] = PairKey(shapeIndex, other);
                count += 1;
                if (count == M2_PAIR_STAGING && !FlushStaged(work, staged, count))
                {
                    return;
                }
                count = count == M2_PAIR_STAGING ? 0 : count;
            }
        }
    }
    if (count > 0 && !FlushStaged(work, staged, count))
    {
        return; // the table is full: the caller collects again
    }
}

// The candidates of the moved set into pairScratch, as CollectSerial puts
// them: on the host's workers when it has them and the set is large, the
// set alike and in another order, which the sort removes. A full table
// collects again in moved order, so the same candidates drop.
static int32_t CollectCandidates(m2World* world, int64_t* dropped)
{
    if (world->enqueueTask == NULL || world->broadphase.movedCount < M2_PARALLEL_MOVERS)
    {
        return CollectSerial(world, dropped);
    }
    CollectWork work;
    work.world = world;
    work.cursor = 0;
    m2RunParallel(world, CollectRange, &work, world->broadphase.movedCount, M2_MOVER_RANGE);
    if (work.cursor > (long)world->contacts.pairCapacity)
    {
        return CollectSerial(world, dropped);
    }
    return (int32_t)work.cursor;
}

// Re-derive pairs touched by the moved set, then batch-merge with the
// untouched remainder.
// NOLINTNEXTLINE(readability-function-cognitive-complexity): merge, diff: one pair stash
void m2UpdatePairs(m2World* world)
{
    world->contacts.pairsDropped = 0;
    if (world->broadphase.movedCount == 0)
    {
        return;
    }

    SortMoved(world);

    int64_t dropped = 0; // every moved shape may meet every other: past 32 bits
    int32_t collected = CollectCandidates(world, &dropped);
    // A full pair table drops the excess candidates, counted loudly in
    // m2Counters.pairsDropped rather than asserted away.
    m2CountDrops(&world->contacts.pairsDropped, dropped);

    // The merge buffer is free until the merge below.
    SortKeys(world->contacts.pairScratch, world->contacts.pairMergeScratch, collected);

    // Old set stash for the end-event diff and the touching carry; the
    // keys are already in oldPairScratch (m2StashContacts).
    memcpy(world->solver.touchingScratch, world->contacts.pairTouching,
           (size_t)world->contacts.pairCount * sizeof(uint8_t));
    int32_t oldCount = world->contacts.pairCount;

    int32_t kept = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        if (world->broadphase.inMoved[a] == 0 && world->broadphase.inMoved[b] == 0 &&
            world->shapes.shapeAlive[a] != 0 && world->shapes.shapeAlive[b] != 0)
        {
            world->contacts.pairKeys[kept] = world->contacts.pairKeys[i];
            kept += 1;
        }
    }

    // Merge the surviving pairs and the new candidates (both sorted)
    // into a separate buffer, keeping the smallest keys when the table
    // is full and counting the rest.
    int32_t i = 0;
    int32_t j = 0;
    int32_t outCount = 0;
    uint64_t previous = 0;
    bool hasPrevious = false;
    while (i < kept || j < collected)
    {
        uint64_t next;
        if (i < kept &&
            (j >= collected || world->contacts.pairKeys[i] <= world->contacts.pairScratch[j]))
        {
            next = world->contacts.pairKeys[i];
            i += 1;
        }
        else
        {
            next = world->contacts.pairScratch[j];
            j += 1;
        }
        if (hasPrevious && next == previous)
        {
            continue;
        }
        previous = next;
        hasPrevious = true;
        if (outCount < world->contacts.pairCapacity)
        {
            world->contacts.pairMergeScratch[outCount] = next;
            outCount += 1;
        }
        else
        {
            m2CountDrops(&world->contacts.pairsDropped, 1);
        }
    }
    memcpy(world->contacts.pairKeys, world->contacts.pairMergeScratch,
           (size_t)outCount * sizeof(uint64_t));
    world->contacts.pairCount = outCount;

#ifndef NDEBUG
    // The invariant that hid a reversed read-back for twenty slices:
    // the pair list must be strictly ascending after every rebuild.
    for (int32_t v = 1; v < world->contacts.pairCount; ++v)
    {
        M2_ASSERT(world->contacts.pairKeys[v - 1] < world->contacts.pairKeys[v]);
    }
#endif

    // Diff old vs new (both sorted): vanished-and-touching pairs emit
    // their end events here (losing a pair kills its contact);
    // surviving pairs carry their touching flag to the new slot.
    {
        int32_t oi = 0;
        int32_t ni = 0;
        while (oi < oldCount || ni < world->contacts.pairCount)
        {
            uint64_t ok = oi < oldCount ? world->contacts.oldPairScratch[oi] : UINT64_MAX;
            uint64_t nk =
                ni < world->contacts.pairCount ? world->contacts.pairKeys[ni] : UINT64_MAX;
            if (ok == nk)
            {
                world->contacts.pairTouching[ni] = world->solver.touchingScratch[oi];
                oi += 1;
                ni += 1;
            }
            else if (ok < nk)
            {
                if (world->solver.touchingScratch[oi] != 0)
                {
                    int32_t a = (int32_t)(ok >> 32);
                    int32_t b = (int32_t)(ok & 0xFFFFFFFFu);
                    // The destroy path emits its own; a sensor's end goes to
                    // the sensor stream.
                    bool alive =
                        world->shapes.shapeAlive[a] != 0 && world->shapes.shapeAlive[b] != 0;
                    bool sensor =
                        world->shapes.shapeSensor[a] != 0 || world->shapes.shapeSensor[b] != 0;
                    if (alive && sensor)
                    {
                        m2EmitSensorEnd(world, a, b);
                    }
                    else if (alive)
                    {
                        m2EmitEnd(world, a, b);
                    }
                }
                oi += 1;
            }
            else
            {
                world->contacts.pairTouching[ni] = 0;
                ni += 1;
            }
        }
    }
}

void m2ClearMoved(m2World* world)
{
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        world->broadphase.inMoved[world->broadphase.moved[m]] = 0;
    }
    world->broadphase.movedCount = 0;
}

void m2PrunePairsOfShape(m2World* world, int32_t shapeIndex)
{
    int32_t kept = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        if (a != shapeIndex && b != shapeIndex)
        {
            world->contacts.pairKeys[kept] = world->contacts.pairKeys[i];
            world->contacts.pairTouching[kept] = world->contacts.pairTouching[i];
            world->contacts.manifolds[kept] = world->contacts.manifolds[i];
            world->contacts.keptContacts[kept] = world->contacts.keptContacts[i];
            kept += 1;
        }
    }
    world->contacts.pairCount = kept;
}
