// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase: fat AABBs in the dynamic trees, the moved set, and the
// candidate pair list rebuilt from moved shapes each step.

#include "broadphase.h"

#include "contact.h"
#include "island.h"
#include "pair_search.h"
#include "proxies.h"
#include "sort.h"
#include "world_internal.h"

#include "maul2d/base.h"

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

// Below this many keys a sort in place is cheaper than clearing the
// radix sort's counters.
#define M2_RADIX_MIN_KEYS 256

// Sorts count keys ascending, with temp (as long) for the passes: a radix
// sort, a byte at a time from the lowest, skipping a byte every key
// shares. Keys are plain integers, so any sort gives the same array.
static void SortKeys(uint64_t* keys, uint64_t* temp, int32_t count)
{
    if (count < M2_RADIX_MIN_KEYS)
    {
        m2SortKeys(keys, count);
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
        m2SortIndices(moved, count);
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

// Re-derive pairs touched by the moved set, then batch-merge with the
// untouched remainder.
// NOLINTNEXTLINE(readability-function-cognitive-complexity): merge, diff: one pair stash
// The pair list as it is written again, in ascending order.
typedef struct PairWriter
{
    m2World* world;
    int32_t count;
} PairWriter;

// Adds a pair, or counts it when the table is full. False for that.
M2_NODISCARD static bool WritePair(PairWriter* writer, uint64_t key, uint8_t touching)
{
    m2World* world = writer->world;
    if (writer->count == world->contacts.pairCapacity)
    {
        m2CountDrops(&world->contacts.pairsDropped, 1);
        return false;
    }
    world->contacts.pairKeys[writer->count] = key;
    world->contacts.pairTouching[writer->count] = touching;
    writer->count += 1;
    return true;
}

// The end event of a touching pair that leaves the list, since losing a
// pair kills its contact. The destroy path emits its own; a sensor's end
// goes to the sensor stream.
static void EndTouch(m2World* world, uint64_t key)
{
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    if (world->shapes.shapeAlive[a] == 0 || world->shapes.shapeAlive[b] == 0)
    {
        return;
    }
    if (world->shapes.shapeSensor[a] != 0 || world->shapes.shapeSensor[b] != 0)
    {
        m2EmitSensorEnd(world, a, b);
    }
    else
    {
        m2EmitEnd(world, a, b);
    }
}

// Whether a pair stays without having been found again: neither shape has
// moved out of its box, and both are there.
M2_NODISCARD static bool PairStays(const m2World* world, uint64_t key)
{
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    return world->broadphase.inMoved[a] == 0 && world->broadphase.inMoved[b] == 0 &&
           world->shapes.shapeAlive[a] != 0 && world->shapes.shapeAlive[b] != 0;
}

// The first place of the list where it may change: a shape of the pair moved, or
// the first pair found, with this key, goes there.
static int32_t FirstChange(const m2World* world, uint64_t key)
{
    const uint64_t* keys = world->contacts.pairKeys;
    const uint8_t* moved = world->broadphase.inMoved;
    int32_t count = world->contacts.pairCount;
    int32_t i = 0;
    while (i < count && keys[i] < key && (moved[keys[i] >> 32] | moved[(uint32_t)keys[i]]) == 0)
    {
        M2_ASSERT(PairStays(world, keys[i])); // a shape that goes takes its pairs along
        i += 1;
    }
    return i;
}

// Moved shapes mostly meet those they met before: only from the first pair on that
// is another one than before do the contacts change their places.
static void SetChangedContactsAside(m2World* world, int32_t first)
{
    const uint64_t* keys = world->contacts.pairKeys;
    const uint64_t* old = world->contacts.oldPairScratch;
    int32_t count = world->contacts.pairCount;
    int32_t oldCount = world->contacts.oldPairCount;
    int32_t both = count < oldCount ? count : oldCount;
    while (first < both && keys[first] == old[first])
    {
        first += 1;
    }
    world->contacts.firstChanged = first;
    if (first < count)
    {
        m2StashContacts(world, first);
    }
}

void m2UpdatePairs(m2World* world)
{
    world->contacts.pairsDropped = 0;
    world->contacts.firstChanged = world->contacts.pairCount;
    if (world->broadphase.movedCount == 0)
    {
        return;
    }

    SortMoved(world);

    int64_t dropped = 0; // every moved shape may meet every other: past 32 bits
    int32_t found = m2CollectCandidates(world, &dropped);
    // A full pair table drops the excess candidates, counted loudly in
    // m2Counters.pairsDropped rather than asserted away.
    m2CountDrops(&world->contacts.pairsDropped, dropped);
    SortKeys(world->contacts.pairScratch, world->contacts.pairMergeScratch, found);

    // No pair is found twice (RecordsPair). Up to the first pair that moved or is
    // new the list stays. From there the old list, set aside, and the pairs
    // found, both sorted, become the new list in one pass. When the table is
    // full the smallest keys stay. A pair that goes on carries its touching
    // flag, one that leaves while touching emits its end event.
    int32_t oldCount = world->contacts.pairCount;
    int32_t first = FirstChange(world, found > 0 ? world->contacts.pairScratch[0] : UINT64_MAX);
    if (first == oldCount && found == 0)
    {
        return;
    }
    world->contacts.oldPairCount = oldCount;
    memcpy(world->contacts.oldPairScratch + first, world->contacts.pairKeys + first,
           (size_t)(oldCount - first) * sizeof(uint64_t));
    const uint64_t* old = world->contacts.oldPairScratch;
    const uint64_t* fresh = world->contacts.pairScratch;
    uint8_t* touching = world->solver.touchingScratch;
    memcpy(touching + first, world->contacts.pairTouching + first,
           (size_t)(oldCount - first) * sizeof(uint8_t));
    PairWriter writer = {world, first};
    int32_t f = 0;
    for (int32_t i = first; i <= oldCount; ++i)
    {
        uint64_t key = i < oldCount ? old[i] : UINT64_MAX; // no pair's key
        for (; f < found && fresh[f] < key; ++f)
        {
            (void)WritePair(&writer, fresh[f], 0);
        }
        if (i == oldCount)
        {
            break;
        }
        bool again = f < found && fresh[f] == key;
        f += again ? 1 : 0;
        bool goesOn = (again || PairStays(world, key)) && WritePair(&writer, key, touching[i]);
        if (!goesOn && touching[i] != 0)
        {
            EndTouch(world, key);
        }
    }
    world->contacts.pairCount = writer.count;
    SetChangedContactsAside(world, first);

#ifndef NDEBUG
    // The invariant that hid a reversed read-back for twenty slices:
    // the pair list must be strictly ascending after every rebuild.
    for (int32_t v = 1; v < world->contacts.pairCount; ++v)
    {
        M2_ASSERT(world->contacts.pairKeys[v - 1] < world->contacts.pairKeys[v]);
    }
#endif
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
    world->contacts.busyCount = -1; // their places are others now
}
