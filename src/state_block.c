// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Saves, opens, checks and loads the state arrays of a snapshot, and fills
// the places never used, which a snapshot leaves out, with what they hold.

#include "state_block.h"

#include "dynamic_tree.h"
#include "state_checks.h"

#include "maul2d/base.h"

#include <stdckdint.h>
#include <string.h>

static void** FieldPointer(m2World* world, const m2StateArray* array)
{
    return (void**)((uint8_t*)world + array->offset);
}

// Whether an array is snapshot state in this world.
M2_NODISCARD static bool InSnapshot(const m2World* world, const m2StateArray* array)
{
    return (array->flags & M2_STATE_SNAPSHOT) != 0 && m2StatePresent(world, array->flags);
}

bool m2StateSnapshotBytes(const m2World* world, size_t* bytesOut)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    size_t total = 0;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        size_t bytes = array->elementSize;
        if (InSnapshot(world, array) &&
            (((array->flags & M2_STATE_POINTER) != 0 &&
              ckd_mul(&bytes, m2StateExtent(world, array->extent), array->elementSize)) ||
             ckd_add(&total, total, bytes)))
        {
            return false;
        }
    }
    *bytesOut = total;
    return true;
}

// The elements of an array that counts names: all of an inline field.
static size_t CountIn(const m2StateCounts* counts, const m2StateArray* array)
{
    return (array->flags & M2_STATE_POINTER) != 0 ? (size_t)counts->at[array->extent] : 1;
}

size_t m2StateBytes(const m2World* world, const m2StateCounts* counts)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    size_t total = 0;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if (InSnapshot(world, array))
        {
            // Below m2StateSnapshotBytes, which fits.
            total += CountIn(counts, array) * array->elementSize;
        }
    }
    return total;
}

// --- Places in use ----------------------------------------------------------

// Where the world keeps an id pool's cursors, its ring and which slots live.
typedef struct m2StatePool
{
    uint32_t used; // the high-water mark
    uint32_t head;
    uint32_t freeCount;
    uint32_t retired;
    uint32_t ring;
    uint32_t alive;
} m2StatePool;

// More than the arrays of any one pool; the shapes have the most.
#define M2_POOL_ROWS 40

#define M2_AT(field) ((uint32_t)offsetof(m2World, field))

// By the pools' extents, the first six.
static const m2StatePool s_pools[] = {
    {M2_AT(bodies.maxBodyIndex), M2_AT(bodies.freeHead), M2_AT(bodies.freeCount),
     M2_AT(bodies.retiredCount), M2_AT(bodies.freeQueue), M2_AT(bodies.alive)},
    {M2_AT(shapes.maxShapeIndex), M2_AT(shapes.shapeFreeHead), M2_AT(shapes.shapeFreeCount),
     M2_AT(shapes.shapeRetiredCount), M2_AT(shapes.shapeFreeQueue), M2_AT(shapes.shapeAlive)},
    {M2_AT(chains.maxChainIndex), M2_AT(chains.chainFreeHead), M2_AT(chains.chainFreeCount),
     M2_AT(chains.chainRetiredCount), M2_AT(chains.chainFreeQueue), M2_AT(chains.chainAlive)},
    {M2_AT(joints.maxJointIndex), M2_AT(joints.jointFreeHead), M2_AT(joints.jointFreeCount),
     M2_AT(joints.jointRetiredCount), M2_AT(joints.jointFreeQueue), M2_AT(joints.jointAlive)},
    {M2_AT(particles.maxParticleIndex), M2_AT(particles.particleFreeHead),
     M2_AT(particles.particleFreeCount), M2_AT(particles.particleRetiredCount),
     M2_AT(particles.particleFreeQueue), M2_AT(particles.particleAlive)},
    {M2_AT(volumes.maxWvIndex), M2_AT(volumes.wvFreeHead), M2_AT(volumes.wvFreeCount),
     M2_AT(volumes.wvRetiredCount), M2_AT(volumes.wvFreeQueue), M2_AT(volumes.wvAlive)},
};
_Static_assert(sizeof(s_pools) / sizeof(s_pools[0]) == (size_t)M2_STATE_POOLS,
               "one row per id pool");

// The lists' counts, from m2_extent_moved on.
static const uint32_t s_lists[] = {
    M2_AT(broadphase.movedCount),         M2_AT(contacts.pairCount),
    M2_AT(events.pendingEndCount),        M2_AT(events.pendingSensorEndCount),
    M2_AT(particles.particleSpringCount), M2_AT(particles.particleTriadCount),
};
_Static_assert(sizeof(s_lists) / sizeof(s_lists[0]) ==
                   (size_t)m2_extent_treeNode0 - (size_t)m2_extent_moved,
               "one row per list");

// An int32 field of the world, or of the incoming block when there is one:
// 0 for a pool this world does not have.
static int32_t Cursor(const m2World* world, const m2StateBlock* in, uint32_t offset)
{
    const uint8_t* field = (const uint8_t*)world + offset;
    int32_t value = 0;
    const uint8_t* from = in != NULL ? m2StateIncoming(world, in, field) : field;
    if (from != NULL)
    {
        memcpy(&value, from, sizeof(value));
    }
    return value;
}

// What the cursors of the world, or of the incoming block, say is in use.
// False when one is out of its pool, which only a block's can be.
M2_NODISCARD static bool CountUsed(const m2World* world, const m2StateBlock* in,
                                   m2StateCounts* counts)
{
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        const m2StatePool* pool = &s_pools[p];
        int64_t capacity = (int64_t)m2StateExtent(world, (uint8_t)p);
        int64_t used = Cursor(world, in, pool->used);
        int64_t head = Cursor(world, in, pool->head);
        // The ring holds every place never used, then the freed ones. A
        // used slot is live, freed, or retired at its last generation.
        int64_t freed = Cursor(world, in, pool->freeCount) - (capacity - used);
        int64_t live = used - freed - Cursor(world, in, pool->retired);
        if (used < 0 || used > capacity || freed < 0 || freed > used || live < 0 || live > used ||
            head < 0 || head > capacity || (head == capacity && capacity > 0))
        {
            return false;
        }
        counts->at[p] = (int32_t)live;
        counts->at[m2SlotsOf((m2Extent)p)] = (int32_t)used;
        counts->at[m2RingOf((m2Extent)p)] = (int32_t)freed;
    }
    for (int32_t k = 0; k < (int32_t)(sizeof(s_lists) / sizeof(s_lists[0])); ++k)
    {
        int32_t extent = (int32_t)m2_extent_moved + k;
        int32_t count = Cursor(world, in, s_lists[k]);
        if (count < 0 || (size_t)count > m2StateExtent(world, (uint8_t)extent))
        {
            return false;
        }
        counts->at[extent] = count;
    }
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        int32_t used =
            Cursor(world, in,
                   M2_AT(broadphase.trees) + (uint32_t)t * (uint32_t)sizeof(m2DynamicTree) +
                       (uint32_t)offsetof(m2DynamicTree, nodesUsed));
        if (used < 0 || used > world->broadphase.treeNodeCapacity)
        {
            return false;
        }
        counts->at[m2TreeExtent(t)] = used;
    }
    return true;
}

void m2StateCount(const m2World* world, m2StateCounts* counts)
{
    bool counted = CountUsed(world, NULL, counts);
    M2_ASSERT(counted); // the world's own cursors are in their pools
    (void)counted;
}

// Where the first freed place lies in a ring of capacity places: behind
// all the ones never used.
static size_t FreedAt(int64_t capacity, int64_t used, int64_t head)
{
    return (size_t)((head + (capacity - used)) % capacity);
}

// --- Places not in use ------------------------------------------------------

// Every body slot, live or not, holds a unit rotation.
static const m2Transform s_identity = {{0.0, 0.0}, {1.0f, 0.0f}};

// Fills the elements [from, to) of an array with what a place not in use
// holds: 0, or -1 for a link, no rotation for a pose, and a free node
// linked to the next for a tree's.
static void FreshElements(const m2World* world, const m2StateArray* array, uint8_t* data,
                          size_t from, size_t to)
{
    if (from >= to)
    {
        return;
    }
    if (array->check == (uint8_t)m2_check_transform)
    {
        for (size_t i = from; i < to; ++i)
        {
            memcpy(data + i * sizeof(s_identity), &s_identity, sizeof(s_identity));
        }
        return;
    }
    if (array->check == (uint8_t)m2_check_treeNode)
    {
        for (size_t i = from; i < to; ++i)
        {
            m2TreeNode node = m2TreeFreshNode((int32_t)i, world->broadphase.treeNodeCapacity);
            memcpy(data + i * sizeof(node), &node, sizeof(node));
        }
        return;
    }
    // -1 has every bit set.
    memset(data + from * array->elementSize, (array->flags & M2_STATE_NONE) != 0 ? 0xFF : 0,
           (to - from) * array->elementSize);
}

// Fills a pool's ring from its head with the places from `used` on.
static void SeedRing(int32_t* ring, int32_t capacity, int32_t head, int32_t used)
{
    int32_t at = head;
    for (int32_t slot = used; slot < capacity; ++slot)
    {
        ring[at] = slot;
        at = at + 1 == capacity ? 0 : at + 1;
    }
}

static int32_t* Ring(const m2World* world, const m2StatePool* pool)
{
    int32_t* ring = NULL;
    memcpy((void*)&ring, (const uint8_t*)world + pool->ring, sizeof(ring));
    return ring;
}

void m2StateSeed(m2World* world)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        bool zero = (array->flags & M2_STATE_NONE) == 0 &&
                    array->check != (uint8_t)m2_check_transform &&
                    array->check != (uint8_t)m2_check_treeNode;
        if ((array->flags & M2_STATE_POINTER) != 0 && !zero)
        {
            FreshElements(world, array, *FieldPointer(world, array), 0,
                          m2StateExtent(world, array->extent));
        }
    }
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        int32_t capacity = (int32_t)m2StateExtent(world, (uint8_t)p);
        SeedRing(Ring(world, &s_pools[p]), capacity, 0, 0);
        memcpy((uint8_t*)world + s_pools[p].freeCount, &capacity, sizeof(capacity));
    }
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        world->broadphase.trees[t] = (m2DynamicTree){M2_NULL_NODE, 0, 0, 0};
    }
}

// --- Save and load ----------------------------------------------------------

// The rows of one id pool in a snapshot, and where the world keeps them.
typedef struct m2PoolRows
{
    const m2StateArray* array;
    uint8_t* data; // by slot
    size_t packed; // where the first lies in the snapshot's arrays
} m2PoolRows;

typedef struct m2PoolTable
{
    int32_t count;
    m2PoolRows rows[M2_POOL_ROWS];
} m2PoolTable;

static void AddRows(m2PoolTable pools[M2_STATE_POOLS], const m2StateArray* array, uint8_t* data,
                    size_t packed)
{
    m2PoolTable* pool = &pools[array->extent];
    M2_ASSERT(pool->count < M2_POOL_ROWS);
    pool->rows[pool->count] = (m2PoolRows){array, data, packed};
    pool->count += 1;
}

// The end of the run of slots from `slot` on that are all live or all dead.
static int32_t RunEnd(const uint8_t* alive, int32_t slot, int32_t used)
{
    bool live = alive[slot] != 0;
    do
    {
        slot += 1;
    } while (slot < used && (alive[slot] != 0) == live);
    return slot;
}

M2_NODISCARD static bool IsRow(const m2StateArray* array)
{
    return array->extent < (uint8_t)M2_STATE_POOLS;
}

M2_NODISCARD static bool IsRing(const m2StateArray* array)
{
    return array->extent >= (uint8_t)m2_extent_bodyRing && array->extent < (uint8_t)m2_extent_moved;
}

static const uint8_t* AliveOf(const m2World* world, int32_t pool)
{
    const uint8_t* alive = NULL;
    memcpy((void*)&alive, (const uint8_t*)world + s_pools[pool].alive, sizeof(alive));
    return alive;
}

// Copies the freed places of a ring, in the order they are handed out: up
// to the ring's end, then on from its start.
static void SaveRing(const m2World* world, const m2StateCounts* counts, m2Extent pool,
                     const uint8_t* ring, uint8_t* out)
{
    size_t bytes = (size_t)counts->at[m2RingOf(pool)] * sizeof(int32_t);
    if (bytes == 0)
    {
        return;
    }
    size_t capacity = m2StateExtent(world, (uint8_t)pool);
    size_t first = FreedAt((int64_t)capacity, counts->at[m2SlotsOf(pool)],
                           Cursor(world, NULL, s_pools[pool].head));
    size_t toEnd = (capacity - first) * sizeof(int32_t);
    size_t part = bytes < toEnd ? bytes : toEnd;
    memcpy(out, ring + first * sizeof(int32_t), part);
    memcpy(out + part, ring, bytes - part);
}

void m2StateSave(const m2World* world, const m2StateCounts* counts, uint8_t* out)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    m2PoolTable pools[M2_STATE_POOLS];
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        pools[p].count = 0;
    }
    size_t at = 0;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if (!InSnapshot(world, array))
        {
            continue;
        }
        bool pointer = (array->flags & M2_STATE_POINTER) != 0;
        // Only read here; a load writes through the same table of rows.
        m2World* w = (m2World*)world;
        uint8_t* data = pointer ? *FieldPointer(w, array) : (uint8_t*)w + array->offset;
        size_t bytes = CountIn(counts, array) * array->elementSize;
        if (pointer && IsRow(array))
        {
            AddRows(pools, array, data, at);
        }
        else if (IsRing(array))
        {
            SaveRing(world, counts, (m2Extent)(array->extent - (uint8_t)m2_extent_bodyRing), data,
                     out + at);
        }
        else if (bytes > 0)
        {
            memcpy(out + at, data, bytes);
        }
        at += bytes;
    }
    // The live slots' rows, run by run: one copy an array when all live.
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        const uint8_t* alive = AliveOf(world, p);
        int32_t used = counts->at[m2SlotsOf((m2Extent)p)];
        size_t row = 0;
        for (int32_t slot = 0; slot < used;)
        {
            int32_t end = RunEnd(alive, slot, used);
            size_t run = (size_t)(end - slot);
            for (int32_t k = 0; alive[slot] != 0 && k < pools[p].count; ++k)
            {
                const m2PoolRows* r = &pools[p].rows[k];
                size_t size = r->array->elementSize;
                memcpy(out + r->packed + row * size, r->data + (size_t)slot * size, run * size);
            }
            row += alive[slot] != 0 ? run : 0;
            slot = end;
        }
    }
}

// The bytes from one array of a block to the next.
static size_t Stride(const m2World* world, const m2StateBlock* in, const m2StateArray* array)
{
    size_t count = in->full && (array->flags & M2_STATE_POINTER) != 0
                       ? m2StateExtent(world, array->extent)
                       : CountIn(&in->counts, array);
    return count * array->elementSize;
}

m2StateRing m2StateFreed(const m2World* world, const m2StateBlock* in, m2Extent pool)
{
    const m2StatePool* cursors = &s_pools[pool];
    int32_t capacity = (int32_t)m2StateExtent(world, (uint8_t)pool);
    m2StateRing ring = {m2StateIncoming(world, in, (const uint8_t*)world + cursors->ring), 0,
                        in->counts.at[m2RingOf(pool)]};
    if (in->full && capacity > 0)
    {
        ring.first = (int32_t)FreedAt(capacity, in->counts.at[m2SlotsOf(pool)],
                                      Cursor(world, in, cursors->head));
        ring.wrap = capacity;
    }
    return ring;
}

// A snapshot of 1.9 writes out what a later one leaves out. Its rings must
// start with the places never used, ascending, as every world's do; and it
// has no mark for its trees' nodes, which is found from their end.
M2_NODISCARD static bool OpenFull(const m2World* world, m2StateBlock* block)
{
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        int32_t capacity = (int32_t)m2StateExtent(world, (uint8_t)p);
        int32_t used = block->counts.at[m2SlotsOf((m2Extent)p)];
        int32_t unused = capacity - used;
        m2StateRing ring = m2StateFreed(world, block, (m2Extent)p);
        for (int32_t k = 0; ring.bytes != NULL && k < unused; ++k)
        {
            if (m2StateFreedSlot(ring, k - unused) != used + k)
            {
                return false;
            }
        }
    }
    int32_t capacity = world->broadphase.treeNodeCapacity;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        const uint8_t* nodes =
            m2StateIncoming(world, block, (const void*)&world->broadphase.treeNodes[t]);
        int32_t used = capacity;
        if (block->counts.at[m2TreeExtent(t)] != capacity)
        {
            return false; // 1.9 keeps the capacity where the mark is now
        }
        while (used > 0)
        {
            m2TreeNode fresh = m2TreeFreshNode(used - 1, capacity);
            // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
            if (memcmp(nodes + (size_t)(used - 1) * sizeof(fresh), &fresh, sizeof(fresh)) != 0)
            {
                break;
            }
            used -= 1;
        }
        block->counts.at[m2TreeExtent(t)] = used;
    }
    return true;
}

// Which row holds each slot ever used, by the block's own word for which
// are live; false when they are not as many as its cursors say.
M2_NODISCARD static bool FindRows(m2World* world, const m2StateBlock* block)
{
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        const uint8_t* alive =
            m2StateIncoming(world, block, (const uint8_t*)world + s_pools[p].alive);
        int32_t* rowOf = world->restoreRows[p];
        int32_t live = 0;
        for (int32_t slot = 0; slot < block->counts.at[m2SlotsOf((m2Extent)p)]; ++slot)
        {
            bool lives = alive[slot] != 0;
            rowOf[slot] = !lives ? -1 : block->full ? slot : live;
            live += lives ? 1 : 0;
        }
        if (live != block->counts.at[p])
        {
            return false;
        }
    }
    return true;
}

bool m2StateOpen(m2World* world, const uint8_t* bytes, size_t size, const m2StateCounts* counts,
                 m2StateBlock* block, size_t* bytesOut)
{
    memset(block, 0, sizeof(*block));
    block->bytes = bytes;
    block->full = counts == NULL;
    size_t need = 0;
    if (counts == NULL)
    {
        bool fits = m2StateSnapshotBytes(world, &need);
        M2_ASSERT(fits); // m2CreateWorld measured it
        (void)fits;
    }
    else
    {
        for (int32_t e = 0; e < (int32_t)M2_STATE_EXTENTS; ++e)
        {
            if (counts->at[e] < 0 || (size_t)counts->at[e] > m2StateExtent(world, (uint8_t)e))
            {
                return false;
            }
        }
        block->counts = *counts;
        need = m2StateBytes(world, counts);
    }
    if (size < need)
    {
        return false;
    }
    m2StateCounts used;
    memset(&used, 0, sizeof(used));
    if (!CountUsed(world, block, &used) ||
        (counts != NULL && memcmp(&used, counts, sizeof(used)) != 0))
    {
        return false;
    }
    block->counts = used;
    *bytesOut = need;
    return FindRows(world, block) && (!block->full || OpenFull(world, block));
}

// Lands a pool's ring: the places never used, then the freed ones, from the
// head the block brought.
static void LoadRing(m2World* world, const m2StateBlock* in, m2Extent pool)
{
    m2StateRing from = m2StateFreed(world, in, pool);
    if (from.bytes == NULL)
    {
        return; // a pool this world does not have
    }
    int32_t freed = in->counts.at[m2RingOf(pool)];
    int32_t capacity = (int32_t)m2StateExtent(world, (uint8_t)pool);
    int32_t* ring = Ring(world, &s_pools[pool]);
    int32_t head = Cursor(world, NULL, s_pools[pool].head);
    int32_t used = in->counts.at[m2SlotsOf(pool)];
    SeedRing(ring, capacity, head, used);
    int32_t at = freed > 0 ? (int32_t)FreedAt(capacity, used, head) : 0;
    for (int32_t k = 0; k < freed; ++k)
    {
        ring[at] = m2StateFreedSlot(from, k);
        at = at + 1 == capacity ? 0 : at + 1;
    }
}

// Lands one pool's rows, run by run. The rows of dead slots stay as they
// are, since nothing reads one before a create has written it.
static void LoadPool(m2World* world, const m2StateBlock* in, int32_t pool, const m2PoolTable* rows)
{
    const uint8_t* alive = AliveOf(world, pool); // the block's have landed
    int32_t used = in->counts.at[m2SlotsOf((m2Extent)pool)];
    for (int32_t slot = 0; slot < used;)
    {
        int32_t next = RunEnd(alive, slot, used);
        int32_t row = world->restoreRows[pool][slot];
        for (int32_t k = 0; row >= 0 && k < rows->count; ++k)
        {
            const m2PoolRows* r = &rows->rows[k];
            size_t size = r->array->elementSize;
            memcpy(r->data + (size_t)slot * size, in->bytes + r->packed + (size_t)row * size,
                   (size_t)(next - slot) * size);
        }
        slot = next;
    }
}

void m2StateLoad(m2World* world, const m2StateBlock* in)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    // Past the places the world itself has used, creation's values are
    // still there, so a rollback clears only what lies between the two.
    m2StateCounts was;
    m2StateCount(world, &was);
    m2PoolTable pools[M2_STATE_POOLS];
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        pools[p].count = 0;
    }
    size_t at = 0;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if (!InSnapshot(world, array))
        {
            continue;
        }
        bool pointer = (array->flags & M2_STATE_POINTER) != 0;
        uint8_t* data = pointer ? *FieldPointer(world, array) : (uint8_t*)world + array->offset;
        size_t count = CountIn(&in->counts, array);
        if (pointer && IsRow(array))
        {
            AddRows(pools, array, data, at);
        }
        else if (!IsRing(array))
        {
            if (count > 0)
            {
                memcpy(data, in->bytes + at, count * array->elementSize);
            }
            // A list's elements past its count are never read.
            if (pointer && (array->extent < (uint8_t)m2_extent_bodyRing ||
                            array->extent >= (uint8_t)m2_extent_treeNode0))
            {
                FreshElements(world, array, data, count, (size_t)was.at[array->extent]);
            }
        }
        at += Stride(world, in, array);
    }
    for (int32_t p = 0; p < M2_STATE_POOLS; ++p)
    {
        LoadPool(world, in, p, &pools[p]);
        LoadRing(world, in, (m2Extent)p);
    }
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        world->broadphase.trees[t].nodesUsed = in->counts.at[m2TreeExtent(t)];
    }
}

// How many places of an extent an incoming array's values may name: those
// ever used. A count or a ring's cursor goes by the capacity.
static int64_t RangeOf(const m2World* world, const m2StateBlock* in, const m2StateArray* array)
{
    bool index = array->check == (uint8_t)m2_check_index ||
                 array->check == (uint8_t)m2_check_indexOrNone ||
                 array->check == (uint8_t)m2_check_pairKey;
    return in != NULL && index && array->range < (uint8_t)M2_STATE_EXTENTS
               ? (int64_t)in->counts
                     .at[array->range < (uint8_t)M2_STATE_POOLS ? m2SlotsOf((m2Extent)array->range)
                                                                : (m2Extent)array->range]
               : (int64_t)m2StateExtent(world, array->range);
}

// Checks the rows of a snapshot of 1.9 that belong to live slots.
M2_NODISCARD static bool CheckLiveRows(const m2World* world, const m2StateBlock* in,
                                       const m2StateArray* array, const uint8_t* data,
                                       m2StateBounds bounds)
{
    const int32_t* rowOf = world->restoreRows[array->extent];
    int32_t used = in->counts.at[m2SlotsOf((m2Extent)array->extent)];
    for (int32_t slot = 0; slot < used; ++slot)
    {
        if (rowOf[slot] >= 0 &&
            !m2StateCheckElements(data + (size_t)slot * array->elementSize, 1, array->elementSize,
                                  (m2Check)array->check, bounds))
        {
            return false;
        }
    }
    return true;
}

bool m2StateValidate(const m2World* world, const m2StateBlock* in)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    const uint8_t* data = in->bytes;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if (!InSnapshot(world, array))
        {
            continue;
        }
        m2StateBounds bounds = {RangeOf(world, in, array), in->counts.at[m2_extent_shapeSlot]};
        bool valid = true;
        if ((array->flags & M2_STATE_POINTER) != 0 && IsRow(array) && in->full)
        {
            valid = CheckLiveRows(world, in, array, data, bounds);
        }
        else if (!IsRing(array)) // m2SnapshotCheck reads each freed place
        {
            valid = m2StateCheckElements(data, CountIn(&in->counts, array), array->elementSize,
                                         (m2Check)array->check, bounds);
        }
        if (!valid)
        {
            return false;
        }
        data += Stride(world, in, array);
    }
    return true;
}

// The row a field lies in, and where that row's array starts in the block;
// null when the field is not in this world's snapshots.
static const m2StateArray* FindArray(const m2World* world, const m2StateBlock* in, size_t offset,
                                     size_t* at)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    *at = 0;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if (!InSnapshot(world, array))
        {
            continue;
        }
        // An inline field may be one member of the struct a row holds.
        size_t held = (array->flags & M2_STATE_POINTER) != 0 ? 1 : (size_t)array->elementSize;
        if (offset >= array->offset && offset < array->offset + held)
        {
            return array;
        }
        *at += Stride(world, in, array);
    }
    return NULL;
}

const uint8_t* m2StateIncoming(const m2World* world, const m2StateBlock* in, const void* field)
{
    size_t offset = (size_t)((const uint8_t*)field - (const uint8_t*)world);
    size_t at = 0;
    const m2StateArray* array = FindArray(world, in, offset, &at);
    return array != NULL ? in->bytes + at + (offset - array->offset) : NULL;
}

m2StateColumn m2StateIncomingColumn(const m2World* world, const m2StateBlock* in, const void* field)
{
    // As FreshElements fills them; no row's element is larger.
    static const uint8_t zeros[sizeof(m2ShapeGeometry)] = {0};
    static const int32_t none = -1;
    size_t at = 0;
    const m2StateArray* array =
        FindArray(world, in, (size_t)((const uint8_t*)field - (const uint8_t*)world), &at);
    if (array == NULL)
    {
        return (m2StateColumn){NULL, NULL, NULL, 0};
    }
    // With every slot live, a slot's row is the slot.
    bool rows = (array->flags & M2_STATE_POINTER) != 0 && IsRow(array) &&
                in->counts.at[array->extent] < in->counts.at[m2SlotsOf((m2Extent)array->extent)];
    M2_ASSERT(!rows || array->elementSize <= sizeof(zeros));
    const uint8_t* fresh = zeros;
    if (array->check == (uint8_t)m2_check_transform)
    {
        fresh = (const uint8_t*)&s_identity;
    }
    else if ((array->flags & M2_STATE_NONE) != 0)
    {
        fresh = (const uint8_t*)&none;
    }
    return (m2StateColumn){in->bytes + at, rows ? world->restoreRows[array->extent] : NULL, fresh,
                           array->elementSize};
}
