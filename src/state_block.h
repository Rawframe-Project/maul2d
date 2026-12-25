// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's state arrays as a snapshot holds them: each as far as it is
// in use, by the counts in the snapshot's header. Everything here goes by
// the state table (world_state.h), so a new row is saved, checked and
// restored without a line of its own.

#ifndef MAUL2D_SRC_STATE_BLOCK_H
#define MAUL2D_SRC_STATE_BLOCK_H

#include "world_internal.h"
#include "world_state.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// How many id pools there are; the first extents are their rows.
#define M2_STATE_POOLS ((int32_t)m2_extent_bodySlot)

// What an id pool keeps of every slot, the ring of its free places, and a
// tree's nodes.
static inline m2Extent m2SlotsOf(m2Extent pool)
{
    return (m2Extent)((int)pool + (int)m2_extent_bodySlot);
}

static inline m2Extent m2RingOf(m2Extent pool)
{
    return (m2Extent)((int)pool + (int)m2_extent_bodyRing);
}

static inline m2Extent m2TreeExtent(int32_t tree)
{
    return (m2Extent)((int)m2_extent_treeNode0 + tree);
}

// How many elements of each extent a snapshot holds.
typedef struct m2StateCounts
{
    int32_t at[M2_STATE_EXTENTS];
} m2StateCounts;

// An incoming snapshot's state arrays, which are read in place. `counts`
// says how many elements of each there are to read. They lie one behind the
// other, each as long as its count, or, in a snapshot of 1.9 (`full`), as
// long as its capacity with a row for every slot, dead ones too.
typedef struct m2StateBlock
{
    const uint8_t* bytes;
    m2StateCounts counts;
    bool full;
} m2StateBlock;

// One array of a block, read by slot (m2StateCell): `rows` says which row
// holds a slot's element, null when the elements lie by their index.
typedef struct m2StateColumn
{
    const uint8_t* bytes;
    const int32_t* rows;
    const uint8_t* fresh; // the element of a slot without a row
    size_t elementSize;
} m2StateColumn;

// The element of a slot, or of a list or tree at an index, which must lie
// within what the block holds. A dead slot reads as creation leaves one.
// The bytes may be unaligned. `size` is
// the element's: a constant to the caller, which spares a multiplication.
static inline const uint8_t* m2StateCell(m2StateColumn column, int32_t slot, size_t size)
{
    M2_ASSERT(size == column.elementSize);
    int32_t row = column.rows != NULL ? column.rows[slot] : slot;
    return row >= 0 ? column.bytes + (size_t)row * size : column.fresh;
}

// Fills every array of freshly allocated, zeroed state with what a place
// never used holds, and every pool's ring with all of its places.
void m2StateSeed(m2World* world);

// The most bytes the snapshot state can take, from the capacities already
// set in the world alone, so a def is measured before anything is
// allocated. Returns false when the sum does not fit a size_t.
M2_NODISCARD bool m2StateSnapshotBytes(const m2World* world, size_t* bytesOut);

// How much of each array a snapshot of the world holds now, and the bytes
// they take.
void m2StateCount(const m2World* world, m2StateCounts* counts);
size_t m2StateBytes(const m2World* world, const m2StateCounts* counts);

// Copies the snapshot state into out, which has room for m2StateBytes.
void m2StateSave(const m2World* world, const m2StateCounts* counts, uint8_t* out);

// Takes the counts of an incoming snapshot's header, or for one of 1.9,
// which has none, what its cursors say (counts is then null). Returns false
// when one is out of its pool, or the block's cursors say another; no array
// is read by a count before it is checked. Which row holds which slot goes
// into the world's restoreRows. `size` is how many bytes there are; those
// past the block's own are never read. *bytesOut is what the block takes.
M2_NODISCARD bool m2StateOpen(m2World* world, const uint8_t* bytes, size_t size,
                              const m2StateCounts* counts, m2StateBlock* block, size_t* bytesOut);

// Checks an open block against the table before any of it lands: every
// index within the slots ever used, every flag a flag, every count
// within its capacity, every number within its range.
M2_NODISCARD bool m2StateValidate(const m2World* world, const m2StateBlock* in);

// Lands a block m2StateValidate and m2SnapshotCheck accepted. What it leaves
// out of the slots, the rings and the trees goes back to what creation puts
// there; the rows of slots without a live object are never read.
void m2StateLoad(m2World* world, const m2StateBlock* in);

// The freed places of a pool in an open block, in the order they are handed
// out (m2StateFreedSlot).
typedef struct m2StateRing
{
    const uint8_t* bytes;
    int32_t first; // where the first lies
    int32_t wrap;  // how many elements lie there before the first follows the last
} m2StateRing;

m2StateRing m2StateFreed(const m2World* world, const m2StateBlock* in, m2Extent pool);

// The k-th freed place, for k below the ring's count. k may go below 0 in a
// snapshot of 1.9, to the places never used that lie before them.
static inline int32_t m2StateFreedSlot(m2StateRing ring, int32_t k)
{
    int64_t at = (int64_t)ring.first + k;
    at += at < 0 ? ring.wrap : at >= ring.wrap ? -(int64_t)ring.wrap : 0;
    int32_t slot;
    memcpy(&slot, ring.bytes + (size_t)at * sizeof(slot), sizeof(slot));
    return slot;
}

// Where an open snapshot block holds the bytes of one state field (a world
// member such as &world->bodies.alive); NULL when the field is not in this
// world's snapshots. The bytes may be unaligned: read them with memcpy.
const uint8_t* m2StateIncoming(const m2World* world, const m2StateBlock* in, const void* field);

// The array of a field, to read by slot.
m2StateColumn m2StateIncomingColumn(const m2World* world, const m2StateBlock* in,
                                    const void* field);

#endif // MAUL2D_SRC_STATE_BLOCK_H
