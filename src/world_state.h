// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's state table: every array the world owns, with its element
// size, its length and whether it is snapshot state. Allocation,
// release, the snapshot walk and the memory footprint all come from the
// one table in world_state.c, so a new array is one struct field and one
// table row.

#ifndef MAUL2D_SRC_WORLD_STATE_H
#define MAUL2D_SRC_WORLD_STATE_H

#include "world_hash.h"
#include "world_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// How many elements an array holds, as a function of the capacities. The
// first ones are those of a snapshot's arrays, in the order of the counts
// in its header, so their order is part of the format.
typedef enum m2Extent
{
    // The rows of the id pools: a snapshot holds those of the live objects,
    // in slot order. A dead slot's row is never read, so none is written.
    m2_extent_body,
    m2_extent_shape,
    m2_extent_chain, // chain slots: as many as shape slots
    m2_extent_joint,
    m2_extent_particle,
    m2_extent_waterVolume,
    // What a pool keeps of a slot dead or alive, in the same order: a
    // snapshot holds the slots below the pool's high-water mark. The rest
    // were never used.
    m2_extent_bodySlot,
    m2_extent_shapeSlot,
    m2_extent_chainSlot,
    m2_extent_jointSlot,
    m2_extent_particleSlot,
    m2_extent_waterVolumeSlot,
    // Their rings of free places, in the same order: a snapshot holds the
    // freed ones, in the order they are handed out. The places never used
    // come before them in the ring, ascending, and are not written.
    m2_extent_bodyRing,
    m2_extent_shapeRing,
    m2_extent_chainRing,
    m2_extent_jointRing,
    m2_extent_particleRing,
    m2_extent_waterVolumeRing,
    // The lists: a snapshot holds their elements up to their count.
    m2_extent_moved,
    m2_extent_pair,
    m2_extent_contactEnd,
    m2_extent_sensorEnd,
    m2_extent_particleSpring,
    m2_extent_particleTriad,
    // The nodes of each broadphase tree, up to the highest ever taken.
    m2_extent_treeNode0,
    m2_extent_treeNode1,
    m2_extent_treeNode2,
    M2_STATE_EXTENTS, // how many a snapshot's header counts

    m2_extent_one = M2_STATE_EXTENTS,
    m2_extent_treeNode, // any tree's nodes, as a range
    m2_extent_jointEdge,
    m2_extent_particleStage,
    m2_extent_particlePair,
    m2_extent_particleBody,
    m2_extent_constraintBytes,
    m2_extent_contactBlockBytes,
    m2_extent_jointBlockBytes,
    m2_extent_markBytes,
} m2Extent;

#define M2_STATE_SNAPSHOT  0x01u // walked by snapshots and restores
#define M2_STATE_PARTICLES 0x02u // exists only when the world has particles
#define M2_STATE_FLUIDS    0x04u // exists only when the world has water volumes
#define M2_STATE_POINTER   0x08u // the field points at the array; else it is inline
#define M2_STATE_HASH      0x10u // folded into m2World_Hash (m2StateHash)
#define M2_STATE_NONE      0x20u // a place not in use holds -1; else state_block.c says what

typedef struct m2StateArray
{
    uint32_t offset;      // of the field in m2World
    uint32_t elementSize; // bytes per element (inline: bytes of the field)
    uint8_t extent;       // m2Extent
    uint8_t extra;        // elements allocated beyond the extent, never walked
    uint8_t flags;
    uint8_t check; // m2Check, validated on restore
    uint8_t range; // m2Extent the checked values index into
} m2StateArray;

// The table's rows, in snapshot byte order. countOut receives how many.
const m2StateArray* m2StateTable(size_t* countOut);

// How many elements an extent has in this world, by its capacities, and
// whether the world has the arrays with these flags at all.
size_t m2StateExtent(const m2World* world, uint8_t extent);
M2_NODISCARD bool m2StatePresent(const m2World* world, uint8_t flags);

// Allocates every array, sized from the capacities already set in the
// world, and adds them to its memory footprint. Returns false when an
// allocation is refused; m2StateFree releases whatever was allocated.
M2_NODISCARD bool m2StateAllocate(m2World* world);
void m2StateFree(m2World* world);

// Checks one body slot against the same rules a restore applies, so a
// creation that checked its def can assert it wrote a slot a snapshot of
// the world will restore.
M2_NODISCARD bool m2StateBodyValid(const m2World* world, int32_t index);

// Folds the state the table marks as hashed into one hash: per-object
// arrays by live slot, keyed by the slot index; counted arrays up to their
// count, keyed by it; and each pool's identity (its cursors, free queue in
// order and generations), which decides where the next object lands.
uint64_t m2StateHash(const m2World* world, m2HashPart part);

#endif // MAUL2D_SRC_WORLD_STATE_H
