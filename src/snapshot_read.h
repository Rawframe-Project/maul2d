// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Reads of an incoming snapshot block for its structural check. The bytes
// may be unaligned, so every read goes through memcpy.

#ifndef MAUL2D_SRC_SNAPSHOT_READ_H
#define MAUL2D_SRC_SNAPSHOT_READ_H

#include "dynamic_tree.h"
#include "state_block.h"
#include "world_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

M2_NODISCARD static inline bool InPool(int32_t index, int32_t capacity)
{
    return index >= 0 && index < capacity;
}

// One slot's element of an array, or a list's or a tree's at an index.
static inline void ReadCell(m2StateColumn column, int32_t slot, void* out, size_t size)
{
    memcpy(out, m2StateCell(column, slot, size), size);
}

static inline uint8_t ReadU8(m2StateColumn column, int32_t slot)
{
    return *m2StateCell(column, slot, sizeof(uint8_t));
}

static inline int32_t ReadI32(m2StateColumn column, int32_t slot)
{
    int32_t value;
    ReadCell(column, slot, &value, sizeof(value));
    return value;
}

static inline float ReadF32(m2StateColumn column, int32_t slot)
{
    float value;
    ReadCell(column, slot, &value, sizeof(value));
    return value;
}

static inline uint32_t ReadU32(m2StateColumn column, int32_t slot)
{
    uint32_t value;
    ReadCell(column, slot, &value, sizeof(value));
    return value;
}

static inline uint64_t ReadU64(m2StateColumn column, int32_t slot)
{
    uint64_t value;
    ReadCell(column, slot, &value, sizeof(value));
    return value;
}

static inline m2Vec2 ReadVec2(m2StateColumn column, int32_t slot)
{
    m2Vec2 value;
    ReadCell(column, slot, &value, sizeof(value));
    return value;
}

static inline m2TreeNode ReadNode(m2StateColumn nodes, int32_t index)
{
    m2TreeNode node;
    ReadCell(nodes, index, &node, sizeof(node));
    return node;
}

// The slots of a pool ever used, or the elements of a list or a tree, below
// which every one an array names must lie.
static inline int32_t Held(const m2StateBlock* in, m2Extent extent)
{
    return in->counts.at[(int32_t)extent < M2_STATE_POOLS ? m2SlotsOf(extent) : extent];
}

static inline int32_t InlineI32(const m2World* world, const m2StateBlock* in, const void* field)
{
    int32_t value;
    memcpy(&value, m2StateIncoming(world, in, field), sizeof(value));
    return value;
}

// The incoming copy of a field, in a function that names the world
// `world` and the block `in`; every field the checks read is snapshot
// state in every world that has its pool. Each file that uses it undefines
// it at its end.
#define M2_IN(field) m2StateIncomingColumn(world, in, (const void*)&world->field)

#endif // MAUL2D_SRC_SNAPSHOT_READ_H
