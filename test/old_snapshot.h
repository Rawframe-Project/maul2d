// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Writes a world's snapshot as 1.9 did, for the tests of the one older form
// a restore still reads: a 56-byte header, then every array at its
// capacity, as it lies in the world. test_restore holds its bytes to the
// hash of those 1.9.0 wrote for the same scene.

#ifndef MAUL2D_TEST_OLD_SNAPSHOT_H
#define MAUL2D_TEST_OLD_SNAPSHOT_H

#include "state_block.h"
#include "world_internal.h"
#include "world_state.h"

#include "maul2d/maul2d.h"

#include <stdint.h>
#include <string.h>

enum
{
    OLD_HEADER_BYTES = 56
};

static inline int64_t OldSnapshotSize(const m2World* world)
{
    size_t arrays = 0;
    return m2StateSnapshotBytes(world, &arrays) ? OLD_HEADER_BYTES + (int64_t)arrays : 0;
}

// Where a block of 1.9's arrays holds a field.
static inline uint8_t* OldField(const m2World* world, uint8_t* arrays, const void* field)
{
    m2StateBlock block;
    memset(&block, 0, sizeof(block));
    block.bytes = arrays;
    block.full = true;
    return (uint8_t*)(uintptr_t)m2StateIncoming(world, &block, field);
}

static inline uint64_t OldConfigHash(void)
{
    uint64_t h = 0xCBF29CE484222325ull;
    const int32_t words[3] = {11, 4, 8}; // the format, a float and a position's double
    const char* policy = "contract-off;no-fast-math;explicit-fma";
    for (int32_t i = 0; i < 3; ++i)
    {
        h = m2Hash64(h, &words[i], 4);
    }
    return m2Hash64(h, policy, (int32_t)strlen(policy));
}

// Writes OldSnapshotSize(world) bytes.
static inline void WriteOldSnapshot(const m2World* world, uint8_t* out)
{
    const int32_t shapes = world->shapes.shapeCapacity;
    const int32_t capacities[6] = {world->bodies.bodyCapacity,  shapes,
                                   world->joints.jointCapacity, world->particles.particleCapacity,
                                   world->volumes.wvCapacity,   world->contacts.pairCapacity};
    const uint32_t prefix[4] = {0x4E53324Du, 0x80010009u, 11u, OLD_HEADER_BYTES};
    const uint64_t config = OldConfigHash();
    const double radius = (double)world->particles.particleRadius;
    memcpy(out, prefix, sizeof(prefix));
    memcpy(out + 16, &config, sizeof(config));
    memcpy(out + 24, capacities, sizeof(capacities));
    memcpy(out + 48, &radius, sizeof(radius));

    uint8_t* arrays = out + OLD_HEADER_BYTES;
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    uint8_t* at = arrays;
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if ((array->flags & M2_STATE_SNAPSHOT) == 0 || !m2StatePresent(world, array->flags))
        {
            continue;
        }
        const uint8_t* data = (const uint8_t*)world + array->offset;
        size_t bytes = array->elementSize;
        if ((array->flags & M2_STATE_POINTER) != 0)
        {
            data = *(const uint8_t* const*)(const void*)data;
            bytes *= m2StateExtent(world, array->extent);
        }
        memcpy(at, data, bytes);
        at += bytes;
    }
    // A tree's header held its capacity where its mark is now.
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        memcpy(OldField(world, arrays, &world->broadphase.trees[t].nodesUsed),
               &world->broadphase.treeNodeCapacity, sizeof(int32_t));
    }
}

#endif // MAUL2D_TEST_OLD_SNAPSHOT_H
