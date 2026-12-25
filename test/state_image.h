// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A world's snapshot state laid out flat: every array of the state table at
// its capacity, in table order. A test edits a field at the place its index
// says, dead slots' rows and never-used ones included, and packs the image
// into a snapshot.

#ifndef MAUL2D_TEST_STATE_IMAGE_H
#define MAUL2D_TEST_STATE_IMAGE_H

#include "helpers.h"
#include "state_block.h"
#include "world_internal.h"
#include "world_state.h"

#include "maul2d/maul2d.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static inline int64_t ImageSize(const m2World* world)
{
    size_t bytes = 0;
    return m2StateSnapshotBytes(world, &bytes) ? (int64_t)bytes : 0;
}

// One array of the state table: its memory in a world and its bytes, 0 for
// one that is not in the world's snapshots.
static inline uint8_t* ImageArray(m2World* world, const m2StateArray* array, size_t* bytes)
{
    *bytes = 0;
    if ((array->flags & M2_STATE_SNAPSHOT) == 0 || !m2StatePresent(world, array->flags))
    {
        return NULL;
    }
    uint8_t* data = (uint8_t*)world + array->offset;
    *bytes = array->elementSize;
    if ((array->flags & M2_STATE_POINTER) != 0)
    {
        *bytes *= m2StateExtent(world, array->extent);
        data = *(uint8_t**)(void*)data;
    }
    return data;
}

// Copies the world's state into its image, or an image into the world.
static inline void CopyImage(m2World* world, uint8_t* image, bool intoWorld)
{
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    for (size_t i = 0; i < rows; ++i)
    {
        size_t bytes = 0;
        uint8_t* data = ImageArray(world, &table[i], &bytes);
        if (bytes > 0)
        {
            memcpy(intoWorld ? data : image, intoWorld ? image : data, bytes);
        }
        image += bytes;
    }
}

// Where the world's image holds a field, a world member such as
// &world->bodies.alive; NULL for one that is not in its snapshots.
static inline uint8_t* ImageField(const m2World* world, uint8_t* image, const void* field)
{
    size_t offset = (size_t)((const uint8_t*)field - (const uint8_t*)world);
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        size_t bytes = 0;
        (void)ImageArray((m2World*)(uintptr_t)world, array, &bytes);
        size_t held = (array->flags & M2_STATE_POINTER) != 0 ? 1 : (size_t)array->elementSize;
        if (bytes > 0 && offset >= array->offset && offset < array->offset + held)
        {
            return image + (offset - array->offset);
        }
        image += bytes;
    }
    return NULL;
}

// A world of the same shape as another.
static inline m2World* SameShape(const m2World* world)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = world->bodies.bodyCapacity;
    def.shapeCapacity = world->shapes.shapeCapacity;
    def.jointCapacity = world->joints.jointCapacity;
    def.particleCapacity = world->particles.particleCapacity;
    def.particleRadius = world->particles.particleRadius;
    def.waterVolumeCapacity = world->volumes.wvCapacity;
    return NewWorld(&def);
}

// Packs an image of the world's shape into a snapshot, checking nothing but
// its cursors, which say how much of each array there is: they must be ones
// a world can have. Returns the snapshot's size; the caller frees *out.
static inline int64_t PackImage(const m2World* world, uint8_t* image, uint8_t** out)
{
    m2World* twin = SameShape(world);
    CopyImage(twin, image, true);
    int64_t size = SnapshotBytes(twin);
    int64_t written = 0;
    *out = (uint8_t*)malloc((size_t)size);
    bool packed = *out != NULL && m2World_Snapshot(twin, *out, size, &written) == m2_success;
    m2DestroyWorld(twin);
    return packed ? written : 0;
}

#endif // MAUL2D_TEST_STATE_IMAGE_H
