// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Fuzzes m2World_Restore with hostile snapshot bytes. The first input byte
// picks the form: even, the rest of the input is the snapshot; odd, the
// rest is a list of (offset, byte) edits to a valid snapshot of the fuzz
// scene, which reaches past the header without seeds that a format bump
// would make stale: today's snapshot, or with the second bit set that of
// 1.9, which a restore still reads. The promises:
//   - a refused snapshot changes nothing (the hash stays) and counts no
//     misuse, since the bytes are untrusted;
//   - an accepted one leaves a world that validates, snapshots back to the
//     same bytes (one of 1.9 to bytes that restore to the same state), and
//     steps.

#include "fuzz_scene.h"
#include "old_snapshot.h"

#include "maul2d/maul2d.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static m2World* s_world;
static uint8_t* s_valid;
static uint8_t* s_old; // the same state as 1.9 wrote it
static uint8_t* s_bytes;
static uint8_t* s_again;
static int64_t s_size; // the valid snapshot's own
static int64_t s_most;
static int64_t s_oldSize;

static void Setup(void)
{
    m2WorldDef def = FuzzSceneDef();
    s_world = NewWorld(&def);
    if (s_world == NULL || !BuildFuzzScene(s_world))
    {
        FuzzFail("the fuzz scene builds");
    }
    s_size = SnapshotBytes(s_world);
    s_most = m2World_GetSnapshotSize(s_world);
    s_oldSize = OldSnapshotSize(s_world);
    int64_t room = s_most > s_oldSize ? s_most : s_oldSize;
    s_valid = (uint8_t*)malloc((size_t)s_size);
    s_old = (uint8_t*)malloc((size_t)s_oldSize);
    s_bytes = (uint8_t*)malloc((size_t)room);
    s_again = (uint8_t*)malloc((size_t)s_most);
    if (s_valid == NULL || s_old == NULL || s_bytes == NULL || s_again == NULL ||
        Snapshot(s_world, s_valid, s_size) != s_size)
    {
        FuzzFail("the fuzz scene snapshots");
    }
    WriteOldSnapshot(s_world, s_old);
    if (!Restore(s_world, s_old, s_oldSize) || !Restore(s_world, s_valid, s_size))
    {
        FuzzFail("the fuzz scene restores in both forms");
    }
}

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    if (s_world == NULL)
    {
        Setup();
    }
    if (size == 0)
    {
        return 0;
    }
    const uint8_t* bytes = data + 1;
    int64_t count = (int64_t)(size - 1);
    if ((data[0] & 1u) != 0)
    {
        bool old = (data[0] & 2u) != 0;
        count = old ? s_oldSize : s_size;
        memcpy(s_bytes, old ? s_old : s_valid, (size_t)count);
        for (size_t i = 1; i + 2 < size; i += 3)
        {
            uint32_t offset = ((uint32_t)data[i] | ((uint32_t)data[i + 1] << 8)) % (uint32_t)count;
            s_bytes[offset] = data[i + 2];
        }
        bytes = s_bytes;
    }

    uint64_t hash = m2World_Hash(s_world);
    uint64_t misuse = m2World_GetCounters(s_world).misuseCount;
    m2Result result = m2World_Restore(s_world, bytes, count);
    if (m2World_GetCounters(s_world).misuseCount != misuse)
    {
        FuzzFail("untrusted snapshot bytes count no misuse");
    }
    if (result != m2_success)
    {
        if (m2World_Hash(s_world) != hash)
        {
            FuzzFail("a refused snapshot changes nothing");
        }
        return 0;
    }
    if (!m2World_Validate(s_world))
    {
        FuzzFail("an accepted snapshot leaves a valid world");
    }
    int64_t again = SnapshotBytes(s_world);
    uint32_t format = 0;
    memcpy(&format, bytes + 8, sizeof(format)); // behind the magic and the version
    hash = m2World_Hash(s_world);
    if (Snapshot(s_world, s_again, s_most) != s_most ||
        (format != 11u && (again > count || memcmp(s_again, bytes, (size_t)again) != 0)))
    {
        FuzzFail("an accepted snapshot snapshots back to its bytes");
    }
    if (!Restore(s_world, s_again, again) || m2World_Hash(s_world) != hash)
    {
        FuzzFail("and those restore to the same state");
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        Step(s_world, 1.0f / 60.0f, 4);
    }
    if (!m2World_Validate(s_world))
    {
        FuzzFail("a world from an accepted snapshot steps into a valid world");
    }
    if (!Restore(s_world, s_valid, s_size))
    {
        FuzzFail("the valid snapshot restores");
    }
    return 0;
}
