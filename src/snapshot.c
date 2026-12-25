// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Snapshots and hashing: the header around the state table's arrays, what
// a restore accepts, and the world hashes built on the same table.

#include "snapshot.h"

#include "fpenv.h"
#include "joint.h"
#include "joint_edges.h"
#include "journal.h"
#include "snapshot_check.h"
#include "state_block.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define M2_SNAPSHOT_MAGIC M2_STATE_MAGIC('M', '2', 'S', 'N')

#define M2_SNAPSHOT_VERSION 12u

// The one older form still read, that of 1.9: this release continues it on
// the same bits. A release that changes a result must stop reading it.
#define M2_SNAPSHOT_1_9_ABI     (UINT32_C(0x80000000) | (UINT32_C(1) << 16) | UINT32_C(9))
#define M2_SNAPSHOT_1_9_VERSION 11u

// --- Snapshot -------------------------------------------------------------------

// The header says which release, which build and which world shape wrote
// the bytes, and how much of each array follows; everything else, pool
// cursors included, is the state table's. The world shape is the capacities
// and the particle radius, which sets the particle state a world can make
// (spring rest lengths, triad spawn corners) and is the one def setting the
// restore check measures by. It is held widened to a double, which keeps
// the header free of padding. A snapshot of 1.9 has this part alone.
typedef struct m2SnapshotShape
{
    m2StatePrefix prefix;
    uint64_t configHash;
    int32_t capacities[6];
    double particleRadius;
} m2SnapshotShape;

_Static_assert(sizeof(m2SnapshotShape) == 56, "snapshot header must be padding-free");

typedef struct m2SnapshotHeader
{
    m2SnapshotShape shape;
    uint64_t size; // of the whole snapshot, this header included
    m2StateCounts counts;
    int32_t zero; // keeps the header a multiple of 8
} m2SnapshotHeader;

_Static_assert(sizeof(m2SnapshotHeader) == 56 + 8 + 4 * (size_t)M2_STATE_EXTENTS + 4 &&
                   sizeof(m2SnapshotHeader) % 8 == 0,
               "snapshot header must be padding-free");

static void WorldCapacities(const m2World* world, int32_t capacities[6])
{
    capacities[0] = world->bodies.bodyCapacity;
    capacities[1] = world->shapes.shapeCapacity;
    capacities[2] = world->joints.jointCapacity;
    capacities[3] = world->particles.particleCapacity;
    capacities[4] = world->volumes.wvCapacity;
    capacities[5] = world->contacts.pairCapacity;
}

static uint64_t ConfigHash(uint32_t formatVersion)
{
    // Everything that changes what the serialized bytes MEAN, and
    // nothing that does not (SIMD backend and worker count are
    // deliberately absent: the format is portable across them). The
    // ABI version that wrote the bytes is the prefix's, not part of this.
    uint64_t h = 0xCBF29CE484222325ull;
    int32_t version = (int32_t)formatVersion;
    int32_t realSize = (int32_t)sizeof(float);
    int32_t posSize = (int32_t)sizeof(double);
    const char* fpPolicy = "contract-off;no-fast-math;explicit-fma";
    h = m2Hash64(h, &version, 4);
    h = m2Hash64(h, &realSize, 4);
    h = m2Hash64(h, &posSize, 4);
    h = m2Hash64(h, fpPolicy, (int32_t)strlen(fpPolicy));
    return h;
}

// The most bytes a snapshot of the world can take, its header and the state
// table's arrays, from the world's capacities; INT64_MAX when they do not
// fit a size_t. A world m2CreateWorld accepted has a size below INT64_MAX.
static int64_t SnapshotBytes(const m2World* world)
{
    size_t block = 0;
    if (!m2StateSnapshotBytes(world, &block) ||
        block > (size_t)INT64_MAX - sizeof(m2SnapshotHeader))
    {
        return INT64_MAX;
    }
    return (int64_t)(sizeof(m2SnapshotHeader) + block);
}

bool m2SnapshotFits(const m2World* world)
{
    return SnapshotBytes(world) < INT64_MAX;
}

static M2_NOINLINE int64_t WorldGetSnapshotSizeWorker(const m2World* world)
{
    return world != NULL ? SnapshotBytes(world) : 0;
}

int64_t m2World_GetSnapshotSize(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    int64_t result = WorldGetSnapshotSizeWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

// Zeroes the part of the caller's buffer no snapshot is in: the rest behind
// one, and after a failure, which writes none of its bytes, the whole
// capacity, so no bytes of an earlier snapshot are left to read as this one.
static void ClearSnapshotBuffer(void* buffer, int64_t capacity)
{
    if (buffer != NULL && capacity > 0 && m2SizeFitsMemory(capacity))
    {
        memset(buffer, 0, (size_t)capacity);
    }
}

static M2_NOINLINE m2Result WorldSnapshotWorker(const m2World* world, void* buffer,
                                                int64_t capacity, int64_t* bytesOut)
{
    // No buffer of no capacity measures, as a list call does.
    if (bytesOut == NULL || world == NULL || capacity < 0 || (buffer == NULL && capacity > 0))
    {
        ClearSnapshotBuffer(buffer, capacity);
        if (bytesOut != NULL)
        {
            *bytesOut = 0;
        }
        return m2Refuse(world, m2_errorInvalid);
    }
    *bytesOut = 0;
    m2SnapshotHeader header;
    memset(&header, 0, sizeof(header));
    m2StateCount(world, &header.counts);
    int64_t size = (int64_t)(sizeof(header) + m2StateBytes(world, &header.counts));
    if (buffer == NULL || capacity < size)
    {
        ClearSnapshotBuffer(buffer, capacity);
        *bytesOut = size; // the size a buffer must have
        return m2_errorCapacity;
    }

    header.shape.prefix =
        m2MakeStatePrefix(M2_SNAPSHOT_MAGIC, M2_SNAPSHOT_VERSION, (int32_t)sizeof(header));
    header.shape.configHash = ConfigHash(M2_SNAPSHOT_VERSION);
    WorldCapacities(world, header.shape.capacities);
    header.shape.particleRadius = (double)world->particles.particleRadius;
    header.size = (uint64_t)size;

    uint8_t* out = buffer;
    memcpy(out, &header, sizeof(header));
    m2StateSave(world, &header.counts, out + sizeof(header));
    // A program that stores or sends its whole buffer must not pass on what
    // the memory behind the snapshot held. The clearing stops at the size a
    // host asks for, m2World_GetSnapshotSize: a program that names a larger
    // capacity than it has is not written past its memory.
    int64_t most = SnapshotBytes(world);
    ClearSnapshotBuffer(out + size, (capacity < most ? capacity : most) - size);
    *bytesOut = size; // at most capacity
    return m2_success;
}

m2Result m2World_Snapshot(const m2World* world, void* bufferOut, int64_t capacity,
                          int64_t* bytesOut)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = WorldSnapshotWorker(world, bufferOut, capacity, bytesOut);
    m2FloatEnvLeave(env);
    return result;
}

// Whether untrusted bytes are a snapshot of 1.9, by its prefix.
M2_NODISCARD static bool IsFrom1_9(const void* buffer, int64_t size)
{
    m2StatePrefix prefix;
    if (size < (int64_t)sizeof(prefix))
    {
        return false;
    }
    memcpy(&prefix, buffer, sizeof(prefix));
    return prefix.magic == M2_SNAPSHOT_MAGIC && prefix.abiVersion == M2_SNAPSHOT_1_9_ABI &&
           prefix.formatVersion == M2_SNAPSHOT_1_9_VERSION;
}

// Reads the header of untrusted bytes and opens the arrays behind it.
// *sizeOut is the snapshot's own size, header included.
static m2Result OpenSnapshot(m2World* world, const void* buffer, int64_t size, m2StateBlock* block,
                             int64_t* sizeOut)
{
    // Only the minor version that wrote a snapshot reads it, but for 1.9's.
    bool old = IsFrom1_9(buffer, size);
    m2SnapshotHeader header;
    memset(&header, 0, sizeof(header));
    size_t headerBytes = old ? sizeof(header.shape) : sizeof(header);
    m2Result prefix = old ? m2_success
                          : m2CheckStatePrefix(buffer, size, M2_SNAPSHOT_MAGIC, M2_SNAPSHOT_VERSION,
                                               (int32_t)sizeof(header));
    if (prefix != m2_success)
    {
        return prefix;
    }
    if (size < (int64_t)headerBytes)
    {
        return m2_errorFormat;
    }
    memcpy(&header, buffer, headerBytes);
    if (header.shape.prefix.headerBytes != (uint32_t)headerBytes)
    {
        return m2_errorFormat;
    }
    if (header.shape.configHash != ConfigHash(old ? M2_SNAPSHOT_1_9_VERSION : M2_SNAPSHOT_VERSION))
    {
        return m2_errorVersion; // a build whose bytes mean something else
    }
    int32_t capacities[6];
    WorldCapacities(world, capacities);
    if (memcmp(header.shape.capacities, capacities, sizeof(capacities)) != 0 ||
        !(header.shape.particleRadius == (double)world->particles.particleRadius))
    {
        return m2_errorFormat; // another world shape
    }
    size_t blockBytes = 0;
    if (!m2SizeFitsMemory(size) ||
        !m2StateOpen(world, (const uint8_t*)buffer + headerBytes, (size_t)size - headerBytes,
                     old ? NULL : &header.counts, block, &blockBytes))
    {
        return m2_errorFormat;
    }
    *sizeOut = (int64_t)(headerBytes + blockBytes);
    // A snapshot of 1.9 has one size. A later one says its own, and what a
    // larger buffer holds behind it is not read.
    if (old ? size != *sizeOut : (header.size != (uint64_t)*sizeOut || header.zero != 0))
    {
        return m2_errorFormat;
    }
    return m2_success;
}

static M2_NOINLINE m2Result WorldRestoreWorker(m2World* world, const void* buffer, int64_t size)
{
    m2Result writer = m2CheckWriter(world);
    if (writer != m2_success)
    {
        return writer;
    }
    if (buffer == NULL)
    {
        return m2Refuse(world, m2_errorInvalid);
    }
    // From here on the bytes are untrusted input: refusing them is no
    // misuse of the API, so nothing is counted.
    // Hostile bytes are checked before any of them land: the header, how
    // much of each array there is, every row the table describes, cursors
    // included, then how the rows fit together.
    m2StateBlock block;
    int64_t own = 0;
    m2Result opened = OpenSnapshot(world, buffer, size, &block, &own);
    if (opened != m2_success)
    {
        return opened;
    }
    if (!m2StateValidate(world, &block) || !m2SnapshotCheck(world, &block))
    {
        return m2_errorFormat;
    }
    // The adjacency lists are derived: emptied while the world still says
    // which slots they use, and linked again from the joints that landed.
    m2ClearJointEdges(world);
    m2StateLoad(world, &block);
    m2LinkJoints(world);

    // Restores are first-class journal citizens: the tape carries the
    // snapshot itself, so rollback-heavy sessions replay bit-exactly.
    // The price is tape size, and that is the caller's tradeoff.
    m2JournalRecordRestore(world, buffer, own);

    // The last step's events belong to an abandoned timeline: cleared on
    // restore, emitted again by the steps simulated again. The end events
    // queued for the next step came with the snapshot.
    world->events.beginEventCount = 0;
    world->events.endEventCount = 0;
    world->events.sensorBeginCount = 0;
    world->events.sensorEndCount = 0;
    world->events.jointBreakEventCount = 0;
    return m2_success;
}

m2Result m2World_Restore(m2World* world, const void* buffer, int64_t size)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = WorldRestoreWorker(world, buffer, size);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE uint64_t WorldHashWorker(const m2World* world)
{
    return world != NULL ? m2StateHash(world, m2_hashAll) : 0;
}

uint64_t m2World_Hash(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    uint64_t result = WorldHashWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

// Subsystem hashes: independent seeds on purpose (the total is not
// a function of the parts).
static M2_NOINLINE m2WorldHashParts WorldGetHashPartsWorker(const m2World* world)
{
    m2WorldHashParts parts;
    memset(&parts, 0, sizeof(parts));
    if (world == NULL)
    {
        return parts;
    }
    parts.world = m2StateHash(world, m2_hashWorld);
    parts.bodies = m2StateHash(world, m2_hashBodies);
    parts.contacts = m2StateHash(world, m2_hashContacts);
    parts.joints = m2StateHash(world, m2_hashJoints);
    parts.particles = m2StateHash(world, m2_hashParticles);
    parts.volumes = m2StateHash(world, m2_hashVolumes);
    return parts;
}

m2WorldHashParts m2World_GetHashParts(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2WorldHashParts result = WorldGetHashPartsWorker(world);
    m2FloatEnvLeave(env);
    return result;
}
