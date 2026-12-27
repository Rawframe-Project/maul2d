// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The structural check of an incoming snapshot, run on its bytes in place
// before any of them land. m2StateValidate has already checked each array
// alone (every index within its pool, every flag a flag); this checks how
// the arrays fit together, so that no later call or step can index past
// a pool, loop forever or overflow a fixed stack:
//   - each free queue holds every freed slot that is not retired, once;
//   - each body's shape list holds exactly its live shapes, with no cycle;
//   - shapes, chains and joints point at live owners, and particle
//     springs and triads at live particles;
//   - each live joint's length, limits and reference hold what its kind
//     keeps there, in the ranges its def and setters give them;
//   - each body's mass data is what its shapes give it, bit for bit, or
//     an override m2Body_SetMassData would have accepted;
//   - each live water volume's box has area, as its def must;
//   - each broadphase tree is a balanced tree whose leaves are exactly the
//     live shapes of enabled bodies of its type, with boxes that contain
//     their children, and its free list holds every other node;
//   - the moved list and its flags agree, and the pairs are ordered and
//     join live shapes in the broadphase;
//   - each pair the next step keeps is one the broadphase would make, by
//     the shapes' kinds, their bodies' types and filters and the joints
//     between their bodies;
//   - each pair's touching flag is its manifold's, and each frozen pair,
//     both ends unmoved and static or asleep for two step ends, holds the
//     manifold its shapes give at their bodies' poses: the step copies it
//     forward instead of computing it;
//   - each end event queued for the next step carries the step count and
//     names two shape slots;
//   - each static body and each sleeping body is still, and only a dynamic
//     body sleeps;
//   - each shape of a static or sleeping body lies inside its fat box at
//     the body's pose: the step refits no such box before it, or a host,
//     queries it.
// The moved list, the pairs, the frozen manifolds and the queued end
// events are checked in snapshot_pairs.c. The bytes may be unaligned, so
// every read goes through memcpy (snapshot_read.h). A snapshot leaves out
// the places never used, so an index past those it holds would read the
// next array: every index read is bounded here too, though m2StateValidate
// has already held each one to them, and the check stands on its own. The
// only memory written is the world's restoreMarks and pairScratch scratch.

#include "snapshot_check.h"

#include "buoyancy.h"
#include "core.h"
#include "dynamic_tree.h"
#include "geometry.h"
#include "joint.h"
#include "mass.h"
#include "snapshot_pairs.h"
#include "snapshot_read.h"
#include "state_block.h"

#include "maul2d/base.h"

#include <string.h>

// --- Free queues ------------------------------------------------------------

// One pool's places in use and its ring of free ones, as the incoming
// bytes have them. A slot whose generation is exhausted retires: it stays
// out of the ring and is counted. The places above the highest one used
// were never handed out, and a snapshot leaves them out: the bytes hold the
// freed places alone.
typedef struct Pool
{
    m2StateColumn alive;       // uint8 per slot
    m2StateColumn generations; // uint32 per slot
    int32_t capacity;
    int32_t head;
    int32_t count;
    bool hasTail; // whether the pool keeps a tail cursor
    int32_t tail; // read only when hasTail
    int32_t retired;
    m2Extent extent; // of the slots; the ring's is m2RingOf(extent)
} Pool;

// The slots in use hold every live one, and the freed part of the ring
// holds each dead, unretired one of them exactly once. Returns the live
// count, or -1.
static int32_t CheckPool(const m2World* world, const m2StateBlock* in, const Pool* pool)
{
    int32_t used = Held(in, pool->extent);
    int32_t freed = Held(in, m2RingOf(pool->extent));
    int32_t live = 0;
    int32_t exhausted = 0;
    for (int32_t i = 0; i < used; ++i)
    {
        if (ReadU8(pool->alive, i) != 0)
        {
            live += 1;
        }
        else if (ReadU32(pool->generations, i) == M2_LAST_GENERATION)
        {
            exhausted += 1;
        }
    }
    // Each count is checked against the capacity before this, but their sum
    // reaches three times a capacity no checked product bounds (bodies,
    // joints, water volumes), so the sums are taken in 64 bits.
    int32_t cursors = pool->capacity > 0 ? pool->capacity : 1;
    if (!InPool(pool->head, cursors) || pool->count < 0 || exhausted != pool->retired ||
        (int64_t)live + pool->count + pool->retired != pool->capacity ||
        (pool->hasTail && (!InPool(pool->tail, cursors) ||
                           pool->tail != ((int64_t)pool->head + pool->count) % cursors)))
    {
        return -1;
    }
    uint8_t* marks = world->restoreMarks;
    memset(marks, 0, (size_t)used);
    const uint8_t* ring = m2StateFreed(world, in, pool->extent);
    for (int32_t k = 0; k < freed; ++k)
    {
        int32_t slot = m2StateFreedSlot(ring, k);
        if (!InPool(slot, used))
        {
            return -1;
        }
        bool retiredSlot = ReadU32(pool->generations, slot) == M2_LAST_GENERATION;
        if (ReadU8(pool->alive, slot) != 0 || retiredSlot || marks[slot] != 0)
        {
            return -1;
        }
        marks[slot] = 1;
    }
    return live;
}

// Each end of `count` links, `ends` arrays of particle slots, is a live
// particle. m2StateValidate has checked count against the links' capacity.
M2_NODISCARD static bool LinksJoinLive(int32_t particles, m2StateColumn alive,
                                       const m2StateColumn* ends, int32_t endCount, int32_t count,
                                       int32_t capacity)
{
    M2_ASSERT(count >= 0 && count <= capacity);
    (void)capacity;
    for (int32_t k = 0; k < count; ++k)
    {
        for (int32_t e = 0; e < endCount; ++e)
        {
            int32_t p = ReadI32(ends[e], k);
            if (!InPool(p, particles) || ReadU8(alive, p) == 0)
            {
                return false;
            }
        }
    }
    return true;
}

// A spring's rest length and a triad's spawn corners hold what a fill
// makes: a rest length above 0 and at most one particle diameter, and
// corners within one lattice stride of their centroid on each axis. The
// header has matched the snapshot's particle radius to this world's, and
// the counts are already in range.
M2_NODISCARD static bool LinkShapesInRange(const m2World* world, const m2StateBlock* in)
{
    float diameter = 2.0f * world->particles.particleRadius;
    float stride = 0.75f * diameter; // the fill's lattice stride
    m2StateColumn rests = M2_IN(particles.particleSpringRest);
    int32_t springs = InlineI32(world, in, &world->particles.particleSpringCount);
    for (int32_t k = 0; k < springs; ++k)
    {
        float rest = ReadF32(rests, k);
        if (!(rest > 0.0f && rest <= diameter))
        {
            return false;
        }
    }
    const m2StateColumn corners[3] = {M2_IN(particles.particleTriadPA),
                                      M2_IN(particles.particleTriadPB),
                                      M2_IN(particles.particleTriadPC)};
    int32_t triads = InlineI32(world, in, &world->particles.particleTriadCount);
    for (int32_t k = 0; k < triads; ++k)
    {
        for (int32_t c = 0; c < 3; ++c)
        {
            m2Vec2 corner = ReadVec2(corners[c], k);
            if (!(m2AbsF(corner.x) <= stride && m2AbsF(corner.y) <= stride))
            {
                return false;
            }
        }
    }
    return true;
}

// Every flag byte or word holds only the bits the library defines: a
// joint's flags, a body's linear locks and, in a world with particles,
// each particle's behavior flags.
M2_NODISCARD static bool CheckFlagBits(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn jointFlags = M2_IN(joints.jointFlags);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if ((ReadU8(jointFlags, j) & ~M2_JOINT_FLAGS) != 0)
        {
            return false;
        }
    }
    m2StateColumn locks = M2_IN(bodies.motionLocks);
    for (int32_t b = 0; b < Held(in, m2_extent_body); ++b)
    {
        if ((ReadU8(locks, b) & ~M2_LOCKS) != 0)
        {
            return false;
        }
    }
    if (world->particles.particleCapacity == 0)
    {
        return true;
    }
    m2StateColumn particleFlags = M2_IN(particles.particleFlags);
    for (int32_t p = 0; p < Held(in, m2_extent_particle); ++p)
    {
        if ((ReadU32(particleFlags, p) & ~M2_PARTICLE_FLAGS) != 0)
        {
            return false;
        }
    }
    return true;
}

// Springs and triads join live particles only, as a particle's death
// leaves them: one with a dead end would push that slot's velocity and
// latch onto the next particle emitted there.
M2_NODISCARD static bool CheckParticleLinks(const m2World* world, const m2StateBlock* in)
{
    int32_t particles = Held(in, m2_extent_particle);
    m2StateColumn alive = M2_IN(particles.particleAlive);
    const m2StateColumn springs[2] = {M2_IN(particles.particleSpringA),
                                      M2_IN(particles.particleSpringB)};
    const m2StateColumn triads[3] = {M2_IN(particles.particleTriadA),
                                     M2_IN(particles.particleTriadB),
                                     M2_IN(particles.particleTriadC)};
    return LinksJoinLive(particles, alive, springs, 2,
                         InlineI32(world, in, &world->particles.particleSpringCount),
                         world->particles.particleSpringCapacity) &&
           LinksJoinLive(particles, alive, triads, 3,
                         InlineI32(world, in, &world->particles.particleTriadCount),
                         world->particles.particleTriadCapacity) &&
           LinkShapesInRange(world, in);
}

// Each live water volume's box passes the test m2CreateWaterVolume puts its
// def's box to (m2WaterBoxValid), since no call changes the box later.
M2_NODISCARD static bool VolumeBoxesHaveArea(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(volumes.wvAlive);
    m2StateColumn lowers = M2_IN(volumes.wvLower);
    m2StateColumn uppers = M2_IN(volumes.wvUpper);
    for (int32_t v = 0; v < Held(in, m2_extent_waterVolume); ++v)
    {
        m2WorldAabb box;
        ReadCell(lowers, v, &box.lowerBound, sizeof(box.lowerBound));
        ReadCell(uppers, v, &box.upperBound, sizeof(box.upperBound));
        if (ReadU8(alive, v) != 0 && !m2WaterBoxValid(box))
        {
            return false;
        }
    }
    return true;
}

// The particle and water volume pools, which exist only in worlds that
// have them.
M2_NODISCARD static bool CheckFluidPools(m2World* world, const m2StateBlock* in)
{
    if (world->particles.particleCapacity > 0)
    {
        const Pool particles = {M2_IN(particles.particleAlive),
                                M2_IN(particles.particleGenerations),
                                world->particles.particleCapacity,
                                InlineI32(world, in, &world->particles.particleFreeHead),
                                InlineI32(world, in, &world->particles.particleFreeCount),
                                false,
                                0,
                                InlineI32(world, in, &world->particles.particleRetiredCount),
                                m2_extent_particle};
        int32_t live = CheckPool(world, in, &particles);
        if (live < 0 || live != InlineI32(world, in, &world->particles.particleCount) ||
            !CheckParticleLinks(world, in))
        {
            return false;
        }
    }
    if (world->volumes.wvCapacity > 0)
    {
        const Pool volumes = {M2_IN(volumes.wvAlive),
                              M2_IN(volumes.wvGenerations),
                              world->volumes.wvCapacity,
                              InlineI32(world, in, &world->volumes.wvFreeHead),
                              InlineI32(world, in, &world->volumes.wvFreeCount),
                              false,
                              0,
                              InlineI32(world, in, &world->volumes.wvRetiredCount),
                              m2_extent_waterVolume};
        if (CheckPool(world, in, &volumes) < 0 || !VolumeBoxesHaveArea(world, in))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckPools(m2World* world, const m2StateBlock* in)
{
    const Pool bodies = {M2_IN(bodies.alive),
                         M2_IN(bodies.generations),
                         world->bodies.bodyCapacity,
                         InlineI32(world, in, &world->bodies.freeHead),
                         InlineI32(world, in, &world->bodies.freeCount),
                         true,
                         InlineI32(world, in, &world->bodies.freeTail),
                         InlineI32(world, in, &world->bodies.retiredCount),
                         m2_extent_body};
    const Pool shapes = {M2_IN(shapes.shapeAlive),
                         M2_IN(shapes.shapeGenerations),
                         world->shapes.shapeCapacity,
                         InlineI32(world, in, &world->shapes.shapeFreeHead),
                         InlineI32(world, in, &world->shapes.shapeFreeCount),
                         true,
                         InlineI32(world, in, &world->shapes.shapeFreeTail),
                         InlineI32(world, in, &world->shapes.shapeRetiredCount),
                         m2_extent_shape};
    const Pool joints = {M2_IN(joints.jointAlive),
                         M2_IN(joints.jointGenerations),
                         world->joints.jointCapacity,
                         InlineI32(world, in, &world->joints.jointFreeHead),
                         InlineI32(world, in, &world->joints.jointFreeCount),
                         true,
                         InlineI32(world, in, &world->joints.jointFreeTail),
                         InlineI32(world, in, &world->joints.jointRetiredCount),
                         m2_extent_joint};
    const Pool chains = {M2_IN(chains.chainAlive),
                         M2_IN(chains.chainGenerations),
                         world->shapes.shapeCapacity,
                         InlineI32(world, in, &world->chains.chainFreeHead),
                         InlineI32(world, in, &world->chains.chainFreeCount),
                         true,
                         InlineI32(world, in, &world->chains.chainFreeTail),
                         InlineI32(world, in, &world->chains.chainRetiredCount),
                         m2_extent_chain};
    if (CheckPool(world, in, &bodies) < 0 || CheckPool(world, in, &shapes) < 0 ||
        CheckPool(world, in, &joints) < 0 || CheckPool(world, in, &chains) < 0)
    {
        return false;
    }
    return CheckFluidPools(world, in);
}

// --- Owners and lists -------------------------------------------------------

// Each live body's shape list holds only its own live shapes and ends
// within the pool; together the lists hold every live shape, so no shape
// is on two lists and none is missing. A dead body owns no list.
M2_NODISCARD static bool CheckShapeLists(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn bodyAlive = M2_IN(bodies.alive);
    m2StateColumn heads = M2_IN(bodies.bodyShapeHead);
    m2StateColumn shapeAlive = M2_IN(shapes.shapeAlive);
    m2StateColumn shapeBody = M2_IN(shapes.shapeBody);
    m2StateColumn shapeNext = M2_IN(shapes.shapeNext);
    int32_t shapes = Held(in, m2_extent_shape);
    int32_t listed = 0;
    for (int32_t b = 0; b < Held(in, m2_extent_body); ++b)
    {
        int32_t s = ReadI32(heads, b);
        if (ReadU8(bodyAlive, b) == 0 && s != -1)
        {
            return false;
        }
        for (int32_t steps = 0; s != -1; ++steps)
        {
            if (steps >= shapes || !InPool(s, shapes) || ReadU8(shapeAlive, s) == 0 ||
                ReadI32(shapeBody, s) != b)
            {
                return false;
            }
            listed += 1;
            s = ReadI32(shapeNext, s);
        }
    }
    int32_t live = 0;
    for (int32_t s = 0; s < shapes; ++s)
    {
        live += ReadU8(shapeAlive, s) != 0 ? 1 : 0;
    }
    return listed == live;
}

// A live chain belongs to a live body, and a live shape of a chain shares
// the chain's body.
M2_NODISCARD static bool CheckChains(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn bodyAlive = M2_IN(bodies.alive);
    m2StateColumn chainAlive = M2_IN(chains.chainAlive);
    m2StateColumn chainBody = M2_IN(chains.chainBody);
    m2StateColumn shapeAlive = M2_IN(shapes.shapeAlive);
    m2StateColumn shapeBody = M2_IN(shapes.shapeBody);
    m2StateColumn shapeChain = M2_IN(shapes.shapeChain);
    for (int32_t c = 0; c < Held(in, m2_extent_chain); ++c)
    {
        int32_t body = ReadI32(chainBody, c);
        if (ReadU8(chainAlive, c) != 0 &&
            (!InPool(body, Held(in, m2_extent_body)) || ReadU8(bodyAlive, body) == 0))
        {
            return false;
        }
    }
    for (int32_t s = 0; s < Held(in, m2_extent_shape); ++s)
    {
        int32_t chain = ReadI32(shapeChain, s);
        if (ReadU8(shapeAlive, s) != 0 && chain != -1 &&
            (!InPool(chain, Held(in, m2_extent_chain)) || ReadU8(chainAlive, chain) == 0 ||
             ReadI32(chainBody, chain) != ReadI32(shapeBody, s)))
        {
            return false;
        }
    }
    return true;
}

// A live joint joins two live bodies.
// The fields a joint's kind gives its own meaning, as one joint holds
// them. The state table has already put every one of them in the float
// range.
typedef struct JointFields
{
    uint8_t type;
    float length;
    float lower;
    float upper;
    float reference;
    float correction; // jointDamping
} JointFields;

// The motor and limit kinds keep angle limits (revolute) or translation
// limits (prismatic, wheel) in lower and upper.
M2_NODISCARD static bool LimitsValid(const JointFields* f)
{
    if (f->type == (uint8_t)m2_revoluteJoint)
    {
        return m2ValidAngle(f->lower) && m2ValidAngle(f->upper);
    }
    return m2ValidReach(f->lower) && m2ValidReach(f->upper);
}

// What each kind keeps in the fields it overloads, by the validators its
// def and setters use, or by what the step itself writes there. A field a
// kind never reads needs only the state table's finite check. Ranges
// only, not the order of a pair: a range out of order stays bounded.
// Accumulated state the step grows without a bound (a gear's phase in
// reference, a ratchet's angle and tooth in upper and lower) stays any
// finite value, so every snapshot a world writes restores.
M2_NODISCARD static bool JointKindValid(const JointFields* f)
{
    switch ((m2JointType)f->type)
    {
    case m2_distanceJoint:
        // A rest length set or taken from the anchors; a range from 0, open
        // above when it has no maximum.
        return m2ValidSpan(f->length) && m2ValidReach(f->lower) && f->lower >= 0.0f &&
               ((m2ValidReach(f->upper) && f->upper >= 0.0f) || f->upper == M2_OPEN_LENGTH);
    case m2_revoluteJoint:
    case m2_prismaticJoint:
        return LimitsValid(f) && m2ValidAngle(f->reference);
    case m2_wheelJoint:
        return LimitsValid(f);
    case m2_weldJoint:
        return m2ValidAngle(f->reference);
    case m2_motorJoint:
        // The force budget in length, the angular offset in reference.
        return m2ValidMaxForce(f->length) && m2ValidAngle(f->reference) &&
               m2ValidFraction(f->correction);
    case m2_mouseJoint:
        return m2ValidMaxForce(f->length);
    case m2_gearJoint:
        return m2ValidRatio(f->length);
    case m2_pulleyJoint:
        // The ratio in length, the rope total (one side plus ratio times
        // the other) in reference.
        return m2ValidRatio(f->length) && f->length > 0.0f &&
               m2WithinF(f->reference, 0.0f, (1.0f + f->length) * 2.0f * (float)M2_REACH_LIMIT);
    case m2_ratchetJoint:
        // The tooth pitch in length, its phase in reference.
        return m2ValidRatchetTooth(f->length) && m2ValidAngle(f->reference);
    case m2_filterJoint:
        return true;
    }
    return false;
}

// Each kind's unused impulse slots stay 0, as m2FinishJoint leaves them
// and no solver row for that kind writes them. A slot a kind can write
// (a limit, motor or spring impulse) stays allowed even when its switch
// is off, because turning it off leaves the old impulse there.
typedef struct JointImpulses
{
    m2Vec2 point;
    float motor;
    float lower;
    float upper;
    float spring;
} JointImpulses;

M2_NODISCARD static bool JointImpulsesValid(m2JointType type, const JointImpulses* imp)
{
    bool allowX = true;
    bool allowY = false;
    bool allowMotor = false;
    bool allowLimits = false;
    bool allowSpring = false;
    switch (type)
    {
    case m2_revoluteJoint:
    case m2_prismaticJoint:
        allowY = true;
        allowMotor = true;
        allowLimits = true;
        allowSpring = true;
        break;
    case m2_wheelJoint:
        allowY = true;
        allowMotor = true;
        allowLimits = true;
        break;
    case m2_weldJoint:
    case m2_motorJoint:
    case m2_mouseJoint:
        allowY = true;
        allowMotor = true;
        break;
    case m2_distanceJoint:
        allowLimits = true;
        break;
    case m2_gearJoint:
    case m2_pulleyJoint:
    case m2_ratchetJoint:
        break;
    case m2_filterJoint:
        allowX = false;
        break;
    default:
        return false;
    }
    return (allowX || imp->point.x == 0.0f) && (allowY || imp->point.y == 0.0f) &&
           (allowMotor || imp->motor == 0.0f) &&
           (allowLimits || (imp->lower == 0.0f && imp->upper == 0.0f)) &&
           (allowSpring || imp->spring == 0.0f);
}

M2_NODISCARD static bool CheckJoints(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn bodyAlive = M2_IN(bodies.alive);
    m2StateColumn jointAlive = M2_IN(joints.jointAlive);
    m2StateColumn bodyA = M2_IN(joints.jointBodyA);
    m2StateColumn bodyB = M2_IN(joints.jointBodyB);
    m2StateColumn types = M2_IN(joints.jointType);
    m2StateColumn lengths = M2_IN(joints.jointLength);
    m2StateColumn lowers = M2_IN(joints.jointLower);
    m2StateColumn uppers = M2_IN(joints.jointUpper);
    m2StateColumn references = M2_IN(joints.jointRefAngle);
    m2StateColumn dampings = M2_IN(joints.jointDamping);
    m2StateColumn impulses = M2_IN(joints.jointImpulse);
    m2StateColumn motorImpulses = M2_IN(joints.jointMotorImpulse);
    m2StateColumn lowerImpulses = M2_IN(joints.jointLowerImpulse);
    m2StateColumn upperImpulses = M2_IN(joints.jointUpperImpulse);
    m2StateColumn springImpulses = M2_IN(joints.jointSpringImpulse);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if (ReadU8(jointAlive, j) == 0)
        {
            continue;
        }
        int32_t a = ReadI32(bodyA, j);
        int32_t b = ReadI32(bodyB, j);
        int32_t bodies = Held(in, m2_extent_body);
        if (!InPool(a, bodies) || !InPool(b, bodies) || ReadU8(bodyAlive, a) == 0 ||
            ReadU8(bodyAlive, b) == 0)
        {
            return false;
        }
        JointFields fields = {ReadU8(types, j),   ReadF32(lengths, j),    ReadF32(lowers, j),
                              ReadF32(uppers, j), ReadF32(references, j), ReadF32(dampings, j)};
        JointImpulses imp = {ReadVec2(impulses, j), ReadF32(motorImpulses, j),
                             ReadF32(lowerImpulses, j), ReadF32(upperImpulses, j),
                             ReadF32(springImpulses, j)};
        if (!JointKindValid(&fields) || !JointImpulsesValid((m2JointType)fields.type, &imp))
        {
            return false;
        }
    }
    return true;
}

// Every live shape's geometry is one the library would keep: valid for its
// type, and a polygon exactly as the library builds it from its vertices,
// normals included.
M2_NODISCARD static bool CheckGeometry(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn shapeAlive = M2_IN(shapes.shapeAlive);
    m2StateColumn geometries = M2_IN(shapes.shapeGeometry);
    for (int32_t s = 0; s < Held(in, m2_extent_shape); ++s)
    {
        if (ReadU8(shapeAlive, s) == 0)
        {
            continue;
        }
        m2ShapeGeometry geometry;
        ReadCell(geometries, s, &geometry, sizeof(geometry));
        if (!m2GeometryIsCanonical(&geometry))
        {
            return false;
        }
    }
    return true;
}

// --- Mass data ---------------------------------------------------------------

// A body's shapes in the incoming bytes, for the mass sum.
typedef struct IncomingShapes
{
    m2StateColumn next;
    m2StateColumn geometries;
    m2StateColumn densities;
} IncomingShapes;

static int32_t IncomingNext(const void* context, int32_t shape)
{
    return ReadI32(((const IncomingShapes*)context)->next, shape);
}

static m2MassData IncomingShapeMass(const void* context, int32_t shape)
{
    const IncomingShapes* shapes = context;
    m2ShapeGeometry geometry;
    ReadCell(shapes->geometries, shape, &geometry, sizeof(geometry));
    float density;
    ReadCell(shapes->densities, shape, &density, sizeof(density));
    return m2ComputeShapeMass(&geometry, density);
}

// Mass data set by m2Body_SetMassData: a dynamic body's, with inverses a
// float can invert back, as the setter's own rules leave them.
M2_NODISCARD static bool OverrideValid(float invMass, float invInertia, bool dynamic,
                                       bool fixedRotation)
{
    return dynamic && m2MassInversesValid(invMass, invInertia) &&
           (!fixedRotation || invInertia == 0.0f);
}

// Every live body's mass data is what its shapes give it, bit for bit, or
// a valid override: derived data a world would never hold cannot land.
M2_NODISCARD static bool CheckMass(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(bodies.alive);
    m2StateColumn types = M2_IN(bodies.types);
    m2StateColumn fixed = M2_IN(bodies.fixedRotations);
    m2StateColumn overrides = M2_IN(bodies.massOverrides);
    m2StateColumn heads = M2_IN(bodies.bodyShapeHead);
    m2StateColumn invMass = M2_IN(bodies.invMass);
    m2StateColumn invInertia = M2_IN(bodies.invInertia);
    m2StateColumn centers = M2_IN(bodies.localCenters);
    IncomingShapes source = {M2_IN(shapes.shapeNext), M2_IN(shapes.shapeGeometry),
                             M2_IN(shapes.shapeDensity)};
    for (int32_t b = 0; b < Held(in, m2_extent_body); ++b)
    {
        if (ReadU8(alive, b) == 0)
        {
            continue;
        }
        m2BodyMass stored = {ReadF32(invMass, b), ReadF32(invInertia, b), {0.0f, 0.0f}};
        ReadCell(centers, b, &stored.center, sizeof(stored.center));
        if (ReadU8(overrides, b) != 0)
        {
            if (!OverrideValid(stored.invMass, stored.invInertia,
                               ReadU8(types, b) == (uint8_t)m2_dynamicBody, ReadU8(fixed, b) != 0))
            {
                return false;
            }
            continue;
        }
        m2MassShapes shapes = {&source, ReadI32(heads, b), IncomingNext, IncomingShapeMass};
        m2BodyMass derived = m2BodyMassFromShapes(ReadU8(types, b), ReadU8(fixed, b) != 0, &shapes);
        // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
        if (memcmp(&derived, &stored, sizeof(derived)) != 0)
        {
            return false;
        }
    }
    return true;
}

// --- Broadphase trees -------------------------------------------------------

// What a tree's leaves must agree with: the shapes and the bodies they
// belong to.
typedef struct Leaves
{
    m2StateColumn shapeAlive;
    m2StateColumn shapeBody;
    m2StateColumn proxyIds;
    m2StateColumn bodyTypes;
    m2StateColumn bodyDisabled;
    int32_t shapes; // how many the block holds
} Leaves;

// A node as reached from its parent: its own rules, and its children's
// links back to it.
M2_NODISCARD static bool CheckNode(m2StateColumn nodes, int32_t capacity, int32_t index,
                                   int32_t tree, const Leaves* leaves)
{
    m2TreeNode node = ReadNode(nodes, index);
    if (node.height == 0)
    {
        int32_t s = node.userData;
        if (node.child1 != M2_NULL_NODE || node.child2 != M2_NULL_NODE || s < 0 ||
            s >= leaves->shapes || ReadU8(leaves->shapeAlive, s) == 0 ||
            ReadI32(leaves->proxyIds, s) != index)
        {
            return false;
        }
        // A live shape's body is live and in range: CheckShapeLists ran first.
        int32_t body = ReadI32(leaves->shapeBody, s);
        return ReadU8(leaves->bodyTypes, body) == (uint8_t)tree &&
               ReadU8(leaves->bodyDisabled, body) == 0;
    }
    int32_t a = node.child1;
    int32_t b = node.child2;
    if (node.height < 1 || node.userData != -1 || a < 0 || a >= capacity || b < 0 ||
        b >= capacity || a == b)
    {
        return false;
    }
    m2TreeNode childA = ReadNode(nodes, a);
    m2TreeNode childB = ReadNode(nodes, b);
    int32_t taller = childA.height > childB.height ? childA.height : childB.height;
    return childA.parent == index && childB.parent == index && childA.height >= 0 &&
           childB.height >= 0 && node.height == 1 + taller && childA.height - childB.height <= 1 &&
           childB.height - childA.height <= 1 && m2Aabb_Contains(node.aabb, childA.aabb) &&
           m2Aabb_Contains(node.aabb, childB.aabb);
}

// Walks the tree from its root without a stack, down a child only after
// the child names the node as its parent, so the walk visits each node
// once and cannot cycle. Returns the leaves visited, or -1.
static int32_t WalkTree(m2StateColumn nodes, int32_t capacity, int32_t root, int32_t tree,
                        const Leaves* leaves, int32_t* visitedOut)
{
    int32_t visited = 0;
    int32_t leafCount = 0;
    int32_t previous = M2_NULL_NODE;
    int32_t current = root;
    if (root != M2_NULL_NODE &&
        (root < 0 || root >= capacity || ReadNode(nodes, root).parent != M2_NULL_NODE))
    {
        return -1;
    }
    for (int64_t steps = 0; current != M2_NULL_NODE; ++steps)
    {
        if (steps > 3 * (int64_t)capacity || current < 0 || current >= capacity)
        {
            return -1;
        }
        m2TreeNode node = ReadNode(nodes, current);
        int32_t next;
        if (previous == node.parent)
        {
            // Arrived from above: the node's first visit.
            visited += 1;
            if (visited > capacity || !CheckNode(nodes, capacity, current, tree, leaves))
            {
                return -1;
            }
            leafCount += node.height == 0 ? 1 : 0;
            next = node.height == 0 ? node.parent : node.child1;
        }
        else
        {
            next = previous == node.child1 ? node.child2 : node.parent;
        }
        previous = current;
        current = next;
    }
    *visitedOut = visited;
    return leafCount;
}

// The free list runs through parent links and holds free nodes only. It
// ends in the nodes never taken, which the block leaves out: a link to the
// first of them, at `held`, stands for them all. Returns its length, or -1.
static int32_t WalkFreeList(m2StateColumn nodes, int32_t held, int32_t capacity, int32_t head)
{
    int32_t length = 0;
    for (int32_t n = head; n != M2_NULL_NODE;)
    {
        if (n == held && held < capacity)
        {
            return length + (capacity - held);
        }
        if (length >= held || n < 0 || n >= held)
        {
            return -1;
        }
        m2TreeNode node = ReadNode(nodes, n);
        if (node.height != -1)
        {
            return -1;
        }
        length += 1;
        n = node.parent;
    }
    return length;
}

// Every node is in the tree or on the free list: the tree's nodes are
// exactly the ones the walk visits, and the free list holds the rest. Each
// live shape of an enabled body has a leaf in its body type's tree, and no
// other shape has a proxy.
M2_NODISCARD static bool CheckTrees(const m2World* world, const m2StateBlock* in)
{
    const Leaves leaves = {M2_IN(shapes.shapeAlive),   M2_IN(shapes.shapeBody),
                           M2_IN(broadphase.proxyIds), M2_IN(bodies.types),
                           M2_IN(bodies.disabled),     Held(in, m2_extent_shape)};
    const uint8_t* headers = m2StateIncoming(world, in, &world->broadphase.trees);
    const m2StateColumn nodeArrays[M2_TREE_COUNT] = {M2_IN(broadphase.treeNodes[0]),
                                                     M2_IN(broadphase.treeNodes[1]),
                                                     M2_IN(broadphase.treeNodes[2])};
    int32_t capacity = world->broadphase.treeNodeCapacity;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2DynamicTree tree;
        memcpy(&tree, headers + (size_t)t * sizeof(tree), sizeof(tree));
        int32_t held = Held(in, m2TreeExtent(t));
        int32_t visited = 0;
        int32_t leafCount = WalkTree(nodeArrays[t], held, tree.root, t, &leaves, &visited);
        int32_t free = WalkFreeList(nodeArrays[t], held, capacity, tree.freeList);
        if (leafCount < 0 || free < 0 || visited + free != capacity || tree.nodeCount != visited ||
            (visited > 0 && visited != 2 * leafCount - 1))
        {
            return false;
        }
    }
    for (int32_t s = 0; s < leaves.shapes; ++s)
    {
        int32_t proxy = ReadI32(leaves.proxyIds, s);
        bool wanted = ReadU8(leaves.shapeAlive, s) != 0 &&
                      ReadU8(leaves.bodyDisabled, ReadI32(leaves.shapeBody, s)) == 0;
        if (!wanted)
        {
            if (proxy != M2_NULL_NODE)
            {
                return false;
            }
            continue;
        }
        int32_t tree = ReadU8(leaves.bodyTypes, ReadI32(leaves.shapeBody, s));
        if (!InPool(tree, M2_TREE_COUNT) || !InPool(proxy, Held(in, m2TreeExtent(tree))))
        {
            return false;
        }
        m2TreeNode leaf = ReadNode(nodeArrays[tree], proxy);
        if (leaf.height != 0 || leaf.userData != s)
        {
            return false;
        }
    }
    return true;
}

// Bodies the world holds still: a static body never moves, since its def
// carries no velocity, the velocity setters refuse it and a type change to
// static zeroes its velocities; a sleeping body is dynamic and still, since
// only a dynamic body sleeps, both ways into sleep zero its velocities and
// every call that moves a body wakes it. The step reads both: the solver
// takes a static body's velocity, and waking keeps a sleeper's.
M2_NODISCARD static bool CheckStillBodies(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(bodies.alive);
    m2StateColumn types = M2_IN(bodies.types);
    m2StateColumn asleep = M2_IN(bodies.asleep);
    m2StateColumn linear = M2_IN(bodies.linearVelocities);
    m2StateColumn angular = M2_IN(bodies.angularVelocities);
    for (int32_t b = 0; b < Held(in, m2_extent_body); ++b)
    {
        bool still = ReadU8(types, b) == (uint8_t)m2_staticBody || ReadU8(asleep, b) != 0;
        if (ReadU8(alive, b) == 0 || !still)
        {
            continue;
        }
        m2Vec2 velocity = ReadVec2(linear, b);
        bool moves = velocity.x != 0.0f || velocity.y != 0.0f || ReadF32(angular, b) != 0.0f;
        if (moves || (ReadU8(asleep, b) != 0 && ReadU8(types, b) != (uint8_t)m2_dynamicBody))
        {
            return false;
        }
    }
    return true;
}

// Every live body keeps a positive sleep threshold: its def and its
// setter store the default for 0. With 0, a body would never rest.
M2_NODISCARD static bool CheckSleepThresholds(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(bodies.alive);
    m2StateColumn thresholds = M2_IN(bodies.sleepThresholds);
    for (int32_t b = 0; b < Held(in, m2_extent_body); ++b)
    {
        if (ReadU8(alive, b) != 0 && !(ReadF32(thresholds, b) > 0.0f))
        {
            return false;
        }
    }
    return true;
}

// The boxes the step will not refit before it queries them: those of
// static bodies, which never move in a step, and of sleeping dynamic
// bodies, which a world refits as they fall asleep. Each must hold its
// shape's tight box at the body's pose, by the step's own computation and
// test. Awake bodies' boxes lag their poses by the last step in every
// snapshot, and the next step refits them first.
M2_NODISCARD static bool CheckRestingBoxes(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn alive = M2_IN(shapes.shapeAlive);
    m2StateColumn owners = M2_IN(shapes.shapeBody);
    m2StateColumn geometries = M2_IN(shapes.shapeGeometry);
    m2StateColumn proxies = M2_IN(broadphase.proxyIds);
    m2StateColumn types = M2_IN(bodies.types);
    m2StateColumn asleep = M2_IN(bodies.asleep);
    m2StateColumn transforms = M2_IN(bodies.transforms);
    const m2StateColumn nodes[3] = {M2_IN(broadphase.treeNodes[0]), M2_IN(broadphase.treeNodes[1]),
                                    M2_IN(broadphase.treeNodes[2])};
    for (int32_t s = 0; s < Held(in, m2_extent_shape); ++s)
    {
        int32_t proxy = ReadI32(proxies, s);
        if (ReadU8(alive, s) == 0 || proxy < 0)
        {
            continue;
        }
        int32_t body = ReadI32(owners, s);
        uint8_t type = ReadU8(types, body);
        bool resting = type == (uint8_t)m2_staticBody ||
                       (type == (uint8_t)m2_dynamicBody && ReadU8(asleep, body) != 0);
        if (!resting)
        {
            continue;
        }
        m2ShapeGeometry geometry;
        ReadCell(geometries, s, &geometry, sizeof(geometry));
        m2Transform xf;
        ReadCell(transforms, body, &xf, sizeof(xf));
        if (!m2Aabb_Contains(ReadNode(nodes[type], proxy).aabb, m2ComputeShapeAabb(&geometry, xf)))
        {
            return false;
        }
    }
    return true;
}

#undef M2_IN

bool m2SnapshotCheck(m2World* world, const m2StateBlock* in)
{
    return CheckPools(world, in) && CheckShapeLists(world, in) && CheckChains(world, in) &&
           CheckJoints(world, in) && CheckGeometry(world, in) && CheckMass(world, in) &&
           CheckTrees(world, in) && m2SnapshotCheckPairs(world, in) &&
           CheckRestingBoxes(world, in) && CheckStillBodies(world, in) &&
           CheckSleepThresholds(world, in) && CheckFlagBits(world, in);
}
