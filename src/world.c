// SPDX-License-Identifier: MIT AND Zlib
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2013 Google, Inc. (LiquidFun)
//
// The world: creation and destruction, the step, world settings,
// enumeration; world_validate.c holds the invariant check.
//
// The strengths the particles start with are those of LiquidFun's
// b2ParticleSystem.h.
// Theirs: damping, viscous, powder, spring and elastic strength in
// m2DefaultWorldDef.
// Ours: all else here.
// Their license is in LICENSES/Zlib-liquidfun.txt.

#include "world.h"

#include "allocator.h"
#include "broadphase.h"
#include "buoyancy.h"
#include "contact.h"
#include "cpu.h"
#include "fpenv.h"
#include "island.h"
#include "journal.h"
#include "parallel.h"
#include "particle.h"
#include "proxies.h"
#include "snapshot.h"
#include "solver.h"
#include "state_block.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stdckdint.h>
#include <string.h>

// --- Defs & world lifecycle ----------------------------------------------------

m2WorldDef m2DefaultWorldDefValues(void)
{
    m2WorldDef def;
    memset(&def, 0, sizeof(def));
    def.gravity = (m2Vec2){0.0f, -10.0f};
    def.enableSleep = true;
    def.bodyCapacity = 1024;
    def.shapeCapacity = 2048;
    def.jointCapacity = 256;
    def.particleCapacity = 0;    // fluids are opt-in
    def.waterVolumeCapacity = 0; // buoyancy volumes are opt-in
    def.particleRadius = 0.05f;
    def.particleDensity = 1.0f;
    def.particleGravityScale = 1.0f;
    def.particlePressureStrength = 0.2f;
    def.particleDampingStrength = 1.0f;
    def.particleViscousStrength = 0.25f; // viscous-flagged particles only
    def.particlePowderStrength = 0.5f;
    def.particleSpringStrength = 0.25f;  // overlapping nets sum
    def.particleElasticStrength = 0.25f; // stiff blobs combine spring|elastic flags
    def.particleCohesionStrength = 0.2f;
    def.particleNearPressureStrength = 0.2f;
    def.internalValue = M2_WORLD_COOKIE;
    return def;
}

// Checks a world def past its cookie and version. The particle settings
// are checked whatever the particle capacity: the world keeps them, and a
// snapshot carries the radius, which a restore compares. The particle
// radius floor, M2_MIN_PARTICLE_RADIUS, is four linear slops so the skin
// laws keep meaning.
static m2Result WorldDefCheck(const m2WorldDef* def)
{
    if (def->bodyCapacity < 1 || def->shapeCapacity < 1 || def->jointCapacity < 1 ||
        def->waterVolumeCapacity < 0 || def->particleCapacity < 0 ||
        (def->allocator.alloc == NULL) != (def->allocator.free == NULL))
    {
        return m2_errorInvalid;
    }
    m2Result result = m2CheckAcceleration(def->gravity);
    // A particle's mass is its density over a square of 1.5 radii, the
    // spacing of a fill; it must be a mass a body could have.
    float stride = 1.5f * def->particleRadius;
    result = m2BothChecks(
        result, m2CheckPositive(def->particleRadius, M2_MIN_PARTICLE_RADIUS, M2_LOCAL_LIMIT));
    result = m2BothChecks(result, m2CheckDensity(def->particleDensity));
    if (result == m2_success)
    {
        result = m2CheckMass(def->particleDensity * stride * stride);
    }
    result = m2BothChecks(result, m2CheckGravityScale(def->particleGravityScale));
    const float strengths[8] = {
        def->particlePressureStrength,     def->particleDampingStrength,
        def->particleViscousStrength,      def->particleCohesionStrength,
        def->particleNearPressureStrength, def->particlePowderStrength,
        def->particleSpringStrength,       def->particleElasticStrength,
    };
    for (int32_t i = 0; i < 8; ++i)
    {
        result = m2BothChecks(result, m2CheckCoefficient(strengths[i]));
    }
    return result;
}

// Copies the def's settings and capacities into a zeroed world. The
// derived capacities are checked products, so a def too large to address
// is refused instead of wrapping. Each broadphase tree gets two nodes per
// shape slot, which no tree can run out of: a tree of L leaves holds
// 2L - 1 nodes, a live shape is at most one leaf, and a restore proves
// the same of a snapshot's trees (snapshot_check.c), so no insert fails.
M2_NODISCARD static bool ApplyWorldDef(m2World* world, const m2WorldDef* def)
{
    int32_t shapeCap = def->shapeCapacity;
    int32_t particleCap = def->particleCapacity;
    m2Particles* p = &world->particles;
    int32_t jointEdges = 0; // a joint's two adjacency edges, one per body
    if (ckd_mul(&jointEdges, 2, def->jointCapacity) ||
        ckd_mul(&world->broadphase.treeNodeCapacity, 2, shapeCap) ||
        ckd_mul(&world->contacts.pairCapacity, 8, shapeCap) ||
        ckd_mul(&p->particlePairCapacity, 12, particleCap) ||
        ckd_mul(&p->particleSpringCapacity, 4, particleCap) ||
        ckd_mul(&p->particleTriadCapacity, 2, particleCap) ||
        ckd_mul(&p->particleBodyCapacity, 4, particleCap))
    {
        return false;
    }
    world->gravity = def->gravity;
    world->windVelocity = (m2Vec2){0.0f, 0.0f};
    world->windLinearDrag = 0.0f; // wind is opt-in via m2World_SetWind
    world->bodies.bodyCapacity = def->bodyCapacity;
    world->shapes.shapeCapacity = shapeCap;
    world->broadphase.boxMargin = M2_BOX_MARGIN;
    world->joints.jointCapacity = def->jointCapacity;
    world->volumes.wvCapacity = def->waterVolumeCapacity;
    world->enqueueTask = def->enqueueTask;
    world->finishTask = def->finishTask;
    world->userTaskContext = def->userTaskContext;

    p->particleCapacity = particleCap;
    p->particleRadius = def->particleRadius;
    p->particleDensity = def->particleDensity;
    p->particleGravityScale = def->particleGravityScale;
    p->particlePressureStrength = def->particlePressureStrength;
    p->particleDampingStrength = def->particleDampingStrength;
    p->particleViscousStrength = def->particleViscousStrength;
    p->particleCohesion = def->particleCohesionStrength;
    p->particlePowderStrength = def->particlePowderStrength;
    p->particleSpringStrength = def->particleSpringStrength;
    p->particleElasticStrength = def->particleElasticStrength;
    p->particleNearPressure = def->particleNearPressureStrength;
    return true;
}

static M2_NOINLINE m2Result CreateWorldWorker(const m2WorldDef* def, m2World** worldOut)
{
    if (worldOut == NULL)
    {
        return m2_errorInvalid;
    }
    *worldOut = NULL;
    // Before any solver kernel runs, make sure this CPU can execute the
    // backend the binary was built for: a typed refusal beats a bare
    // illegal-instruction trap on pre-Haswell hardware.
    if (!m2CheckCpu(NULL))
    {
        return m2_errorUnsupported;
    }
    if (def == NULL || def->internalValue != M2_WORLD_COOKIE)
    {
        return m2_errorInvalid;
    }
    if (def->version != M2_ABI_VERSION)
    {
        return m2_errorVersion;
    }
    m2Result checked = WorldDefCheck(def);
    if (checked != m2_success)
    {
        return checked;
    }
    // The world's snapshot size must fit a size_t: measured on the def's
    // capacities alone, before anything is allocated.
    m2World shape;
    memset(&shape, 0, sizeof(shape));
    if (!ApplyWorldDef(&shape, def) || !m2SnapshotFits(&shape))
    {
        return m2_errorCapacity;
    }
    m2Allocator allocator = m2ResolveAllocator(&def->allocator);
    m2World* world = m2AllocZeroed(&allocator, sizeof(m2World));
    if (world == NULL)
    {
        return m2_errorCapacity;
    }
    world->allocator = allocator;
    if (!ApplyWorldDef(world, def) || !m2StateAllocate(world))
    {
        m2StateFree(world);
        m2Free(&allocator, world, sizeof(m2World));
        return m2_errorCapacity;
    }
    m2StateSeed(world);

    world->sleepEnabled = def->enableSleep ? 1 : 0;
    *worldOut = world;
    return m2_success;
}

m2Result m2CreateWorld(const m2WorldDef* def, m2World** worldOut)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = CreateWorldWorker(def, worldOut);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE void DestroyWorldWorker(m2World* world)
{
    // Host code the world runs may not destroy it under its own feet.
    if (m2CheckWriter(world) != m2_success)
    {
        return;
    }
    // The frees are host code, and a free hook may read the world back.
    // The pools are freed from a copy, and the world first becomes an
    // empty one: every capacity, extent and count 0, every pool null and
    // every tree empty. A reader the hook calls finds every id stale and
    // every list empty, never a pool already freed. Nothing may change a
    // world being destroyed: its writers refuse from here on.
    m2World pools = *world;
    memset(world, 0, sizeof(*world));
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        world->broadphase.trees[t].root = M2_NULL_NODE;
        world->broadphase.trees[t].freeList = M2_NULL_NODE;
    }
    world->allocator = pools.allocator;
    m2EnterHostCode(world);
    m2StateFree(&pools);
    m2Free(&pools.allocator, world, sizeof(m2World));
}

void m2DestroyWorld(m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    DestroyWorldWorker(world);
    m2FloatEnvLeave(env);
}

// Opens a fresh event window: clears the public buffers, then flushes the
// ends queued by destroys between steps (they belong to this window).
static void OpenEventWindow(m2World* world)
{
    world->events.beginEventCount = 0;
    world->events.endEventCount = 0;
    for (int32_t i = 0; i < world->events.pendingEndCount && i < world->contacts.pairCapacity; ++i)
    {
        world->events.endEvents[world->events.endEventCount++] = world->events.pendingEndEvents[i];
    }
    world->events.pendingEndCount = 0;
    world->events.sensorBeginCount = 0;
    world->events.sensorEndCount = 0;
    for (int32_t i = 0; i < world->events.pendingSensorEndCount && i < world->contacts.pairCapacity;
         ++i)
    {
        world->events.sensorEndEvents[world->events.sensorEndCount++] =
            world->events.pendingSensorEnd[i];
    }
    world->events.pendingSensorEndCount = 0;
    world->events.jointBreakEventCount = 0;
}

// Of the bodies [begin, end), whether a dynamic one stirs, and whether one is
// kinematic. A body that JUST fell asleep still owes one manifold refresh (its
// stash can be one solve stale - the same freshness rule the frozen pairs live
// by), so it counts as stirring.
static uint8_t Stirring(const m2World* world, int32_t begin, int32_t end, uint8_t* kinematic)
{
    const uint8_t* alive = world->bodies.alive;
    const uint8_t* types = world->bodies.types;
    const uint8_t* disabled = world->bodies.disabled;
    const uint8_t* asleep = world->bodies.asleep;
    const uint8_t* streaks = world->bodies.sleepStreak;
    uint8_t stirs = 0;
    uint8_t moves = 0;
    // One expression a body, so that the compiler does many at once.
    for (int32_t i = begin; i < end; ++i)
    {
        uint8_t awake = (uint8_t)((asleep[i] == 0) | (streaks[i] < 2));
        stirs |= (uint8_t)((alive[i] != 0) & (types[i] == (uint8_t)m2_dynamicBody) &
                           (disabled[i] == 0) & awake);
        moves |= (uint8_t)((alive[i] != 0) & (types[i] == (uint8_t)m2_kinematicBody));
    }
    *kinematic = moves;
    return stirs;
}

M2_NODISCARD static bool KinematicMoves(const m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        if (world->bodies.alive[i] != 0 && world->bodies.types[i] == (uint8_t)m2_kinematicBody &&
            (world->bodies.linearVelocities[i].x != 0.0f ||
             world->bodies.linearVelocities[i].y != 0.0f ||
             world->bodies.angularVelocities[i] != 0.0f))
        {
            return true;
        }
    }
    return false;
}

// Hibernation: when every dynamic body sleeps, no kinematic moves and
// nothing was teleported, the pipeline provably changes no state (frozen
// pairs keep their contacts, islands rebuild to the same roots, the solver
// has no constraints), so the step can skip it bit-identically. Only a
// disabled body may hold a force then, and the step still clears it.
M2_NODISCARD static bool WorldIsHibernating(const m2World* world)
{
    if (!m2PairsStand(world) || world->particles.particleCount != 0)
    {
        return false;
    }
    int32_t slots = world->bodies.maxBodyIndex;
    for (int32_t begin = 0; begin < slots; begin += 64)
    {
        int32_t end = slots - begin < 64 ? slots : begin + 64;
        uint8_t kinematic = 0;
        if (Stirring(world, begin, end, &kinematic) != 0 ||
            (kinematic != 0 && KinematicMoves(world, begin, end)))
        {
            return false;
        }
    }
    return true;
}

// Brings the boxes of every moving body around it before the pairs are
// searched. The last step left each body inside its boxes and every call
// that moves one refits it, so only a restore leaves anything to do.
static void CheckBoxes(m2World* world)
{
    if (world->broadphase.boxesUnchecked == 0)
    {
#ifndef NDEBUG
        M2_ASSERT(m2BoxesFit(world));
#endif
        return;
    }
    m2MarkLeavers(world, 0, world->bodies.maxBodyIndex);
    m2RefitLeavers(world);
    m2ReachBoxesAtRest(world);
    world->broadphase.boxesUnchecked = 0;
}

M2_NODISCARD static bool IsSensorPair(const m2World* world, int32_t i)
{
    int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
    int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
    return world->shapes.shapeSensor[a] != 0 || world->shapes.shapeSensor[b] != 0;
}

// Contact begin and end events for every solid pair whose touching flag
// changed, in canonical pair order. A solid pair touches when its
// manifold has a point, speculative ones included: that is how the
// solver stops a body before it arrives. Sensor pairs wait for
// EmitSensorEvents.
static void EmitTouchEvents(m2World* world)
{
    const uint8_t* changes = world->contacts.touchChanges;
    int32_t count = world->contacts.busyCount;
    for (int32_t k = 0; k < count; ++k)
    {
        const uint8_t* next = memchr(changes + k, 1, (size_t)(count - k));
        if (next == NULL)
        {
            return;
        }
        k = (int32_t)(next - changes);
        int32_t i = world->contacts.busyPairs[k];
        if (IsSensorPair(world, i))
        {
            continue;
        }
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        world->contacts.pairTouching[i] ^= 1;
        if (world->contacts.pairTouching[i] != 0)
        {
            m2EmitBegin(world, a, b, i);
            m2WakeIfFoundAgain(world, a, b);
        }
        else
        {
            m2EmitEnd(world, a, b);
        }
    }
}

// Whether a sensor pair's shapes overlap where the solve left them: some
// manifold point at or below zero separation. The speculative points a
// manifold also keeps lie outside, so they do not count.
M2_NODISCARD static bool SensorPairOverlaps(const m2World* world, int32_t a, int32_t b)
{
    m2RelativePose pose = m2MakeRelativePose(world->bodies.transforms[world->shapes.shapeBody[a]],
                                             world->bodies.transforms[world->shapes.shapeBody[b]]);
    m2Manifold m =
        m2ComputeManifold(&world->shapes.shapeGeometry[a], &world->shapes.shapeGeometry[b], pose);
    for (int32_t k = 0; k < m.pointCount; ++k)
    {
        if (m.points[k].separation <= 0.0f)
        {
            return true;
        }
    }
    return false;
}

// Sensor begin and end events for every sensor pair whose overlap
// changed, in canonical pair order, from the poses the solve left: a
// sensor reports who is inside after the step, as Box2D's do, and
// m2Shape_GetSensorOverlaps lists the same. The pairs are the ones the
// step began with; a shape that ends the step inside a sensor it was not
// near at the start is reported a step later.
static void EmitSensorEvents(m2World* world)
{
    if (memchr(world->shapes.shapeSensor, 1, (size_t)world->shapes.maxShapeIndex) == NULL)
    {
        return;
    }
    for (int32_t k = 0; k < world->contacts.busyCount; ++k)
    {
        int32_t i = world->contacts.busyPairs[k];
        if (!IsSensorPair(world, i))
        {
            continue;
        }
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        uint8_t overlapping = SensorPairOverlaps(world, a, b) ? 1 : 0;
        if (overlapping != world->contacts.pairTouching[i])
        {
            if (overlapping != 0)
            {
                m2EmitSensorBegin(world, a, b);
            }
            else
            {
                m2EmitSensorEnd(world, a, b);
            }
            world->contacts.pairTouching[i] = overlapping;
        }
    }
}

// Particle lifetimes count down and expire in ascending slot order at
// step end; derived from state, so no journal op, and it replays and
// rolls back by itself.
static void AgeParticles(m2World* world, float dt)
{
    for (int32_t i = 0; i < world->particles.maxParticleIndex; ++i)
    {
        if (world->particles.particleAlive[i] == 0 || world->particles.particleLifetime[i] <= 0.0f)
        {
            continue;
        }
        world->particles.particleLifetime[i] -= dt;
        if (world->particles.particleLifetime[i] <= 0.0f)
        {
            m2DestroyParticleInternal(world, i); // derived death is never recorded
        }
    }
}

// Two consecutive step ends asleep guarantee the stashed manifolds were
// computed from these exact transforms.
static void AgeSleepStreaks(m2World* world)
{
    const uint8_t* alive = world->bodies.alive;
    const uint8_t* types = world->bodies.types;
    const uint8_t* asleep = world->bodies.asleep;
    uint8_t* streaks = world->bodies.sleepStreak;
    int32_t slots = world->bodies.maxBodyIndex;
    // One expression a body, so that the compiler does many at once.
    for (int32_t i = 0; i < slots; ++i)
    {
        uint8_t next = (uint8_t)(streaks[i] < 2 ? streaks[i] + 1 : 2);
        next = asleep[i] != 0 ? next : 0;
        bool dynamic = (alive[i] != 0) & (types[i] == (uint8_t)m2_dynamicBody);
        streaks[i] = dynamic ? next : streaks[i];
    }
}

// Forces live for exactly one step.
static void ClearForces(m2World* world)
{
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        world->bodies.forces[i] = (m2Vec2){0.0f, 0.0f};
        world->bodies.torques[i] = 0.0f;
    }
}

// Wall-clock stage times from the step's clock marks: start, pairs,
// contacts, islands, solve, end. Diagnostics only.
static void RecordProfile(m2World* world, const uint64_t marks[6])
{
    world->profile.step = (float)((double)(marks[5] - marks[0]) * 1.0e-6);
    world->profile.broadphase = (float)((double)(marks[1] - marks[0]) * 1.0e-6);
    world->profile.narrowphase = (float)((double)(marks[2] - marks[1]) * 1.0e-6);
    world->profile.solve = (float)((double)(marks[4] - marks[3]) * 1.0e-6);
    world->profile.sleep =
        (float)((double)(marks[3] - marks[2]) * 1.0e-6 + (double)(marks[5] - marks[4]) * 1.0e-6);
}

static void StepWorld(m2World* world, float dt, int32_t substepCount);

static M2_NOINLINE m2Result WorldStepWorker(m2World* world, float dt, int32_t substepCount)
{
    m2Result writer = m2CheckWriter(world);
    if (writer != m2_success)
    {
        return writer;
    }
    // At least one substep; the cap is a published bound.
    m2Result checked = m2BothChecks(
        m2CheckTimeStep(dt),
        m2BothChecks(m2CheckValid(substepCount >= 1), m2CheckCount(substepCount, M2_MAX_SUBSTEPS)));
    if (checked != m2_success)
    {
        return m2Refuse(world, checked);
    }
    if (world->recorder.journalActive != 0)
    {
        m2OpStep marker;
        memset(&marker, 0, sizeof(marker));
        marker.dt = dt;
        marker.substepCount = substepCount;
        m2JournalRecord(world, m2_opStep, &marker, (int32_t)sizeof(marker));
    }
    // The task hooks run host code inside the step: until it returns, the
    // world's writers refuse.
    m2EnterHostCode(world);
    StepWorld(world, dt, substepCount);
    m2LeaveHostCode(world);
    return m2_success;
}

m2Result m2World_Step(m2World* world, float dt, int32_t substepCount)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = WorldStepWorker(world, dt, substepCount);
    m2FloatEnvLeave(env);
    return result;
}

// Lists the pairs of the bodies that woke since so many slept, and returns how many
// sleep now.
static int32_t ListIfWoken(m2World* world, int32_t sleepers)
{
    int32_t now = m2CountSleepers(world);
    if (now != sleepers)
    {
        m2ListWokenPairs(world);
    }
    return now;
}

static void StepWorld(m2World* world, float dt, int32_t substepCount)
{
    OpenEventWindow(world);

    // Wall-clock diagnostics only; never fed back into simulation.
    uint64_t tStart = m2TimeNowNs();
    if (WorldIsHibernating(world))
    {
        world->profile.step = (float)((double)(m2TimeNowNs() - tStart) * 1.0e-6);
        world->profile.broadphase = 0.0f;
        world->profile.narrowphase = 0.0f;
        world->profile.solve = 0.0f;
        world->profile.sleep = 0.0f;
        ClearForces(world); // a disabled body may have been given some
        world->stepCount += 1;
        return;
    }

    // Collide first: broadphase and narrowphase build fresh manifolds from
    // the current positions (warm-start impulses carry over through them),
    // then the solver moves the world.
    CheckBoxes(world);
    m2SettleContacts(world);
    m2UpdatePairs(world, dt);
    uint64_t tPairs = m2TimeNowNs();
    int32_t sleepers = m2CountSleepers(world);
    m2UpdateContacts(world, dt);
    m2ClearMoved(world);
    uint64_t tContacts = m2TimeNowNs();
    EmitTouchEvents(world);

    if (world->particles.particleCount > 0)
    {
        // The fluid pass runs once per step before the rigid solve, with
        // pairs frozen at step start, and before the island update, so a
        // body the water wakes pulls its whole island awake.
        m2SolveParticles(world, dt);
        AgeParticles(world, dt);
    }
    if (world->volumes.maxWvIndex > 0)
    {
        // Buoyancy feeds the force accumulators before the solve, so it
        // integrates alongside gravity and dies with the step.
        m2ApplyWaterVolumes(world, dt);
    }
    if (world->windLinearDrag > 0.0f)
    {
        // Wind after buoyancy and before the solve: an area-weighted
        // linear drag toward the wind velocity, into the same accumulators.
        m2ApplyWind(world, dt);
    }
    // The particles may have woken a body, and the islands wake those that touch
    // it: each time their pairs join the list.
    sleepers = ListIfWoken(world, sleepers);
    m2UpdateIslandsAndWake(world);
    (void)ListIfWoken(world, sleepers);
    uint64_t tIslands = m2TimeNowNs();
    m2SolveStep(world, dt, substepCount);
    uint64_t tSolve = m2TimeNowNs();
    m2UpdateSleep(world, dt);
    // The solve marked the bodies that left their boxes. Moved now, the trees
    // hold every shape where the step leaves it, for a query between steps.
    m2RefitLeavers(world);
    EmitSensorEvents(world);
#ifdef MAUL2D_VALIDATE
    // The validate build walks the invariants after every step.
    M2_ASSERT(m2World_Validate(world));
#endif
    AgeSleepStreaks(world);
    uint64_t tEnd = m2TimeNowNs();

    uint64_t marks[6] = {tStart, tPairs, tContacts, tIslands, tSolve, tEnd};
    RecordProfile(world, marks);
    ClearForces(world);
    world->stepCount += 1;
}

uint64_t m2World_GetStepCount(const m2World* world)
{
    return world != NULL ? world->stepCount : 0;
}

m2MemoryUsage m2World_GetMemoryUsage(const m2World* world)
{
    m2MemoryUsage usage = {0};
    if (world != NULL)
    {
        usage.persistentBytes = world->memoryBytes + (int64_t)sizeof(m2World);
    }
    return usage;
}

static M2_NOINLINE void WorldEnableSleepWorker(m2World* world, bool flag)
{
    if (m2CheckWriter(world) != m2_success)
    {
        return;
    }
    if (world == NULL)
    {
        return;
    }
    uint8_t next = flag ? 1 : 0;
    if (world->sleepEnabled == next)
    {
        return; // no-op stays unjournaled, like SetGravity
    }
    if (world->recorder.journalActive != 0)
    {
        m2OpFlag record;
        record.flag = next;
        m2JournalRecord(world, m2_opEnableSleep, &record, (int32_t)sizeof(record));
    }
    world->sleepEnabled = next;
    if (next == 0)
    {
        // The rule that let them sleep is gone; wake everyone (the
        // SetGravity law).
        for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
        {
            if (world->bodies.alive[i] != 0 && world->bodies.types[i] == (uint8_t)m2_dynamicBody)
            {
                world->bodies.asleep[i] = 0;
                world->bodies.sleepTimes[i] = 0.0f;
            }
        }
    }
}

void m2World_EnableSleep(m2World* world, bool flag)
{
    uint64_t env = m2FloatEnvEnter();
    WorldEnableSleepWorker(world, flag);
    m2FloatEnvLeave(env);
}

bool m2World_IsSleepEnabled(const m2World* world)
{
    return world != NULL && world->sleepEnabled != 0;
}

static M2_NOINLINE m2Profile WorldGetProfileWorker(const m2World* world)
{
    if (world == NULL)
    {
        m2Profile zero = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        return zero;
    }
    return world->profile;
}

m2Profile m2World_GetProfile(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2Profile result = WorldGetProfileWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE double WorldGetKineticEnergyWorker(const m2World* world)
{
    if (world == NULL)
    {
        return 0.0;
    }
    double energy = 0.0;
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] == 0 || world->bodies.types[i] != (uint8_t)m2_dynamicBody ||
            world->bodies.invMass[i] == 0.0f)
        {
            continue;
        }
        double vx = (double)world->bodies.linearVelocities[i].x;
        double vy = (double)world->bodies.linearVelocities[i].y;
        energy += 0.5 * (1.0 / (double)world->bodies.invMass[i]) * (vx * vx + vy * vy);
        if (world->bodies.invInertia[i] > 0.0f)
        {
            double w = (double)world->bodies.angularVelocities[i];
            energy += 0.5 * (1.0 / (double)world->bodies.invInertia[i]) * w * w;
        }
    }
    return energy;
}

double m2World_GetKineticEnergy(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    double result = WorldGetKineticEnergyWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE void WorldSetGravityWorker(m2World* world, m2Vec2 gravity)
{
    if (m2CheckWriter(world) != m2_success)
    {
        return;
    }
    if (world == NULL || !m2ValidAcceleration(gravity))
    {
        m2Refuse(world, m2_errorInvalid);
        return;
    }
    if (world->gravity.x == gravity.x && world->gravity.y == gravity.y)
    {
        return; // no-op, not journaled
    }
    if (world->recorder.journalActive != 0)
    {
        m2OpVec record;
        memset(&record, 0, sizeof(record));
        record.value = gravity;
        m2JournalRecord(world, m2_opSetGravity, &record, (int32_t)sizeof(record));
    }
    world->gravity = gravity;
    // Honesty over precedent: a sleeping stack must feel the new
    // world. Wake every dynamic sleeper (deterministic, one pass).
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] != 0 && world->bodies.types[i] == (uint8_t)m2_dynamicBody &&
            world->bodies.asleep[i] != 0)
        {
            world->bodies.asleep[i] = 0;
            world->bodies.sleepTimes[i] = 0.0f;
        }
    }
}

void m2World_SetGravity(m2World* world, m2Vec2 gravity)
{
    uint64_t env = m2FloatEnvEnter();
    WorldSetGravityWorker(world, gravity);
    m2FloatEnvLeave(env);
}

static M2_NOINLINE m2Vec2 WorldGetGravityWorker(const m2World* world)
{
    return world != NULL ? world->gravity : (m2Vec2){0.0f, 0.0f};
}

m2Vec2 m2World_GetGravity(const m2World* world)
{
    uint64_t env = m2FloatEnvEnter();
    m2Vec2 result = WorldGetGravityWorker(world);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE void WorldSetWindWorker(m2World* world, m2Vec2 velocity, float linearDrag)
{
    if (m2CheckWriter(world) != m2_success)
    {
        return;
    }
    if (world == NULL || !m2ValidRate(linearDrag) || !m2ValidVelocity(velocity))
    {
        m2Refuse(world, m2_errorInvalid);
        return;
    }
    if (world->windVelocity.x == velocity.x && world->windVelocity.y == velocity.y &&
        world->windLinearDrag == linearDrag)
    {
        return; // no-op, not journaled
    }
    if (world->recorder.journalActive != 0)
    {
        m2OpSetWind record;
        memset(&record, 0, sizeof(record));
        record.velocity = velocity;
        record.linearDrag = linearDrag;
        m2JournalRecord(world, m2_opSetWind, &record, (int32_t)sizeof(record));
    }
    world->windVelocity = velocity;
    world->windLinearDrag = linearDrag;
    // Deliberate deviation from SetGravity, which wakes every sleeper:
    // wind is expected to change often (gusts), so waking all sleepers
    // on each change would defeat sleeping. Asleep bodies are frozen and
    // deterministically skip the wind pass, exactly as they skip gravity
    // integration; a settled pile stays settled until roused otherwise.
}

void m2World_SetWind(m2World* world, m2Vec2 velocity, float linearDrag)
{
    uint64_t env = m2FloatEnvEnter();
    WorldSetWindWorker(world, velocity, linearDrag);
    m2FloatEnvLeave(env);
}

static M2_NOINLINE void WorldGetWindWorker(const m2World* world, m2Vec2* velocityOut,
                                           float* linearDragOut)
{
    if (velocityOut != NULL)
    {
        *velocityOut = world != NULL ? world->windVelocity : (m2Vec2){0.0f, 0.0f};
    }
    if (linearDragOut != NULL)
    {
        *linearDragOut = world != NULL ? world->windLinearDrag : 0.0f;
    }
}

void m2World_GetWind(const m2World* world, m2Vec2* velocityOut, float* linearDragOut)
{
    uint64_t env = m2FloatEnvEnter();
    WorldGetWindWorker(world, velocityOut, linearDragOut);
    m2FloatEnvLeave(env);
}

m2Counters m2World_GetCounters(const m2World* world)
{
    m2Counters counters;
    memset(&counters, 0, sizeof(counters));
    if (world == NULL)
    {
        return counters;
    }
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] == 0)
        {
            continue;
        }
        counters.bodyCount += 1;
        // Static and kinematic bodies never sleep, and count as little as in maul3d.
        bool awake = world->bodies.types[i] == (uint8_t)m2_dynamicBody &&
                     world->bodies.disabled[i] == 0 && world->bodies.asleep[i] == 0;
        counters.awakeCount += awake ? 1 : 0;
    }
    for (int32_t i = 0; i < world->shapes.maxShapeIndex; ++i)
    {
        counters.shapeCount += world->shapes.shapeAlive[i] != 0 ? 1 : 0;
    }
    for (int32_t i = 0; i < world->joints.maxJointIndex; ++i)
    {
        counters.jointCount += world->joints.jointAlive[i] != 0 ? 1 : 0;
    }
    counters.contactCount = world->contacts.pairCount;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        counters.touchingCount += world->contacts.pairTouching[i] != 0 ? 1 : 0;
    }
    counters.constraintCount = world->solver.lastConstraintCount;
    counters.colorCount = world->solver.lastGraphColors;
    counters.overflowCount = world->solver.lastOverflow;
    counters.stepCount = world->stepCount;
    counters.pairsDropped = world->contacts.pairsDropped;
    counters.particlePairsDropped = world->particles.particlePairsDropped;
    counters.particleBodyContactsDropped = world->particles.particleBodyContactsDropped;
    counters.particleCreatesRefused = world->particles.particleCreatesRefused;
    counters.misuseCount = m2MisuseCount(world);
    counters.allPairsDropped = world->contacts.allPairsDropped;
    counters.touchingDropped = world->contacts.touchingDropped;
    return counters;
}

static M2_NOINLINE int32_t WorldGetBodiesWorker(const m2World* world, m2BodyId* ids,
                                                int32_t capacity)
{
    if (world == NULL || !m2ListOutputValid(ids, capacity))
    {
        return m2RefuseList(world, ids, capacity, sizeof(*ids));
    }
    int32_t total = 0;
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] == 0)
        {
            continue;
        }
        if (ids != NULL && total < capacity)
        {
            m2BodyId id = {(uint32_t)(i + 1), world->bodies.generations[i]};
            ids[total] = id;
        }
        total += 1;
    }
    return total;
}

int32_t m2World_GetBodies(const m2World* world, m2BodyId* idsOut, int32_t capacity)
{
    uint64_t env = m2FloatEnvEnter();
    int32_t result = WorldGetBodiesWorker(world, idsOut, capacity);
    m2FloatEnvLeave(env);
    return result;
}

int32_t m2World_GetJoints(const m2World* world, m2JointId* idsOut, int32_t capacity)
{
    if (world == NULL || !m2ListOutputValid(idsOut, capacity))
    {
        return m2RefuseList(world, idsOut, capacity, sizeof(*idsOut));
    }
    int32_t total = 0;
    for (int32_t i = 0; i < world->joints.maxJointIndex; ++i)
    {
        if (world->joints.jointAlive[i] == 0)
        {
            continue;
        }
        if (idsOut != NULL && total < capacity)
        {
            m2JointId id = {(uint32_t)(i + 1), world->joints.jointGenerations[i]};
            idsOut[total] = id;
        }
        total += 1;
    }
    return total;
}

int32_t m2World_GetChains(const m2World* world, m2ChainId* idsOut, int32_t capacity)
{
    if (world == NULL || !m2ListOutputValid(idsOut, capacity))
    {
        return m2RefuseList(world, idsOut, capacity, sizeof(*idsOut));
    }
    int32_t total = 0;
    for (int32_t i = 0; i < world->chains.maxChainIndex; ++i)
    {
        if (world->chains.chainAlive[i] == 0)
        {
            continue;
        }
        if (idsOut != NULL && total < capacity)
        {
            m2ChainId id = {(uint32_t)(i + 1), world->chains.chainGenerations[i]};
            idsOut[total] = id;
        }
        total += 1;
    }
    return total;
}
