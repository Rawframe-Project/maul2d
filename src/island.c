// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Islands and sleeping. Islands are rebuilt each step with a
// deterministic union-find over touching contacts in canonical pair
// order. Rebuilding from canonical inputs is history-free, so island
// structure needs no snapshot blocks. What DOES persist - and is
// snapshot state and hashed - is per-body sleep: the asleep flag and
// the sleep timer.
//
// Wake rules: any awake member wakes its whole island; a moving
// kinematic touching the island disturbs it; API setters wake
// their body directly, and the island coupling spreads it next step.

#include "island.h"

#include "proxies.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <string.h>

#define M2_TIME_TO_SLEEP 0.5f // seconds under tolerance

static int32_t Find(int32_t* parent, int32_t i)
{
    while (parent[i] != i)
    {
        parent[i] = parent[parent[i]]; // halving; deterministic
        i = parent[i];
    }
    return i;
}

static void Union(int32_t* parent, int32_t a, int32_t b)
{
    int32_t ra = Find(parent, a);
    int32_t rb = Find(parent, b);
    // Min-root union: canonical regardless of processing order.
    if (ra < rb)
    {
        parent[rb] = ra;
    }
    else if (rb < ra)
    {
        parent[ra] = rb;
    }
}

// A body rests below its sleep threshold t and below a spin that scales
// with it. The spin limit is the angular tolerance times t over the
// default on purpose: at the default the quotient is exactly 1.0f, so the
// limit is exactly M2_SLEEP_ANGULAR_TOLERANCE and t * t is the default's
// own square, the bits of a compare against the constants. A form such as
// t * 2.4f rounds to another float at the default and moves results.
M2_NODISCARD static bool BodySlow(const m2World* world, int32_t i)
{
    m2Vec2 v = world->bodies.linearVelocities[i];
    float w = world->bodies.angularVelocities[i];
    float t = world->bodies.sleepThresholds[i];
    float spin = M2_SLEEP_ANGULAR_TOLERANCE * (t / M2_SLEEP_LINEAR_TOLERANCE);
    return v.x * v.x + v.y * v.y < t * t && w > -spin && w < spin;
}

M2_NODISCARD static bool IsDynamic(const m2World* world, int32_t i)
{
    return world->bodies.types[i] == (uint8_t)m2_dynamicBody;
}

// Whether a contact or a joint carries a wake between two dynamic bodies: one of
// them sleeps and the other does not.
M2_NODISCARD static bool Wakes(const m2World* world, int32_t bodyA, int32_t bodyB)
{
    return (world->bodies.asleep[bodyA] != 0) != (world->bodies.asleep[bodyB] != 0);
}

// What a contact does to the islands.
typedef struct m2Link
{
    int32_t a; // two dynamic bodies it joins, or -1
    int32_t b;
    int32_t disturbed; // a dynamic body that a moving kinematic one touches, or -1
} m2Link;

static m2Link LinkOf(const m2World* world, int32_t pair)
{
    m2Link link = {-1, -1, -1};
    int32_t sa = (int32_t)(world->contacts.pairKeys[pair] >> 32);
    int32_t sb = (int32_t)(world->contacts.pairKeys[pair] & 0xFFFFFFFFu);
    if (world->contacts.pairTouching[pair] == 0 || world->shapes.shapeSensor[sa] != 0 ||
        world->shapes.shapeSensor[sb] != 0)
    {
        return link; // sensors never couple islands or disturb sleep
    }
    int32_t bodyA = world->shapes.shapeBody[sa];
    int32_t bodyB = world->shapes.shapeBody[sb];
    bool dynA = IsDynamic(world, bodyA);
    bool dynB = IsDynamic(world, bodyB);
    if (dynA && dynB)
    {
        link.a = bodyA;
        link.b = bodyB;
        return link;
    }
    int32_t other = dynA ? bodyB : bodyA;
    if ((dynA || dynB) && world->bodies.types[other] == (uint8_t)m2_kinematicBody &&
        !BodySlow(world, other))
    {
        link.disturbed = dynA ? bodyA : bodyB;
    }
    return link;
}

// Joins the bodies of touching contacts, in pair order, and notes in
// disturbed the bodies a moving kinematic one touches. Without `all` it reads the
// busy pairs alone, and returns false when a sleeper must wake.
M2_NODISCARD static bool JoinContacts(m2World* world, int32_t* parent, uint8_t* disturbed, bool all)
{
    int32_t count = all ? world->contacts.pairCount : world->contacts.busyCount;
    for (int32_t k = 0; k < count; ++k)
    {
        m2Link link = LinkOf(world, all ? k : world->contacts.busyPairs[k]);
        bool wakes = (link.a >= 0 && Wakes(world, link.a, link.b)) ||
                     (link.disturbed >= 0 && world->bodies.asleep[link.disturbed] != 0);
        if (!all && wakes)
        {
            return false;
        }
        if (link.a >= 0)
        {
            Union(parent, link.a, link.b);
        }
        if (link.disturbed >= 0)
        {
            disturbed[link.disturbed] = 1;
        }
    }
    return true;
}

// A joint between sleepers that may break wakes them after the islands are
// built.
M2_NODISCARD static bool MayWakeLater(const m2World* world, int32_t joint)
{
    return (world->joints.jointBreakForce[joint] != 0.0f ||
            world->joints.jointBreakTorque[joint] != 0.0f) &&
           (world->bodies.asleep[world->joints.jointBodyA[joint]] != 0 ||
            world->bodies.asleep[world->joints.jointBodyB[joint]] != 0);
}

// Joints connect islands exactly like touching contacts do. Without `all` it
// returns false when a sleeper must wake, or may.
M2_NODISCARD static bool JoinJoints(m2World* world, int32_t* parent, bool all)
{
    for (int32_t j = 0; j < world->joints.maxJointIndex; ++j)
    {
        if (world->joints.jointAlive[j] == 0 ||
            world->bodies.disabled[world->joints.jointBodyA[j]] != 0 ||
            world->bodies.disabled[world->joints.jointBodyB[j]] != 0)
        {
            continue;
        }
        int32_t bodyA = world->joints.jointBodyA[j];
        int32_t bodyB = world->joints.jointBodyB[j];
        if (!all && MayWakeLater(world, j))
        {
            return false;
        }
        if (IsDynamic(world, bodyA) && IsDynamic(world, bodyB))
        {
            if (!all && Wakes(world, bodyA, bodyB))
            {
                return false;
            }
            Union(parent, bodyA, bodyB);
        }
    }
    return true;
}

int32_t m2CountSleepers(const m2World* world)
{
    const uint8_t* asleep = world->bodies.asleep;
    int32_t slots = world->bodies.maxBodyIndex;
    int32_t count = 0;
    for (int32_t i = 0; i < slots; ++i)
    {
        count += asleep[i];
    }
    return count;
}

// Wakes the islands that have an awake or a disturbed member.
static void WakeIslands(m2World* world, const int32_t* root, uint8_t* disturbed)
{
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] != 0 && IsDynamic(world, i) &&
            (world->bodies.asleep[i] == 0 || disturbed[i] != 0))
        {
            disturbed[root[i]] = 2; // root marker: the island must be awake
        }
    }
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->bodies.alive[i] != 0 && IsDynamic(world, i) && disturbed[root[i]] == 2 &&
            world->bodies.asleep[i] != 0)
        {
            world->bodies.asleep[i] = 0;
            world->bodies.sleepTimes[i] = 0.0f;
        }
    }
}

// Every body an island of its own, and none disturbed.
static void StartIslands(m2World* world)
{
    int32_t* parent = world->solver.islandParent;
    int32_t slots = world->bodies.maxBodyIndex;
    for (int32_t i = 0; i < slots; ++i)
    {
        parent[i] = i;
    }
    memset(world->solver.islandDisturbed, 0, (size_t)world->bodies.maxBodyIndex);
}

// Min-root union: every path leads downward in index space, so going up the slots
// each parent already names its root, and from then on islandParent holds every
// body's root. The sleep pass does the same for the bodies it walks.
static void NameRoots(m2World* world)
{
    int32_t* parent = world->solver.islandParent;
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        M2_ASSERT(parent[i] <= i);
        parent[i] = parent[parent[i]];
    }
}

// Pre-solve: builds the islands over touching contacts and joints, and
// wakes those that have any awake member or a moving-kinematic toucher.
// Without a sleeper and with sleep off, nothing reads them. While no sleeper
// wakes, only the islands of the awake are built: nothing reads the others.
void m2UpdateIslandsAndWake(m2World* world)
{
    bool sleepers = m2CountSleepers(world) != 0;
    if (!sleepers && world->sleepEnabled == 0)
    {
        return;
    }
    int32_t* parent = world->solver.islandParent;
    uint8_t* disturbed = world->solver.islandDisturbed;
    StartIslands(world);
    if (JoinJoints(world, parent, false) && JoinContacts(world, parent, disturbed, false))
    {
        return;
    }
    StartIslands(world);
    (void)JoinContacts(world, parent, disturbed, true);
    (void)JoinJoints(world, parent, true);
    NameRoots(world);
    WakeIslands(world, parent, disturbed);
}

// The bodies the sleep pass accounts, of those the step moved: dynamic and awake.
// A disabled one needs none: it does not move, and its timer is 0.
M2_NODISCARD static bool AwakeDynamic(const m2World* world, int32_t i)
{
    return IsDynamic(world, i) && world->bodies.asleep[i] == 0;
}

M2_NODISCARD static bool MayDrowse(const m2World* world, int32_t i)
{
    return world->bodies.sleepEnables[i] != 0;
}

// Advances each awake body's sleep timer; one fast member resets the
// timers of its whole island. Returns whether any timer has crossed the
// window.
M2_NODISCARD static bool AdvanceSleepTimers(m2World* world, float dt)
{
    int32_t* root = world->solver.islandParent;
    uint8_t* islandFast = world->solver.islandDisturbed; // reuse scratch
    memset(islandFast, 0, (size_t)world->bodies.maxBodyIndex);
    for (int32_t k = 0; k < world->solver.movingCount; ++k)
    {
        int32_t i = world->solver.movingBodies[k];
        M2_ASSERT(root[i] <= i);
        root[i] = root[root[i]]; // an awake body's island is awake, and in this list
        if (AwakeDynamic(world, i) && !BodySlow(world, i))
        {
            islandFast[root[i]] = 1;
        }
    }
    bool ripe = false;
    for (int32_t k = 0; k < world->solver.movingCount; ++k)
    {
        int32_t i = world->solver.movingBodies[k];
        if (!AwakeDynamic(world, i))
        {
            continue;
        }
        if (islandFast[root[i]] != 0 || !MayDrowse(world, i))
        {
            world->bodies.sleepTimes[i] = 0.0f;
            continue;
        }
        world->bodies.sleepTimes[i] += dt;
        ripe = ripe || !(world->bodies.sleepTimes[i] < M2_TIME_TO_SLEEP);
    }
    return ripe;
}

// An island sleeps when its minimum timer crosses the window. Two passes
// keep it order-canonical: find sleepy roots, then apply.
static void SleepReadyIslands(m2World* world)
{
    const int32_t* root = world->solver.islandParent;
    uint8_t* objected = world->solver.islandDisturbed; // reuse scratch: a member is not ready
    memset(objected, 0, (size_t)world->bodies.maxBodyIndex);
    for (int32_t k = 0; k < world->solver.movingCount; ++k)
    {
        int32_t i = world->solver.movingBodies[k];
        if (AwakeDynamic(world, i) && world->bodies.sleepTimes[i] < M2_TIME_TO_SLEEP)
        {
            objected[root[i]] = 1;
        }
    }
    for (int32_t k = 0; k < world->solver.movingCount; ++k)
    {
        int32_t i = world->solver.movingBodies[k];
        if (!AwakeDynamic(world, i) || objected[root[i]] != 0)
        {
            continue;
        }
        world->bodies.asleep[i] = 1;
        // The streak counts step ends from now: a body woken and put
        // back to sleep within one step has moved, and its pairs owe
        // one manifold refresh.
        world->bodies.sleepStreak[i] = 0;
        world->bodies.linearVelocities[i] = (m2Vec2){0.0f, 0.0f};
        world->bodies.angularVelocities[i] = 0.0f;
        // The solve moved the body after its boxes were last refitted,
        // and no step refits a sleeping body's boxes: refit them now,
        // so they hold its shapes, as a restore requires.
        m2RefitBodyProxies(world, i);
    }
}

// Post-solve: island-coupled sleep accounting. An island sleeps only
// when every member has stayed under tolerance for the full window; one
// fast member resets the whole island.
void m2UpdateSleep(m2World* world, float dt)
{
    // With sleep off every timer is 0: nothing advances one, and turning
    // sleep off clears them.
    if (world->sleepEnabled != 0 && AdvanceSleepTimers(world, dt))
    {
        SleepReadyIslands(world);
    }
}
