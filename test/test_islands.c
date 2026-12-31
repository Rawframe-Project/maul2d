// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Island/sleep gate: a settled pyramid must sleep with zeroed
// velocities and frozen positions; waking is island-transitive; a
// kinematic sweep into a sleeping stack wakes it (end to
// end); sleep counters survive rollback bit-exactly; and the sleep and
// wake cycle hash crosses CI cells.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2BodyId AddSlab(m2World* world, double y)
{
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, y};
    m2BodyId body = NewBody(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, body, &sd, &slab);
    return body;
}

static m2BodyId AddBox(m2World* world, double x, double y)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){x, y};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, body, &sd, &unit);
    return body;
}

static void TestPyramidSleeps(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);

    m2BodyId boxes[6];
    int32_t count = 0;
    for (int32_t row = 0; row < 3; ++row)
    {
        for (int32_t col = row; col < 3; ++col)
        {
            boxes[count++] = AddBox(world, (double)col - 0.5 * (double)(3 + row) + 0.5,
                                    0.55 + 1.02 * (double)row);
        }
    }

    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        CHECK(!m2Body_IsAwake(world, boxes[i]), "pyramid box sleeps");
        m2Vec2 v = m2Body_GetLinearVelocity(world, boxes[i]);
        CHECK(v.x == 0.0f && v.y == 0.0f, "sleeping velocity zeroed");
    }

    // Frozen: positions must not change at all while asleep.
    m2Pos2 before = m2Body_GetPosition(world, boxes[0]);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Pos2 after = m2Body_GetPosition(world, boxes[0]);
    CHECK(before.x == after.x && before.y == after.y, "sleeping bodies are frozen");

    // Island-transitive wake: shove the top box; the whole pile wakes.
    m2Body_SetLinearVelocity(world, boxes[count - 1], (m2Vec2){2.0f, 0.0f});
    Step(world, 1.0f / 60.0f, 4);
    int32_t awakeCount = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        awakeCount += m2Body_IsAwake(world, boxes[i]) ? 1 : 0;
    }
    CHECK(awakeCount == count, "waking is island-transitive");

    m2DestroyWorld(world);
}

static void TestKinematicWakesSleepers(void)
{
    // End to end: a stack sleeps, a kinematic platform
    // sweeps into it, the stack must wake and get pushed.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);
    m2BodyId a = AddBox(world, 0.0, 0.55);
    m2BodyId b = AddBox(world, 0.0, 1.57);

    for (int32_t i = 0; i < 200; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, a) && !m2Body_IsAwake(world, b), "stack asleep before the sweep");

    m2BodyDef kd = m2DefaultBodyDef();
    kd.type = m2_kinematicBody;
    kd.position = (m2Pos2){-6.0, 0.55};
    kd.linearVelocity = (m2Vec2){8.0f, 0.0f};
    m2BodyId sweeper = NewBody(world, &kd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon blade = m2MakeBox(0.5f, 0.4f);
    NewPolygonShape(world, sweeper, &sd, &blade);

    bool woke = false;
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        if (m2Body_IsAwake(world, a))
        {
            woke = true;
            break;
        }
    }
    CHECK(woke, "kinematic sweep wakes the sleeping stack");
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, a).x > 0.2, "woken box actually gets pushed");

    m2DestroyWorld(world);
}

static void TestSleepRollback(void)
{
    // Snapshot mid-doze (counters running), restore, replay: the sleep
    // moment must land on the identical step, under rollback.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);
    m2BodyId box = AddBox(world, 0.0, 1.2);

    for (int32_t i = 0; i < 45; ++i)
    {
        Step(world, 1.0f / 60.0f, 4); // landed, counters counting
    }
    CHECK(m2Body_IsAwake(world, box), "still dozing off at snapshot time");

    int64_t size = m2World_GetSnapshotSize(world);
    void* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "snapshot");

    int32_t sleepStepA = -1;
    uint64_t hashes[120];
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        hashes[i] = m2World_Hash(world);
        if (sleepStepA < 0 && !m2Body_IsAwake(world, box))
        {
            sleepStepA = i;
        }
    }
    CHECK(sleepStepA >= 0, "box eventually sleeps");

    CHECK(Restore(world, snap, size), "restore");
    int32_t sleepStepB = -1;
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        CHECK(m2World_Hash(world) == hashes[i], "sleep cycle replays bit-exactly");
        if (sleepStepB < 0 && !m2Body_IsAwake(world, box))
        {
            sleepStepB = i;
        }
    }
    CHECK(sleepStepA == sleepStepB, "sleep lands on the identical step after rollback");

    free(snap);
    m2DestroyWorld(world);
}

static void TestTowerSleeps(void)
{
    // Regression tripwire for solver-schedule changes: a plain 8-box
    // tower must fall asleep promptly. Some solver schedules leave
    // exactly this scene grinding forever.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.6f;
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    m2BodyId boxes[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.0, 0.55 + 1.02 * (double)i};
        boxes[i] = NewBody(world, &bd);
        NewPolygonShape(world, boxes[i], &sd, &unit);
    }
    int32_t sleepStep = -1;
    for (int32_t step = 0; step < 300 && sleepStep < 0; ++step)
    {
        Step(world, 1.0f / 60.0f, 4);
        bool allAsleep = true;
        for (int32_t i = 0; i < 8; ++i)
        {
            allAsleep = allAsleep && !m2Body_IsAwake(world, boxes[i]);
        }
        if (allAsleep)
        {
            sleepStep = step;
        }
    }
    CHECK(sleepStep >= 0 && sleepStep < 250, "an eight-box tower sleeps promptly");
    m2DestroyWorld(world);
}

static void TestTeleportWakesBystanders(void)
{
    // Pull the support out from under a sleeping stack by teleporting
    // it away: the sleepers must wake and fall, not float.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);
    m2BodyId support = AddBox(world, 0.0, 0.55);
    m2BodyId rider = AddBox(world, 0.0, 1.57);

    for (int32_t i = 0; i < 200; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, support) && !m2Body_IsAwake(world, rider), "stack asleep");
    double riderY = m2Body_GetPosition(world, rider).y;

    m2Body_SetTransform(world, support, (m2Pos2){50.0, 0.55}, (m2Rot){1.0f, 0.0f});
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_IsAwake(world, rider), "the rider notices its support vanish");
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, rider).y < riderY - 0.5, "and falls");

    m2DestroyWorld(world);
}

// A box alone in a world without gravity, gliding and spinning at the
// given rates, which nothing slows: its rates hold their bits until it
// sleeps.
static m2World* GlideWorld(float speed, float spin, float threshold, m2BodyId* boxOut)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.linearVelocity = (m2Vec2){speed, 0.0f};
    bd.angularVelocity = spin;
    bd.sleepThreshold = threshold;
    *boxOut = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, *boxOut, &sd, &unit);
    return world;
}

// Whether the glide falls asleep within a second.
static bool GlideSleeps(float speed, float spin, float threshold)
{
    m2BodyId box;
    m2World* world = GlideWorld(speed, spin, threshold, &box);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    bool asleep = !m2Body_IsAwake(world, box);
    m2DestroyWorld(world);
    return asleep;
}

// A body rests below its threshold t and below a spin of 0.12 rad/s times
// t / 0.05; 0 in the def, or to the setter, is the default 0.05 m/s.
static void TestSleepThreshold(void)
{
    m2BodyId box;
    m2World* world = GlideWorld(0.0f, 0.0f, 0.0f, &box);
    CHECK(m2Body_GetSleepThreshold(world, box) == 0.05f, "a def's 0 is the default, 0.05 m/s");
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Body_SetSleepThreshold(world, box, 0.3f);
    CHECK(m2Body_GetSleepThreshold(world, box) == 0.3f, "the setter's threshold reads back");
    m2Body_SetSleepThreshold(world, box, 0.0f);
    CHECK(m2Body_GetSleepThreshold(world, box) == 0.05f &&
              m2World_GetCounters(world).misuseCount == misuse,
          "and its 0 is the default too");
    m2Body_SetSleepThreshold(world, box, M2_SPEED_LIMIT);
    CHECK(m2Body_GetSleepThreshold(world, box) == M2_SPEED_LIMIT &&
              m2World_GetCounters(world).misuseCount == misuse,
          "M2_SPEED_LIMIT is taken");
    const float bad[] = {-1.0f, -0.0f, NAN, nextafterf(M2_SPEED_LIMIT, INFINITY)};
    for (int32_t i = 0; i < 4; ++i)
    {
        m2Body_SetSleepThreshold(world, box, bad[i]);
    }
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 3 &&
              m2Body_GetSleepThreshold(world, box) == 0.05f,
          "a negative, NaN or too large threshold changes nothing and counts one misuse; -0 is 0");
    m2DestroyWorld(world);

    m2BodyDef bd = m2DefaultBodyDef();
    m2WorldDef wd = m2DefaultWorldDef();
    m2World* creates = NewWorld(&wd);
    m2BodyId made = m2_nullBodyId;
    bd.sleepThreshold = -1.0f;
    CHECK(m2CreateBody(creates, &bd, &made) == m2_errorInvalid,
          "a def with a negative threshold is refused");
    bd.sleepThreshold = nextafterf(M2_SPEED_LIMIT, INFINITY);
    CHECK(m2CreateBody(creates, &bd, &made) == m2_errorLimit, "and one past M2_SPEED_LIMIT");
    bd.sleepThreshold = M2_SPEED_LIMIT;
    CHECK(m2CreateBody(creates, &bd, &made) == m2_success &&
              m2Body_GetSleepThreshold(creates, made) == M2_SPEED_LIMIT,
          "M2_SPEED_LIMIT itself is made");
    m2DestroyWorld(creates);

    // The speed compares strictly, at exact squares: 0.25 m/s is not below
    // 0.25 and is below the next float up.
    CHECK(!GlideSleeps(0.25f, 0.0f, 0.0f), "a glide at 0.25 m/s stays awake at the default");
    CHECK(!GlideSleeps(0.25f, 0.0f, 0.25f), "and at a threshold of 0.25 m/s");
    CHECK(GlideSleeps(0.25f, 0.0f, nextafterf(0.25f, 1.0f)), "and sleeps at the next float up");
    // The spin limit scales: 0.3 rad/s is past 0.12 and 0.24, inside 0.6.
    CHECK(!GlideSleeps(0.0f, 0.3f, 0.0f), "a spin of 0.3 rad/s stays awake at the default");
    CHECK(!GlideSleeps(0.0f, 0.3f, 0.1f), "and at 0.1 m/s, a limit of 0.24 rad/s");
    CHECK(GlideSleeps(0.0f, 0.3f, 0.25f), "and sleeps at 0.25 m/s, a limit of 0.6 rad/s");
    CHECK(GlideSleeps(0.0f, -0.3f, 0.25f), "either way round");
    CHECK(!GlideSleeps(0.0f, -0.3f, 0.1f), "and stays awake past the limit either way round");
}

// A box rides a kinematic belt that slides at 0.25 m/s and rests on it
// below its own threshold. A moving kinematic body wakes what sleeps on
// it; below its own threshold the belt counts as still. Returns whether
// the rider, once asleep, woke again within two seconds.
static bool BeltWakesRider(float beltThreshold)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef kd = m2DefaultBodyDef();
    kd.type = m2_kinematicBody;
    kd.position = (m2Pos2){0.0, -0.5};
    kd.linearVelocity = (m2Vec2){0.25f, 0.0f};
    kd.sleepThreshold = beltThreshold;
    m2BodyId belt = NewBody(world, &kd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, belt, &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.5};
    bd.linearVelocity = (m2Vec2){0.25f, 0.0f};
    bd.sleepThreshold = 0.3f;
    m2BodyId rider = NewBody(world, &bd);
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, rider, &sd, &unit);
    bool slept = false;
    bool woke = false;
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        bool awake = m2Body_IsAwake(world, rider);
        woke = woke || (slept && awake);
        slept = slept || !awake;
    }
    CHECK(slept, "the rider falls asleep on the belt");
    m2DestroyWorld(world);
    return woke;
}

// A threshold set on a sleeping body leaves it asleep, and governs once
// the body wakes: a glide at 0.03 m/s rests at the default 0.05 m/s and
// stays awake below 0.02 m/s.
static bool GlideAfterThreshold(float threshold, bool* stillAsleep)
{
    m2BodyId box;
    m2World* world = GlideWorld(0.03f, 0.0f, 0.0f, &box);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, box), "the glide at 0.03 m/s sleeps at the default");
    m2Body_SetSleepThreshold(world, box, threshold);
    bool asleep = !m2Body_IsAwake(world, box);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    *stillAsleep = asleep && !m2Body_IsAwake(world, box);
    m2Body_SetLinearVelocity(world, box, (m2Vec2){0.03f, 0.0f});
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    bool sleepsAgain = !m2Body_IsAwake(world, box);
    m2DestroyWorld(world);
    return sleepsAgain;
}

static void TestThresholdOnASleepingBody(void)
{
    bool stillAsleep = false;
    CHECK(!GlideAfterThreshold(0.02f, &stillAsleep) && stillAsleep,
          "a sleeping body given 0.02 m/s stays asleep, and once woken at 0.03 m/s stays awake");
    CHECK(GlideAfterThreshold(0.05f, &stillAsleep) && stillAsleep,
          "given the default again, it stays asleep and, once woken, sleeps again");
}

static void TestKinematicBelowItsThreshold(void)
{
    CHECK(BeltWakesRider(0.0f), "a belt at the default wakes its sleeping rider");
    CHECK(!BeltWakesRider(0.3f), "a belt below its threshold lets it sleep");
}

// A sleeping crate under m2Body_ApplyForceKeepAsleep: nothing changes, not
// even the tape, what m2Body_ApplyForce refuses counts, and no push is
// left for the step that follows a wake.
static void CheckPushOnSleeper(m2World* world, m2BodyId floor, m2BodyId crate)
{
    enum
    {
        CAPACITY = 1 << 20
    };
    uint8_t* tape = malloc(CAPACITY);
    CHECK(tape != NULL && StartJournal(world, tape, CAPACITY), "an empty tape starts");
    int64_t empty = StopJournal(world);
    CHECK(StartJournal(world, tape, CAPACITY), "a second tape starts");
    uint64_t hash = m2World_Hash(world);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Body_ApplyForceKeepAsleep(world, crate, (m2Vec2){500.0f, 0.0f});
    CHECK(m2World_Hash(world) == hash && !m2Body_IsAwake(world, crate),
          "a push leaves a sleeper as it was");
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "and is no misuse");
    m2Body_ApplyForceKeepAsleep(world, crate, (m2Vec2){NAN, 0.0f});
    m2Body_ApplyForceKeepAsleep(world, floor, (m2Vec2){1.0f, 0.0f});
    m2Body_ApplyForceKeepAsleep(world, (m2BodyId){0}, (m2Vec2){1.0f, 0.0f});
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 3,
          "a bad force, a static body and a null id each count one");
    CHECK(empty > 0 && StopJournal(world) == empty, "none of it is on the tape");
    free(tape);

    m2Body_SetAwake(world, crate, true);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(fabsf(m2Body_GetLinearVelocity(world, crate).x) < 0.001f,
          "a woken crate has no push waiting for it");
}

// A crate that friction holds against a steady push falls asleep under
// m2Body_ApplyForceKeepAsleep and never under m2Body_ApplyForce, and until
// then both give it the same bits.
static void TestSteadyPushLetsABodySleep(void)
{
    enum
    {
        CAPACITY = 1 << 20
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* worlds[2] = {NewWorld(&def), NewWorld(&def)};
    m2BodyId floors[2];
    m2BodyId crates[2];
    for (int32_t w = 0; w < 2; ++w)
    {
        floors[w] = AddSlab(worlds[w], -0.5);
        crates[w] = AddBox(worlds[w], 0.0, 0.5);
    }
    uint8_t* tape = malloc(CAPACITY);
    CHECK(tape != NULL && StartJournal(worlds[0], tape, CAPACITY), "the tape starts");
    m2Vec2 push = {2.0f, 0.0f}; // friction holds up to about 6 N
    int32_t awake = 0;
    bool same = true;
    for (int32_t i = 0; i < 120; ++i)
    {
        bool moves = m2Body_IsAwake(worlds[0], crates[0]);
        m2Body_ApplyForceKeepAsleep(worlds[0], crates[0], push);
        m2Body_ApplyForce(worlds[1], crates[1], push);
        Step(worlds[0], 1.0f / 60.0f, 4);
        Step(worlds[1], 1.0f / 60.0f, 4);
        if (moves)
        {
            m2Transform a = m2Body_GetTransform(worlds[0], crates[0]);
            m2Transform b = m2Body_GetTransform(worlds[1], crates[1]);
            same = same && memcmp(&a, &b, sizeof(a)) == 0;
            awake += 1;
        }
    }
    CHECK(awake >= 30 && same, "both pushes move an awake crate to the same bits");
    CHECK(!m2Body_IsAwake(worlds[0], crates[0]), "the crate sleeps in the push");
    CHECK(m2Body_IsAwake(worlds[1], crates[1]), "m2Body_ApplyForce keeps it awake");
    int64_t bytes = StopJournal(worlds[0]);
    m2World* replayed = NewWorld(&def);
    CHECK(bytes > 0 && ReplayJournal(replayed, tape, bytes), "the tape replays");
    CHECK(m2World_Hash(replayed) == m2World_Hash(worlds[0]), "onto the same bits");
    free(tape);

    CheckPushOnSleeper(worlds[0], floors[0], crates[0]);
    m2Body_ApplyForceKeepAsleep(worlds[0], crates[0], (m2Vec2){500.0f, 0.0f});
    Step(worlds[0], 1.0f / 60.0f, 4);
    CHECK(m2Body_GetLinearVelocity(worlds[0], crates[0]).x > 1.0f, "awake, it takes the push");
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
    m2DestroyWorld(replayed);
}

// A tape that gives a sleeping body such a push is refused: no world
// writes that record.
static void TestPushOnSleeperIsRefusedInATape(void)
{
    enum
    {
        CAPACITY = 1 << 20
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyId asleep = AddBox(world, 0.0, 0.0);
    m2BodyId awake = AddBox(world, 5.0, 0.0);
    m2Body_SetAwake(world, asleep, false);
    uint8_t* tape = malloc(CAPACITY);
    CHECK(tape != NULL && StartJournal(world, tape, CAPACITY), "the tape starts");
    struct
    {
        m2BodyId body;
        m2Vec2 force;
    } record = {awake, {123.25f, -7.5f}};
    m2Body_ApplyForceKeepAsleep(world, awake, record.force);
    int64_t bytes = StopJournal(world);
    int64_t at = bytes - (int64_t)sizeof(record);
    CHECK(at > 0 && memcmp(tape + at, &record, sizeof(record)) == 0, "the tape ends in the push");
    m2World* twin = NewWorld(&def);
    CHECK(ReplayJournal(twin, tape, bytes) && m2World_Hash(twin) == m2World_Hash(world),
          "as recorded it replays");
    memcpy(tape + at, &asleep, sizeof(asleep));
    CHECK(m2World_ReplayJournal(twin, tape, bytes) == m2_errorFormat,
          "on the sleeper it is refused");
    CHECK(m2World_Hash(twin) == m2World_Hash(world), "and changes nothing");
    free(tape);
    m2DestroyWorld(world);
    m2DestroyWorld(twin);
}

// The step drops what a disabled body was given, also while everything
// else sleeps, so nothing adds up for the step after it is enabled.
static void TestDisabledBodyKeepsNoForce(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId crate = AddBox(world, 0.0, 0.0);
    m2Body_SetAwake(world, AddBox(world, 5.0, 0.0), false);
    m2Body_Enable(world, crate, false);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    for (int32_t i = 0; i < 60; ++i)
    {
        m2Body_ApplyForceKeepAsleep(world, crate, (m2Vec2){10.0f, 0.0f});
        m2Body_ApplyForce(world, crate, (m2Vec2){0.0f, 10.0f});
        m2Body_ApplyTorque(world, crate, 10.0f);
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "a disabled body takes a force");
    m2Body_Enable(world, crate, true);
    Step(world, 1.0f / 60.0f, 4);
    m2Vec2 v = m2Body_GetLinearVelocity(world, crate);
    CHECK(v.x == 0.0f && v.y == 0.0f && m2Body_GetAngularVelocity(world, crate) == 0.0f,
          "enabled, it has none left");
    m2DestroyWorld(world);
}

// Boxes in a row that hang together through one another. They are made in
// such an order that the pass joins the row's two halves last, so one of
// them reaches its island's first body only through another.
static void ExpectRowSleepsTogether(bool restless)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    const double places[] = {-20.0, 0.0, 20.0, 4.0, 2.0, 1.0, 3.0};
    m2BodyId boxes[7];
    for (int32_t i = 0; i < 7; ++i)
    {
        m2BodyDef bodyDef = m2DefaultBodyDef();
        bodyDef.type = m2_dynamicBody;
        bodyDef.position = (m2Pos2){places[i], 0.0};
        bodyDef.enableSleep = i != 1 || !restless;
        boxes[i] = NewBody(world, &bodyDef);
        m2ShapeDef shapeDef = m2DefaultShapeDef();
        m2Polygon unit = m2MakeBox(0.5f, 0.5f);
        NewPolygonShape(world, boxes[i], &shapeDef, &unit);
    }
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_GetCounters(world).touchingCount == 4, "the row's boxes touch");
    int32_t awake = 0;
    for (int32_t i = 0; i < 7; ++i)
    {
        awake += m2Body_IsAwake(world, boxes[i]) ? 1 : 0;
    }
    CHECK(awake == (restless ? 5 : 0),
          restless ? "one that never sleeps keeps its row awake" : "a row at rest sleeps as one");
    m2DestroyWorld(world);
}

// A body put to sleep by hand in a world with sleep off wakes with the
// awake one it touches.
static void TestSleeperWakesWithSleepOff(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.enableSleep = false;
    m2World* world = NewWorld(&def);
    m2BodyId box = AddBox(world, 0.0, 0.0);
    m2BodyId other = AddBox(world, 1.0, 0.0);
    Step(world, 1.0f / 60.0f, 4);
    m2Body_SetAwake(world, box, false);
    CHECK(!m2Body_IsAwake(world, box) && m2Body_IsAwake(world, other), "one of two sleeps");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_IsAwake(world, box), "and wakes with the other");
    m2DestroyWorld(world);
}

// A sensor couples no islands: a spinning one does not keep the box inside
// it awake.
static void TestSensorKeepsNobodyAwake(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId box = AddBox(world, 0.0, 0.0);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    bodyDef.angularVelocity = 1.0f;
    m2BodyId spinner = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    shapeDef.isSensor = true;
    m2Polygon zone = m2MakeBox(2.0f, 2.0f);
    NewPolygonShape(world, spinner, &shapeDef, &zone);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_GetCounters(world).touchingCount == 1, "the box is in the zone");
    CHECK(!m2Body_IsAwake(world, box) && m2Body_IsAwake(world, spinner),
          "the box sleeps while the zone spins on");
    m2DestroyWorld(world);
}

// Stacks that sleep, a ball that flies over them and lands on one, a lift that
// lifts another, and calls that wake, take away and move.
static m2World* SleepersScene(m2BodyId boxes[24])
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);
    for (int32_t i = 0; i < 24; ++i)
    {
        boxes[i] = AddBox(world, -11.0 + 2.0 * (double)(i / 3), 0.5 + (double)(i % 3));
    }
    for (int32_t n = 0; n < 90; ++n)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-14.0, 5.0};
    bd.linearVelocity = (m2Vec2){16.0f, 2.0f};
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.3f};
    NewCircleShape(world, NewBody(world, &bd), &sd, &ball);
    bd.type = m2_kinematicBody;
    bd.position = (m2Pos2){9.0, -0.4};
    bd.linearVelocity = (m2Vec2){0.0f, 0.2f};
    m2Polygon lift = m2MakeBox(0.4f, 0.1f);
    NewPolygonShape(world, NewBody(world, &bd), &sd, &lift);
    return world;
}

static void DisturbSleepers(m2World* world, const m2BodyId boxes[24], int32_t step)
{
    if (step == 40)
    {
        DestroyBody(world, boxes[4]); // from the middle of a stack
    }
    if (step == 100)
    {
        m2Body_SetTransform(world, boxes[8], (m2Pos2){-7.3, 2.6}, m2MakeRot(0.1f));
    }
    if (step == 130)
    {
        m2Body_ApplyLinearImpulse(world, boxes[15], (m2Vec2){1.5f, 0.0f});
    }
}

// A step goes on from what the last one listed as busy; a restored world lists
// everything anew. Both must come to the same bits, and contacts.
static void TestRestoredSleepersGoOnAlike(void)
{
    enum
    {
        MOST = 256
    };
    m2BodyId boxes[2][24];
    m2World* worlds[2];
    for (int32_t w = 0; w < 2; ++w)
    {
        worlds[w] = SleepersScene(boxes[w]);
    }
    int64_t size = m2World_GetSnapshotSize(worlds[1]);
    void* bytes = malloc((size_t)size);
    int32_t differ = 0;
    int32_t asleepMost = 0;
    int32_t asleepLeast = 24;
    for (int32_t n = 0; n < 240; ++n)
    {
        static m2ContactData data[2][MOST];
        int32_t counts[2];
        for (int32_t w = 0; w < 2; ++w)
        {
            DisturbSleepers(worlds[w], boxes[w], n);
            Step(worlds[w], 1.0f / 60.0f, 4);
            memset(data[w], 0, sizeof(data[w]));
            counts[w] = m2World_GetContactData(worlds[w], data[w], MOST);
        }
        differ += m2World_Hash(worlds[0]) != m2World_Hash(worlds[1]) || counts[0] != counts[1] ||
                  memcmp(data[0], data[1], sizeof(data[0])) != 0;
        int64_t written = 0;
        CHECK(m2World_Snapshot(worlds[1], bytes, size, &written) == m2_success, "it is saved");
        CHECK(m2World_Restore(worlds[1], bytes, written) == m2_success, "and restored");
        int32_t asleep = 0;
        for (int32_t i = 0; i < 24; ++i)
        {
            asleep +=
                m2Body_IsValid(worlds[0], boxes[0][i]) && !m2Body_IsAwake(worlds[0], boxes[0][i]);
        }
        asleepMost = asleep > asleepMost ? asleep : asleepMost;
        asleepLeast = asleep < asleepLeast ? asleep : asleepLeast;
    }
    CHECK(differ == 0, "each step ends alike");
    CHECK(asleepMost >= 18 && asleepLeast <= 15, "some sleep on while others wake");
    free(bytes);
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// A square whose lowest corner lies just past the end of a box and just above it: their
// faces are near enough for a contact, but no point of it is. Raised a little and put to
// sleep, the pair leaves nothing behind, and the world takes its own snapshot back.
static void TestContactWithoutPointsLeavesNothing(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){0.0, -0.5};
    m2Polygon box = m2MakeBox(1.0f, 0.5f);
    NewPolygonShape(world, NewBody(world, &bd), &sd, &box);
    // The corner is at (1.007, 0.0195), and an edge goes up and left from it at 40 degrees.
    const double c = 0.76604444;
    const double s = 0.64278761;
    bd.type = m2_dynamicBody;
    bd.rotation = (m2Rot){(float)c, (float)-s};
    bd.position = (m2Pos2){1.007 + 0.5 * (s - c), 0.0195 + 0.5 * (s + c)};
    m2BodyId square = NewBody(world, &bd);
    m2Polygon sides = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, square, &sd, &sides);
    Step(world, 1.0f / 60.0f, 4);
    static const m2Manifold none = {0};
    CHECK(world->contacts.pairCount == 1 &&
              memcmp(&world->contacts.manifolds[0], &none, sizeof(none)) == 0,
          "a near pair without a point has an empty contact");
    bd.position.y += 0.0015;
    m2Body_SetTransform(world, square, bd.position, bd.rotation);
    Step(world, 1.0f / 60.0f, 4);
    m2Body_SetAwake(world, square, false);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(world->contacts.pairCount == 1 && !m2Body_IsAwake(world, square), "it sleeps there");
    int64_t size = m2World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)size);
    int64_t written = 0;
    uint64_t hash = m2World_Hash(world);
    CHECK(m2World_Snapshot(world, bytes, size, &written) == m2_success, "it is saved");
    CHECK(m2World_Restore(world, bytes, written) == m2_success, "and restored");
    CHECK(m2World_Hash(world) == hash, "as it was");
    free(bytes);
    m2DestroyWorld(world);
}

// Points of touching contacts that are not marked as persisted.
static int32_t FreshPoints(const m2World* world)
{
    int32_t fresh = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        const m2Manifold* m = &world->contacts.manifolds[i];
        for (int32_t k = 0; k < m->pointCount; ++k)
        {
            fresh += (m->points[k].flags & 1) == 0 ? 1 : 0;
        }
    }
    return fresh;
}

// A box that drifts to a floor and falls asleep on its way, so that from some
// heights its contact is first found once it sleeps. Its first frozen step marks
// the points as persisted, in a world restored just before it too.
static void TestFirstFrozenStepMarksThePoints(void)
{
    int32_t foundAsleep = 0;
    int32_t unlike = 0;
    for (int32_t i = 0; i < 20; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        def.bodyCapacity = 8;
        def.shapeCapacity = 8;
        m2World* world = NewWorld(&def);
        AddSlab(world, -0.5);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.linearVelocity = (m2Vec2){0.0f, -1.0f};
        bd.sleepThreshold = 2.0f;
        bd.position = (m2Pos2){0.0, 1.02 + 0.001 * (double)i};
        m2BodyId box = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon unit = m2MakeBox(0.5f, 0.5f);
        NewPolygonShape(world, box, &sd, &unit);
        bd.sleepThreshold = 0.0f;
        bd.position = (m2Pos2){0.0, 30.0};
        m2Circle ball = {{0.0f, 0.0f}, 0.3f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &ball); // goes on moving
        int64_t size = m2World_GetSnapshotSize(world);
        void* bytes = malloc((size_t)size);
        for (int32_t n = 0; n < 40; ++n)
        {
            int64_t written = 0;
            CHECK(m2World_Snapshot(world, bytes, size, &written) == m2_success, "it is saved");
            m2World* restored = NewWorld(&def); // one that has made no step
            CHECK(m2World_Restore(restored, bytes, written) == m2_success, "and restored");
            Step(world, 1.0f / 60.0f, 4);
            Step(restored, 1.0f / 60.0f, 4);
            unlike += m2World_Hash(world) != m2World_Hash(restored);
            m2DestroyWorld(restored);
            foundAsleep += !m2Body_IsAwake(world, box) && FreshPoints(world) > 0 ? 1 : 0;
        }
        CHECK(!m2Body_IsAwake(world, box), "the box sleeps");
        CHECK(FreshPoints(world) == 0, "every point of a frozen contact is marked");
        free(bytes);
        m2DestroyWorld(world);
    }
    CHECK(foundAsleep > 0, "some contacts are found once the box sleeps");
    CHECK(unlike == 0, "a restored world marks them in the same step");
}

// A ball falls on a stack that sleeps. In the step in which it wakes the stack, all
// of its contacts are solved, as when a call woke it just before.
static void TestStackWokenByAHitIsSolvedAtOnce(void)
{
    int32_t wakesAt = -1;
    m2Pos2 places[2][4];
    for (int32_t w = 0; w < 2; ++w)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        AddSlab(world, -0.5);
        m2BodyId stack[4];
        for (int32_t i = 0; i < 4; ++i)
        {
            stack[i] = AddBox(world, 0.0, 0.5 + (double)i);
        }
        for (int32_t n = 0; n < 90; ++n)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(!m2Body_IsAwake(world, stack[0]), "the stack sleeps");
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.1, 5.5};
        bd.linearVelocity = (m2Vec2){0.0f, -6.0f};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.4f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &ball);
        for (int32_t n = 0; n < 60 && (w == 0 ? wakesAt < 0 : n <= wakesAt); ++n)
        {
            for (int32_t i = 0; i < 4 && w == 1 && n == wakesAt; ++i)
            {
                m2Body_SetAwake(world, stack[i], true);
            }
            Step(world, 1.0f / 60.0f, 4);
            wakesAt = w == 0 && m2Body_IsAwake(world, stack[0]) ? n : wakesAt;
        }
        for (int32_t i = 0; i < 4; ++i)
        {
            places[w][i] = m2Body_GetPosition(world, stack[i]);
        }
        m2DestroyWorld(world);
    }
    CHECK(wakesAt > 0, "the ball wakes the stack");
    CHECK(memcmp(places[0], places[1], sizeof(places[0])) == 0, "both stacks end alike");
}

// A joint that breaks between steps' sleepers wakes what it held, and the step
// counts the rest of the body it woke.
static void TestBreakThatWakesCountsTheRest(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &gd);
    m2BodyId box = AddBox(world, 0.0, -2.0);
    m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
    jd.bodyIdA = ground;
    jd.bodyIdB = box;
    jd.localAnchorB = (m2Vec2){0.0f, 2.0f};
    m2JointId joint = NewRevoluteJoint(world, &jd);
    for (int32_t n = 0; n < 60; ++n)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, box), "the hanging box sleeps");
    AddBox(world, 20.0, 0.0); // falls, so the world does not rest
    m2Joint_SetBreakLimits(world, joint, 0.01f, 0.0f);
    m2Body_SetAwake(world, box, false);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(!m2Joint_IsValid(world, joint), "the joint breaks");
    CHECK(m2Body_IsAwake(world, box), "and wakes the box");
    CHECK(world->bodies.sleepTimes[box.index1 - 1] == 1.0f / 60.0f, "which rested in this step");
    m2DestroyWorld(world);
}

// Drops of water fall on the first of two crates that touch and sleep. The second
// wakes in the same step, and a world restored just before goes on alike.
static void TestWaterWakesTheNeighborToo(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 64;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5);
    m2BodyId crates[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        crates[i] = AddBox(world, 1.0 * (double)i, 0.5);
    }
    for (int32_t n = 0; n < 90; ++n)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, crates[0]) && !m2Body_IsAwake(world, crates[2]), "they sleep");
    m2ParticleDef pd = m2DefaultParticleDef();
    pd.position = (m2Pos2){-0.4, 1.6};
    pd.velocity = (m2Vec2){0.0f, -4.0f};
    m2ParticleId drop;
    CHECK(m2CreateParticle(world, &pd, &drop) == m2_success, "a drop falls");
    int64_t size = m2World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)size);
    int32_t late = 0;
    int32_t unlike = 0;
    for (int32_t n = 0; n < 60; ++n)
    {
        int64_t written = 0;
        CHECK(m2World_Snapshot(world, bytes, size, &written) == m2_success, "it is saved");
        m2World* restored = NewWorld(&def);
        CHECK(m2World_Restore(restored, bytes, written) == m2_success, "and restored");
        Step(world, 1.0f / 60.0f, 4);
        Step(restored, 1.0f / 60.0f, 4);
        unlike += m2World_Hash(world) != m2World_Hash(restored);
        m2DestroyWorld(restored);
        late += m2Body_IsAwake(world, crates[0]) != m2Body_IsAwake(world, crates[2]);
        if (m2Body_IsAwake(world, crates[0]))
        {
            break;
        }
    }
    CHECK(m2Body_IsAwake(world, crates[0]), "the drop wakes the first");
    CHECK(late == 0, "and its neighbors with it");
    CHECK(unlike == 0, "a restored world does the same");
    free(bytes);
    m2DestroyWorld(world);
}

int main(void)
{
    TestWaterWakesTheNeighborToo();
    TestFirstFrozenStepMarksThePoints();
    TestStackWokenByAHitIsSolvedAtOnce();
    TestBreakThatWakesCountsTheRest();
    TestRestoredSleepersGoOnAlike();
    TestContactWithoutPointsLeavesNothing();
    ExpectRowSleepsTogether(true);
    ExpectRowSleepsTogether(false);
    TestSleeperWakesWithSleepOff();
    TestSensorKeepsNobodyAwake();
    TestDisabledBodyKeepsNoForce();
    TestPushOnSleeperIsRefusedInATape();
    TestSteadyPushLetsABodySleep();
    TestSleepThreshold();
    TestKinematicBelowItsThreshold();
    TestThresholdOnASleepingBody();
    TestTeleportWakesBystanders();
    TestTowerSleeps();
    TestPyramidSleeps();
    TestKinematicWakesSleepers();
    TestSleepRollback();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
