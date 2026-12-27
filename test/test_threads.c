// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The threading law: worker count is NON-SEMANTIC. The same
// busy scene - stacks, joints, a motorized car, bullets - must produce
// bit-identical trajectories at 1, 2 and 4 workers, and rollback must
// hold under a parallel solver. The 4-worker trajectory is the 14th
// gated line, so the law also holds across compilers and platforms.

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2WorldDef BusyDef(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    def.jointCapacity = 32;
    return def;
}

static m2World* BuildBusyWorld(const m2WorldDef* def)
{
    m2World* world = NewWorld(def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){5.5e5, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    fs.friction = 0.8f;
    m2Polygon slab = m2MakeBox(40.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    // A pyramid: plenty of contacts sharing bodies = many colors.
    m2ShapeDef bs = m2DefaultShapeDef();
    bs.friction = 0.6f;
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    int32_t rows = 8;
    for (int32_t i = 0; i < rows; ++i)
    {
        for (int32_t j = i; j < rows; ++j)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position =
                (m2Pos2){5.5e5 + (double)j - 0.5 * (double)(rows + i), 0.55 + 1.05 * (double)i};
            m2BodyId body = NewBody(world, &bd);
            NewPolygonShape(world, body, &bs, &unit);
        }
    }

    // A revolute chain off a tower.
    m2BodyDef ad = m2DefaultBodyDef();
    ad.position = (m2Pos2){5.5e5 - 14.0, 8.0};
    m2BodyId anchor = NewBody(world, &ad);
    m2BodyId prev = anchor;
    m2Polygon link = m2MakeBox(0.4f, 0.1f);
    for (int32_t i = 0; i < 6; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){5.5e5 - 14.0 + 0.8 * (double)(i + 1), 8.0};
        m2BodyId linkBody = NewBody(world, &bd);
        NewPolygonShape(world, linkBody, &bs, &link);
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = prev;
        jd.bodyIdB = linkBody;
        jd.localAnchorA =
            prev.index1 == anchor.index1 ? (m2Vec2){0.0f, 0.0f} : (m2Vec2){0.4f, 0.0f};
        jd.localAnchorB = (m2Vec2){-0.4f, 0.0f};
        NewRevoluteJoint(world, &jd);
        prev = linkBody;
    }

    // A motorized car heading for the pyramid.
    m2BodyDef cd = m2DefaultBodyDef();
    cd.type = m2_dynamicBody;
    cd.position = (m2Pos2){5.5e5 - 20.0, 1.0};
    m2BodyId chassis = NewBody(world, &cd);
    m2Polygon deck = m2MakeBox(0.9f, 0.15f);
    NewPolygonShape(world, chassis, &bs, &deck);
    for (int32_t i = 0; i < 2; ++i)
    {
        m2BodyDef wd = m2DefaultBodyDef();
        wd.type = m2_dynamicBody;
        wd.position = (m2Pos2){5.5e5 - 20.0 + (i == 0 ? -0.6 : 0.6), 0.55};
        m2BodyId wheel = NewBody(world, &wd);
        m2ShapeDef ws = m2DefaultShapeDef();
        ws.friction = 0.9f;
        m2Circle tire = {{0.0f, 0.0f}, 0.3f};
        NewCircleShape(world, wheel, &ws, &tire);
        m2WheelJointDef ride = m2DefaultWheelJointDef();
        ride.bodyIdA = chassis;
        ride.bodyIdB = wheel;
        ride.localAnchorA = (m2Vec2){i == 0 ? -0.6f : 0.6f, -0.45f};
        ride.localAxisA = (m2Vec2){0.0f, 1.0f};
        ride.springHertz = 4.0f;
        ride.springDampingRatio = 0.7f;
        ride.enableLimit = true;
        ride.lowerTranslation = -0.2f;
        ride.upperTranslation = 0.2f;
        ride.enableMotor = true;
        ride.motorSpeed = -12.0f;
        ride.maxMotorEffort = 20.0f;
        NewWheelJoint(world, &ride);
    }

    return world;
}

static m2World* BuildBusyScene(int32_t workerCount)
{
    m2WorldDef def = BusyDef();
    static int32_t s_workers[TP_MAX_WORKERS + 1];
    s_workers[workerCount] = workerCount;
    TpUseWorkers(&def, &s_workers[workerCount]);
    return BuildBusyWorld(&def);
}

static void FireBullet(m2World* world, int32_t step)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.enableBullet = true;
    bd.position = (m2Pos2){5.5e5 + 25.0, 2.0 + 0.5 * (double)(step % 3)};
    bd.linearVelocity = (m2Vec2){-90.0f, 0.0f};
    m2BodyId bullet = NewBody(world, &bd);
    if (bullet.index1 != 0)
    {
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.density = 3.0f;
        m2Circle ball = {{0.0f, 0.0f}, 0.15f};
        NewCircleShape(world, bullet, &sd, &ball);
    }
}

static uint64_t RunWorld(m2World* world, int32_t steps)
{
    uint64_t h = M2_HASH_INIT;
    for (int32_t i = 0; i < steps; ++i)
    {
        if (i % 45 == 20)
        {
            FireBullet(world, i);
        }
        Step(world, 1.0f / 60.0f, 4);
        uint64_t worldHash = m2World_Hash(world);
        h = m2Hash64(h, &worldHash, (int32_t)sizeof(worldHash));
    }
    m2DestroyWorld(world);
    return h;
}

static uint64_t RunTrajectory(int32_t workerCount, int32_t steps)
{
    return RunWorld(BuildBusyScene(workerCount), steps);
}

static void TestWorkerCountIsNonSemantic(void)
{
    uint64_t serial = RunTrajectory(1, 150);
    uint64_t two = RunTrajectory(2, 150);
    uint64_t four = RunTrajectory(4, 150);
    uint64_t eight = RunTrajectory(8, 150);
    CHECK(serial == two, "2 workers match the serial bits");
    CHECK(serial == four, "4 workers match the serial bits");
    CHECK(serial == eight, "8 workers match the serial bits");
}

// Hosts of other shapes. The solve keeps one task open while its ranges
// wait for the calling thread's next stage, so a host that runs every
// range inside its enqueue, one that runs them only when finish is
// called, and one that runs each item as its own range one after another
// must all finish every step, with the serial bits.
typedef struct HeldTask
{
    m2TaskFunction* task;
    void* taskContext;
    int32_t itemCount;
    int32_t enqueues;
} HeldTask;

static void* InlineEnqueue(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                           void* taskContext, void* userContext)
{
    (void)minRange;
    HeldTask* held = (HeldTask*)userContext;
    held->enqueues += 1;
    for (int32_t i = 0; i < itemCount; ++i)
    {
        task(i, i + 1, taskContext);
    }
    return NULL;
}

static void InlineFinish(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

static void* DeferredEnqueue(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                             void* taskContext, void* userContext)
{
    (void)minRange;
    HeldTask* held = (HeldTask*)userContext;
    held->task = task;
    held->taskContext = taskContext;
    held->itemCount = itemCount;
    held->enqueues += 1;
    return held;
}

static void DeferredFinish(void* userTask, void* userContext)
{
    (void)userContext;
    HeldTask* held = (HeldTask*)userTask;
    held->task(0, held->itemCount, held->taskContext);
}

static uint64_t RunWithHooks(m2EnqueueTaskFunction* enqueue, m2FinishTaskFunction* finish,
                             HeldTask* held)
{
    m2WorldDef def = BusyDef();
    def.enqueueTask = enqueue;
    def.finishTask = finish;
    def.userTaskContext = held;
    return RunWorld(BuildBusyWorld(&def), 150);
}

static void TestAnyHostShapeKeepsTheBits(void)
{
    uint64_t serial = RunTrajectory(1, 150);
    HeldTask inlineHost = {0};
    HeldTask deferredHost = {0};
    CHECK(RunWithHooks(InlineEnqueue, InlineFinish, &inlineHost) == serial,
          "a host that runs ranges inside its enqueue matches the serial bits");
    CHECK(RunWithHooks(DeferredEnqueue, DeferredFinish, &deferredHost) == serial,
          "a host that runs ranges in its finish matches the serial bits");
    CHECK(inlineHost.enqueues >= 150 && deferredHost.enqueues >= 150,
          "every step handed its solve to the hooks");
}

// A world whose pair search runs on the hooks: every disc leaves its fat
// box every step, so each step searches with hundreds of moved shapes.
// Rained discs fall in a loose grid; piled ones all sit on one spot and
// want far more pairs than the table keeps, so the search on the hooks
// overflows and collects again on the calling thread.
static m2World* BuildDiscWorld(m2WorldDef* def, bool piled)
{
    def->bodyCapacity = 320;
    def->shapeCapacity = 320;
    m2World* world = NewWorld(def);
    m2BodyDef fd = m2DefaultBodyDef();
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(40.0f, 0.5f);
    NewPolygonShape(world, floor, &sd, &slab);
    int32_t count = piled ? 160 : 300;
    for (int32_t i = 0; i < count; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = piled ? (m2Pos2){0.001 * (double)i, 1.0}
                            : (m2Pos2){0.7 * (double)(i % 30) - 10.0, 2.0 + 0.7 * (double)(i / 30)};
        bd.linearVelocity = (m2Vec2){0.0f, -12.0f};
        m2Circle disc = {{0.0f, 0.0f}, 0.25f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &disc);
    }
    return world;
}

typedef struct DiscRun
{
    uint64_t hash;
    int64_t dropped;
} DiscRun;

static DiscRun RunDiscs(m2WorldDef def, bool piled)
{
    m2World* world = BuildDiscWorld(&def, piled);
    DiscRun run = {M2_HASH_INIT, 0};
    for (int32_t i = 0; i < 40; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        uint64_t worldHash = m2World_Hash(world);
        run.hash = m2Hash64(run.hash, &worldHash, (int32_t)sizeof(worldHash));
        run.dropped += m2World_GetCounters(world).pairsDropped;
    }
    m2DestroyWorld(world);
    return run;
}

static void TestPairSearchOnWorkersKeepsTheBits(void)
{
    for (int32_t k = 0; k < 2; ++k)
    {
        bool piled = k == 1;
        DiscRun serial = RunDiscs(m2DefaultWorldDef(), piled);
        int32_t four = 4;
        m2WorldDef pooled = m2DefaultWorldDef();
        TpUseWorkers(&pooled, &four);
        DiscRun workers = RunDiscs(pooled, piled);
        HeldTask inlineHost = {0};
        m2WorldDef inlined = m2DefaultWorldDef();
        inlined.enqueueTask = InlineEnqueue;
        inlined.finishTask = InlineFinish;
        inlined.userTaskContext = &inlineHost;
        DiscRun ranges = RunDiscs(inlined, piled);
        CHECK(workers.hash == serial.hash && ranges.hash == serial.hash,
              piled ? "a pile that fills the pair table keeps the serial bits on the hooks"
                    : "hundreds of moved discs keep the serial bits on the hooks");
        CHECK(workers.dropped == serial.dropped && ranges.dropped == serial.dropped &&
                  (serial.dropped > 0) == piled,
              piled ? "and drops the same pairs" : "and drop no pair");
    }
}

// Many static platforms teleported in every step and one disc among them:
// the search has hundreds of moved shapes and hardly a pair, so that it runs
// out of nodes to part among the workers.
static uint64_t RunTeleports(m2WorldDef def)
{
    enum
    {
        PLATFORMS = 200
    };
    def.bodyCapacity = PLATFORMS + 1;
    def.shapeCapacity = PLATFORMS + 1;
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon plate = m2MakeBox(0.5f, 0.1f);
    m2BodyId platforms[PLATFORMS];
    m2BodyDef bd = m2DefaultBodyDef();
    for (int32_t i = 0; i < PLATFORMS; ++i)
    {
        bd.position = (m2Pos2){2.0 * (double)i, 0.0};
        platforms[i] = NewBody(world, &bd);
        NewPolygonShape(world, platforms[i], &sd, &plate);
    }
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){100.0, 0.6};
    m2Circle disc = {{0.0f, 0.0f}, 0.25f};
    NewCircleShape(world, NewBody(world, &bd), &sd, &disc);
    uint64_t hash = M2_HASH_INIT;
    for (int32_t step = 0; step < 40; ++step)
    {
        double shift = step % 2 == 0 ? 0.5 : 0.0;
        for (int32_t i = 0; i < PLATFORMS; ++i)
        {
            m2Body_SetTransform(world, platforms[i], (m2Pos2){2.0 * (double)i + shift, 0.0},
                                (m2Rot){1.0f, 0.0f});
        }
        Step(world, 1.0f / 60.0f, 4);
        uint64_t worldHash = m2World_Hash(world);
        hash = m2Hash64(hash, &worldHash, (int32_t)sizeof(worldHash));
    }
    CHECK(m2World_GetCounters(world).contactCount > 0, "the disc has found a platform");
    m2DestroyWorld(world);
    return hash;
}

static void TestFewPairsAmongManyMovers(void)
{
    m2WorldDef serial = m2DefaultWorldDef();
    m2WorldDef inlined = m2DefaultWorldDef();
    HeldTask inlineHost = {0};
    inlined.enqueueTask = InlineEnqueue;
    inlined.finishTask = InlineFinish;
    inlined.userTaskContext = &inlineHost;
    CHECK(RunTeleports(inlined) == RunTeleports(serial),
          "platforms teleported around one disc keep the serial bits on the hooks");
}

int main(void)
{
    TestWorkerCountIsNonSemantic();
    TestAnyHostShapeKeepsTheBits();
    TestPairSearchOnWorkersKeepsTheBits();
    TestFewPairsAmongManyMovers();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
