// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Worlds with more pairs near each other than the table holds: what touches stays, a pair
// that had no room is found as soon as there is some, and every twin chooses the same.

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define HEAP  240
#define STEPS 240

static uint32_t s_seed;

// In [low, high).
static float Draw(float low, float high)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return low + (high - low) * (float)(s_seed >> 8) / 16777216.0f;
}

static void AddWall(m2World* world, m2BodyId body, float left, float right, float low, float high)
{
    m2Vec2 corners[4] = {{left, low}, {right, low}, {right, high}, {left, high}};
    m2Polygon wall = MakePolygon(corners, 4, 0.0f);
    m2ShapeDef sd = m2DefaultShapeDef();
    NewPolygonShape(world, body, &sd, &wall);
}

// Capsules of 1 m that fall into a shaft 2.4 m wide, each row before the last one lies. The
// table has room for `perShape` shapes' pairs a body.
static m2World* Shaft(int32_t perShape, int32_t* workers, m2BodyId bodies[HEAP])
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = HEAP + 8;
    def.shapeCapacity = perShape * (HEAP + 8);
    if (workers != NULL)
    {
        TpUseWorkers(&def, workers);
    }
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &bd);
    AddWall(world, ground, -2.2f, -1.2f, 0.0f, 80.0f);
    AddWall(world, ground, 1.2f, 2.2f, 0.0f, 80.0f);
    AddWall(world, ground, -2.2f, 2.2f, -1.0f, 0.0f);
    s_seed = 7;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Capsule bar = {{-0.46f, 0.0f}, {0.46f, 0.0f}, 0.04f};
    bd.type = m2_dynamicBody;
    for (int32_t i = 0; i < HEAP; ++i)
    {
        bd.position.x = (i % 2 == 0 ? -0.6 : 0.6) + (double)Draw(-0.05f, 0.05f);
        bd.position.y = 0.3 + 0.12 * (double)(i / 2);
        bd.rotation = m2MakeRot(Draw(-0.1f, 0.1f));
        bodies[i] = NewBody(world, &bd);
        NewCapsuleShape(world, bodies[i], &sd, &bar);
    }
    return world;
}

static float MeanHeight(const m2World* world, const m2BodyId bodies[HEAP])
{
    float sum = 0.0f;
    for (int32_t i = 0; i < HEAP; ++i)
    {
        sum += (float)m2Body_GetPosition(world, bodies[i]).y;
    }
    return sum / (float)HEAP;
}

// A heap with a tight table lies as high as with room for all its pairs.
static void TestHeapLiesAsHigh(void)
{
    float heights[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        m2BodyId bodies[HEAP];
        m2World* world = Shaft(k == 0 ? 1 : 8, NULL, bodies);
        int64_t dropped = 0;
        for (int32_t i = 0; i < STEPS; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
            dropped += m2World_GetCounters(world).pairsDropped;
        }
        m2Counters c = m2World_GetCounters(world);
        CHECK((dropped > 0) == (k == 0), "only the tight table drops pairs");
        CHECK(c.allPairsDropped == (uint64_t)dropped, "and the count of all steps has each");
        CHECK(c.touchingDropped == 0, "and none while it is full of what touches");
        heights[k] = MeanHeight(world, bodies);
        m2DestroyWorld(world);
    }
    CHECK(fabsf(heights[0] - heights[1]) < 0.01f * heights[1], "the heap lies as high");
}

static m2BodyId BoxAt(m2World* world, double x, float half, bool isLocked)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){x, 0.0};
    bd.motionLocks = (m2MotionLocks){isLocked, isLocked, isLocked};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(half, half);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

#define LOCKED 20

// Two boxes 5 cm in each other, and a table that is full of bodies locked in each other.
static m2World* FullOfTouching(m2BodyId locked[LOCKED], m2BodyId boxes[2])
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = LOCKED + 2;
    def.shapeCapacity = LOCKED + 2;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    for (int32_t i = 0; i < LOCKED; ++i)
    {
        locked[i] = BoxAt(world, 0.01 * (double)i, 0.5f, true);
    }
    boxes[0] = BoxAt(world, 40.0, 0.5f, false);
    boxes[1] = BoxAt(world, 40.95, 0.5f, false);
    return world;
}

static float Overlap(const m2World* world, const m2BodyId boxes[2])
{
    double left = m2Body_GetPosition(world, boxes[0]).x;
    double right = m2Body_GetPosition(world, boxes[1]).x;
    return 1.0f - (float)(right - left);
}

// A pair without room is looked for in every step. As soon as others go, it is found, though
// nothing moved and both bodies sleep, and it wakes them.
static void TestLostPairIsFoundAgain(void)
{
    m2BodyId locked[LOCKED];
    m2BodyId boxes[2];
    m2World* world = FullOfTouching(locked, boxes);
    for (uint64_t i = 1; i <= 100; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2Counters now = m2World_GetCounters(world);
        CHECK(now.pairsDropped == 15, "every step counts what has no room");
        CHECK(now.allPairsDropped == 15 * i && now.touchingDropped == 15 * i, "and adds it up");
    }
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.awakeCount == 0 && Overlap(world, boxes) > 0.049f, "the two sleep in each other");
    for (int32_t i = 0; i < LOCKED / 2; ++i)
    {
        CHECK(DestroyBody(world, locked[i]) == m2_success, "a body goes");
    }
    for (int32_t i = 0; i < 100; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    c = m2World_GetCounters(world);
    CHECK(c.pairsDropped == 0, "now all have room");
    CHECK(c.allPairsDropped == 1500 && c.touchingDropped == 1500,
          "who asks now still learns of it");
    CHECK(Overlap(world, boxes) < 0.006f, "and the two push each other out");
    m2DestroyWorld(world);
}

// With very many pairs that touch, a step looks for the dropped ones of some shapes only, by
// turns. None is forgotten: when most bodies are gone, two that were never told of each other
// push each other out.
static void TestLostPairsHaveTheirTurn(void)
{
    enum
    {
        DISCS = 200
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = DISCS + 2;
    def.shapeCapacity = DISCS + 2;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId discs[DISCS];
    for (int32_t i = 0; i < DISCS; ++i)
    {
        discs[i] = BoxAt(world, 0.0001 * (double)i, 0.5f, true);
    }
    m2BodyId boxes[2] = {BoxAt(world, 40.0, 0.5f, false), BoxAt(world, 40.95, 0.5f, false)};
    int32_t least = DISCS * DISCS;
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        int32_t dropped = m2World_GetCounters(world).pairsDropped;
        least = dropped < least ? dropped : least;
    }
    CHECK(least > 0 && least < 16000, "a step does not look for all 18,000 that have no room");
    for (int32_t i = 20; i < DISCS; ++i)
    {
        CHECK(DestroyBody(world, discs[i]) == m2_success, "a body goes");
    }
    for (int32_t i = 0; i < 100; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(Overlap(world, boxes) < 0.02f, "the two push each other out until they sleep");
    CHECK(m2World_GetCounters(world).contactCount == 191, "and every other pair is found");
    m2DestroyWorld(world);
}

#define CENTER 200
#define RING   20
#define CROWD  (CENTER + RING)

static m2BodyId LockedAt(m2World* world, m2Pos2 p, float half)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = p;
    bd.motionLocks = (m2MotionLocks){true, true, true};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(half, half);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

// Boxes locked in one place, over nine tables of pairs, each a little nearer to the small ones
// along two sides of them, which touch nothing. So how long a small one rests hangs on the
// last box whose distance a step works out.
static m2World* Crowd(uint32_t seed, m2BodyId bodies[CROWD])
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = CROWD;
    def.shapeCapacity = CROWD;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    s_seed = seed * 2654435761u;
    for (int32_t i = 0; i < CENTER; ++i)
    {
        m2Pos2 p = {0.0001 * (double)i, 0.0001 * (double)i};
        bodies[i] = LockedAt(world, p, 0.5f);
    }
    for (int32_t i = 0; i < RING; ++i)
    {
        double along = -0.45 + 0.1 * (double)(i / 2);
        double off = (double)Draw(0.6f, 0.64f);
        m2Pos2 p = {i % 2 == 0 ? off : along, i % 2 == 0 ? along : off};
        bodies[CENTER + i] = LockedAt(world, p, 0.03f);
    }
    return world;
}

// What is chosen and what rests does not hang on the shape of the trees, which no hash tells
// of: two worlds of one hash go on alike, though one had all its bodies away and back.
static void TestTreesDoNotMatter(void)
{
    int64_t dropped = 0;
    int32_t parted = 0;
    for (uint32_t seed = 1; seed <= 4; ++seed)
    {
        m2BodyId bodies[2][CROWD];
        m2World* worlds[2] = {Crowd(seed, bodies[0]), Crowd(seed, bodies[1])};
        for (int32_t away = 1; away >= 0; --away)
        {
            for (int32_t k = 0; k < CROWD; ++k)
            {
                int32_t i = (k * 37) % CROWD; // 37 is no part of the count
                m2Pos2 p = m2Body_GetPosition(worlds[0], bodies[0][i]);
                p.x += away != 0 ? 100.0 + 3.0 * (double)k : 0.0;
                m2Body_SetTransform(worlds[1], bodies[1][i], p, m2MakeRot(0.0f));
            }
        }
        for (int32_t i = 0; i < 12; ++i)
        {
            parted += m2World_Hash(worlds[0]) != m2World_Hash(worlds[1]) ? 1 : 0;
            Step(worlds[0], 1.0f / 60.0f, 4);
            Step(worlds[1], 1.0f / 60.0f, 4);
            dropped += m2World_GetCounters(worlds[0]).pairsDropped;
        }
        m2DestroyWorld(worlds[0]);
        m2DestroyWorld(worlds[1]);
    }
    CHECK(dropped > 0, "the table is full");
    CHECK(parted == 0, "two worlds of one hash go on alike");
}

// New bodies that are put to sleep in each other stay so: only a lost pair wakes its bodies.
static void TestPutToSleepStaysAsleep(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyId bodies[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.95 * (double)i, 0.0};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.5f, 0.5f);
        bodies[i] = NewBody(world, &bd);
        NewPolygonShape(world, bodies[i], &sd, &box);
    }
    m2Body_SetAwake(world, bodies[0], false);
    m2Body_SetAwake(world, bodies[1], false);
    uint32_t awake = 0;
    for (int32_t i = 0; i < 5; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        awake += (uint32_t)m2World_GetCounters(world).awakeCount;
    }
    CHECK(awake == 0, "bodies put to sleep stay asleep");
    m2DestroyWorld(world);
}

// A fast ball into a heap whose table is full stops as it does with room for all.
static void TestFastBallStops(void)
{
    float depths[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        m2BodyId bodies[HEAP];
        m2World* world = Shaft(k == 0 ? 1 : 8, NULL, bodies);
        for (int32_t i = 0; i < STEPS / 2; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.1, 2.0 * (double)MeanHeight(world, bodies) + 4.0};
        bd.linearVelocity = (m2Vec2){0.0f, -60.0f};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle disc = {{0.0f, 0.0f}, 0.3f};
        m2BodyId ball = NewBody(world, &bd);
        NewCircleShape(world, ball, &sd, &disc);
        for (int32_t i = 0; i < 60; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        depths[k] = (float)m2Body_GetPosition(world, ball).y;
        m2DestroyWorld(world);
    }
    CHECK(fabsf(depths[0] - depths[1]) < 0.5f, "the ball stops where it does with room for all");
}

// Workers, a rollback and a replay choose the same pairs to the bit.
static void TestTwinsChooseTheSame(void)
{
    const int64_t journalBytes = 1 << 22;
    void* journal = malloc((size_t)journalBytes);
    int32_t counts[3] = {1, 3, 8};
    uint64_t hashes[3] = {0};
    for (int32_t k = 0; k < 3; ++k)
    {
        m2BodyId bodies[HEAP];
        m2World* world = Shaft(1, k == 0 ? NULL : &counts[k], bodies);
        for (int32_t i = 0; i < 80; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m2World_GetCounters(world).pairsDropped > 0, "the table is full");
        int64_t bytes = SnapshotBytes(world);
        void* snapshot = malloc((size_t)bytes);
        CHECK(Snapshot(world, snapshot, bytes) == bytes, "a snapshot of it");
        CHECK(StartJournal(world, journal, journalBytes), "the recording starts");
        for (int32_t i = 0; i < 20; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        int64_t taped = StopJournal(world);
        hashes[k] = m2World_Hash(world);
        CHECK(Restore(world, snapshot, bytes), "it goes back");
        for (int32_t i = 0; i < 20; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m2World_Hash(world) == hashes[k], "a rollback chooses the same pairs");
        CHECK(ReplayJournal(world, journal, taped), "the tape plays");
        CHECK(m2World_Hash(world) == hashes[k], "and so does a replay");
        free(snapshot);
        m2DestroyWorld(world);
    }
    CHECK(hashes[1] == hashes[0] && hashes[2] == hashes[0], "any number of workers as well");
    free(journal);
}

// A snapshot while two bodies sleep in each other keeps what was lost.
static void TestRollbackKeepsWhatWasLost(void)
{
    m2BodyId locked[LOCKED];
    m2BodyId boxes[2];
    m2World* world = FullOfTouching(locked, boxes);
    for (int32_t i = 0; i < 100; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    int64_t bytes = SnapshotBytes(world);
    void* snapshot = malloc((size_t)bytes);
    CHECK(Snapshot(world, snapshot, bytes) == bytes, "a snapshot of it");
    uint64_t hashes[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        for (int32_t i = 0; i < LOCKED / 2; ++i)
        {
            CHECK(DestroyBody(world, locked[i]) == m2_success, "a body goes");
        }
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        hashes[k] = m2World_Hash(world);
        CHECK(Overlap(world, boxes) < 0.04f, "the two push each other out");
        CHECK(Restore(world, snapshot, bytes), "it goes back");
    }
    CHECK(hashes[0] == hashes[1], "the same again");
    free(snapshot);
    m2DestroyWorld(world);
}

#define ROWS 18

// Two stacks of boxes locked in one place, 2.5 cm from each other. The boxes of a stack do
// not meet, so there are as many pairs as boxes in a stack squared: more than the table of a
// world with three shapes more holds, none that touches, and all nearer than two bodies that
// are farther off.
static void AddStacks(m2World* world)
{
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.motionLocks = (m2MotionLocks){true, true, true};
    for (int32_t i = 0; i < 2 * ROWS; ++i)
    {
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.groupIndex = i % 2 == 0 ? -1 : -2;
        bd.position = (m2Pos2){i % 2 == 0 ? 0.0 : 1.025, 0.0};
        NewPolygonShape(world, NewBody(world, &bd), &sd, &square);
    }
}

// Two bodies near each other go for each other slowly enough to stay in their boxes for some
// steps, turn or not, or one of them stands. Or the first one is a bullet, all but at rest,
// and a plate strikes it from behind. Returns where the first one is in the end.
static m2Pos2 Meet(uint32_t seed, int32_t perShape, int64_t* dropped)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2 * ROWS + 3;
    def.shapeCapacity = perShape * (2 * ROWS + 3);
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddStacks(world);
    s_seed = seed * 2654435761u;
    (void)Draw(0.0f, 1.0f);
    m2BodyId bodies[2];
    bool isStruck = seed % 4 == 1;
    float speed = 0.05f * powf(200.0f, Draw(0.0f, 1.0f)); // 5 cm/s to 10 m/s
    float halves[2] = {Draw(0.1f, 0.5f), Draw(0.1f, 0.5f)};
    float gap = Draw(0.03f, 0.18f);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t k = 0; k < 2; ++k)
    {
        float side = k == 0 ? -1.0f : 1.0f;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = k == 1 && seed % 3 == 0 ? m2_staticBody : m2_dynamicBody;
        bd.position =
            (m2Pos2){40.0 + (double)(side * (halves[k] + 0.5f * gap)), (double)Draw(-0.05f, 0.05f)};
        bd.linearVelocity = (m2Vec2){-side * speed * Draw(0.1f, 1.0f), 0.0f};
        bd.angularVelocity = seed % 2 == 0 ? Draw(-4.0f, 4.0f) : 0.0f;
        bd.enableBullet = isStruck && k == 0;
        bd.linearVelocity.x *= isStruck ? 0.01f : 1.0f;
        bodies[k] = NewBody(world, &bd);
        m2Polygon plate = m2MakeBox(halves[k], Draw(0.05f, 0.3f));
        NewPolygonShape(world, bodies[k], &sd, &plate);
    }
    if (isStruck)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){39.9 - (double)(2.0f * halves[0]) - (double)Draw(0.1f, 0.5f), 0.0};
        bd.linearVelocity = (m2Vec2){speed + 1.0f, 0.0f};
        m2Polygon plate = m2MakeBox(0.02f, 0.6f);
        NewPolygonShape(world, NewBody(world, &bd), &sd, &plate);
    }
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        *dropped += m2World_GetCounters(world).pairsDropped;
    }
    m2Pos2 end = m2Body_GetPosition(world, bodies[0]);
    m2DestroyWorld(world);
    return end;
}

// A dropped pair rests while its shapes are too far apart to touch. It is found in time, so
// two bodies meet as they do in a world with room for all.
static void TestRestingPairIsFoundInTime(void)
{
    // Seven where a struck bullet is carried past where the solver left it, and two where the
    // bodies are so slow that they fall asleep as they meet.
    static const uint32_t s_more[] = {4873, 6061, 6821, 12929, 14513, 17093, 19885, 6551, 9503};
    int64_t dropped = 0;
    int64_t none = 0;
    int32_t parted = 0;
    for (uint32_t i = 0; i < 129; ++i)
    {
        uint32_t seed = i < 120 ? i + 1 : s_more[i - 120];
        m2Pos2 tight = Meet(seed, 1, &dropped);
        m2Pos2 roomy = Meet(seed, 8, &none);
        bool isSame = tight.x == roomy.x && tight.y == roomy.y;
        if (!isSame)
        {
            printf("meeting %u parts by %g\n", seed, hypot(tight.x - roomy.x, tight.y - roomy.y));
        }
        parted += isSame ? 0 : 1;
    }
    CHECK(dropped > 0 && none == 0, "only the tight table drops pairs");
    CHECK(parted == 0, "they meet as with room for all, to the bit");
}

// A sensor does not forget who is in it for pairs that are only near, and when even what
// touches has no room, the count says so.
static void TestSensorKeepsWhoIsIn(void)
{
    for (int32_t k = 0; k < 2; ++k)
    {
        bool isFullOfTouching = k == 1;
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 2 * ROWS + 2;
        def.shapeCapacity = 2 * ROWS + 2;
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        if (isFullOfTouching)
        {
            for (int32_t i = 0; i < 2 * ROWS; ++i)
            {
                BoxAt(world, 0.001 * (double)i, 0.5f, true);
            }
        }
        else
        {
            AddStacks(world);
        }
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){40.0, 0.0};
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.isSensor = true;
        m2Polygon zone = m2MakeBox(1.0f, 1.0f);
        NewPolygonShape(world, NewBody(world, &bd), &sd, &zone);
        BoxAt(world, 40.0, 0.25f, false);
        int32_t begins = 0;
        int32_t ends = 0;
        int32_t silent = 0;
        for (int32_t i = 0; i < 90; ++i)
        {
            uint64_t before = m2World_GetCounters(world).touchingDropped;
            Step(world, 1.0f / 60.0f, 4);
            m2SensorEvents events = m2World_GetSensorEvents(world);
            begins += events.beginCount;
            ends += events.endCount;
            silent += i > 1 && m2World_GetCounters(world).touchingDropped == before ? 1 : 0;
        }
        CHECK(ends == 0 && begins == (isFullOfTouching ? 0 : 1), "who is in stays in");
        CHECK(silent == (isFullOfTouching ? 0 : 88), "one that is not told of is counted");
        m2DestroyWorld(world);
    }
}

// Bars side by side whose boxes all meet: they fill the table of a world of 22 shapes and
// touch nothing.
#define BARS 20

// A heap of sleepers with resting pairs costs nothing: nobody looks for them.
static void TestRestingPairsLetTheWorldSleep(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = BARS + 2;
    def.shapeCapacity = BARS + 2;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon bar = m2MakeBox(8.0f, 0.05f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.rotation = m2MakeRot(0.785f);
    for (int32_t i = 0; i < BARS + 2; ++i)
    {
        bd.position = (m2Pos2){0.2 * (double)i, -0.2 * (double)i};
        NewPolygonShape(world, NewBody(world, &bd), &sd, &bar);
    }
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetCounters(world).pairsDropped == 55, "some pairs have no room");
    for (int32_t i = 0; i < 100; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.awakeCount == 0 && c.pairsDropped == 0, "all sleep, and nobody looks for a pair");
    m2DestroyWorld(world);
}

// A refused tape puts the count back, like every other.
static void TestRefusedReplayKeepsTheCount(void)
{
    const int64_t journalBytes = 1 << 20;
    void* journal = malloc((size_t)journalBytes);
    m2BodyId locked[LOCKED];
    m2BodyId boxes[2];
    m2World* recorder = FullOfTouching(locked, boxes);
    CHECK(DestroyBody(recorder, locked[0]) == m2_success, "a body goes");
    CHECK(DestroyBody(recorder, locked[1]) == m2_success, "and another");
    CHECK(StartJournal(recorder, journal, journalBytes), "the recording starts");
    for (int32_t i = 0; i < 3; ++i)
    {
        Step(recorder, 1.0f / 60.0f, 4);
    }
    int64_t taped = StopJournal(recorder);
    CHECK(m2World_GetCounters(recorder).touchingDropped == 0, "the tape's steps drop nothing");
    m2World* world = FullOfTouching(locked, boxes);
    for (int32_t i = 0; i < 3; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Counters before = m2World_GetCounters(world);
    CHECK(before.touchingDropped == 45, "the world's do");
    CHECK(!ReplayJournal(world, journal, taped - 3), "a tape cut short is refused");
    m2Counters after = m2World_GetCounters(world);
    CHECK(SameCounters(&before, &after), "and every count is as before");
    int64_t size = SnapshotBytes(recorder);
    void* bytes = malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(recorder, bytes, size) == size, "a snapshot");
    CHECK(Restore(world, bytes, size), "a world that dropped nothing is brought in");
    after = m2World_GetCounters(world);
    CHECK(after.allPairsDropped == 45 && after.touchingDropped == 45, "the counts stay");
    free(bytes);
    m2DestroyWorld(world);
    m2DestroyWorld(recorder);
    free(journal);
}

int main(void)
{
    TestHeapLiesAsHigh();
    TestLostPairIsFoundAgain();
    TestLostPairsHaveTheirTurn();
    TestTreesDoNotMatter();
    TestPutToSleepStaysAsleep();
    TestFastBallStops();
    TestTwinsChooseTheSame();
    TestRollbackKeepsWhatWasLost();
    TestRefusedReplayKeepsTheCount();
    TestRestingPairIsFoundInTime();
    TestRestingPairsLetTheWorldSleep();
    TestSensorKeepsWhoIsIn();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
