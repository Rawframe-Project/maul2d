// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase seen through the counters: a wide mover pairs with
// everything it overlaps, a full pair table counts what it drops, and
// pairs met from both ends are kept once.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/maul2d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void TestWideMoverPairsEverything(void)
{
    // One dynamic slab over 300 static posts: every post pairs with it,
    // past the 256 hits a single tree query once kept.
    enum
    {
        POSTS = 300
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = POSTS + 4;
    def.shapeCapacity = POSTS + 4;
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < POSTS; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){0.1 * (double)i, 0.0};
        m2Circle post = {{0.0f, 0.0f}, 0.05f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &post);
    }
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.gravityScale = 0.0f;
    bd.position = (m2Pos2){15.0, 0.0};
    m2Polygon slab = m2MakeBox(16.0f, 0.2f);
    NewPolygonShape(world, NewBody(world, &bd), &sd, &slab);
    Step(world, 1.0f / 60.0f, 4);
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.contactCount == POSTS, "the slab pairs with all 300 posts");
    CHECK(c.pairsDropped == 0, "and nothing overflowed");
    m2DestroyWorld(world);
}

static void TestFullPairTableIsCounted(void)
{
    // Twenty discs stacked on one spot want 190 pairs, more than a
    // world of twenty shapes keeps. The pairs that do not fit are
    // counted, not silently lost.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 20;
    def.shapeCapacity = 20;
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < 20; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.001 * (double)i, 0.0};
        m2Circle disc = {{0.0f, 0.0f}, 0.5f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &disc);
    }
    Step(world, 1.0f / 60.0f, 1);
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.pairsDropped > 0, "some pairs do not fit");
    CHECK(c.contactCount + c.pairsDropped == 190,
          "and every one of the 190 is either kept or counted");
    m2DestroyWorld(world);
}

static void TestFullTableMergeIsCounted(void)
{
    // Twenty-four discs locked on one spot want 276 pairs; a world of 24
    // shapes keeps 192. Locked, they never leave their fat boxes, so the
    // pairs that fit stay without being met again. One disc teleported a
    // millimeter meets its 23 neighbors anew: they fit the candidate
    // scratch, so every pair lost now is lost where the surviving pairs
    // and the new ones merge into the full table, and is counted there.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 24;
    def.shapeCapacity = 24;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2BodyId last = m2_nullBodyId;
    for (int32_t i = 0; i < 24; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.001 * (double)i, 0.0};
        bd.motionLocks = (m2MotionLocks){true, true, true};
        m2Circle disc = {{0.0f, 0.0f}, 0.5f};
        last = NewBody(world, &bd);
        NewCircleShape(world, last, &sd, &disc);
    }
    Step(world, 1.0f / 60.0f, 1);
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.contactCount == 192 && c.contactCount + c.pairsDropped == 276,
          "the table fills, and the 84 pairs past it are counted");
    Step(world, 1.0f / 60.0f, 1);
    c = m2World_GetCounters(world);
    CHECK(c.contactCount == 192 && c.pairsDropped == 0,
          "with nothing moving, the pairs stay and nothing is dropped");
    m2Body_SetTransform(world, last, (m2Pos2){0.024, 0.0}, m2MakeRot(0.0f));
    Step(world, 1.0f / 60.0f, 1);
    c = m2World_GetCounters(world);
    CHECK(c.contactCount == 192 && c.pairsDropped > 0 && c.pairsDropped <= 23,
          "the merge into the full table counts each pair it drops");
    m2DestroyWorld(world);
}

static void TestDuplicateCandidatesDoNotCrowdTheTable(void)
{
    // Seventeen discs on one spot make 136 distinct pairs, which fit a
    // table of 144. Every pair is met from both ends while all of them
    // move; recording it once keeps the duplicates from crowding out
    // pairs that fit.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 18;
    def.shapeCapacity = 18;
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < 17; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.001 * (double)i, 0.0};
        m2Circle disc = {{0.0f, 0.0f}, 0.5f};
        NewCircleShape(world, NewBody(world, &bd), &sd, &disc);
    }
    Step(world, 1.0f / 60.0f, 1);
    m2Counters c = m2World_GetCounters(world);
    CHECK(c.contactCount == 136 && c.pairsDropped == 0, "all 136 distinct pairs fit");
    m2DestroyWorld(world);
}

// Every shape slot fits every tree: a full shape pool in one tree, then
// moved into another body type's tree a body at a time, disabled and
// enabled again, and refilled after destroys. No insert fails (the world
// asserts it), every shape keeps its proxy and the world validates.
static void TestFullShapePoolFitsEveryTree(void)
{
    enum
    {
        SHAPES = 16
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = SHAPES;
    def.shapeCapacity = SHAPES;
    m2World* world = NewWorld(&def);
    m2BodyId bodies[SHAPES];
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    for (int32_t i = 0; i < SHAPES; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){(double)i, 0.0};
        bodies[i] = NewBody(world, &bd);
        NewCircleShape(world, bodies[i], &sd, &ball);
    }
    CHECK(m2World_GetCounters(world).shapeCount == SHAPES && m2World_Validate(world),
          "a full shape pool fits the static tree");
    for (int32_t i = 0; i < SHAPES; ++i)
    {
        m2Body_SetType(world, bodies[i], m2_kinematicBody);
    }
    CHECK(m2World_Validate(world), "and moves into the kinematic tree a body at a time");
    for (int32_t i = 0; i < SHAPES; ++i)
    {
        m2Body_SetType(world, bodies[i], m2_dynamicBody);
        m2Body_Enable(world, bodies[i], false);
    }
    for (int32_t i = 0; i < SHAPES; ++i)
    {
        m2Body_Enable(world, bodies[i], true);
    }
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_Validate(world), "then into the dynamic tree, out of it and back");
    for (int32_t i = 0; i < SHAPES; i += 2)
    {
        CHECK(DestroyBody(world, bodies[i]) == m2_success, "half the bodies go");
    }
    for (int32_t i = 0; i < SHAPES; i += 2)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){(double)i, 2.0};
        bodies[i] = NewBody(world, &bd);
        NewCircleShape(world, bodies[i], &sd, &ball);
    }
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetCounters(world).shapeCount == SHAPES && m2World_Validate(world),
          "and the refilled pool fits again");
    m2DestroyWorld(world);
}

// The shapes a world box overlaps, by brute force over every shape's
// tight box, in slot order as m2World_OverlapAabb lists them.
static int32_t OverlapByHand(const m2World* world, const m2ShapeId* shapes, int32_t count,
                             m2WorldAabb box, m2ShapeId* out)
{
    int32_t n = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        m2WorldAabb b = m2Shape_GetAabb(world, shapes[i]);
        if (b.lowerBound.x <= box.upperBound.x && box.lowerBound.x <= b.upperBound.x &&
            b.lowerBound.y <= box.upperBound.y && box.lowerBound.y <= b.upperBound.y)
        {
            out[n] = shapes[i];
            n += 1;
        }
    }
    return n;
}

// Proxies that drift keep their leaves and refit the boxes above them,
// and ones that jump, a fast body and teleports, are reinserted. Either
// way every query finds exactly the shapes it overlaps, and every
// snapshot restores, which checks each tree's balance and that every
// node's box holds its children's.
static void TestDriftingProxiesStayFindable(void)
{
    enum
    {
        SIDE = 10,
        SHAPES = SIDE * SIDE + 1,
        STEPS = 240
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = SHAPES;
    def.shapeCapacity = SHAPES;
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2BodyId bodies[SHAPES];
    m2ShapeId shapes[SHAPES];
    uint32_t seed = 12345u;
    for (int32_t i = 0; i < SHAPES; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){(double)(i % SIDE), (double)(i / SIDE)};
        seed = seed * 1664525u + 1013904223u;
        bd.linearVelocity.x = (float)((int32_t)(seed >> 24) - 128) / 64.0f;
        seed = seed * 1664525u + 1013904223u;
        bd.linearVelocity.y = (float)((int32_t)(seed >> 24) - 128) / 64.0f;
        if (i == SHAPES - 1)
        {
            bd.position = (m2Pos2){-20.0, 4.5};
            bd.linearVelocity = (m2Vec2){60.0f, 0.0f}; // crosses the field
        }
        bodies[i] = NewBody(world, &bd);
        shapes[i] = NewCircleShape(world, bodies[i], &sd, &ball);
    }
    int64_t size = m2World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)size);
    bool found = true;
    bool restores = bytes != NULL;
    for (int32_t step = 0; step < STEPS; ++step)
    {
        if (step % 30 == 15)
        {
            m2BodyId jumper = bodies[step % SIDE];
            m2Pos2 far = {30.0 + (double)step, -10.0};
            m2Body_SetTransform(world, jumper, far, m2Body_GetRotation(world, jumper));
        }
        Step(world, 1.0f / 60.0f, 4);
        for (int32_t q = 0; q < 4; ++q)
        {
            double x = -4.0 + 0.05 * (double)step + 3.0 * (double)q;
            m2WorldAabb box = {{x, -2.0 + (double)q}, {x + 2.5, 1.0 + 2.0 * (double)q}};
            m2ShapeId listed[SHAPES];
            m2ShapeId expected[SHAPES];
            int32_t n = m2World_OverlapAabb(world, box, m2DefaultQueryFilter(), listed, SHAPES);
            int32_t m = OverlapByHand(world, shapes, SHAPES, box, expected);
            found = found && n == m && memcmp(listed, expected, (size_t)n * sizeof(m2ShapeId)) == 0;
        }
        if (restores && step % 40 == 39)
        {
            restores = Snapshot(world, bytes, size) == size && Restore(world, bytes, size);
        }
    }
    CHECK(found, "every query finds exactly the shapes it overlaps");
    CHECK(restores, "and every snapshot restores, trees and all");
    free(bytes);
    m2DestroyWorld(world);
}

// Boxes of every body type, every third a sensor, on a grid whose pitch lets
// the fat boxes of neighbors barely meet. Every step moves some of them to
// other places of the grid, all types alike. The step's own assertion holds
// the walk of the trees to the pairs that a query for each shape finds.
static void TestWalkFindsWhatQueriesFind(void)
{
    enum
    {
        BOXES = 120,
        SIDE = 9
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = BOXES;
    def.shapeCapacity = BOXES;
    m2World* world = NewWorld(&def);
    m2BodyId bodies[BOXES];
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    double pitch = 1.0 + 2.0 * 0.11; // a fat box reaches 0.11 m further out
    uint32_t random = 1;
    for (int32_t i = 0; i < BOXES; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = (m2BodyType)(i % 3);
        bd.position = (m2Pos2){(double)(i % SIDE) * pitch, (double)(i / SIDE) * pitch};
        bodies[i] = NewBody(world, &bd);
        sd.isSensor = i % 9 < 3;
        NewPolygonShape(world, bodies[i], &sd, &box);
    }
    int32_t most = 0;
    for (int32_t step = 0; step < 200; ++step)
    {
        for (int32_t k = 0; k < step % 20; ++k)
        {
            random = random * 1664525u + 1013904223u;
            uint32_t place = (random >> 16) % (uint32_t)(SIDE * SIDE);
            m2Pos2 to = {(double)(place % SIDE) * pitch, (double)(place / SIDE) * pitch};
            m2Body_SetTransform(world, bodies[(random >> 8) % BOXES], to, (m2Rot){1.0f, 0.0f});
        }
        Step(world, 1.0f / 60.0f, 1);
        int32_t held = m2World_GetCounters(world).contactCount;
        most = held > most ? held : most;
    }
    CHECK(most > BOXES && m2World_Validate(world), "the grid is full of pairs, and valid");
    m2DestroyWorld(world);
}

int main(void)
{
    TestFullTableMergeIsCounted();
    TestWideMoverPairsEverything();
    TestFullPairTableIsCounted();
    TestDuplicateCandidatesDoNotCrowdTheTable();
    TestFullShapePoolFitsEveryTree();
    TestDriftingProxiesStayFindable();
    TestWalkFindsWhatQueriesFind();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
