// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// CCD gate: a fast bullet must stop at a thin wall that the same body
// tunnels through without the flag; the earliest wall wins; bullets
// ignore each other; the whole thing replays under rollback;
// and the bullet spray hash crosses CI cells.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    ROUNDS = 12 // shots of one kind from different heights
};

static const float s_step = 1.0f / 60.0f;

static void AddWall(m2World* world, double x, float halfThickness, float halfHeight)
{
    m2BodyDef wd = m2DefaultBodyDef();
    wd.position = (m2Pos2){x, 0.0};
    m2BodyId wall = NewBody(world, &wd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slabShape = m2MakeBox(halfThickness, halfHeight);
    NewPolygonShape(world, wall, &sd, &slabShape);
}

static m2BodyId FireBall(m2World* world, double x, float speed, bool enableBullet)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){x, 0.0};
    bd.linearVelocity = (m2Vec2){speed, 0.0f};
    bd.gravityScale = 0.0f;
    bd.enableBullet = enableBullet;
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.1f};
    NewCircleShape(world, ball, &sd, &circle);
    return ball;
}

// A joint that keeps two bodies from colliding keeps a bullet's sweep from
// stopping at the other one: a wheel inside its car, and a ball that swings
// through the post it hangs from.
static void TestJointedBodyDoesNotStopItsBullet(void)
{
    m2Pos2 ends[2][2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.2f};

        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.linearVelocity = (m2Vec2){30.0f, 0.0f};
        m2BodyId car = NewBody(world, &bd);
        m2Polygon hull = m2MakeBox(1.0f, 0.5f);
        NewPolygonShape(world, car, &sd, &hull);
        bd.position.x = 0.8;
        bd.enableBullet = i == 1;
        m2BodyId wheel = NewBody(world, &bd);
        NewCircleShape(world, wheel, &sd, &ball);

        m2BodyDef pd = m2DefaultBodyDef();
        pd.position.y = 20.0;
        m2BodyId post = NewBody(world, &pd);
        m2Circle round = {{0.0f, 0.0f}, 0.5f};
        NewCircleShape(world, post, &sd, &round);
        bd.position = (m2Pos2){0.55, 20.0};
        bd.linearVelocity = (m2Vec2){0.0f, 30.0f};
        m2BodyId bob = NewBody(world, &bd);
        NewCircleShape(world, bob, &sd, &ball);

        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = car;
        jd.bodyIdB = wheel;
        jd.localAnchorA = (m2Vec2){0.8f, 0.0f};
        m2JointId joint;
        CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "the wheel is jointed");
        jd.bodyIdA = post;
        jd.bodyIdB = bob;
        jd.localAnchorA = (m2Vec2){0.0f, 0.0f};
        jd.localAnchorB = (m2Vec2){-0.55f, 0.0f};
        CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "the ball hangs");
        for (int32_t k = 0; k < 60; ++k)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        ends[i][0] = m2Body_GetPosition(world, car);
        ends[i][1] = m2Body_GetPosition(world, bob);
        m2DestroyWorld(world);
    }
    CHECK(fabs(ends[1][0].x - 30.0) < 0.01, "the wheel does not hold its car back");
    CHECK(ends[0][1].x == ends[1][1].x && ends[0][1].y == ends[1][1].y,
          "the ball swings as a plain body does");
}

static void TestThinWall(void)
{
    // 150 m/s ball, 0.2 m wall: one substep moves ~0.625 m - a clean
    // tunnel for discrete stepping.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 0.0, 0.1f, 4.0f);

    m2BodyId normal = FireBall(world, -12.0, 150.0f, false);
    m2BodyId bullet = FireBall(world, -12.0, 150.0f, true);
    m2Body_SetLinearVelocity(world, bullet, (m2Vec2){150.0f, 0.0f});
    // Separate lanes so the two balls never meet.
    // (Re-create at different y: cheaper to just move the normal ball.)
    DestroyBody(world, normal);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-12.0, 2.0};
    bd.linearVelocity = (m2Vec2){150.0f, 0.0f};
    bd.gravityScale = 0.0f;
    m2BodyId tunneler = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.1f};
    NewCircleShape(world, tunneler, &sd, &circle);

    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, tunneler).x < 0.0,
          "an unflagged fast ball is stopped by the static wall too, swept once per step");
    CHECK(m2Body_GetPosition(world, bullet).x < 0.0, "bullet is stopped by the thin wall");
    m2Vec2 v = m2Body_GetLinearVelocity(world, bullet);
    CHECK(v.x < 10.0f, "bullet velocity resolved by the contact after impact");

    m2DestroyWorld(world);
}

static void TestEarliestWallWins(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 0.0, 0.05f, 4.0f);
    AddWall(world, 3.0, 0.05f, 4.0f);

    m2BodyId bullet = FireBall(world, -10.0, 200.0f, true);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, bullet).x < 0.0, "bullet stops at the FIRST wall");

    m2DestroyWorld(world);
}

static void TestBulletsIgnoreEachOther(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);

    m2BodyId left = FireBall(world, -8.0, 120.0f, true);
    m2BodyId right = FireBall(world, 8.0, -120.0f, true);
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    // No sweep between bullets: both cross the middle unhindered.
    CHECK(m2Body_GetPosition(world, left).x > 4.0, "left bullet passes (no bullet-vs-bullet TOI)");
    CHECK(m2Body_GetPosition(world, right).x < -4.0, "right bullet passes");

    m2DestroyWorld(world);
}

static void TestCcdRollback(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 2.0, 0.1f, 4.0f);
    FireBall(world, -12.0, 170.0f, true);

    Step(world, 1.0f / 60.0f, 4); // bullet mid-flight

    int64_t size = m2World_GetSnapshotSize(world);
    void* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "snapshot");
    uint64_t hashes[30];
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        hashes[i] = m2World_Hash(world);
    }
    CHECK(Restore(world, snap, size), "restore");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        CHECK(m2World_Hash(world) == hashes[i], "bullet impact replays bit-exactly");
    }
    free(snap);
    m2DestroyWorld(world);
}

// A field of thin static walls at x = 0.01 k, created in a scrambled and
// mirrored order so slots do not follow position: a bullet sweeping
// them meets them in an order that follows neither slot nor position. With reshuffle, each wall
// goes far away and back, in reverse order: its leaf is reinserted, so the tree takes another shape
// while every pose and fat box comes back the same. Without, each wall is teleported in place,
// which marks it moved as the round trip does. The two worlds hash the same.
static m2World* WallField(int32_t walls, bool reshuffle)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = walls + 4;
    def.shapeCapacity = walls + 4;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId ids[128];
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(0.01f, 2.0f);
    for (int32_t i = 0; i < walls; ++i)
    {
        m2BodyDef wd = m2DefaultBodyDef();
        wd.position = (m2Pos2){0.01 * (double)(walls - 1 - (i * 37) % walls), 0.0};
        ids[i] = NewBody(world, &wd);
        NewPolygonShape(world, ids[i], &sd, &slab);
    }
    Step(world, 1.0f / 60.0f, 4); // the creation's moved flags clear
    const m2Rot level = {1.0f, 0.0f};
    for (int32_t i = walls - 1; i >= 0; --i)
    {
        m2Pos2 home = m2Body_GetPosition(world, ids[i]);
        if (reshuffle)
        {
            m2Body_SetTransform(world, ids[i], (m2Pos2){home.x + 1000.0, home.y}, level);
        }
        m2Body_SetTransform(world, ids[i], home, level);
    }
    return world;
}

// A bullet whose sweep overlaps 100 walls stops at the same place
// whatever the tree's history.
static void TestCrowdedSweepIgnoresTreeHistory(void)
{
    m2World* plain = WallField(100, false);
    m2World* reshuffled = WallField(100, true);
    CHECK(m2World_Hash(plain) == m2World_Hash(reshuffled), "the fields hash the same");
    FireBall(plain, -0.5, 400.0f, true); // a substep sweeps all 100 walls
    FireBall(reshuffled, -0.5, 400.0f, true);
    bool same = true;
    for (int32_t i = 0; i < 30 && same; ++i)
    {
        Step(plain, 1.0f / 60.0f, 4);
        Step(reshuffled, 1.0f / 60.0f, 4);
        same = m2World_Hash(plain) == m2World_Hash(reshuffled);
    }
    CHECK(same, "and step on to the same bits");
    m2DestroyWorld(plain);
    m2DestroyWorld(reshuffled);
}

// A wall at x = 5 created after 320 small circles 12 cm to either side
// of a bullet's lane, from x = 3 to 7: more than 100 of them overlap a
// substep's sweep among them, and the bullet touches none. Only the wall
// stops it.
static void TestBulletStopsBehindACrowd(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 340;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < 160; ++i)
    {
        float x = 3.0f + 0.025f * (float)i;
        m2Circle above = {{x, 0.12f}, 0.01f};
        m2Circle below = {{x, -0.12f}, 0.01f};
        NewCircleShape(world, ground, &sd, &above);
        NewCircleShape(world, ground, &sd, &below);
    }
    AddWall(world, 5.0, 0.05f, 1.0f);
    m2BodyId bullet = FireBall(world, 0.0, 300.0f, true);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, bullet).x < 5.0,
          "the bullet stops at the wall behind the crowd");
    m2DestroyWorld(world);
}

// A wall on its own body, as AddWall makes, with its shape def given.
static void AddWallWith(m2World* world, double x, const m2ShapeDef* sd)
{
    m2BodyDef wd = m2DefaultBodyDef();
    wd.position = (m2Pos2){x, 0.0};
    m2BodyId wall = NewBody(world, &wd);
    m2Polygon slab = m2MakeBox(0.05f, 4.0f);
    NewPolygonShape(world, wall, sd, &slab);
}

// A bullet shot at 200 m/s from x = -10 through the walls a world holds;
// returns where it is after 30 steps.
static double ShootThrough(m2World* world, int32_t groupIndex)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-10.0, 0.0};
    bd.linearVelocity = (m2Vec2){200.0f, 0.0f};
    bd.gravityScale = 0.0f;
    bd.enableBullet = true;
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.groupIndex = groupIndex;
    m2Circle circle = {{0.0f, 0.0f}, 0.1f};
    NewCircleShape(world, ball, &sd, &circle);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    return m2Body_GetPosition(world, ball).x;
}

static m2World* WallWorld(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    return NewWorld(&def);
}

// A sensor never blocks a bullet, and a shared group decides before the
// masks do: a negative one lets the bullet through a wall, a positive one
// stops it at a wall whose mask excludes it.
static void TestBulletFiltersAndSensors(void)
{
    m2World* world = WallWorld();
    m2ShapeDef sensor = m2DefaultShapeDef();
    sensor.isSensor = true;
    AddWallWith(world, 0.0, &sensor);
    AddWall(world, 3.0, 0.05f, 4.0f);
    double x = ShootThrough(world, 0);
    CHECK(x > 0.0 && x < 3.0, "a bullet passes a sensor and stops at the wall behind it");
    m2DestroyWorld(world);

    world = WallWorld();
    m2ShapeDef apart = m2DefaultShapeDef();
    apart.groupIndex = -2;
    AddWallWith(world, 0.0, &apart);
    CHECK(ShootThrough(world, -2) > 3.0, "a shared negative group lets it through a wall");
    m2DestroyWorld(world);

    world = WallWorld();
    m2ShapeDef together = m2DefaultShapeDef();
    together.groupIndex = 2;
    together.maskBits = 0;
    AddWallWith(world, 0.0, &together);
    CHECK(ShootThrough(world, 2) < 0.0,
          "a shared positive group stops it at a wall whose mask excludes it");
    m2DestroyWorld(world);
}

static void TestSegmentBulletStops(void)
{
    // A bullet whose only shape is a segment is swept by the circle that
    // holds the segment, as any other bullet: it stops at a thin wall.
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 0.0, 0.05f, 5.0f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    // One step moves it 10 m: unswept, it would land at x = 0.2, past
    // the wall, not on the wall's center.
    bd.position = (m2Pos2){-9.8, 0.0};
    bd.linearVelocity = (m2Vec2){600.0f, 0.0f};
    bd.enableBullet = true;
    m2BodyId bullet = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Segment rod = {{0.0f, -0.5f}, {0.0f, 0.5f}};
    m2ShapeId shape = m2_nullShapeId;
    CHECK(m2CreateSegmentShape(world, bullet, &sd, &rod, &shape) == m2_success,
          "the bullet takes a segment");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, bullet).x < 0.0, "a segment bullet stops at a thin wall");
    m2DestroyWorld(world);
}

static void TestCapsuleBulletStops(void)
{
    // A bullet whose only shape is a capsule is swept by the circle that
    // holds the capsule, its radius included: it stops at a thin wall.
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 0.0, 0.05f, 5.0f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    // One step moves it 10 m: unswept, it would land at x = 0.2, past
    // the wall, not on the wall's center.
    bd.position = (m2Pos2){-9.8, 0.0};
    bd.linearVelocity = (m2Vec2){600.0f, 0.0f};
    bd.enableBullet = true;
    m2BodyId bullet = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Capsule rod = {{0.0f, -0.5f}, {0.0f, 0.5f}, 0.05f};
    NewCapsuleShape(world, bullet, &sd, &rod);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, bullet).x < 0.0, "a capsule bullet stops at a thin wall");
    m2DestroyWorld(world);
}

// A bullet stops at a thin static post of each rounded or bare shape, not
// only at a box: the sweep measures its distance to a circle, a capsule
// and a segment as well as to a polygon.
static void TestBulletStopsAtEveryPostShape(void)
{
    for (int32_t kind = 0; kind < 3; ++kind)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 4;
        def.shapeCapacity = 4;
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyDef pd = m2DefaultBodyDef();
        m2BodyId post = NewBody(world, &pd);
        m2ShapeDef sd = m2DefaultShapeDef();
        if (kind == 0)
        {
            m2Circle disc = {{0.0f, 0.0f}, 0.05f};
            NewCircleShape(world, post, &sd, &disc);
        }
        else if (kind == 1)
        {
            m2Capsule pole = {{0.0f, -4.0f}, {0.0f, 4.0f}, 0.05f};
            NewCapsuleShape(world, post, &sd, &pole);
        }
        else
        {
            m2Segment line = {{0.0f, -4.0f}, {0.0f, 4.0f}};
            NewSegmentShape(world, post, &sd, &line);
        }
        m2BodyId bullet = FireBall(world, -12.0, 150.0f, true);
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).x < 0.0,
              "a bullet stops at a thin circle, capsule or segment");
        m2DestroyWorld(world);
    }
}

// The bullet shapes the floor tests try: a circle, three whose bounding
// circle reaches far past their inside (a capsule, a thin box and a
// segment), each lying flat, and a compound of a capsule lying flat with
// a ball held above it.
typedef enum BulletKind
{
    BULLET_CIRCLE,
    BULLET_CAPSULE,
    BULLET_THIN_BOX,
    BULLET_SEGMENT,
    BULLET_COMPOUND,
    BULLET_KINDS
} BulletKind;

static const char* const s_bulletKindNames[BULLET_KINDS] = {"circle", "capsule", "thin box",
                                                            "segment", "compound"};

// How high the bullet's origin rests above the floor's top.
static double RestHeight(BulletKind kind)
{
    static const double heights[BULLET_KINDS] = {0.1, 0.05, 0.01, 0.0, 0.05};
    return heights[kind];
}

static void AddBulletShape(m2World* world, m2BodyId body, const m2ShapeDef* sd, BulletKind kind)
{
    if (kind == BULLET_CIRCLE)
    {
        m2Circle ball = {{0.0f, 0.0f}, 0.1f};
        NewCircleShape(world, body, sd, &ball);
    }
    else if (kind == BULLET_CAPSULE || kind == BULLET_COMPOUND)
    {
        m2Capsule rod = {{-0.5f, 0.0f}, {0.5f, 0.0f}, 0.05f};
        NewCapsuleShape(world, body, sd, &rod);
        if (kind == BULLET_COMPOUND)
        {
            m2Circle ball = {{0.0f, 0.3f}, 0.1f};
            NewCircleShape(world, body, sd, &ball);
        }
    }
    else if (kind == BULLET_THIN_BOX)
    {
        m2Polygon plank = m2MakeBox(0.5f, 0.01f);
        NewPolygonShape(world, body, sd, &plank);
    }
    else
    {
        m2Segment line = {{-0.5f, 0.0f}, {0.5f, 0.0f}};
        NewSegmentShape(world, body, sd, &line);
    }
}

// A bullet of the given kind on a frictionless floor, with gravity: it
// rests on the floor, touching it where every sweep begins.
static m2World* FloorWorld(float floorHalfHeight, BulletKind kind, m2BodyId* bullet, float speed)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -(double)floorHalfHeight};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.0f;
    m2Polygon slab = m2MakeBox(200.0f, floorHalfHeight);
    NewPolygonShape(world, floor, &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-150.0, RestHeight(kind)};
    bd.motionLocks.angularZ = true;
    bd.enableBullet = true;
    *bullet = NewBody(world, &bd);
    AddBulletShape(world, *bullet, &sd, kind);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4); // settle onto the floor
    }
    m2Body_SetLinearVelocity(world, *bullet, (m2Vec2){speed, 0.0f});
    return world;
}

static void TestBulletSlidesAlongWall(void)
{
    // 60 m/s along the floor is 0.25 m a substep, so every substep sweeps,
    // and every sweep begins touching the floor.
    for (int32_t kind = 0; kind < BULLET_KINDS; ++kind)
    {
        m2BodyId bullet;
        m2World* world = FloorWorld(0.5f, (BulletKind)kind, &bullet, 60.0f);
        double start = m2Body_GetPosition(world, bullet).x;
        for (int32_t i = 0; i < 60; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        double rest = RestHeight((BulletKind)kind);
        if (!(p.x - start > 59.0 && p.x - start < 61.0 && p.y > rest - 0.02 && p.y < rest + 0.02))
        {
            printf("  %s bullet: moved %.4f m, at height %.4f\n", s_bulletKindNames[kind],
                   p.x - start, p.y);
        }
        CHECK(p.x - start > 59.0 && p.x - start < 61.0,
              "a bullet of every shape slides 60 m along a frictionless floor in 1 s");
        CHECK(p.y > rest - 0.02 && p.y < rest + 0.02, "and stays on the floor");
        m2DestroyWorld(world);
    }
}

static void TestBulletStruckIntoTheWallItRestsOn(void)
{
    // A bullet resting on a 0.02 m plank is sent straight down at 400 m/s,
    // 1.67 m a substep: the contact holding it is soft, so the sweep must
    // still stop it before it passes the floor.
    for (int32_t kind = 0; kind < BULLET_KINDS; ++kind)
    {
        m2BodyId bullet;
        m2World* world = FloorWorld(0.01f, (BulletKind)kind, &bullet, 0.0f);
        m2Body_SetLinearVelocity(world, bullet, (m2Vec2){0.0f, -400.0f});
        double rest = RestHeight((BulletKind)kind);
        double lowest = m2Body_GetPosition(world, bullet).y;
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
            double y = m2Body_GetPosition(world, bullet).y;
            lowest = y < lowest ? y : lowest;
        }
        double end = m2Body_GetPosition(world, bullet).y;
        if (!(lowest > -0.02 && end > rest - 0.02))
        {
            printf("  %s bullet: lowest %.4f, ended at %.4f\n", s_bulletKindNames[kind], lowest,
                   end);
        }
        CHECK(lowest > -0.02,
              "a bullet of every shape struck into the thin floor it rests on stays in it");
        CHECK(end > rest - 0.02, "and ends on top of it");
        m2DestroyWorld(world);
    }
}

// Fast bodies that are not bullets sweep once per step, against static
// shapes only: a kinematic wall does not stop them, as in Box2D.
static void TestFastBodySweepsOnlyStatics(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef kd = m2DefaultBodyDef();
    kd.type = m2_kinematicBody;
    m2BodyId moving = NewBody(world, &kd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(0.1f, 4.0f);
    NewPolygonShape(world, moving, &sd, &slab);
    m2BodyId ball = FireBall(world, -12.0, 150.0f, false);
    m2BodyId bullet = FireBall(world, -12.0, 150.0f, true);
    m2Body_SetTransform(world, bullet, (m2Pos2){-12.0, 2.0}, (m2Rot){1.0f, 0.0f});
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, ball).x > 1.0, "a fast ball passes a thin kinematic wall");
    CHECK(m2Body_GetPosition(world, bullet).x < 0.0, "a bullet does not");
    m2DestroyWorld(world);
}

// A fast body that is not a bullet, resting on a frictionless floor and
// sent along it at 60 m/s, 1 m a step, sweeps every step from where it
// touches the floor: its contact lets it slide, so it keeps its motion.
static void TestFastBodySlidesAlongFloor(void)
{
    for (int32_t kind = 0; kind < BULLET_KINDS; ++kind)
    {
        m2BodyId body;
        m2World* world = FloorWorld(0.5f, (BulletKind)kind, &body, 60.0f);
        m2Body_EnableBullet(world, body, false);
        double start = m2Body_GetPosition(world, body).x;
        for (int32_t i = 0; i < 60; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, body);
        double rest = RestHeight((BulletKind)kind);
        if (!(p.x - start > 59.0 && p.x - start < 61.0 && p.y > rest - 0.02 && p.y < rest + 0.02))
        {
            printf("  fast %s: moved %.4f m, at height %.4f\n", s_bulletKindNames[kind],
                   p.x - start, p.y);
        }
        CHECK(p.x - start > 59.0 && p.x - start < 61.0,
              "a fast body of every shape slides 60 m along a frictionless floor in 1 s");
        CHECK(p.y > rest - 0.02 && p.y < rest + 0.02, "and stays on the floor");
        m2DestroyWorld(world);
    }
}

// A capsule lying on a frictionless floor, sent along it at 30 m/s while
// it turns at 3 rad/s, rocks on along the floor: its contact points move
// along the floor, or lower a raised end through the gap it had, never
// into the floor, so the sweep never holds it back.
static void TestFastTumblingCapsuleKeepsSliding(void)
{
    m2BodyId body;
    m2World* world = FloorWorld(0.5f, BULLET_CAPSULE, &body, 30.0f);
    m2Body_EnableBullet(world, body, false);
    m2Body_SetMotionLocks(world, body, (m2MotionLocks){0});
    m2Body_SetAngularVelocity(world, body, 3.0f);
    double start = m2Body_GetPosition(world, body).x;
    double lowest = 1.0e9;
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        lowest =
            m2Body_GetPosition(world, body).y < lowest ? m2Body_GetPosition(world, body).y : lowest;
    }
    double moved = m2Body_GetPosition(world, body).x - start;
    if (!(moved > 25.0 && lowest > 0.0))
    {
        printf("  tumbling capsule moved %.4f m, lowest at %.4f\n", moved, lowest);
    }
    CHECK(moved > 25.0, "a fast capsule tumbling along a frictionless floor keeps its motion");
    CHECK(lowest > 0.0, "and stays above the floor");
    m2DestroyWorld(world);
}

// A bullet of each kind fired at a one-sided chain at 400 m/s, 1.67 m a
// substep: from above it stops on the chain, from below it passes. The
// last kind is a ball held 0.3 m below the origin, fired at 60 m/s: in a
// substep the origin stays above the chain while the ball crosses it.
static void TestBulletMeetsChainFromEitherSide(void)
{
    static const m2Vec2 points[5] = {
        {2.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}, {-1.0f, 0.0f}, {-2.0f, 0.0f}};
    for (int32_t below = 0; below < 2; ++below)
    {
        for (int32_t kind = 0; kind <= BULLET_KINDS; ++kind)
        {
            bool offset = kind == BULLET_KINDS;
            float speed = offset ? 60.0f : 400.0f;
            double drop = offset ? 0.3 : 0.0; // the lowest shape's center below the origin
            m2WorldDef def = m2DefaultWorldDef();
            def.bodyCapacity = 4;
            def.shapeCapacity = 8;
            def.gravity = (m2Vec2){0.0f, 0.0f};
            m2World* world = NewWorld(&def);
            m2BodyDef cd = m2DefaultBodyDef();
            m2BodyId ground = NewBody(world, &cd);
            m2ChainDef chain = m2DefaultChainDef();
            chain.points = points;
            chain.count = 5;
            NewChain(world, ground, &chain);
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){0.3, below != 0 ? -3.0 : 3.0};
            bd.linearVelocity = (m2Vec2){0.0f, below != 0 ? speed : -speed};
            bd.motionLocks.angularZ = true;
            bd.enableBullet = true;
            m2BodyId body = NewBody(world, &bd);
            m2ShapeDef sd = m2DefaultShapeDef();
            if (offset)
            {
                m2Circle ball = {{0.0f, -0.3f}, 0.1f};
                NewCircleShape(world, body, &sd, &ball);
            }
            else
            {
                AddBulletShape(world, body, &sd, (BulletKind)kind);
            }
            double lowest = 3.0;
            for (int32_t i = 0; i < 10; ++i)
            {
                Step(world, 1.0f / 60.0f, 4);
                double y = m2Body_GetPosition(world, body).y;
                lowest = y < lowest ? y : lowest;
            }
            double end = m2Body_GetPosition(world, body).y;
            bool ok = below != 0 ? end > 1.0 : lowest - drop > -0.02;
            if (!ok)
            {
                printf("  %s bullet from %s: lowest %.4f, ended at %.4f\n",
                       offset ? "offset ball" : s_bulletKindNames[kind],
                       below != 0 ? "below" : "above", lowest, end);
            }
            CHECK(ok,
                  "a bullet of every shape stops on a chain from above and passes it from below");
            m2DestroyWorld(world);
        }
    }
}

// A body of each kind, bullet or not, resting on a frictionless chain of
// 1 m links and sent along it at 60 m/s: it crosses a seam every few
// substeps, onto a link it has no contact with yet, and keeps its motion.
static void TestSlidesOverChainSeams(void)
{
    enum
    {
        LINKS = 400
    };
    static m2Vec2 points[LINKS + 1];
    for (int32_t bullet = 0; bullet < 2; ++bullet)
    {
        for (int32_t kind = 0; kind < BULLET_KINDS; ++kind)
        {
            m2WorldDef def = m2DefaultWorldDef();
            def.bodyCapacity = 4;
            def.shapeCapacity = LINKS + 4;
            m2World* world = NewWorld(&def);
            for (int32_t i = 0; i <= LINKS; ++i)
            {
                // Right to left, so the side above is the solid one.
                points[i] = (m2Vec2){200.0f - (float)i, 0.0f};
            }
            m2BodyDef cd = m2DefaultBodyDef();
            m2BodyId ground = NewBody(world, &cd);
            m2ChainDef chain = m2DefaultChainDef();
            chain.points = points;
            chain.count = LINKS + 1;
            chain.friction = 0.0f;
            NewChain(world, ground, &chain);
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){-150.0, RestHeight((BulletKind)kind)};
            bd.motionLocks.angularZ = true;
            bd.enableBullet = bullet != 0;
            m2BodyId body = NewBody(world, &bd);
            m2ShapeDef sd = m2DefaultShapeDef();
            sd.friction = 0.0f;
            AddBulletShape(world, body, &sd, (BulletKind)kind);
            for (int32_t i = 0; i < 30; ++i)
            {
                Step(world, 1.0f / 60.0f, 4);
            }
            m2Body_SetLinearVelocity(world, body, (m2Vec2){60.0f, 0.0f});
            double start = m2Body_GetPosition(world, body).x;
            for (int32_t i = 0; i < 60; ++i)
            {
                Step(world, 1.0f / 60.0f, 4);
            }
            m2Pos2 p = m2Body_GetPosition(world, body);
            if (!(p.x - start > 59.0 && p.x - start < 61.0))
            {
                printf("  %s %s on a chain: moved %.4f m, at height %.4f\n",
                       bullet != 0 ? "bullet" : "fast", s_bulletKindNames[kind], p.x - start, p.y);
            }
            CHECK(p.x - start > 59.0 && p.x - start < 61.0,
                  "a body of every shape slides 60 m over the seams of a chain in 1 s");
            m2DestroyWorld(world);
        }
    }
}

// An unflagged ball of 0.3 m flies at 300 m/s, 5 m a step, past the top
// of a thin static wall, its lower 0.1 m in the wall's way. The sweep
// meets the wall through the ball's radius: the ball stops at the wall's
// corner, and may then roll over it, but never passes through it.
static void TestFastBallGrazesWallTop(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef wd = m2DefaultBodyDef();
    wd.position = (m2Pos2){0.0, 0.5};
    m2BodyId wall = NewBody(world, &wd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(0.01f, 0.5f);
    NewPolygonShape(world, wall, &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-12.0, 1.2};
    bd.linearVelocity = (m2Vec2){300.0f, 0.0f};
    m2BodyId ball = NewBody(world, &bd);
    m2Circle round = {{0.0f, 0.0f}, 0.3f};
    NewCircleShape(world, ball, &sd, &round);
    m2Pos2 prev = m2Body_GetPosition(world, ball);
    bool through = false;
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2Pos2 p = m2Body_GetPosition(world, ball);
        if (prev.x < 0.0 && p.x >= 0.0 && p.y < 1.25)
        {
            printf("  the ball crossed the wall at height %.4f\n", p.y);
            through = true;
        }
        prev = p;
    }
    CHECK(!through, "a fast ball grazing a thin wall's top crosses only over it");
    m2DestroyWorld(world);
}

// A thin plank spinning fast as it flies sweeps with its rotation: it
// stops at a thin static wall whatever angle it reaches it at.
static void TestSpinningPlankStopsAtWall(void)
{
    for (int32_t k = 0; k < 8; ++k)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 4;
        def.shapeCapacity = 4;
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        AddWall(world, 0.0, 0.05f, 6.0f);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-12.0, 0.0};
        bd.linearVelocity = (m2Vec2){120.0f, 0.0f};
        bd.angularVelocity = 10.0f + 7.0f * (float)k;
        m2BodyId plank = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon board = m2MakeBox(1.0f, 0.01f);
        NewPolygonShape(world, plank, &sd, &board);
        double highest = -1.0e9;
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
            double x = m2Body_GetPosition(world, plank).x;
            highest = x > highest ? x : highest;
        }
        if (highest >= 0.0)
        {
            printf("  plank spinning at %.0f rad/s reached x %.3f\n", 10.0 + 7.0 * (double)k,
                   highest);
        }
        CHECK(highest < 0.0, "a fast spinning plank never crosses a thin static wall");
        m2DestroyWorld(world);
    }
}

// Bullets of every kind, spinning freely, bounce around a closed square
// of 0.5 m walls at 100 m/s, 1.7 m a step. They keep meeting the walls
// they already touch, at every angle: none may leave the square.
static void TestSpinningBulletsStayInTheArena(void)
{
    enum
    {
        COLUMNS = 20,
        ROWS = 12
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = COLUMNS * ROWS + 8;
    def.shapeCapacity = 2 * COLUMNS * ROWS + 8;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    const double half = 15.0;
    const double centers[4][2] = {{0.0, -half}, {0.0, half}, {-half, 0.0}, {half, 0.0}};
    for (int32_t w = 0; w < 4; ++w)
    {
        m2BodyDef wd = m2DefaultBodyDef();
        wd.position = (m2Pos2){centers[w][0], centers[w][1]};
        m2BodyId wall = NewBody(world, &wd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = w < 2 ? m2MakeBox(15.25f, 0.25f) : m2MakeBox(0.25f, 15.25f);
        NewPolygonShape(world, wall, &sd, &slab);
    }
    m2ShapeDef bouncy = m2DefaultShapeDef();
    bouncy.restitution = 0.8f;
    uint32_t seed = 12345u;
    m2BodyId bullets[COLUMNS * ROWS];
    for (int32_t i = 0; i < COLUMNS * ROWS; ++i)
    {
        seed = seed * 1664525u + 1013904223u;
        double angle = 6.283185307179586 * (double)(seed >> 8) / 16777216.0;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position =
            (m2Pos2){-11.4 + 1.2 * (double)(i % COLUMNS), -7.2 + 1.2 * (double)(i / COLUMNS)};
        bd.linearVelocity = (m2Vec2){(float)(100.0 * cos(angle)), (float)(100.0 * sin(angle))};
        bd.enableBullet = true;
        bullets[i] = NewBody(world, &bd);
        AddBulletShape(world, bullets[i], &bouncy, (BulletKind)(i % BULLET_KINDS));
    }
    int32_t escaped[BULLET_KINDS] = {0};
    for (int32_t step = 0; step < 300; ++step)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    int32_t total = 0;
    for (int32_t i = 0; i < COLUMNS * ROWS; ++i)
    {
        m2Pos2 p = m2Body_GetPosition(world, bullets[i]);
        bool inside = fabs(p.x) < half && fabs(p.y) < half;
        escaped[i % BULLET_KINDS] += inside ? 0 : 1;
        total += inside ? 0 : 1;
    }
    if (total > 0)
    {
        printf("  escaped: %d circles, %d capsules, %d thin boxes, %d segments, %d compounds\n",
               escaped[0], escaped[1], escaped[2], escaped[3], escaped[4]);
    }
    CHECK(total == 0, "no spinning bullet of any shape leaves the square");
    m2DestroyWorld(world);
}

// A compound bullet rests its capsule on the top of a thin wall, with a
// ball hanging 0.39 m beside the wall, and is sent along the wall's top at
// 100 m/s, 0.42 m a substep. The capsule's contact lets the capsule slide,
// but the ball has none with the wall: it must stop at the wall's side.
static void TestCompoundBulletStopsBesideTheWallItRestsOn(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef wd = m2DefaultBodyDef();
    wd.position = (m2Pos2){0.0, -3.0};
    m2BodyId wall = NewBody(world, &wd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.0f;
    m2Polygon slab = m2MakeBox(0.05f, 3.0f);
    NewPolygonShape(world, wall, &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.05};
    bd.motionLocks.angularZ = true;
    bd.enableBullet = true;
    m2BodyId bullet = NewBody(world, &bd);
    m2Capsule rod = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.05f};
    NewCapsuleShape(world, bullet, &sd, &rod);
    m2Circle ball = {{0.54f, -0.3f}, 0.1f};
    NewCircleShape(world, bullet, &sd, &ball);
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(world, 1.0f / 60.0f, 4); // settle onto the wall's top
    }
    m2Body_SetLinearVelocity(world, bullet, (m2Vec2){-100.0f, 0.0f});
    double leftmost = m2Body_GetPosition(world, bullet).x;
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        leftmost = x < leftmost ? x : leftmost;
    }
    // The ball's center stays right of the wall's side by its radius.
    double ballLeftmost = leftmost + 0.54;
    if (!(ballLeftmost > 0.13))
    {
        printf("  the ball reached x %.4f\n", ballLeftmost);
    }
    CHECK(ballLeftmost > 0.13,
          "each shape of a compound bullet stops at a wall, though another shape slides on it");
    m2DestroyWorld(world);
}

// The pass remembers how thin a shape is. A ball that was wide when it was
// measured and is thin now, by a new geometry or by a restore, has to stop
// at a wall it would have been too wide to pass before.
static void TestThinnessFollowsTheShape(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    AddWall(world, 5.0, 0.01f, 4.0f);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    m2BodyId ball = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Circle wide = {{0.0f, 0.0f}, 1.0f};
    m2Circle thin = {{0.0f, 0.0f}, 0.05f};
    m2ShapeId shape = NewCircleShape(world, ball, &shapeDef, &thin);
    int64_t capacity = SnapshotBytes(world);
    void* buffer = malloc((size_t)capacity);
    int64_t size = Snapshot(world, buffer, capacity);

    for (int32_t round = 0; round < 2; ++round)
    {
        m2Shape_SetCircle(world, shape, &wide);
        Step(world, 1.0f / 60.0f, 4);
        if (round == 0)
        {
            m2Shape_SetCircle(world, shape, &thin);
        }
        else
        {
            CHECK(Restore(world, buffer, size), "the thin ball is restored");
        }
        // 0.47 m a step: less than half the wide ball's radius.
        m2Body_SetTransform(world, ball, (m2Pos2){0.17, 0.0}, (m2Rot){1.0f, 0.0f});
        m2Body_SetLinearVelocity(world, ball, (m2Vec2){28.0f, 0.0f});
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m2Body_GetPosition(world, ball).x < 5.0,
              round == 0 ? "a ball made thin stops at the wall" : "as does a restored one");
    }
    free(buffer);
    m2DestroyWorld(world);
}

// A plank turning about a center far from its middle, slowly and by half a
// turn a step. An assertion build holds that no body the pass lets go at
// once would have swept.
static void TestTurnsAboutAFarCenter(void)
{
    const float spins[] = {0.81f, 3.0f, 60.0f, 188.5f};
    for (int32_t k = 0; k < 4; ++k)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyDef bodyDef = m2DefaultBodyDef();
        bodyDef.type = m2_dynamicBody;
        m2BodyId plank = NewBody(world, &bodyDef);
        m2ShapeDef shapeDef = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(1.0f, 0.05f);
        NewPolygonShape(world, plank, &shapeDef, &box);
        m2MassData mass = m2Body_GetMassData(world, plank);
        mass.center = (m2Vec2){0.9f, 0.0f};
        m2Body_SetMassData(world, plank, mass);
        m2Body_SetAngularVelocity(world, plank, spins[k]);
        for (int32_t i = 0; i < 10; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        float spin = m2Body_GetAngularVelocity(world, plank);
        CHECK(spin > 0.9f * spins[k], "nothing stops a plank alone");
        m2DestroyWorld(world);
    }
}

typedef struct FlatShot
{
    bool bullet;
    bool box; // else a ball
    float size;
    float speed;
    float half; // of the wall's thickness
    float wallX;
    float wallY; // toward the shot
} FlatShot;

// Whether the wall still has the body on its side after the shot has come down on it.
static bool FlatShotStops(const FlatShot* shot, float degrees, int32_t round)
{
    float angle = degrees * 0.017453293f;
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m2World* world = NewWorld(&def);
    bool still = shot->wallX == 0.0f && shot->wallY == 0.0f;
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = still ? m2_staticBody : m2_kinematicBody;
    bd.position = (m2Pos2){0.0, -(double)shot->half};
    bd.linearVelocity = (m2Vec2){shot->wallX, shot->wallY};
    m2BodyId wall = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(30.0f, shot->half);
    NewPolygonShape(world, wall, &sd, &slab);
    float down = shot->speed * sinf(angle);
    float height = 1.5f * shot->size + 0.03f +
                   (0.1f + (down + shot->wallY) * s_step) * (float)(round + 1) / (float)ROUNDS;
    float along = shot->speed * cosf(angle);
    float time = height / (down + shot->wallY);
    bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.enableBullet = shot->bullet;
    bd.position = (m2Pos2){-(double)(along * time), (double)height};
    bd.rotation = m2MakeRot(shot->box ? 0.7f * (float)round : 0.0f);
    bd.linearVelocity = (m2Vec2){along, -down};
    m2BodyId body = NewBody(world, &bd);
    if (shot->box)
    {
        m2Polygon box = m2MakeBox(shot->size, shot->size);
        NewPolygonShape(world, body, &sd, &box);
    }
    else
    {
        m2Circle ball = {{0.0f, 0.0f}, shot->size};
        NewCircleShape(world, body, &sd, &ball);
    }
    int32_t steps = (int32_t)(time / s_step) + 4;
    for (int32_t k = 0; k < steps; ++k)
    {
        Step(world, s_step, 4);
    }
    bool stops = m2Body_GetLocalPoint(world, wall, m2Body_GetPosition(world, body)).y > 0.0f;
    m2DestroyWorld(world);
    return stops;
}

// Shots at a long wall from nearly along it to square on. At a flat angle a shot
// comes near the wall slowly, and far along it.
static void TestShotsStopAtAnyAngle(void)
{
    static const FlatShot shots[] = {
        {true, false, 0.01f, 100.0f, 0.01f, 0.0f, 0.0f},
        {true, false, 0.01f, 200.0f, 0.01f, 0.0f, 0.0f},
        {true, false, 0.05f, 400.0f, 0.005f, 0.0f, 0.0f},
        {true, true, 0.05f, 400.0f, 0.02f, 0.0f, 0.0f},
        {true, false, 0.01f, 200.0f, 0.01f, 20.0f, 0.0f},
        {true, false, 0.01f, 200.0f, 0.01f, 0.0f, 5.0f},
        {true, false, 0.05f, 400.0f, 0.02f, 0.0f, 20.0f},
        {true, true, 0.05f, 50.0f, 0.005f, 20.0f, 0.0f},
        {true, true, 0.05f, 100.0f, 0.01f, 0.0f, 5.0f},
        {true, true, 0.05f, 400.0f, 0.05f, 0.0f, 20.0f},
        {false, false, 0.01f, 50.0f, 0.005f, 0.0f, 0.0f},
        {false, false, 0.01f, 200.0f, 0.01f, 0.0f, 0.0f},
        {false, false, 0.05f, 200.0f, 0.01f, 0.0f, 0.0f},
        {false, true, 0.05f, 100.0f, 0.02f, 0.0f, 0.0f},
        {false, true, 0.05f, 400.0f, 0.02f, 0.0f, 0.0f},
        // A blow turns it half around in a step, through a wall much thinner than it is.
        {false, true, 0.05f, 400.0f, 0.005f, 0.0f, 0.0f},
    };
    static const float angles[] = {1.0f, 2.0f, 4.0f, 6.0f, 8.0f, 12.0f, 20.0f, 45.0f, 90.0f};
    for (int32_t i = 0; i < (int32_t)(sizeof(shots) / sizeof(shots[0])); ++i)
    {
        for (int32_t k = 0; k < (int32_t)(sizeof(angles) / sizeof(angles[0])); ++k)
        {
            int32_t passed = 0;
            for (int32_t round = 0; round < ROUNDS; ++round)
            {
                passed += FlatShotStops(&shots[i], angles[k], round) ? 0 : 1;
            }
            if (passed > 0)
            {
                printf("shot %d at %g degrees: %d of %d passed\n", i, (double)angles[k], passed,
                       ROUNDS);
            }
            CHECK(passed == 0, "no shot passes the wall");
        }
    }
}

// Balls and boxes that go through the edge of a round post, from grazing it to square
// on. Each comes out on the side it went in from, so only the way between tells.
static void TestRoundPostsStop(void)
{
    static const float posts[] = {0.05f, 0.25f, 1.0f, 2.0f};
    static const float sizes[] = {0.05f, 0.5f};
    static const float speeds[] = {60.0f, 200.0f};
    static const float angles[] = {10.0f, 15.0f, 20.0f, 30.0f, 60.0f};
    for (int32_t i = 0; i < 4 * 2 * 2 * 5 * 2; ++i)
    {
        float post = posts[i % 4];
        float size = sizes[i / 4 % 2];
        float speed = speeds[i / 8 % 2];
        float angle = angles[i / 16 % 5] * 0.017453293f;
        bool box = i / 80 != 0;
        if ((post + size) * (1.0f - cosf(angle)) < 0.01f)
        {
            continue; // so shallow that a contact may let it by
        }
        int32_t untouched = 0;
        for (int32_t round = 0; round < ROUNDS; ++round)
        {
            m2WorldDef def = m2DefaultWorldDef();
            def.gravity = (m2Vec2){0.0f, 0.0f};
            def.bodyCapacity = 64; // thousands of worlds, and most of a shot is making one
            def.shapeCapacity = 256;
            m2World* world = NewWorld(&def);
            m2BodyDef bd = m2DefaultBodyDef();
            m2ShapeDef sd = m2DefaultShapeDef();
            m2Circle circle = {{0.0f, 0.0f}, post};
            NewCircleShape(world, NewBody(world, &bd), &sd, &circle);
            float from = post + size + 0.1f + speed * s_step * (float)round / (float)ROUNDS;
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){-(double)from, (double)((post + size) * cosf(angle))};
            bd.rotation = m2MakeRot(0.7f * (float)round);
            bd.linearVelocity = (m2Vec2){speed, 0.0f};
            m2BodyId body = NewBody(world, &bd);
            m2Circle ball = {{0.0f, 0.0f}, size};
            m2Polygon square = m2MakeBox(size, size);
            if (box)
            {
                NewPolygonShape(world, body, &sd, &square);
            }
            else
            {
                NewCircleShape(world, body, &sd, &ball);
            }
            int32_t steps = (int32_t)(2.0f * from / (speed * s_step)) + 3;
            for (int32_t k = 0; k < steps; ++k)
            {
                Step(world, s_step, 4);
            }
            m2Vec2 v = m2Body_GetLinearVelocity(world, body);
            untouched += v.x == speed && v.y == 0.0f ? 1 : 0;
            m2DestroyWorld(world);
        }
        CHECK(untouched == 0, "no body goes through the post's edge");
    }
}

// A wheel that is not quite round hops over its floor and nears it in most steps. The
// sweep does not hold it up.
static void TestFastWheelKeepsItsWay(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        float radius = i == 0 ? 0.5f : 1.0f;
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){0.0, -0.5};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon floor = m2MakeBox(100.0f, 0.5f);
        NewPolygonShape(world, NewBody(world, &bd), &sd, &floor);
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-40.0, (double)radius};
        bd.linearVelocity = (m2Vec2){40.0f, 0.0f};
        bd.angularVelocity = -40.0f / radius;
        m2BodyId wheel = NewBody(world, &bd);
        m2Capsule rim = {{0.0f, 0.0f}, {0.02f * radius, 0.0f}, radius};
        NewCapsuleShape(world, wheel, &sd, &rim);
        for (int32_t k = 0; k < 120; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(fabs(m2Body_GetPosition(world, wheel).x - 40.0) < 0.4, "it goes its whole way");
        m2DestroyWorld(world);
    }
}

// Shots at a chain floor, with the bullet flag and as plain fast bodies, at many speeds
// and angles. The floor is one-sided, so what ends a step just behind it is let go. It has
// no thickness that could hold a shot otherwise.
static void TestShotsStopAtAChainFloor(void)
{
    static const float speeds[] = {20.0f, 50.0f, 100.0f, 400.0f};
    static const float angles[] = {90.0f, 45.0f, 10.0f};
    int32_t under[2] = {0, 0};
    for (int32_t i = 0; i < 72 * 8; ++i)
    {
        float speed = speeds[i % 4];
        float angle = 0.017453293f * angles[i / 4 % 3];
        int32_t kind = i / 12 % 3;
        bool bullet = i / 36 % 2 == 0;
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 64;
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        m2Vec2 points[42];
        for (int32_t k = 0; k < 42; ++k)
        {
            points[k] = (m2Vec2){130.0f - 4.0f * (float)k, 0.0f};
        }
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = points;
        cd.count = 42;
        NewChain(world, NewBody(world, &bd), &cd);
        bd.type = m2_dynamicBody;
        bd.enableBullet = bullet;
        float part = (float)(i / 72) / 8.0f;
        bd.position = (m2Pos2){0.0, 0.1 + (double)(speed * sinf(angle) * s_step * part)};
        bd.rotation = m2MakeRot(0.37f * (float)(i / 72 + 1));
        bd.linearVelocity = (m2Vec2){speed * cosf(angle), -speed * sinf(angle)};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.05f};
        m2Polygon box = m2MakeBox(0.05f, 0.05f);
        m2Capsule pill = {{-0.05f, 0.0f}, {0.05f, 0.0f}, 0.03f};
        (void)(kind == 0   ? NewCircleShape(world, body, &sd, &ball)
               : kind == 1 ? NewPolygonShape(world, body, &sd, &box)
                           : NewCapsuleShape(world, body, &sd, &pill));
        for (int32_t k = 0; k < 12; ++k)
        {
            Step(world, s_step, 4);
        }
        under[bullet ? 0 : 1] += m2Body_GetPosition(world, body).y < 0.0 ? 1 : 0;
        m2DestroyWorld(world);
    }
    printf("under the chain floor: %d bullets, %d plain bodies\n", under[0], under[1]);
    CHECK(under[0] == 0, "no bullet falls through a chain floor");
    CHECK(under[1] == 0, "nor a fast body");
}

// A standing chain of five points, and a body thrown at it.
static m2World* RoofWorld(const m2Vec2* points, bool gravity)
{
    m2WorldDef def = m2DefaultWorldDef();
    if (!gravity)
    {
        def.gravity = (m2Vec2){0.0f, 0.0f};
    }
    def.bodyCapacity = 64; // thousands of worlds, and most of a shot is making one
    def.shapeCapacity = 256;
    m2World* world = NewWorld(&def);
    m2BodyDef cd = m2DefaultBodyDef();
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = points;
    chain.count = 5;
    NewChain(world, NewBody(world, &cd), &chain);
    return world;
}

// The most steps in a row in which a body that has a speed stayed in its place.
static int32_t StepsInPlace(m2World* world, m2BodyId body, int32_t steps)
{
    int32_t still = 0;
    int32_t most = 0;
    m2Pos2 last = m2Body_GetPosition(world, body);
    for (int32_t i = 0; i < steps; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2Pos2 p = m2Body_GetPosition(world, body);
        m2Vec2 v = m2Body_GetLinearVelocity(world, body);
        double speed = sqrt((double)(v.x * v.x + v.y * v.y));
        double went = sqrt((p.x - last.x) * (p.x - last.x) + (p.y - last.y) * (p.y - last.y));
        still = speed > 1.0 && went < 0.1 * speed / 60.0 ? still + 1 : 0;
        most = still > most ? still : most;
        last = p;
    }
    return most;
}

// A fast body that meets a chain at its corner goes on. The sweep held it where the step
// began, no contact took its speed, and it hung there for good.
static void TestNothingHangsAtACorner(void)
{
    static const m2Vec2 edge[5] = {
        {10.0f, 0.0f}, {5.0f, 0.0f}, {0.0f, 0.0f}, {-5.0f, -5.0f}, {-10.0f, -10.0f}};
    static const m2Vec2 roof[5] = {
        {10.0f, -5.0f}, {5.0f, -5.0f}, {0.0f, 0.0f}, {-5.0f, -5.0f}, {-10.0f, -5.0f}};
    for (int32_t i = 0; i < 4; ++i)
    {
        bool isBox = i % 2 == 1;
        m2World* world = RoofWorld(isBox ? roof : edge, false);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = i >= 2;
        bd.position = isBox ? (m2Pos2){1.9437, 2.2853} : (m2Pos2){0.9791, 2.8362};
        bd.rotation = m2MakeRot(isBox ? 0.3f : 0.0f);
        bd.linearVelocity = isBox ? (m2Vec2){-6.428f, -7.660f} : (m2Vec2){-13.681f, -37.588f};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.05f};
        m2Polygon box = m2MakeBox(0.1f, 0.1f);
        if (isBox)
        {
            NewPolygonShape(world, body, &sd, &box);
        }
        else
        {
            NewCircleShape(world, body, &sd, &ball);
        }
        CHECK(StepsInPlace(world, body, 240) < 5, "what meets a corner does not hang there");
        m2DestroyWorld(world);
    }
}

// Nor does a corner hold what slows by damping alone, which is no contact's hold, or what
// the game gives its speed in every step: a box on its way over the top of a roof, from the
// step at which it is there.
static void TestCornerLetsDampedAndDrivenGo(void)
{
    static const m2Vec2 roof[5] = {
        {10.0f, -5.0f}, {5.0f, -5.0f}, {0.0f, 0.0f}, {-5.0f, -5.0f}, {-10.0f, -5.0f}};
    for (int32_t i = 0; i < 4; ++i)
    {
        bool isDriven = i % 2 == 1;
        m2World* world = RoofWorld(roof, false);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = i >= 2;
        bd.position = (m2Pos2){1.9437, 2.2853};
        bd.rotation = m2MakeRot(0.3f);
        bd.linearVelocity = (m2Vec2){-6.428f, -7.660f};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.friction = 0.0f;
        m2Polygon box = m2MakeBox(0.1f, 0.1f);
        NewPolygonShape(world, body, &sd, &box);
        (void)StepsInPlace(world, body, isDriven ? 20 : 17);
        m2Body_SetLinearDamping(world, body, isDriven ? 0.0f : 5.0f);
        int32_t still = 0;
        int32_t most = 0;
        for (int32_t k = 0; k < 30; ++k)
        {
            if (isDriven)
            {
                m2Body_SetLinearVelocity(world, body, bd.linearVelocity);
            }
            still = StepsInPlace(world, body, 1) > 0 ? still + 1 : 0;
            most = still > most ? still : most;
        }
        CHECK(most < 5, "no corner holds what damping slows or the game drives");
        m2DestroyWorld(world);
    }
}

// A bullet or a fast body that a slope holds does not slide along an axis it is locked
// against: neither where the slope stands, nor where it moves and would take the body along.
static void TestLockedBodyDoesNotSlide(void)
{
    static const m2Vec2 slope[5] = {
        {10.0f, 10.0f}, {5.0f, 5.0f}, {0.0f, 0.0f}, {-5.0f, -5.0f}, {-10.0f, -10.0f}};
    double most = 0.0;
    for (int32_t i = 0; i < 64; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        def.bodyCapacity = 2;
        def.shapeCapacity = 16;
        m2World* world = NewWorld(&def);
        m2BodyDef cd = m2DefaultBodyDef();
        cd.type = i % 2 == 0 ? m2_kinematicBody : m2_staticBody;
        cd.linearVelocity.x = i % 2 == 0 ? 8.0f : 0.0f;
        m2ChainDef chain = m2DefaultChainDef();
        chain.points = slope;
        chain.count = 5;
        NewChain(world, NewBody(world, &cd), &chain);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = i % 4 < 2;
        bd.motionLocks.linearX = true;
        bd.position = (m2Pos2){0.0, 0.3 + 0.03 * (double)(i / 4)};
        bd.linearVelocity = (m2Vec2){0.0f, -30.0f};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.01f};
        NewCircleShape(world, body, &sd, &ball);
        for (int32_t k = 0; k < 8; ++k)
        {
            Step(world, s_step, 4);
            most = fmax(most, fabs(m2Body_GetPosition(world, body).x));
        }
        m2DestroyWorld(world);
    }
    CHECK(most < 1.0e-6, "a locked axis holds at a slope");
}

// How far sideways a box goes that comes straight down on a floor and turns, with its shape
// made before the floor's or after it: the contact's normal lies in the frame of the lower
// shape, and the box has turned when its way along the floor is taken. Without friction
// nothing pushes it sideways.
static double SidewaysOnFloor(bool isFirst, float degrees)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position.y = -0.5;
    m2BodyId floor = NewBody(world, &bd);
    bd.type = m2_dynamicBody;
    bd.position.y = 0.55;
    bd.linearVelocity.y = -20.0f;
    bd.angularVelocity = degrees * 0.017453293f / s_step;
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.0f;
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    for (int32_t i = 0; i < 2; ++i)
    {
        bool isBox = (i == 0) == isFirst;
        NewPolygonShape(world, isBox ? body : floor, &sd, isBox ? &box : &slab);
    }
    double most = 0.0;
    for (int32_t k = 0; k < 6; ++k)
    {
        Step(world, s_step, 4);
        most = fmax(most, fabs(m2Body_GetPosition(world, body).x));
    }
    m2DestroyWorld(world);
    return most;
}

static void TestOwnTurnDoesNotTurnTheSlide(void)
{
    for (int32_t i = 0; i < 20; ++i)
    {
        float degrees = 10.0f + (float)i;
        CHECK(SidewaysOnFloor(true, degrees) < 1.0e-4, "made before the floor, it goes straight");
        CHECK(SidewaysOnFloor(false, degrees) < 1.0e-4, "made after the floor, it does too");
    }
}

// A capsule whose middle lies on the floor and that turns half around in every step gets
// no hold from its contact. It slides along the floor, and does not sink through.
static void TestSunkSpinnerSlides(void)
{
    static const m2Vec2 floor[5] = {
        {60.0f, 0.0f}, {20.0f, 0.0f}, {0.0f, 0.0f}, {-20.0f, 0.0f}, {-60.0f, 0.0f}};
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = RoofWorld(floor, true);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = i == 1;
        bd.position = (m2Pos2){-3.0, 0.0002};
        bd.rotation = m2MakeRot(2.5f);
        bd.linearVelocity = (m2Vec2){12.0f, 0.0f};
        bd.angularVelocity = 188.49556f;
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Capsule pill = {{-0.168f, 0.0f}, {0.168f, 0.0f}, 0.07f};
        NewCapsuleShape(world, body, &sd, &pill);
        CHECK(StepsInPlace(world, body, 60) < 5, "it slides on");
        CHECK(m2Body_GetPosition(world, body).y >= 0.0, "and stays above the floor");
        m2DestroyWorld(world);
    }
}

int main(void)
{
    TestRoundPostsStop();
    TestFastWheelKeepsItsWay();
    TestShotsStopAtAnyAngle();
    TestThinnessFollowsTheShape();
    TestTurnsAboutAFarCenter();
    TestCompoundBulletStopsBesideTheWallItRestsOn();
    TestSpinningBulletsStayInTheArena();
    TestBulletSlidesAlongWall();
    TestBulletStruckIntoTheWallItRestsOn();
    TestFastBodySweepsOnlyStatics();
    TestFastBodySlidesAlongFloor();
    TestFastTumblingCapsuleKeepsSliding();
    TestSlidesOverChainSeams();
    TestShotsStopAtAChainFloor();
    TestFastBallGrazesWallTop();
    TestSpinningPlankStopsAtWall();
    TestBulletMeetsChainFromEitherSide();
    TestSegmentBulletStops();
    TestCapsuleBulletStops();
    TestBulletStopsAtEveryPostShape();
    TestCrowdedSweepIgnoresTreeHistory();
    TestBulletStopsBehindACrowd();
    TestBulletFiltersAndSensors();
    TestJointedBodyDoesNotStopItsBullet();
    TestThinWall();
    TestEarliestWallWins();
    TestBulletsIgnoreEachOther();
    TestCcdRollback();
    TestNothingHangsAtACorner();
    TestCornerLetsDampedAndDrivenGo();
    TestLockedBodyDoesNotSlide();
    TestOwnTurnDoesNotTurnTheSlide();
    TestSunkSpinnerSlides();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
