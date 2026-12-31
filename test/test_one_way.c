// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// One-way shapes: what a platform holds and what it lets through, asked of
// contacts, bullets, fast bodies, water, the mover and casts.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static const m2Vec2 UP = {0.0f, 1.0f};
static const float DT = 1.0f / 60.0f;

static void Run(m2World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        Step(world, DT, 4);
    }
}

static m2BodyId BodyAt(m2World* world, m2BodyType type, double x, double y, m2Vec2 velocity)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = type;
    bd.position = (m2Pos2){x, y};
    bd.linearVelocity = velocity;
    return NewBody(world, &bd);
}

// A platform of 4 m by 20 cm around its body, one-way along direction.
static m2ShapeId Platform(m2World* world, m2BodyId body, m2Vec2 direction)
{
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.oneWay = direction;
    m2Polygon plank = m2MakeBox(2.0f, 0.1f);
    return NewPolygonShape(world, body, &sd, &plank);
}

// One of four solid shapes, all 60 cm high.
static m2ShapeId Thing(m2World* world, m2BodyId body, int32_t kind)
{
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.3f};
    m2Capsule pill = {{0.0f, -0.1f}, {0.0f, 0.1f}, 0.2f};
    m2Polygon box = m2MakeBox(0.3f, 0.3f);
    m2Polygon round = m2MakeBox(0.2f, 0.2f);
    round.radius = 0.1f;
    switch (kind)
    {
    case 0:
        return NewCircleShape(world, body, &sd, &ball);
    case 1:
        return NewCapsuleShape(world, body, &sd, &pill);
    case 2:
        return NewPolygonShape(world, body, &sd, &box);
    default:
        return NewPolygonShape(world, body, &sd, &round);
    }
}

// Jumps through from below, comes to rest on top, and the same platform held
// from every side stops it. A platform that hangs upside down holds from below.
static void TestJumpThrough(void)
{
    for (int32_t kind = 0; kind < 4; ++kind)
    {
        for (int32_t way = 0; way < 3; ++way)
        {
            m2WorldDef def = m2DefaultWorldDef();
            m2World* world = NewWorld(&def);
            m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 2.0, (m2Vec2){0.0f, 0.0f});
            m2Vec2 down = {0.0f, -1.0f};
            (void)Platform(world, floor, way == 0 ? UP : (way == 1 ? (m2Vec2){0.0f, 0.0f} : down));
            m2BodyId thing =
                BodyAt(world, m2_dynamicBody, 0.1, 0.5, (m2Vec2){0.0f, 8.0f + (float)kind * 0.3f});
            (void)Thing(world, thing, kind);
            m2Body_SetMotionLocks(world, thing, (m2MotionLocks){.angularZ = true});
            double highest = 0.0;
            for (int32_t i = 0; i < 180; ++i)
            {
                Step(world, DT, 4);
                highest = fmax(highest, m2Body_GetPosition(world, thing).y);
            }
            double end = m2Body_GetPosition(world, thing).y;
            if (way == 0)
            {
                CHECK(highest > 3.0 && fabs(end - 2.4) < 0.02, "it lands on top");
            }
            else
            {
                CHECK(highest < 1.7 && end < 0.0, "it does not come through");
            }
            m2DestroyWorld(world);
        }
    }
}

// What flies against the end of a platform goes through it, and what begins
// inside falls out; within the margin it is lifted.
static void TestSidesAndInside(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    m2ShapeId platform = Platform(world, floor, UP);
    m2BodyId ball = BodyAt(world, m2_dynamicBody, -4.0, 0.0, (m2Vec2){3.0f, 0.0f});
    (void)Thing(world, ball, 0);
    Run(world, 180);
    CHECK(fabs(m2Body_GetPosition(world, ball).x - 5.0) < 0.01, "the ends hold nothing");
    m2World_SetGravity(world, (m2Vec2){0.0f, -10.0f});
    m2BodyId deep = BodyAt(world, m2_dynamicBody, 0.0, 0.3, (m2Vec2){0.0f, 0.0f});
    (void)Thing(world, deep, 2);
    m2BodyId shallow = BodyAt(world, m2_dynamicBody, 1.0, 0.36, (m2Vec2){0.0f, 0.0f});
    (void)Thing(world, shallow, 2);
    Run(world, 60);
    CHECK(m2Body_GetPosition(world, deep).y < -3.0, "10 cm deep is let go");
    CHECK(fabs(m2Body_GetPosition(world, shallow).y - 0.4) < 0.02, "4 cm deep is held");
    m2Shape_SetOneWay(world, platform, UP, 0.2f);
    m2BodyId held = BodyAt(world, m2_dynamicBody, -1.0, 0.3, (m2Vec2){0.0f, 0.0f});
    (void)Thing(world, held, 2);
    Run(world, 60);
    CHECK(fabs(m2Body_GetPosition(world, held).y - 0.4) < 0.02, "a wider margin holds it");
    m2DestroyWorld(world);
}

// A platform that comes down onto a box lets it through, and one that rises
// under a stack keeps all of it.
static void TestMovingPlatforms(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId ground = BodyAt(world, m2_staticBody, 0.0, -0.1, (m2Vec2){0.0f, 0.0f});
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon wide = m2MakeBox(20.0f, 0.1f);
    (void)NewPolygonShape(world, ground, &sd, &wide);
    m2BodyId box = BodyAt(world, m2_dynamicBody, 0.0, 0.3, (m2Vec2){0.0f, 0.0f});
    (void)Thing(world, box, 2);
    m2BodyId falls = BodyAt(world, m2_kinematicBody, 0.0, 1.5, (m2Vec2){0.0f, -0.5f});
    (void)Platform(world, falls, UP);
    m2BodyId rises = BodyAt(world, m2_kinematicBody, 8.0, 1.0, (m2Vec2){0.0f, 5.0f});
    (void)Platform(world, rises, UP);
    m2BodyId stack[5];
    for (int32_t i = 0; i < 5; ++i)
    {
        stack[i] = BodyAt(world, m2_dynamicBody, 8.0, 1.4 + 0.6 * (double)i, (m2Vec2){0.0f, 0.0f});
        (void)Thing(world, stack[i], 2);
    }
    double moved = 0.0;
    for (int32_t s = 0; s < 240; ++s)
    {
        Step(world, DT, 4);
        moved = fmax(moved, fabs(m2Body_GetPosition(world, box).y - 0.3));
    }
    CHECK(moved < 0.01, "a platform coming down passes the box");
    double top = m2Body_GetPosition(world, rises).y + 0.1;
    bool all = true;
    for (int32_t i = 0; i < 5; ++i)
    {
        double at = m2Body_GetPosition(world, stack[i]).y - top - 0.3 - 0.6 * (double)i;
        all = all && fabs(at) < 0.05;
    }
    CHECK(all, "a platform going up keeps the stack");
    m2DestroyWorld(world);
}

// Shots at a platform, as bullets and as fast bodies, at a standing and at a
// moving one: from above they stop, from below and through the end they pass.
static void TestShots(void)
{
    int32_t wrong = 0;
    for (int32_t n = 0; n < 2 * 2 * 3 * 4 * 8; ++n)
    {
        bool bullet = n % 2 == 0;
        bool moves = bullet && n / 2 % 2 == 0; // what is no bullet sweeps standing shapes alone
        int32_t from = n / 4 % 3;              // above, below, the end
        int32_t kind = n / 12 % 4;
        float place = (float)(n / 48);
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyId floor = BodyAt(world, moves ? m2_kinematicBody : m2_staticBody, 0.0, 0.0,
                                (m2Vec2){0.0f, moves ? 1.0f : 0.0f});
        (void)Platform(world, floor, UP);
        double off = 5.0 + 0.23 * (double)place;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = bullet;
        bd.position = from == 2 ? (m2Pos2){off, 0.0} : (m2Pos2){0.3, from == 0 ? off : -off};
        bd.linearVelocity = from == 2   ? (m2Vec2){-150.0f, 0.0f}
                            : from == 0 ? (m2Vec2){20.0f, -150.0f}
                                        : (m2Vec2){20.0f, 150.0f};
        m2BodyId shot = NewBody(world, &bd);
        (void)Thing(world, shot, kind);
        Run(world, 20);
        m2Pos2 at = m2Body_GetPosition(world, shot);
        // What passes loses none of its way.
        double x = bd.position.x + 20.0 * (double)DT * (double)bd.linearVelocity.x;
        double y = bd.position.y + 20.0 * (double)DT * (double)bd.linearVelocity.y;
        bool right = from == 0 ? at.y > m2Body_GetPosition(world, floor).y
                               : fabs(at.x - x) < 0.001 && fabs(at.y - y) < 0.001;
        wrong += right ? 0 : 1;
        m2DestroyWorld(world);
    }
    CHECK(wrong == 0, "shots stop at the top alone");
}

// A small ball that comes out of the top at any depth goes on, and a ball that is
// further in than it came in a step sinks on, by the contacts and by its sweep.
static void TestShotsFromInside(void)
{
    int32_t wrong = 0;
    for (int32_t n = 0; n < 2 * 20; ++n)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
        (void)Platform(world, floor, UP);
        bool out = n % 2 == 0;
        float r = out ? 0.02f : 0.3f;
        double y = out ? -0.005 * (double)n : 0.15;
        float v = out ? 7.0f : -9.5f;
        m2BodyId ball = BodyAt(world, m2_dynamicBody, 0.0, y, (m2Vec2){0.0f, v});
        m2Body_EnableBullet(world, ball, true);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, r};
        (void)NewCircleShape(world, ball, &sd, &circle);
        for (int32_t s = 0; s < 10; ++s)
        {
            Step(world, DT, out ? 4 : 1);
        }
        double end = y + 10.0 * (double)DT * (double)v;
        wrong += fabs(m2Body_GetPosition(world, ball).y - end) < 0.001 ? 0 : 1;
        m2DestroyWorld(world);
    }
    CHECK(wrong == 0, "what is inside goes its way");
}

// A fast plate takes a bullet along through a one-way platform.
static void TestCarriedThrough(void)
{
    int32_t wrong = 0;
    for (int32_t n = 0; n < 40; ++n)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 3.0, (m2Vec2){0.0f, 0.0f});
        (void)Platform(world, floor, UP);
        m2BodyId plate = BodyAt(world, m2_kinematicBody, 0.0, 0.0, (m2Vec2){0.0f, 90.0f});
        (void)Platform(world, plate, (m2Vec2){0.0f, 0.0f});
        m2BodyId ball = BodyAt(world, m2_dynamicBody, 0.0, 0.5 + 0.05 * (double)n, (m2Vec2){0});
        m2Body_EnableBullet(world, ball, true);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, 0.05f};
        (void)NewCircleShape(world, ball, &sd, &circle);
        bool before = true;
        for (int32_t s = 0; s < 6; ++s)
        {
            Step(world, DT, 4);
            before =
                before && m2Body_GetPosition(world, ball).y > m2Body_GetPosition(world, plate).y;
        }
        wrong += before ? 0 : 1;
        m2DestroyWorld(world);
    }
    CHECK(wrong == 0, "the plate keeps the bullet before it");
}

// The angle counts from the direction, which turns with its body: a ramp of 60
// degrees holds a box if its way is its normal and not if it is up, and one of 30
// degrees holds it either way.
static void TestRamps(void)
{
    static const struct
    {
        float slope;
        bool up;
        bool holds;
    } cases[] = {{1.0471976f, false, true}, {1.0471976f, true, false}, {0.5235988f, true, true}};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.rotation = m2MakeRot(cases[i].slope);
        m2BodyId ramp = NewBody(world, &bd);
        // Up in the frame of the ramp, where its normal is {0, 1}.
        m2ShapeId shape =
            Platform(world, ramp, cases[i].up ? (m2Vec2){bd.rotation.s, bd.rotation.c} : UP);
        m2Shape_SetFriction(world, shape, 10.0f);
        m2BodyDef box = m2DefaultBodyDef();
        box.type = m2_dynamicBody;
        box.rotation = bd.rotation;
        box.motionLocks.angularZ = true; // or it would topple
        box.position = (m2Pos2){-0.41 * (double)bd.rotation.s, 0.41 * (double)bd.rotation.c};
        m2BodyId thing = NewBody(world, &box);
        m2ShapeId on = Thing(world, thing, 2);
        m2Shape_SetFriction(world, on, 10.0f);
        Run(world, 30);
        bool stays = fabs(m2Body_GetPosition(world, thing).y - box.position.y) < 0.05;
        CHECK(stays == cases[i].holds, "the angle counts from the direction");
        m2DestroyWorld(world);
    }
}

static void TestMover(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    (void)Platform(world, floor, UP);
    m2Capsule pill = {{0.0f, -0.3f}, {0.0f, 0.3f}, 0.2f};
    m2QueryFilter filter = m2DefaultQueryFilter();
    m2MoverPlane planes[4];
    // Its lowest point stands 50 cm under its middle, the top at 0.1.
    static const struct
    {
        double x;
        double y;
        int32_t planes;
        const char* what;
    } cases[] = {
        {0.0, 0.61, 1, "just above the top"},
        {0.0, 0.57, 1, "3 cm in"},
        {0.0, 0.53, 0, "7 cm in"},
        {0.0, 0.2, 0, "well in"},
        {0.0, -0.59, 0, "under it"},
        {2.19, 0.0, 0, "at its end"},
        {0.0, -0.57, 0, "with its head in it"},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m2Transform at = {{cases[i].x, cases[i].y}, m2MakeRot(0.0f)};
        int32_t count = m2World_CollideMover(world, &pill, at, filter, planes, 4);
        CHECK(count == cases[i].planes, cases[i].what);
        CHECK(count == 0 || planes[0].normal.y > 0.99f, "the plane faces up");
    }
    // A mover so thin that its core is in the platform still finds the way out.
    m2Capsule thin = {{0.0f, -0.5f}, {0.0f, 0.5f}, 0.01f};
    m2Transform in = {{0.0, 0.57}, m2MakeRot(0.0f)};
    int32_t count = m2World_CollideMover(world, &thin, in, filter, planes, 4);
    CHECK(count == 1 && planes[0].normal.y > 0.99f, "4 cm in, by its core");
    in.p.y = 0.5;
    CHECK(m2World_CollideMover(world, &thin, in, filter, planes, 4) == 0, "11 cm in");
    m2DestroyWorld(world);
}

// A capsule walks slowly over the end of the platform and falls a little each
// step, as a character does. The cast down and the plane decide alike at the
// corner: once let go it sinks on, and is not caught and dropped in turn.
static void TestWalkOverTheEnd(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    (void)Platform(world, floor, UP);
    m2Capsule pill = {{0.0f, -0.3f}, {0.0f, 0.3f}, 0.2f};
    m2QueryFilter filter = m2DefaultQueryFilter();
    m2Transform at = {{1.7, 0.605}, m2MakeRot(0.0f)};
    int32_t caught = 0;
    bool fell = false;
    for (int32_t s = 0; s < 2000; ++s)
    {
        m2CastHit hit;
        m2Vec2 down = {0.0f, -0.05f};
        bool stops = m2World_CastCapsuleClosest(world, &pill, at, down, filter, &hit);
        m2MoverPlane planes[4];
        int32_t count = m2World_CollideMover(world, &pill, at, filter, planes, 4);
        // Within the reach of both, the ground under it is a plane to it.
        caught += fell && (stops || count > 0) ? 1 : 0;
        fell = fell || (!stops && count == 0 && at.p.x > 2.0);
        m2Vec2 wish = {0.0005f, stops ? hit.fraction * down.y : down.y};
        m2Vec2 move = m2SolveMover(wish, planes, count).translation;
        at.p.x += (double)move.x;
        at.p.y += (double)move.y;
    }
    CHECK(fell && at.p.y < -10.0, "it goes over the end and falls");
    CHECK(caught == 0, "and nothing catches it on the way");
    // Against the end, at every height, the platform is not there.
    int32_t held = 0;
    for (int32_t n = 0; n < 60; ++n)
    {
        m2Transform from = {{3.0, 0.5 - 0.02 * (double)n}, m2MakeRot(0.0f)};
        m2CastHit hit;
        m2Vec2 in = {-6.0f, 0.0f};
        held += m2World_CastCapsuleClosest(world, &pill, from, in, filter, &hit) ? 1 : 0;
    }
    CHECK(held == 0, "a walk against the end goes on");
    m2DestroyWorld(world);
}

// How many of a ray and three shapes stop at the platform on a way.
static int32_t Stopped(const m2World* world, m2Pos2 from, m2Vec2 way)
{
    m2QueryFilter filter = m2DefaultQueryFilter();
    m2Transform at = {from, m2MakeRot(0.0f)};
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2Capsule pill = {{0.0f, -0.1f}, {0.0f, 0.1f}, 0.1f};
    m2Polygon box = m2MakeBox(0.2f, 0.2f);
    m2CastHit hit;
    return (m2World_CastRayClosest(world, from, way, filter, &hit) ? 1 : 0) +
           (m2World_CastCircleClosest(world, &ball, at, way, filter, &hit) ? 1 : 0) +
           (m2World_CastCapsuleClosest(world, &pill, at, way, filter, &hit) ? 1 : 0) +
           (m2World_CastPolygonClosest(world, &box, at, way, filter, &hit) ? 1 : 0);
}

static void TestCasts(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    m2ShapeId platform = Platform(world, floor, UP);
    CHECK(Stopped(world, (m2Pos2){0.0, 3.0}, (m2Vec2){0.0f, -6.0f}) == 4, "from above");
    CHECK(Stopped(world, (m2Pos2){0.0, 3.0}, (m2Vec2){2.0f, -6.0f}) == 4, "from above, aslant");
    CHECK(Stopped(world, (m2Pos2){0.0, -3.0}, (m2Vec2){0.0f, 6.0f}) == 0, "from below");
    CHECK(Stopped(world, (m2Pos2){-4.0, 0.0}, (m2Vec2){8.0f, 0.0f}) == 0, "through the end");
    CHECK(Stopped(world, (m2Pos2){0.0, 0.0}, (m2Vec2){0.0f, -6.0f}) == 0, "from inside, down");
    CHECK(Stopped(world, (m2Pos2){0.0, 0.0}, (m2Vec2){0.0f, 6.0f}) == 0, "from inside, up");
    // Standing on it, 2 mm over or 2 cm in, the three shapes stop on the way
    // down alone; the ray starts above it.
    CHECK(Stopped(world, (m2Pos2){0.0, 0.302}, (m2Vec2){0.0f, -6.0f}) == 4, "on it, down");
    CHECK(Stopped(world, (m2Pos2){0.0, 0.28}, (m2Vec2){0.0f, -6.0f}) == 4, "a little in, down");
    CHECK(Stopped(world, (m2Pos2){0.0, 0.28}, (m2Vec2){0.0f, 6.0f}) == 0, "a little in, up");
    CHECK(Stopped(world, (m2Pos2){0.0, 0.22}, (m2Vec2){0.0f, -6.0f}) == 1, "8 cm in: the ray");
    m2QueryFilter filter = m2DefaultQueryFilter();
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2Transform under = {{0.0, -3.0}, m2MakeRot(0.0f)};
    m2Transform in = {{0.0, 0.0}, m2MakeRot(0.0f)};
    m2Vec2 up = {0.0f, 6.0f};
    m2CastHit hits[2];
    CHECK(m2World_CastRayAll(world, under.p, up, filter, hits, 2) == 1 &&
              m2World_CastCircleAll(world, &ball, under, up, filter, hits, 2) == 1 &&
              m2World_OverlapCircle(world, &ball, in, filter, NULL, 0) == 1 &&
              ShapeRay(world, platform, under.p, up).hit,
          "lists, overlaps and a cast at the shape see it from every side");
    m2DestroyWorld(world);
}

// A thing that is one-way itself, as a falling plank, holds by the same rule
// against the ground: it stands on its back alone.
static void TestOneWayBody(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    for (int32_t way = 0; way < 2; ++way)
    {
        for (int32_t bullet = 0; bullet < 2; ++bullet)
        {
            m2World* world = NewWorld(&def);
            m2BodyId ground = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
            m2ShapeDef sd = m2DefaultShapeDef();
            m2Polygon wide = m2MakeBox(20.0f, 0.1f);
            (void)NewPolygonShape(world, ground, &sd, &wide);
            m2BodyId plank = BodyAt(world, m2_dynamicBody, 0.0, 5.0, (m2Vec2){0.0f, -90.0f});
            m2Body_EnableBullet(world, plank, bullet == 1);
            (void)Platform(world, plank, (m2Vec2){0.0f, way == 0 ? -1.0f : 1.0f});
            Run(world, 60);
            double y = m2Body_GetPosition(world, plank).y;
            CHECK(way == 0 ? fabs(y - 0.2) < 0.03 : y < -10.0, "a plank holds with its own side");
            m2DestroyWorld(world);
        }
    }
}

static void TestWater(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 256;
    def.particleRadius = 0.05f;
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    (void)Platform(world, floor, UP);
    m2ParticleId falls[8];
    m2ParticleId climbs[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        double x = -1.2 + 0.3 * (double)i;
        falls[i] = EmitParticle(world, (m2Pos2){x, 1.0}, (m2Vec2){0.0f, -20.0f}, 0);
        climbs[i] = EmitParticle(world, (m2Pos2){x + 0.1, -1.0}, (m2Vec2){0.0f, 20.0f}, 0);
    }
    Run(world, 60);
    int32_t above = 0;
    int32_t through = 0;
    for (int32_t i = 0; i < 8; ++i)
    {
        above += m2Particle_GetPosition(world, falls[i]).y > 0.09 ? 1 : 0;
        through += m2Particle_GetPosition(world, climbs[i]).y > 0.09 ? 1 : 0;
    }
    CHECK(above == 8, "water stays on top");
    CHECK(through == 8, "and comes through from below");
    m2DestroyWorld(world);
}

static void TestSettings(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId floor = BodyAt(world, m2_staticBody, 0.0, 0.0, (m2Vec2){0.0f, 0.0f});
    m2ShapeId platform = Platform(world, floor, (m2Vec2){0.0f, 7.0f});
    float margin = 0.0f;
    m2Vec2 way = m2Shape_GetOneWay(world, platform, &margin);
    CHECK(way.x == 0.0f && way.y == 1.0f && margin == 0.05f, "it reads back at length one");
    m2BodyId box = BodyAt(world, m2_dynamicBody, 0.0, 0.4, (m2Vec2){0.0f, 0.0f});
    m2ShapeId solid = Thing(world, box, 2);
    way = m2Shape_GetOneWay(world, solid, NULL);
    CHECK(way.x == 0.0f && way.y == 0.0f, "a shape is solid by default");
    Run(world, 120);
    CHECK(!m2Body_IsAwake(world, box), "it sleeps on the platform");
    m2Shape_SetOneWay(world, platform, (m2Vec2){0.0f, -1.0f}, 0.05f);
    CHECK(m2Body_IsAwake(world, box), "it wakes");
    Run(world, 60);
    CHECK(m2Body_GetPosition(world, box).y < -3.0, "and falls through");
    // One that only just landed is still awake, and stands on a kept contact.
    m2Shape_SetOneWay(world, platform, UP, 0.05f);
    m2BodyId awake = BodyAt(world, m2_dynamicBody, 0.0, 0.41, (m2Vec2){0.0f, 0.0f});
    (void)Thing(world, awake, 2);
    Run(world, 15);
    CHECK(m2Body_IsAwake(world, awake) && m2Body_GetPosition(world, awake).y > 0.38, "it stands");
    m2Shape_SetOneWay(world, platform, (m2Vec2){0.0f, -1.0f}, 0.05f);
    Run(world, 60);
    CHECK(m2Body_GetPosition(world, awake).y < -3.0, "it falls through awake");

    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon plank = m2MakeBox(1.0f, 0.1f);
    static const struct
    {
        m2Vec2 way;
        float margin;
        bool sensor;
    } refused[] = {
        {{NAN, 0.0f}, 0.05f, false},     {{0.0f, INFINITY}, 0.05f, false},
        {{0.0f, 1.0f}, -1.0f, false},    {{0.0f, 1.0f}, NAN, false},
        {{0.0f, 1.0f}, 0.05f, true},     {{0.0f, 2.0e5f}, 0.05f, false},
        {{0.0f, 1.0e-8f}, 0.05f, false},
    };
    for (size_t i = 0; i < sizeof(refused) / sizeof(refused[0]); ++i)
    {
        sd.oneWay = refused[i].way;
        sd.oneWayMargin = refused[i].margin;
        sd.isSensor = refused[i].sensor;
        m2ShapeId id;
        CHECK(m2CreatePolygonShape(world, floor, &sd, &plank, &id) != m2_success, "refused");
        uint64_t before = m2World_GetCounters(world).misuseCount;
        if (!refused[i].sensor)
        {
            m2Shape_SetOneWay(world, platform, refused[i].way, refused[i].margin);
            CHECK(m2World_GetCounters(world).misuseCount == before + 1, "and by the setter");
        }
    }
    way = m2Shape_GetOneWay(world, platform, &margin);
    CHECK(way.y == -1.0f && margin == 0.05f, "a refusal changes nothing");
    m2DestroyWorld(world);
}

// Boxes that jump through platforms, stand on them and sleep half inside one:
// a world that is restored before each step, and one that replays its tape, go
// on as one that does neither.
static void TestRollbackAndReplay(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* worlds[3] = {NewWorld(&def), NewWorld(&def), NewWorld(&def)};
    enum
    {
        TAPE = 1 << 20
    };
    void* tape = malloc(TAPE);
    CHECK(StartJournal(worlds[0], tape, TAPE), "a tape");
    m2ShapeId platforms[2][3];
    for (int32_t w = 0; w < 2; ++w)
    {
        m2World* world = worlds[w];
        m2BodyId ground = BodyAt(world, m2_staticBody, 0.0, -0.1, (m2Vec2){0.0f, 0.0f});
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon wide = m2MakeBox(20.0f, 0.1f);
        (void)NewPolygonShape(world, ground, &sd, &wide);
        for (int32_t i = 0; i < 3; ++i)
        {
            // The lowest cuts through what stands on the ground.
            m2BodyId floor =
                BodyAt(world, m2_staticBody, 0.0, 0.3 + 1.5 * (double)i, (m2Vec2){0.0f, 0.0f});
            platforms[w][i] = Platform(world, floor, UP);
        }
        for (int32_t i = 0; i < 12; ++i)
        {
            m2BodyId thing = BodyAt(world, m2_dynamicBody, -1.8 + 0.33 * (double)i, 0.4,
                                    (m2Vec2){0.3f, i % 3 == 0 ? 0.0f : (float)(4 + i % 5)});
            (void)Thing(world, thing, i % 4);
        }
    }
    int64_t size = m2World_GetSnapshotSize(worlds[1]);
    void* bytes = malloc((size_t)size);
    int32_t differ = 0;
    for (int32_t s = 0; s < 400; ++s)
    {
        for (int32_t w = 0; w < 2; ++w)
        {
            if (s % 90 == 60)
            {
                m2Vec2 way = s % 180 == 60 ? (m2Vec2){0.0f, 0.0f} : UP;
                m2Shape_SetOneWay(worlds[w], platforms[w][s / 90 % 3], way, 0.05f);
            }
            Step(worlds[w], DT, 4);
        }
        differ += m2World_Hash(worlds[0]) != m2World_Hash(worlds[1]) ? 1 : 0;
        int64_t written = Snapshot(worlds[1], bytes, m2World_GetSnapshotSize(worlds[1]));
        CHECK(written > 0 && Restore(worlds[1], bytes, written), "it is saved and restored");
    }
    CHECK(differ == 0, "a restored world goes on alike");
    int64_t taped = StopJournal(worlds[0]);
    CHECK(taped > 0 && ReplayJournal(worlds[2], tape, taped), "the tape replays");
    CHECK(m2World_Hash(worlds[2]) == m2World_Hash(worlds[0]), "to the same end");
    free(bytes);
    free(tape);
    for (int32_t w = 0; w < 3; ++w)
    {
        m2DestroyWorld(worlds[w]);
    }
}

int main(void)
{
    TestJumpThrough();
    TestSidesAndInside();
    TestMovingPlatforms();
    TestShots();
    TestShotsFromInside();
    TestCarriedThrough();
    TestRamps();
    TestMover();
    TestWalkOverTheEnd();
    TestCasts();
    TestOneWayBody();
    TestWater();
    TestSettings();
    TestRollbackAndReplay();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
