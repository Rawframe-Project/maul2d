// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets against bodies that move: every shot aimed at one hits, however
// the target crosses the way and however slow the bullet is; the two go on
// by what their masses leave of the target's way; and what they do not touch
// stays where it is.

#include "helpers.h"
#include "sweep.h"
#include "test_harness.h"
#include "test_task_pool.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum
{
    SHOTS = 40,
    PHASES = 6 // of each holder
};

static const float s_step = 1.0f / 60.0f;

// A number in [0, 1), the next of its seed.
static double Next(uint32_t* seed)
{
    *seed = *seed * 1664525u + 1013904223u;
    return (double)(*seed >> 8) / 16777216.0;
}

static m2World* Weightless(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    return NewWorld(&def);
}

typedef struct Mover
{
    m2BodyType type;
    m2Pos2 position;
    m2Vec2 velocity;
    float spin;
    bool bullet;
} Mover;

static m2BodyId AddMover(m2World* world, Mover mover)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = mover.type;
    bd.position = mover.position;
    bd.linearVelocity = mover.velocity;
    bd.angularVelocity = mover.spin;
    bd.enableBullet = mover.bullet;
    return NewBody(world, &bd);
}

static m2BodyId AddBall(m2World* world, Mover mover, float radius)
{
    m2BodyId body = AddMover(world, mover);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, radius};
    NewCircleShape(world, body, &sd, &circle);
    return body;
}

static m2BodyId AddBox(m2World* world, Mover mover, float halfWidth, float halfHeight)
{
    m2BodyId body = AddMover(world, mover);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

typedef struct Shot
{
    float bullet; // speeds
    float target;
    float bulletRadius;
    float targetRadius; // of a ball; 0 for a plate of 4 cm by 1 m
    m2BodyType type;
    double beside; // how far past the target's middle the bullet's one passes
} Shot;

// How many of the shots change the bullet's velocity. Bullet and target
// would overlap at a moment drawn within a step. All are in one world, in rows
// that lie further apart than anything flies.
static int32_t Hits(Shot shot)
{
    uint32_t seed = 7;
    m2BodyId bullets[SHOTS];
    m2World* world = Weightless();
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        double time = (4.0 + Next(&seed)) / 60.0;
        double half = shot.targetRadius > 0.0f ? (double)shot.targetRadius : 0.5;
        double off = half * (1.6 * Next(&seed) - 0.8);
        double row = 100.0 * i;
        Mover ball = {m2_dynamicBody,
                      {shot.beside - (double)shot.bullet * time, row},
                      {shot.bullet, 0.0f},
                      0.0f,
                      true};
        Mover target = {shot.type,
                        {0.0, row + off - (double)shot.target * time},
                        {0.0f, shot.target},
                        0.0f,
                        false};
        bullets[i] = AddBall(world, ball, shot.bulletRadius);
        if (shot.targetRadius == 0.0f)
        {
            AddBox(world, target, 0.02f, 0.5f);
        }
        else
        {
            AddBall(world, target, shot.targetRadius);
        }
    }
    for (int32_t k = 0; k < 12; ++k)
    {
        Step(world, s_step, 4);
    }
    int32_t hits = 0;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2Vec2 v = m2Body_GetLinearVelocity(world, bullets[i]);
        hits += fabsf(v.x - shot.bullet) > 0.01f || fabsf(v.y) > 0.01f ? 1 : 0;
    }
    m2DestroyWorld(world);
    return hits;
}

static void TestEveryAimedShotHits(void)
{
    static const float bullets[] = {0.0f, 2.0f, 11.0f, 200.0f};
    static const float targets[] = {20.0f, 40.0f, 80.0f};
    for (int32_t k = 0; k < 4 * 3 * 2; ++k)
    {
        Shot shot = {bullets[k / 6],           targets[k / 2 % 3], 0.05f,
                     k % 2 == 1 ? 0.0f : 0.5f, m2_kinematicBody,   0.0};
        CHECK(Hits(shot) == SHOTS, "no shot at a kinematic target misses");
        shot.type = m2_dynamicBody;
        CHECK(Hits(shot) == SHOTS, "nor one at a dynamic target");
    }
}

// Targets so small and fast that a substep takes them far past the bullet, or
// the bullet far past them, and a bullet met at its rim.
static void TestSmallFastTargets(void)
{
    static const Shot shots[] = {
        {0.0f, 200.0f, 0.05f, 0.05f, m2_kinematicBody, 0.0},
        {2.0f, 300.0f, 0.05f, 0.05f, m2_dynamicBody, 0.05},
        {300.0f, 200.0f, 0.05f, 0.05f, m2_kinematicBody, 0.0},
        {350.0f, 30.0f, 0.02f, 0.05f, m2_dynamicBody, 0.0},
        {0.0f, 200.0f, 2.0f, 0.05f, m2_kinematicBody, 1.9},
        {0.0f, 200.0f, 2.0f, 0.05f, m2_dynamicBody, -1.9},
        {0.0f, 58.0f, 2.0f, 0.05f, m2_kinematicBody, 1.97},
    };
    for (size_t i = 0; i < sizeof(shots) / sizeof(shots[0]); ++i)
    {
        CHECK(Hits(shots[i]) == SHOTS, "no small target slips by");
    }
}

// A wall that sweeps along a floor takes a bullet that lies on the floor
// with it: the floor, which the bullet touches, does not hold it back.
static void TestFloorDoesNotHoldABullet(void)
{
    static const float speeds[] = {20.0f, 40.0f, 150.0f};
    uint32_t seed = 3;
    for (int32_t i = 0; i < 3 * 2 * 10; ++i)
    {
        float speed = speeds[i % 3];
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 100.0f, 0.5f);
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet =
            i / 3 % 2 == 0 ? AddBall(world, rest, 0.05f) : AddBox(world, rest, 0.05f, 0.05f);
        double start = -0.6 - (double)speed * (8.0 + Next(&seed)) / 60.0;
        Mover wall = {m2_kinematicBody, {start, 0.501}, {speed, 0.0f}, 0.0f, false};
        m2BodyId pusher = AddBox(world, wall, 0.02f, 0.5f);
        for (int32_t k = 0; k < 14; ++k)
        {
            Step(world, s_step, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        CHECK(p.x > m2Body_GetPosition(world, pusher).x, "the wall pushes the bullet along");
        CHECK(p.y > -0.05, "and not into the floor");
        m2DestroyWorld(world);
    }
}

// A target that carries a bullet toward a thin wall leaves it on this side.
static void TestWallStopsACarriedBullet(void)
{
    uint32_t seed = 5;
    int32_t stopped = 0;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        double time = (4.0 + Next(&seed)) / 60.0;
        double wall = 0.11 + 0.2 * Next(&seed);
        m2World* world = Weightless();
        Mover slab = {m2_staticBody, {0.0, wall}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, slab, 50.0f, 0.02f);
        Mover ball = {m2_dynamicBody, {-200.0 * time, 0.0}, {200.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, ball, 0.05f);
        Mover target = {m2_kinematicBody, {0.0, -40.0 * time}, {0.0f, 40.0f}, 0.0f, false};
        AddBall(world, target, 0.5f);
        for (int32_t k = 0; k < 12; ++k)
        {
            Step(world, s_step, 4);
            double y = m2Body_GetPosition(world, bullet).y;
            CHECK(y < wall, "no bullet is carried through a wall");
            stopped += y > wall - 0.08 ? 1 : 0;
        }
        m2DestroyWorld(world);
    }
    CHECK(stopped > 0, "though some were carried to it");
}

// A long bullet turns with a spinning target instead of ending inside it.
static void TestLongBulletTurnsWithItsTarget(void)
{
    m2World* world = Weightless();
    Mover rod = {m2_dynamicBody, {-0.3, 0.45}, {60.0f, 0.0f}, 0.0f, true};
    m2BodyId bullet = AddBox(world, rod, 0.02f, 0.3f);
    Mover plate = {m2_kinematicBody, {0.0, 0.0}, {0.0f, 0.0f}, 40.0f, false};
    m2BodyId target = AddBox(world, plate, 0.02f, 1.0f);
    Step(world, s_step, 4);
    m2Rot q = m2Body_GetRotation(world, bullet);
    CHECK(q.s > 0.05f, "the bullet has turned");
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        CHECK(world->contacts.manifolds[i].pointCount == 0, "the step began apart");
    }
    Step(world, s_step, 4);
    CHECK(world->contacts.pairCount == 1 && world->contacts.manifolds[0].pointCount > 0,
          "and then has a contact");
    CHECK(world->contacts.manifolds[0].points[0].separation > -0.01f, "that is not deep");
    CHECK(m2Body_GetPosition(world, target).x == 0.0, "the target spins on the spot");
    m2DestroyWorld(world);
}

// A locked axis, and a locked rotation, hold a bullet that is met.
static void TestLocksHoldACarriedBullet(void)
{
    for (int32_t i = 0; i < 3; ++i)
    {
        m2World* world = Weightless();
        Mover rod = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBox(world, rod, 0.02f, 0.3f);
        m2MotionLocks locks = {.linearX = i == 0, .linearY = i == 1, .angularZ = i == 2};
        m2Body_SetMotionLocks(world, bullet, locks);
        Mover plate = {m2_kinematicBody, {-1.0, -1.0}, {60.0f, 60.0f}, 20.0f, false};
        AddBox(world, plate, 0.3f, 0.3f);
        for (int32_t k = 0; k < 4; ++k)
        {
            Step(world, s_step, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        m2Rot q = m2Body_GetRotation(world, bullet);
        CHECK((p.x == 0.0) == (i == 0), "a lock holds x, and nothing else does");
        CHECK((p.y == 0.0) == (i == 1), "a lock holds y, and nothing else does");
        CHECK((q.s == 0.0f) == (i == 2), "a lock holds the rotation, and nothing else does");
        m2DestroyWorld(world);
    }
}

// A joint that keeps two bodies from colliding keeps a bullet's sweep from
// stopping at the other one.
static void TestJointedBodyDoesNotStopItsBullet(void)
{
    m2World* world = Weightless();
    Mover chassis = {m2_dynamicBody, {0.0, 0.0}, {30.0f, 0.0f}, 0.0f, false};
    m2BodyId car = AddBox(world, chassis, 1.0f, 0.5f);
    Mover inside = {m2_dynamicBody, {0.8, 0.0}, {30.0f, 0.0f}, 0.0f, true};
    m2BodyId wheel = AddBall(world, inside, 0.2f);
    m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
    jd.bodyIdA = car;
    jd.bodyIdB = wheel;
    jd.localAnchorA = (m2Vec2){0.8f, 0.0f};
    m2JointId joint;
    CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "the wheel is jointed");
    for (int32_t k = 0; k < 60; ++k)
    {
        Step(world, s_step, 4);
    }
    CHECK(fabs(m2Body_GetPosition(world, car).x - 30.0) < 0.01, "the car keeps its speed");
    CHECK(fabs(m2Body_GetPosition(world, wheel).x - 30.8) < 0.01, "and so does the wheel");
    m2DestroyWorld(world);
}

// Nor from the body it hangs from, though the two overlap.
static void TestBulletSwingsThroughItsAnchor(void)
{
    m2Pos2 ends[4];
    for (int32_t i = 0; i < 4; ++i)
    {
        m2World* world = Weightless();
        bool moves = i >= 2;
        Mover post = {moves ? m2_kinematicBody : m2_staticBody,
                      {0.0, 0.0},
                      {moves ? 5.0f : 0.0f, 0.0f},
                      0.0f,
                      false};
        m2BodyId anchor = AddBall(world, post, 0.5f);
        Mover bob = {m2_dynamicBody, {0.55, 0.0}, {0.0f, 30.0f}, 0.0f, i % 2 == 1};
        m2BodyId ball = AddBall(world, bob, 0.1f);
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = anchor;
        jd.bodyIdB = ball;
        jd.localAnchorB = (m2Vec2){-0.55f, 0.0f};
        m2JointId joint;
        CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "the ball hangs");
        for (int32_t k = 0; k < 10; ++k)
        {
            Step(world, s_step, 4);
        }
        ends[i] = m2Body_GetPosition(world, ball);
        m2DestroyWorld(world);
    }
    CHECK(ends[0].x == ends[1].x && ends[0].y == ends[1].y, "it swings as a plain body does");
    CHECK(ends[2].x == ends[3].x && ends[2].y == ends[3].y, "and from a post that moves");
}

// Of two targets met at the same time, the bullet goes with the one whose
// shape has the lower slot.
static void TestLowerSlotDecidesATie(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        // The wider one reaches further left, and is the first in one world
        // and the second in the other. The faces that are met lie together.
        float up = i == 0 ? 30.0f : -30.0f;
        m2World* world = Weightless();
        Mover narrow = {m2_kinematicBody, {0.0, 0.0}, {0.0f, up}, 0.0f, false};
        Mover wide = {m2_kinematicBody, {-0.25, 0.0}, {0.0f, -up}, 0.0f, false};
        AddBox(world, i == 0 ? narrow : wide, i == 0 ? 0.125f : 0.375f, 5.0f);
        AddBox(world, i == 0 ? wide : narrow, i == 0 ? 0.375f : 0.125f, 5.0f);
        Mover ball = {m2_dynamicBody, {1.0, 0.0}, {-100.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, ball, 0.05f);
        Step(world, s_step, 4);
        CHECK(m2Body_GetPosition(world, bullet).y > 0.0, "the lower slot takes it");
        m2DestroyWorld(world);
    }
}

// A bullet that follows a faster floor down, with a contact against it, is
// not taken along: it does not go into the floor where that is by then.
static void TestBulletBehindAFasterFloor(void)
{
    m2World* world = Weightless();
    Mover floor = {m2_kinematicBody, {0.0, 0.0}, {0.0f, -40.0f}, 0.0f, false};
    AddBox(world, floor, 5.0f, 0.5f);
    Mover ball = {m2_dynamicBody, {0.0, 0.553}, {0.0f, -30.0f}, 0.0f, true};
    m2BodyId bullet = AddBall(world, ball, 0.05f);
    Step(world, s_step, 4);
    CHECK(world->contacts.manifolds[0].pointCount == 1, "the step began with a contact");
    CHECK(fabs(m2Body_GetPosition(world, bullet).y - (0.553 - 30.0 / 60.0)) < 1.0e-6,
          "the bullet falls at its own speed");
    m2DestroyWorld(world);
}

// Where slow bullets go does not depend on a fast body that they never
// touch: a wheel under their floor.
static void TestSlowBulletsIgnoreAFastNeighbor(void)
{
    uint64_t motion[2] = {M2_HASH_INIT, M2_HASH_INIT};
    for (int32_t i = 0; i < 2; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 10.0f, 0.5f);
        for (int32_t k = 0; k < 24; ++k)
        {
            Mover mover = {m2_dynamicBody,
                           {0.5 * (k % 4) + 0.1 * (k / 4 % 2), 0.4 + 0.5 * (k / 4)},
                           {1.0f, 0.0f},
                           0.0f,
                           true};
            AddBox(world, mover, 0.2f, 0.2f);
        }
        int32_t count = world->bodies.maxBodyIndex;
        Mover wheel = {m2_kinematicBody, {1.0, -3.1}, {0.0f, 0.0f}, i == 0 ? 0.0f : 200.0f, false};
        AddBall(world, wheel, 2.0f);
        for (int32_t k = 0; k < 90; ++k)
        {
            Step(world, s_step, 4);
            motion[i] = m2Hash64(motion[i], world->bodies.transforms,
                                 count * (int32_t)sizeof(world->bodies.transforms[0]));
        }
        m2DestroyWorld(world);
    }
    CHECK(motion[0] == motion[1], "slow bullets move the same");
}

// Steps until the first step that moves the body and returns how far that one
// took it beyond what its velocity after the step says; 0 when none does.
static double Jump(m2World* world, m2BodyId body)
{
    m2Pos2 last = m2Body_GetPosition(world, body);
    m2Vec2 before = m2Body_GetLinearVelocity(world, body);
    for (int32_t k = 0; k < 12; ++k)
    {
        Step(world, s_step, 4);
        m2Pos2 p = m2Body_GetPosition(world, body);
        double reached = p.x - last.x - (double)before.x / 60.0;
        if (fabs(reached) > 1.0e-6)
        {
            return reached;
        }
        last = p;
    }
    return 0.0;
}

// A body that a bullet at rest meets goes on with it by the part of its way
// that its momentum gives the two, and the bullet with it.
static void TestMassesShareTheWay(void)
{
    static const struct
    {
        float bullet; // radii
        float target;
        float speed;
        m2BodyType type;
    } cases[] = {
        {1.0f, 0.05f, 30.0f, m2_dynamicBody}, // the small ball stops at the large one
        {0.05f, 1.0f, 30.0f, m2_dynamicBody}, // and the large one hardly notices
        {0.3f, 0.3f, 30.0f, m2_dynamicBody},    {0.3f, 0.2f, 60.0f, m2_dynamicBody},
        {0.05f, 0.5f, 30.0f, m2_kinematicBody},
    };
    uint32_t seed = 13;
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        double most = 0.0;
        double way = (double)cases[i].speed / 60.0;
        double share = 1.0;
        for (int32_t k = 0; k < SHOTS; ++k)
        {
            m2World* world = Weightless();
            Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
            m2BodyId bullet = AddBall(world, rest, cases[i].bullet);
            double start = (double)(cases[i].bullet + cases[i].target) + (3.0 + Next(&seed)) * way;
            Mover mover = {cases[i].type, {-start, 0.0}, {cases[i].speed, 0.0f}, 0.0f, false};
            m2BodyId target = AddBall(world, mover, cases[i].target);
            double mine = (double)m2Body_GetMass(world, bullet);
            double theirs = (double)m2Body_GetMass(world, target);
            share = cases[i].type == m2_dynamicBody ? theirs / (theirs + mine) : 1.0;
            double jump = Jump(world, bullet);
            double apart =
                m2Body_GetPosition(world, bullet).x - m2Body_GetPosition(world, target).x;
            CHECK(fabs(apart - (double)(cases[i].bullet + cases[i].target)) < 0.006,
                  "the two touch after the step");
            CHECK(jump > -1.0e-6 && jump <= share * way + 1.0e-5,
                  "the bullet goes no further than the masses let it");
            most = jump > most ? jump : most;
            for (int32_t n = 0; n < 8; ++n)
            {
                Step(world, s_step, 4);
            }
            if (cases[i].type == m2_dynamicBody)
            {
                double u = (double)m2Body_GetLinearVelocity(world, bullet).x;
                double v = (double)m2Body_GetLinearVelocity(world, target).x;
                double brought = theirs * (double)cases[i].speed;
                CHECK(fabs(mine * u + theirs * v - brought) < 1.0e-5 * brought,
                      "no momentum comes or goes");
                CHECK(mine * u * u + theirs * v * v < 1.00001 * brought * (double)cases[i].speed,
                      "and no energy comes");
            }
            m2DestroyWorld(world);
        }
        CHECK(most > 0.7 * share * way, "and some go nearly that far");
    }
}

// A chain on a body that moves stops a bullet from its solid side only.
static void TestMovingChainIsOneSided(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = Weightless();
        Mover raft = {m2_kinematicBody, {0.0, 0.0}, {0.0f, 40.0f}, 0.0f, false};
        m2BodyId body = AddMover(world, raft);
        static const m2Vec2 points[4] = {
            {-20.0f, 0.0f}, {-5.0f, 0.0f}, {5.0f, 0.0f}, {20.0f, 0.0f}};
        m2Vec2 turned[4];
        for (int32_t k = 0; k < 4; ++k)
        {
            turned[k] = points[i == 0 ? 3 - k : k];
        }
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = turned;
        cd.count = 4;
        NewChain(world, body, &cd);
        Mover rest = {m2_dynamicBody, {0.0, 1.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        for (int32_t k = 0; k < 6; ++k)
        {
            Step(world, s_step, 4);
        }
        bool taken = m2Body_GetPosition(world, bullet).y > 3.0;
        CHECK(taken == (i == 0), "its solid side takes the bullet, its other one passes");
        m2DestroyWorld(world);
    }
}

// Each of some targets apart is met by the bullet before it, whichever slots
// they have and however many there are.
static void TestEachBulletFindsItsTarget(void)
{
    for (int32_t count = 1; count <= 7; ++count)
    {
        for (int32_t stride = 1; stride <= 3; ++stride)
        {
            m2World* world = Weightless();
            m2BodyId bullets[7];
            for (int32_t k = 0; k < count; ++k)
            {
                // 7 is prime, so each stride gives each place once.
                double x = 10.0 * (double)((k * stride) % 7);
                Mover rest = {m2_dynamicBody, {x, 0.0}, {0.0f, 0.0f}, 0.0f, true};
                bullets[k] = AddBall(world, rest, 0.05f);
                Mover plate = {m2_kinematicBody, {x - 0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
                AddBox(world, plate, 0.02f, 0.5f);
            }
            Step(world, s_step, 4);
            for (int32_t k = 0; k < count; ++k)
            {
                double x = 10.0 * (double)((k * stride) % 7);
                CHECK(m2Body_GetPosition(world, bullets[k]).x > x + 0.5, "it is taken along");
            }
            m2DestroyWorld(world);
        }
    }
}

// The higher dominance goes its whole way, the lower one is held, and so is
// a body that pushes a bullet along a locked axis.
static void TestDominanceAndLocksDecideTheShare(void)
{
    for (int32_t i = 0; i < 4; ++i)
    {
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.3f);
        Mover mover = {m2_dynamicBody, {-1.0, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        m2BodyId target = AddBall(world, mover, 0.3f);
        m2Body_SetDominance(world, target, (int8_t)(i == 1 ? 1 : i == 2 ? -1 : 0));
        m2MotionLocks locks = {.linearX = i == 3};
        m2Body_SetMotionLocks(world, bullet, locks);
        Step(world, s_step, 4);
        // They meet 0.4 m along the way of 1 m.
        double share = i == 0 ? 0.5 : i == 1 ? 1.0 : 0.0;
        CHECK(fabs(m2Body_GetPosition(world, target).x - (-0.6 + 0.6 * share)) < 0.006,
              "the target gets as far as its share");
        CHECK(fabs(m2Body_GetPosition(world, bullet).x - 0.6 * share) < 0.006,
              "and the bullet with it");
        m2DestroyWorld(world);
    }
}

// What a bullet and its target do not touch stays where it is, to the bit.
static void TestNothingElseMoves(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = Weightless();
        double back = 3.0 + 0.011 * i;
        // A ball that passes half a meter beside a rod, inside its circle.
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId rod = AddBox(world, rest, 1.0f, 0.02f);
        Mover ball = {m2_kinematicBody, {-back, 0.55}, {40.0f, 0.0f}, 0.0f, false};
        AddBall(world, ball, 0.05f);
        // A fast body that a wall stops before a bullet behind it.
        Mover slab = {m2_staticBody, {0.0, 20.0}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, slab, 0.02f, 3.0f);
        rest.position = (m2Pos2){0.3, 20.0};
        m2BodyId behind = AddBall(world, rest, 0.05f);
        Mover fast = {m2_dynamicBody, {-back, 20.0}, {80.0f, 0.0f}, 0.0f, false};
        AddBall(world, fast, 0.1f);
        // One that the wall stops at once, and a bullet behind its back.
        fast.position.x = -0.6 - 0.005 * i;
        fast.position.y = 22.0;
        AddBall(world, fast, 0.1f);
        rest.position = (m2Pos2){-1.1, 22.0};
        m2BodyId left = AddBall(world, rest, 0.05f);
        // A row of bricks that touch, and a bullet into the first.
        m2BodyId bricks[4];
        rest.bullet = false;
        for (int32_t k = 0; k < 4; ++k)
        {
            rest.position = (m2Pos2){0.2 + 0.4 * k, 40.0};
            bricks[k] = AddBox(world, rest, 0.2f, 0.2f);
        }
        Mover shot = {m2_dynamicBody, {-back, 40.0}, {200.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        for (int32_t k = 0; k < 12; ++k)
        {
            double still = m2Body_GetPosition(world, bricks[0]).x;
            bool hit = m2Body_GetLinearVelocity(world, bullet).x < 199.0f;
            Step(world, s_step, 4);
            CHECK(hit || m2Body_GetLinearVelocity(world, bullet).x < 199.0f ||
                      m2Body_GetPosition(world, bricks[0]).x == still,
                  "a brick is not shoved before it is pushed");
            for (int32_t n = 1; n < 4; ++n)
            {
                double apart = m2Body_GetPosition(world, bricks[n]).x -
                               m2Body_GetPosition(world, bricks[n - 1]).x;
                CHECK(apart > 0.4 - 0.02, "nor any brick into the next");
            }
        }
        m2Pos2 p = m2Body_GetPosition(world, rod);
        CHECK(p.x == 0.0 && p.y == 0.0 && m2Body_GetRotation(world, rod).s == 0.0f,
              "a rod passed at a distance stays");
        p = m2Body_GetPosition(world, behind);
        CHECK(p.x == 0.3 && p.y == 20.0, "a bullet behind a wall stays");
        CHECK(m2Body_GetPosition(world, left).x == -1.1, "one left behind too");
        CHECK(m2Body_GetPosition(world, bullet).x < 0.2, "and the last one hits the bricks");
        m2DestroyWorld(world);
    }
}

// A bullet on a floor under a body that falls on it: neither goes into the
// floor, and a flat one is not turned into it.
static void TestFloorHoldsBoth(void)
{
    uint32_t seed = 17;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 50.0f, 0.5f);
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, {0.0f, 0.0f}, 0.0f, true};
        bool flat = i % 2 == 0;
        m2BodyId bullet = flat ? AddBox(world, rest, 0.5f, 0.05f) : AddBall(world, rest, 0.05f);
        bool kinematic = i % 4 >= 2;
        double height = 0.6 + 30.0 * (6.0 + Next(&seed)) / 60.0;
        Mover falls = {kinematic ? m2_kinematicBody : m2_dynamicBody,
                       {flat ? 0.4 : 0.02, height},
                       {0.0f, -30.0f},
                       kinematic ? 60.0f : 0.0f,
                       false};
        m2BodyId ball = AddBall(world, falls, 0.5f);
        for (int32_t k = 0; k < 7; ++k)
        {
            Step(world, s_step, 4);
            m2Pos2 p = m2Body_GetPosition(world, bullet);
            float turn = fabsf(m2Body_GetRotation(world, bullet).s);
            CHECK(p.y > 0.05 - 0.03, "the floor holds the bullet");
            CHECK(!flat || !kinematic || turn < 0.03f, "and keeps a flat one from turning");
            CHECK(kinematic || m2Body_GetPosition(world, ball).y > 0.55, "and it the ball");
        }
        m2DestroyWorld(world);
    }
}

// A kinematic body that presses a bullet against a floor at a slant takes it
// along the floor.
static void TestPressedBulletGoesAlongItsFloor(void)
{
    uint32_t seed = 19;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 50.0f, 0.5f);
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        double time = (6.0 + Next(&seed)) / 60.0;
        Mover plow = {
            m2_kinematicBody, {-0.2 - 60.0 * time, 0.5 + 6.0 * time}, {60.0f, -6.0f}, 0.0f, false};
        m2BodyId pusher = AddBox(world, plow, 0.02f, 0.6f);
        for (int32_t k = 0; k < 7; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).x > m2Body_GetPosition(world, pusher).x,
              "the bullet goes along the floor");
        m2DestroyWorld(world);
    }
}

// A bullet in a groove whose sides stand at 60 degrees, and a kinematic ball
// that falls into it at a slant: neither side gives way to the other.
static void TestGrooveHoldsItsBullet(void)
{
    uint32_t seed = 23;
    const double c60 = 0.5;
    const double s60 = 0.8660254037844386;
    int32_t met = 0;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        for (int32_t side = -1; side <= 1; side += 2)
        {
            // Its upper face goes up from the origin to this side.
            m2Pos2 at = {(double)side * (c60 + 0.25 * s60), s60 - 0.25 * c60};
            Mover slab = {m2_staticBody, at, {0.0f, 0.0f}, 0.0f, false};
            m2BodyId body = AddBox(world, slab, 2.0f, 0.25f);
            m2Body_SetTransform(world, body, at, (m2Rot){(float)c60, (float)(side * s60)});
        }
        Mover rest = {m2_dynamicBody, {0.0, 0.1}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        double time = (6.0 + Next(&seed)) / 60.0;
        float slant = (float)(i % 5) * 6.0f - 12.0f;
        Mover falls = {m2_kinematicBody,
                       {-(double)slant * time, 0.65 + 30.0 * time},
                       {slant, -30.0f},
                       0.0f,
                       false};
        AddBall(world, falls, 0.5f);
        for (int32_t k = 0; k < 8; ++k)
        {
            Step(world, s_step, 4);
            m2Vec2 v = m2Body_GetLinearVelocity(world, bullet);
            if (v.x * v.x + v.y * v.y > 1.0f)
            {
                met += 1; // the contact pushes from here on, as with any body
                break;
            }
            m2Pos2 p = m2Body_GetPosition(world, bullet);
            CHECK(p.y * c60 - fabs(p.x) * s60 > 0.05 - 0.008, "it is taken into neither side");
        }
        m2DestroyWorld(world);
    }
    CHECK(met == SHOTS, "and the ball meets it each time");
}

// Whatever does not move holds a bullet and what it goes with: a wall, a
// kinematic door that rests, a crate that sleeps.
static void TestWhatStandsHoldsBoth(void)
{
    static const m2BodyType types[] = {m2_staticBody, m2_kinematicBody, m2_dynamicBody};
    for (int32_t i = 0; i < 6; ++i)
    {
        m2World* world = Weightless();
        Mover door = {types[i % 3], {0.55, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        m2BodyId stands = AddBox(world, door, 0.05f, 2.0f);
        if (types[i % 3] == m2_dynamicBody)
        {
            m2Body_SetAwake(world, stands, false);
        }
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        bool kinematic = i >= 3;
        Mover comes = {kinematic ? m2_kinematicBody : m2_dynamicBody,
                       {-1.0, 0.0},
                       {120.0f, 0.0f},
                       0.0f,
                       false};
        m2BodyId target = AddBall(world, comes, 0.5f);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(x > 0.44 && x < 0.456, "it goes up to what stands");
        double behind = x - m2Body_GetPosition(world, target).x;
        CHECK(kinematic ? behind < 0.0 : behind > 0.54, "a dynamic body stays behind it");
        m2DestroyWorld(world);
    }
}

// What can hold a bullet, one at a time, in TestNoHolderIsBroken.
typedef enum Holder
{
    HOLDER_LOCK_ON_SLOPE,  // locked along y, on a slope of 45 degrees
    HOLDER_LIFT_UP,        // a kinematic floor that comes up
    HOLDER_LIFT_DOWN,      // and one that goes down
    HOLDER_PLATE,          // an awake plate that it touches
    HOLDER_PLATE_APART,    // and one a little behind it
    HOLDER_BULLET,         // another bullet that it touches
    HOLDER_PIN,            // a revolute joint to a static body
    HOLDER_ROPE,           // a rope to a body that is awake
    HOLDER_JOINTED_TARGET, // the target's joint to a body that goes with it
    HOLDER_COUNT
} Holder;

typedef struct HeldBullet
{
    m2World* world;
    m2BodyId bullet;
    m2BodyId target;
    m2BodyId other; // what holds it
} HeldBullet;

static HeldBullet HoldBullet(Holder holder, m2BodyType type, double time)
{
    HeldBullet h;
    h.world = Weightless();
    float lift = holder == HOLDER_LIFT_UP ? 5.0f : holder == HOLDER_LIFT_DOWN ? -5.0f : 0.0f;
    bool falls = lift != 0.0f;
    Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, lift}, 0.0f, true};
    h.bullet = AddBall(h.world, rest, 0.05f);
    m2Vec2 speed = falls ? (m2Vec2){0.0f, -30.0f} : (m2Vec2){30.0f, 0.0f};
    // It would meet the bullet at the given time.
    m2Pos2 from = {-(double)speed.x * time - (falls ? 0.0 : 0.35),
                   (double)(lift - speed.y) * time + (falls ? 0.35 : 0.0)};
    Mover comes = {type, from, speed, 0.0f, false};
    h.target = AddBall(h.world, comes, 0.3f);
    h.other = h.bullet;
    Mover other = {m2_dynamicBody, {0.0, 0.0}, {0.0f, lift}, 0.0f, false};
    const double r = 0.05;
    const double s45 = 0.7071067811865476;
    switch (holder)
    {
    case HOLDER_LOCK_ON_SLOPE:
    {
        m2MotionLocks locks = {.linearY = true};
        m2Body_SetMotionLocks(h.world, h.bullet, locks);
        other.type = m2_staticBody;
        other.position = (m2Pos2){(r + 0.25) * s45, -(r + 0.25) * s45};
        h.other = AddBox(h.world, other, 3.0f, 0.25f);
        m2Body_SetTransform(h.world, h.other, other.position, (m2Rot){(float)s45, (float)s45});
        break;
    }
    case HOLDER_LIFT_UP:
    case HOLDER_LIFT_DOWN:
        other.type = m2_kinematicBody;
        other.position.y = -r - 0.25;
        h.other = AddBox(h.world, other, 3.0f, 0.25f);
        break;
    case HOLDER_PLATE:
    case HOLDER_PLATE_APART:
        other.position.x = (holder == HOLDER_PLATE ? r : 0.15) + 0.02;
        h.other = AddBox(h.world, other, 0.02f, 0.5f);
        break;
    case HOLDER_BULLET:
        other.position.x = 2.0 * r;
        other.bullet = true;
        h.other = AddBall(h.world, other, (float)r);
        break;
    case HOLDER_PIN:
    {
        other.type = m2_staticBody;
        other.position.y = 0.5;
        h.other = AddBall(h.world, other, 0.1f);
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = h.other;
        jd.bodyIdB = h.bullet;
        jd.localAnchorB = (m2Vec2){0.0f, 0.5f};
        m2JointId joint;
        CHECK(m2CreateRevoluteJoint(h.world, &jd, &joint) == m2_success, "it is pinned");
        break;
    }
    case HOLDER_ROPE:
    {
        other.position.y = 0.5;
        h.other = AddBall(h.world, other, 0.1f);
        m2DistanceJointDef jd = m2DefaultDistanceJointDef();
        jd.bodyIdA = h.other;
        jd.bodyIdB = h.bullet;
        jd.length = 0.5f;
        jd.maxLength = 0.5f;
        jd.enableSpring = true;
        m2JointId joint;
        CHECK(m2CreateDistanceJoint(h.world, &jd, &joint) == m2_success, "it is tied");
        break;
    }
    case HOLDER_JOINTED_TARGET:
    {
        other.position = (m2Pos2){from.x, from.y + 0.8};
        other.velocity = speed;
        h.other = AddBall(h.world, other, 0.2f);
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = h.other;
        jd.bodyIdB = h.target;
        jd.localAnchorB = (m2Vec2){0.0f, 0.8f};
        m2JointId joint;
        CHECK(m2CreateRevoluteJoint(h.world, &jd, &joint) == m2_success, "they are jointed");
        break;
    }
    case HOLDER_COUNT:
        break;
    }
    return h;
}

// How far the holder is broken: meters into it, past it, or off the joint.
static double Broken(const HeldBullet* h, Holder holder)
{
    m2Pos2 p = m2Body_GetPosition(h->world, h->bullet);
    m2Pos2 o = m2Body_GetPosition(h->world, h->other);
    double dx = p.x - o.x;
    double dy = p.y - o.y;
    switch (holder)
    {
    case HOLDER_LOCK_ON_SLOPE:
        return fmax(fabs(p.y), (p.x - p.y) * 0.7071067811865476);
    case HOLDER_LIFT_UP:
    case HOLDER_LIFT_DOWN:
        return 0.3 - dy;
    case HOLDER_PLATE:
    case HOLDER_PLATE_APART:
        return dx + 0.07;
    case HOLDER_BULLET:
        return dx + 0.1;
    case HOLDER_PIN:
        return hypot(dx, dy + 0.5);
    case HOLDER_ROPE:
        return hypot(dx, dy) - 0.5;
    case HOLDER_JOINTED_TARGET:
    {
        m2Pos2 t = m2Body_GetPosition(h->world, h->target);
        return hypot(t.x - o.x, t.y + 0.8 - o.y);
    }
    case HOLDER_COUNT:
        break;
    }
    return 0.0;
}

// Whether two bodies of one shape each had a contact in the last step.
static bool Touched(const m2World* world, m2BodyId a, m2BodyId b)
{
    return m2TouchingPair(world, world->bodies.bodyShapeHead[a.index1 - 1],
                          world->bodies.bodyShapeHead[b.index1 - 1]) >= 0;
}

// Going with a body never takes a bullet, or that body, through what holds
// it, off its joints or along its locks: not by more than rounding, until the
// contact pushes and the solver has its say.
static void TestNoHolderIsBroken(void)
{
    uint32_t seed = 29;
    for (int32_t i = 0; i < 2 * HOLDER_COUNT * PHASES; ++i)
    {
        Holder holder = (Holder)(i / 2 % HOLDER_COUNT);
        bool kinematic = i % 2 == 1;
        if (kinematic && holder == HOLDER_JOINTED_TARGET)
        {
            continue; // a joint holds no kinematic body
        }
        HeldBullet h = HoldBullet(holder, kinematic ? m2_kinematicBody : m2_dynamicBody,
                                  (6.0 + Next(&seed)) / 60.0);
        bool pushed = false;
        for (int32_t k = 0; k < 12 && !pushed; ++k)
        {
            Step(h.world, s_step, 4);
            pushed = Touched(h.world, h.bullet, h.target);
            CHECK(pushed || Broken(&h, holder) < 0.002, "what holds a bullet still does");
        }
        CHECK(pushed || kinematic, "and a dynamic body meets it");
        m2DestroyWorld(h.world);
    }
}

// Two holders at once: a lock along y, and with it a slope, a plate that both
// touch, or a sleeping crate a little ahead.
static void TestPairsOfHoldersHold(void)
{
    static const double root = 0.7071067811865476;
    uint32_t seed = 53;
    for (int32_t i = 0; i < 6 * PHASES; ++i)
    {
        int32_t second = i % 3;
        bool kinematic = i / 3 % 2 == 1;
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        m2MotionLocks locks = {.linearY = true};
        m2Body_SetMotionLocks(world, bullet, locks);
        double ahead = second == 2 ? 0.12 : 0.05;
        Mover holds = {second == 0 ? m2_staticBody : m2_dynamicBody,
                       {ahead + 0.03, 0.0},
                       {0.0f, 0.0f},
                       0.0f,
                       false};
        if (second == 0)
        {
            holds.position = (m2Pos2){(ahead + 0.03) * root, -(ahead + 0.03) * root};
        }
        m2BodyId holder = AddBox(world, holds, 0.03f, 2.0f);
        if (second == 0)
        {
            m2Body_SetTransform(world, holder, holds.position, (m2Rot){(float)root, -(float)root});
        }
        m2Body_SetAwake(world, holder, second != 2);
        double away = 0.25 + 30.0 * (6.0 + Next(&seed)) / 60.0;
        Mover comes = {kinematic ? m2_kinematicBody : m2_dynamicBody,
                       {-away * root, -away * root},
                       {(float)(30.0 * root), (float)(30.0 * root)},
                       0.0f,
                       false};
        if (second == 0)
        {
            comes.position = (m2Pos2){-away, 0.0};
            comes.velocity = (m2Vec2){30.0f, 0.0f};
        }
        m2BodyId target = AddBall(world, comes, 0.2f);
        for (int32_t k = 0; k < 9 && !Touched(world, bullet, target); ++k)
        {
            Step(world, s_step, 4);
            m2Pos2 p = m2Body_GetPosition(world, bullet);
            double into = second == 0 ? (p.x - p.y) * root + 0.05 - ahead : p.x + 0.05 - ahead;
            CHECK(p.y == 0.0, "the lock holds");
            CHECK(Touched(world, bullet, target) || into < 0.002, "and so does the other");
        }
        m2DestroyWorld(world);
    }
}

// A bullet on a joint is swept in its substeps against what moves: it does
// not fly through a thin plate that comes toward it.
static void TestJointedBulletMeetsInItsSubsteps(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = Weightless();
        Mover flies = {m2_dynamicBody, {0.0, 0.0}, {100.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, flies, 0.05f);
        flies.position.y = 5.0;
        flies.bullet = false;
        m2BodyId partner = AddBall(world, flies, 0.05f);
        m2MotorJointDef jd = m2DefaultMotorJointDef();
        jd.bodyIdA = partner;
        jd.bodyIdB = bullet;
        jd.linearOffset = (m2Vec2){0.0f, -5.0f};
        m2JointId joint;
        CHECK(m2CreateMotorJoint(world, &jd, &joint) == m2_success, "they fly together");
        Mover plate = {m2_kinematicBody, {8.0 + 0.03 * i, 0.0}, {-1.0f, 0.0f}, 0.0f, false};
        m2BodyId wall = AddBox(world, plate, 0.02f, 0.5f);
        for (int32_t k = 0; k < 9; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).x < m2Body_GetPosition(world, wall).x,
              "it stops at the plate");
        m2DestroyWorld(world);
    }
}

// A heavier body that comes at a bullet takes it along, but not through what
// is behind it: a lift under a thin ceiling, or a heavy crate before a thin
// wall, while another body meets the bullet from the side.
static void TestPushIsSwept(void)
{
    uint32_t seed = 61;
    for (int32_t i = 0; i < 8 * PHASES; ++i)
    {
        bool lift = i % 2 == 0;
        float speed = i / 2 % 2 == 0 ? 12.0f : 30.0f;
        m2World* world = Weightless();
        Mover flies = {m2_dynamicBody, {0.0, 0.0}, {0.0f, speed}, 0.0f, true};
        m2BodyId bullet = AddBall(world, flies, 0.05f);
        Mover pushes = {
            lift ? m2_kinematicBody : m2_dynamicBody, {0.0, -0.15}, {0.0f, speed}, 0.0f, false};
        AddBox(world, pushes, 2.0f, 0.1f);
        int32_t steps = 6 + i % 3;
        // Met in the first half of a step, and at the ceiling in the other.
        double time = (steps + 0.5 * Next(&seed)) / 60.0;
        double ceiling = (steps + 0.6 + 0.3 * Next(&seed)) * (double)speed / 60.0 + 0.05;
        Mover stands = {m2_staticBody, {0.0, ceiling + 0.01}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, stands, 4.0f, 0.01f);
        double away = 0.15 + 30.0 * time;
        Mover comes = {m2_kinematicBody, {-away, (double)speed * time}, {30.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.1f);
        for (int32_t k = 0; k < steps + 1; ++k)
        {
            Step(world, s_step, 4);
            CHECK(m2Body_GetPosition(world, bullet).y < ceiling, "it stays below the ceiling");
        }
        m2DestroyWorld(world);
    }
}

// To let a lift rise whose top leans by a degree, a bullet with a locked axis
// would have to go sixty times as far aside, here through the body that it
// met. It stays where they met instead.
static void TestLeaningLiftDoesNotThrow(void)
{
    uint32_t seed = 71;
    for (int32_t i = 0; i < PHASES; ++i)
    {
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        m2MotionLocks locks = {.linearY = true};
        m2Body_SetMotionLocks(world, bullet, locks);
        m2Rot lean = {0.99984769515f, 0.01745240644f};
        Mover rises = {m2_kinematicBody,
                       {0.15 * (double)lean.s, -0.15 * (double)lean.c},
                       {0.0f, 0.5f},
                       0.0f,
                       false};
        m2BodyId lift = AddBox(world, rises, 3.0f, 0.1f);
        m2Body_SetTransform(world, lift, rises.position, lean);
        double away = 0.2 + 0.2 * Next(&seed);
        Mover comes = {m2_kinematicBody, {-away, 0.06}, {30.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.1f);
        Step(world, s_step, 4);
        CHECK(m2Body_GetPosition(world, bullet).x > -0.01, "it is not thrown through the body");
        m2DestroyWorld(world);
    }
}

// A stream of balls drives a box that is a bullet. Some get deep into it, and
// none of them may hold it where it is.
static void TestDeepNeighborsDoNotHoldTheBullet(void)
{
    m2World* world = Weightless();
    Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
    m2BodyId box = AddBox(world, rest, 1.0f, 1.0f);
    for (int32_t i = 0; i < 100; ++i)
    {
        Mover ball = {
            m2_dynamicBody, {-1.2 - 0.37 * i, 0.3 * sin(i * 1.7)}, {30.0f, 0.0f}, 0.0f, false};
        AddBall(world, ball, 0.05f);
    }
    int32_t still = 0;
    for (int32_t k = 0; k < 120; ++k)
    {
        double before = m2Body_GetPosition(world, box).x;
        Step(world, s_step, 4);
        bool moved = m2Body_GetPosition(world, box).x > before + 1.0e-6;
        still = moved || m2Body_GetLinearVelocity(world, box).x < 1.0f ? 0 : still + 1;
        CHECK(still < 5, "the box goes on");
    }
    m2DestroyWorld(world);
}

// A bullet rests on a plate or a chain that sinks, stands, rises or slides,
// and a heavy ball comes down on it: it stays on top. Whichever of the two has
// the lower slot.
static void TestMovingFloorHoldsPressedBullet(void)
{
    uint32_t seed = 73;
    for (int32_t i = 0; i < 24 * PHASES; ++i)
    {
        m2World* world = Weightless();
        m2Vec2 way = {i / 6 % 2 == 0 ? 0.0f : 5.0f, (float)(5 * (i / 2 % 3) - 5)};
        double e = (6.0 + Next(&seed)) / 60.0;
        Mover falls = {m2_dynamicBody, {0.0, 0.4 + 30.0 * e}, {way.x, way.y - 30.0f}, 0.0f, false};
        m2BodyId ball = m2_nullBodyId;
        if (i / 12 % 2 == 1)
        {
            ball = AddBall(world, falls, 0.3f);
        }
        Mover moves = {m2_kinematicBody, {0.0, 0.0}, way, 0.0f, false};
        m2BodyId floor;
        if (i % 2 == 0)
        {
            moves.position.y = -0.02;
            floor = AddBox(world, moves, 3.0f, 0.02f);
        }
        else
        {
            floor = AddMover(world, moves);
            m2Vec2 points[4] = {{20.0f, -5.0f}, {3.0f, 0.0f}, {-3.0f, 0.0f}, {-20.0f, -5.0f}};
            m2ChainDef cd = m2DefaultChainDef();
            cd.points = points;
            cd.count = 4;
            m2ChainId chain;
            CHECK(m2CreateChain(world, floor, &cd, &chain) == m2_success, "it has a chain");
        }
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, way, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        if (i / 12 % 2 == 0)
        {
            ball = AddBall(world, falls, 0.3f);
        }
        m2MassData mass = m2Body_GetMassData(world, ball);
        float times = (i % 5 == 0 ? 1000.0f : 10.0f) * m2Body_GetMass(world, bullet) / mass.mass;
        mass.mass *= times;
        mass.centralInertia *= times;
        m2Body_SetMassData(world, ball, mass);
        for (int32_t k = 0; k < 30; ++k)
        {
            Step(world, s_step, 4);
            m2Pos2 p = m2Body_GetPosition(world, bullet);
            m2Pos2 q = m2Body_GetPosition(world, floor);
            CHECK(p.y > q.y || fabs(p.x - q.x) > 2.9, "it stays on top");
        }
        m2DestroyWorld(world);
    }
}

// A restore in every step beside a world that runs on, with long bullets that
// tumble on a thin floor: what a restore clears must not show.
static void TestRestoreKeepsPressedBullets(void)
{
    uint32_t seed = 67;
    m2WorldDef def = m2DefaultWorldDef();
    m2World* runs = NewWorld(&def);
    m2World* restored = NewWorld(&def);
    m2World* worlds[2] = {runs, restored};
    for (int32_t w = 0; w < 2; ++w)
    {
        seed = 67;
        Mover floor = {m2_staticBody, {0.0, -0.02}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(worlds[w], floor, 60.0f, 0.02f);
        for (int32_t i = 0; i < SHOTS; ++i)
        {
            float spin = (float)(60.0 * Next(&seed) - 30.0);
            Mover stick = {m2_dynamicBody,
                           {1.5 * i - 45.0, 0.3 + Next(&seed)},
                           {0.0f, (float)(-4.0 * Next(&seed))},
                           spin,
                           true};
            AddBox(worlds[w], stick, 0.5f, 0.03f);
        }
    }
    int64_t size = SnapshotBytes(restored);
    for (int32_t k = 0; k < 90; ++k)
    {
        int64_t capacity = SnapshotBytes(restored);
        size = capacity > size ? capacity : size;
        void* bytes = malloc((size_t)size);
        CHECK(bytes != NULL && Snapshot(restored, bytes, size) > 0 &&
                  Restore(restored, bytes, size),
              "it restores");
        free(bytes);
        Step(runs, s_step, 4);
        Step(restored, s_step, 4);
        CHECK(m2World_Hash(runs) == m2World_Hash(restored), "both go on alike");
    }
    m2DestroyWorld(runs);
    m2DestroyWorld(restored);
}

// A jointed body goes on whatever the bullet does: it takes a lighter bullet
// along and leaves a heavier one where it was.
static void TestJointedBodyGoesOn(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        float mine = i == 0 ? 0.1f : 0.5f;
        float other = i == 0 ? 0.3f : 0.1f;
        m2BodyId bullet = AddBall(world, rest, mine);
        Mover comes = {m2_dynamicBody, {-0.6 - 0.2, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        comes.position.x = -(double)(mine + other) - 0.2;
        m2BodyId target = AddBall(world, comes, other);
        comes.position.y = 5.0;
        m2BodyId partner = AddBall(world, comes, other);
        m2MotorJointDef jd = m2DefaultMotorJointDef();
        jd.bodyIdA = partner;
        jd.bodyIdB = target;
        jd.linearOffset = (m2Vec2){0.0f, -5.0f};
        m2JointId joint;
        CHECK(m2CreateMotorJoint(world, &jd, &joint) == m2_success, "they fly together");
        Step(world, s_step, 4);
        CHECK(fabs(m2Body_GetPosition(world, target).x - (comes.position.x + 1.0)) < 1.0e-3,
              "the body ends its way");
        CHECK(fabs(m2Body_GetPosition(world, bullet).x - (i == 0 ? 0.8 : 0.0)) < 0.006,
              "a lighter bullet with it, a heavier one not");
        m2DestroyWorld(world);
    }
}

// A bullet locked along x that a kinematic body would take out of its own way
// along y stays where the step took it, in the body.
static void TestLockedBulletStaysInTheBody(void)
{
    m2World* world = Weightless();
    Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
    m2BodyId bullet = AddBall(world, rest, 0.05f);
    m2MotionLocks locks = {.linearX = true};
    m2Body_SetMotionLocks(world, bullet, locks);
    Mover comes = {m2_kinematicBody, {0.134, 0.345}, {-18.0f, -19.2f}, 0.0f, false};
    m2BodyId target = AddBall(world, comes, 0.3f);
    Step(world, s_step, 4);
    CHECK(fabs(m2Body_GetPosition(world, bullet).y) < 1.0e-6, "it is not taken past it");
    Step(world, s_step, 4);
    CHECK(Touched(world, bullet, target), "so that their contact begins");
    m2DestroyWorld(world);
}

// A thin plate that comes toward the bullet from its far side holds it: one
// that is past its place by the end of the step, and one that comes to its
// way only after the two have gone their share.
static void TestComingPlateStopsTheWay(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover comes = {
            i == 0 ? m2_kinematicBody : m2_dynamicBody, {-0.16, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.05f);
        Mover plate = {m2_kinematicBody, {i == 0 ? 0.5 : 1.2, 0.0}, {-66.0f, 0.0f}, 0.0f, false};
        AddBox(world, plate, 0.02f, 0.5f);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        // The first pair meets with the bullet at 0.17 m.
        CHECK(i == 0 ? x > 0.15 && x < 0.18 : x > 0.0 && x < 0.04, "it does not pass the plate");
        m2DestroyWorld(world);
    }
}

// A joint that only filters holds nothing: its bullet goes along as a free
// one does, to the bit.
static void TestFilterJointHoldsNothing(void)
{
    m2Pos2 ends[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = Weightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        rest.position.y = 5.0;
        m2BodyId other = AddBall(world, rest, 0.05f);
        if (i == 1)
        {
            m2FilterJointDef jd = m2DefaultFilterJointDef();
            jd.bodyIdA = other;
            jd.bodyIdB = bullet;
            m2JointId joint;
            CHECK(m2CreateFilterJoint(world, &jd, &joint) == m2_success, "it filters");
        }
        Mover comes = {m2_kinematicBody, {-0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.3f);
        Step(world, s_step, 4);
        ends[i] = m2Body_GetPosition(world, bullet);
        m2DestroyWorld(world);
    }
    CHECK(ends[0].x > 0.8 && ends[0].x == ends[1].x, "it goes along all the same");
}

typedef struct Rolling
{
    Mover mover; // its velocity is given once the contacts are there
    float radius;
} Rolling;

// Where some balls end a step in which they move, after one that only begins
// their contacts, in a world that makes them in this order or in reverse.
static void EndOfStep(const Rolling* balls, int32_t count, bool reverse, m2Pos2* ends)
{
    m2World* world = Weightless();
    m2BodyId ids[8];
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t which = reverse ? count - 1 - k : k;
        Mover still = balls[which].mover;
        still.velocity = (m2Vec2){0.0f, 0.0f};
        ids[which] = AddBall(world, still, balls[which].radius);
    }
    Step(world, s_step, 4);
    for (int32_t k = 0; k < count; ++k)
    {
        m2Body_SetLinearVelocity(world, ids[k], balls[k].mover.velocity);
    }
    Step(world, s_step, 4);
    for (int32_t k = 0; k < count; ++k)
    {
        ends[k] = m2Body_GetPosition(world, ids[k]);
    }
    m2DestroyWorld(world);
}

// A bullet that a body stops is not pushed into it by a lighter one that
// follows it and touches it.
static void TestLighterNeighborDoesNotPush(void)
{
    // They meet halfway through the step, when the bullet has gone 0.1 m.
    static const Rolling balls[] = {
        {{m2_dynamicBody, {0.0, 0.0}, {12.0f, 0.0f}, 0.0f, true}, 0.05f},
        {{m2_dynamicBody, {-0.09, 0.0}, {12.0f, 0.0f}, 0.0f, false}, 0.04f},
        {{m2_kinematicBody, {0.75, 0.0}, {-36.0f, 0.0f}, 0.0f, false}, 0.3f},
    };
    m2Pos2 ends[3];
    EndOfStep(balls, 3, false, ends);
    CHECK(ends[0].x < 0.106, "it stays where it was met");
}

// A joint that only filters keeps a bullet from meeting the other body.
static void TestFilteredBodyIsNotMet(void)
{
    m2World* world = Weightless();
    Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
    m2BodyId bullet = AddBall(world, rest, 0.05f);
    Mover comes = {m2_kinematicBody, {-0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
    m2BodyId other = AddBall(world, comes, 0.3f);
    m2FilterJointDef jd = m2DefaultFilterJointDef();
    jd.bodyIdA = other;
    jd.bodyIdB = bullet;
    m2JointId joint;
    CHECK(m2CreateFilterJoint(world, &jd, &joint) == m2_success, "it filters");
    for (int32_t k = 0; k < 3; ++k)
    {
        Step(world, s_step, 4);
    }
    CHECK(m2Body_GetPosition(world, bullet).x == 0.0, "it goes through");
    m2DestroyWorld(world);
}

// Bullets that hold each other or that lie on what another bullet stops end
// alike whichever slots they have.
static void TestSlotsDoNotShow(void)
{
    static const Rolling pair[] = {
        // Two that touch: one is taken down and away, one pushed at it.
        {{m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true}, 0.05f},
        {{m2_dynamicBody, {0.1, 0.0}, {0.0f, 0.0f}, 0.0f, true}, 0.05f},
        {{m2_dynamicBody, {0.13, 0.4}, {-30.0f, -60.0f}, 0.0f, false}, 0.05f},
        {{m2_dynamicBody, {0.75, 0.0}, {-60.0f, 0.0f}, 0.0f, false}, 0.3f},
    };
    static const Rolling stack[] = {
        // One on a ball that another stops, and a ball that comes down on it.
        {{m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true}, 0.3f},
        {{m2_dynamicBody, {0.0, 0.8}, {0.0f, -60.0f}, 0.0f, false}, 0.3f},
        {{m2_dynamicBody, {0.0, 1.15}, {0.0f, -60.0f}, 0.0f, true}, 0.05f},
        {{m2_dynamicBody, {0.0, 1.6}, {0.0f, -120.0f}, 0.0f, false}, 0.3f},
    };
    const Rolling* scenes[] = {pair, stack};
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Pos2 ends[2][4];
        EndOfStep(scenes[i], 4, false, ends[0]);
        EndOfStep(scenes[i], 4, true, ends[1]);
        for (int32_t k = 0; k < 4; ++k)
        {
            CHECK(fabs(ends[0][k].x - ends[1][k].x) < 1.0e-5 &&
                      fabs(ends[0][k].y - ends[1][k].y) < 1.0e-5,
                  "the slots do not show");
        }
    }
}

// A body a thousand times as heavy that falls straight onto a bullet does not
// press it into the floor for good.
static void TestHeavyBodyLeavesTheBulletOnItsFloor(void)
{
    uint32_t seed = 31;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 50.0f, 0.5f);
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        double time = (6.0 + Next(&seed)) / 60.0;
        Mover falls = {m2_dynamicBody, {0.0, 0.4 + 30.0 * time}, {0.0f, -30.0f}, 0.0f, false};
        m2BodyId ball = AddBall(world, falls, 0.3f);
        m2MassData mass = m2Body_GetMassData(world, ball);
        float times = 1000.0f * m2Body_GetMass(world, bullet) / mass.mass;
        mass.mass *= times;
        mass.centralInertia *= times;
        m2Body_SetMassData(world, ball, mass);
        for (int32_t k = 0; k < 60; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).y > 0.0, "it is still on the floor");
        m2DestroyWorld(world);
    }
}

// A heavy body that comes down on a bullet on a thin floor, at speeds that
// move the bullet too little in a substep for its sweep there, does not press
// it through.
static void TestThinFloorHoldsPressedBullet(void)
{
    static const float speeds[] = {2.0f, 5.0f, 10.0f, 30.0f};
    uint32_t seed = 41;
    for (int32_t i = 0; i < 4 * PHASES; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Mover floor = {m2_staticBody, {0.0, -0.02}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 20.0f, 0.02f);
        Mover rest = {m2_dynamicBody, {0.0, 0.05}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        float speed = speeds[i % 4];
        double time = (6.0 + Next(&seed)) / 60.0;
        Mover falls = {
            m2_dynamicBody, {0.0, 0.4 + (double)speed * time}, {0.0f, -speed}, 0.0f, false};
        m2BodyId ball = AddBall(world, falls, 0.3f);
        m2MassData mass = m2Body_GetMassData(world, ball);
        float times = 100.0f * m2Body_GetMass(world, bullet) / mass.mass;
        mass.mass *= times;
        mass.centralInertia *= times;
        m2Body_SetMassData(world, ball, mass);
        for (int32_t k = 0; k < 120; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).y > 0.0, "the thin floor holds");
        m2DestroyWorld(world);
    }
}

// A target that turns a rod toward a wall stops turning it there.
static void TestWallStopsTheTurn(void)
{
    m2World* world = Weightless();
    Mover slab = {m2_staticBody, {0.35, 0.0}, {0.0f, 0.0f}, 0.0f, false};
    AddBox(world, slab, 0.02f, 3.0f);
    Mover rest = {m2_dynamicBody, {0.0, 1.0}, {0.0f, 0.0f}, 0.0f, true};
    m2BodyId rod = AddBox(world, rest, 0.02f, 0.8f);
    Mover arm = {m2_kinematicBody, {-0.6, 0.0}, {0.0f, 0.0f}, -60.0f, false};
    AddBox(world, arm, 0.05f, 1.5f);
    for (int32_t k = 0; k < 3; ++k)
    {
        Step(world, s_step, 4);
        m2Transform xf = world->bodies.transforms[rod.index1 - 1];
        double reached = xf.p.x + 0.8 * fabs((double)xf.q.s) + 0.02 * fabs((double)xf.q.c);
        CHECK(reached < 0.35, "no end of the rod gets behind the wall");
    }
    m2DestroyWorld(world);
}

// Two bullets on one target: it gets only as far as either lets it, and the
// one it did not reach stays at its own impact.
static void TestTwoBulletsHoldOneTarget(void)
{
    m2Pos2 ends[2][3];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = Weightless();
        Mover front = {m2_dynamicBody, {0.0, 0.3}, {0.0f, 0.0f}, 0.0f, true};
        Mover rear = {m2_dynamicBody, {0.3, -0.3}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId one = AddBall(world, i == 0 ? front : rear, 0.2f);
        m2BodyId two = AddBall(world, i == 0 ? rear : front, 0.2f);
        Mover plate = {m2_dynamicBody, {-0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        m2BodyId target = AddBox(world, plate, 0.05f, 0.6f);
        Step(world, s_step, 4);
        ends[i][0] = m2Body_GetPosition(world, i == 0 ? one : two);
        ends[i][1] = m2Body_GetPosition(world, i == 0 ? two : one);
        ends[i][2] = m2Body_GetPosition(world, target);
        CHECK(ends[i][0].x > ends[i][2].x + 0.2499 && ends[i][1].x > ends[i][2].x + 0.2499,
              "both are before it");
        m2DestroyWorld(world);
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        CHECK(ends[0][k].x == ends[1][k].x, "whatever slots they have");
    }
}

// Bullets, and fast bodies of all three shapes that cross their ways, in a
// closed pen with two spinning bars. The hash is of every body's motion.
static uint64_t RunPen(double margin, m2WorldDef def)
{
    m2World* world = NewWorld(&def);
    world->broadphase.boxMargin = margin;
    static const m2Pos2 centers[4] = {{0.0, -10.0}, {0.0, 10.0}, {-10.0, 0.0}, {10.0, 0.0}};
    for (int32_t i = 0; i < 4; ++i)
    {
        Mover wall = {m2_staticBody, centers[i], {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, wall, i < 2 ? 10.0f : 0.5f, i < 2 ? 0.5f : 10.0f);
    }
    for (int32_t i = 0; i < 2; ++i)
    {
        Mover bar = {m2_kinematicBody, {8.0 * i - 4.0, 0.0}, {0.0f, 0.0f}, 15.0f, false};
        AddBox(world, bar, 0.1f, 3.0f);
    }
    uint32_t seed = 11;
    for (int32_t i = 0; i < 80; ++i)
    {
        bool bullet = i % 4 == 0;
        float speed = bullet ? 160.0f : 60.0f;
        Mover mover = {m2_dynamicBody,
                       {-8.5 + 1.8 * (i % 10), -8.0 + 2.2 * (i / 10)},
                       {speed * (float)(Next(&seed) - 0.5), speed * (float)(Next(&seed) - 0.5)},
                       (float)(10.0 * Next(&seed)),
                       bullet};
        if (i % 3 == 0)
        {
            AddBall(world, mover, 0.1f);
        }
        else
        {
            AddBox(world, mover, 0.05f, i % 3 == 1 ? 0.05f : 0.4f);
        }
    }
    uint64_t motion = M2_HASH_INIT;
    int32_t count = world->bodies.maxBodyIndex;
    for (int32_t k = 0; k < 120; ++k)
    {
        Step(world, s_step, 4);
        motion = m2Hash64(motion, world->bodies.transforms,
                          count * (int32_t)sizeof(world->bodies.transforms[0]));
        motion = m2Hash64(motion, world->bodies.linearVelocities,
                          count * (int32_t)sizeof(world->bodies.linearVelocities[0]));
    }
    CHECK(m2World_Validate(world), "the pen stays valid");
    m2DestroyWorld(world);
    return motion;
}

// The fat boxes, and the workers, change nothing about what a bullet meets.
static void TestBoxesAndWorkersHideNoTarget(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    uint64_t usual = RunPen(0.1, def);
    static const double margins[] = {0.01, 0.05, 0.4};
    for (int32_t i = 0; i < 3; ++i)
    {
        CHECK(RunPen(margins[i], def) == usual, "boxes of another size, the same motion");
    }
    int32_t workers = 4;
    TpUseWorkers(&def, &workers);
    CHECK(RunPen(0.1, def) == usual, "four workers, the same motion");
}

int main(void)
{
    TestEveryAimedShotHits();
    TestSmallFastTargets();
    TestFloorDoesNotHoldABullet();
    TestWallStopsACarriedBullet();
    TestLongBulletTurnsWithItsTarget();
    TestMassesShareTheWay();
    TestMovingChainIsOneSided();
    TestEachBulletFindsItsTarget();
    TestDominanceAndLocksDecideTheShare();
    TestNothingElseMoves();
    TestFloorHoldsBoth();
    TestPressedBulletGoesAlongItsFloor();
    TestGrooveHoldsItsBullet();
    TestWhatStandsHoldsBoth();
    TestNoHolderIsBroken();
    TestPairsOfHoldersHold();
    TestJointedBulletMeetsInItsSubsteps();
    TestPushIsSwept();
    TestLeaningLiftDoesNotThrow();
    TestDeepNeighborsDoNotHoldTheBullet();
    TestMovingFloorHoldsPressedBullet();
    TestRestoreKeepsPressedBullets();
    TestJointedBodyGoesOn();
    TestLockedBulletStaysInTheBody();
    TestComingPlateStopsTheWay();
    TestLighterNeighborDoesNotPush();
    TestFilteredBodyIsNotMet();
    TestFilterJointHoldsNothing();
    TestSlotsDoNotShow();
    TestHeavyBodyLeavesTheBulletOnItsFloor();
    TestThinFloorHoldsPressedBullet();
    TestWallStopsTheTurn();
    TestTwoBulletsHoldOneTarget();
    TestLocksHoldACarriedBullet();
    TestJointedBodyDoesNotStopItsBullet();
    TestBulletSwingsThroughItsAnchor();
    TestLowerSlotDecidesATie();
    TestBulletBehindAFasterFloor();
    TestSlowBulletsIgnoreAFastNeighbor();
    TestBoxesAndWorkersHideNoTarget();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
