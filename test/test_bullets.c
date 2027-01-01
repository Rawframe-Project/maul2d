// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets against bodies that move: every shot aimed at one hits, however
// the target crosses the way and however slow the bullet is; the two go on
// by what their masses leave of the target's way; and what they do not touch
// stays where it is.

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum
{
    SHOTS = 40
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

// For a few bodies: where a test shoots thousands of times, making the world is most of it.
static m2World* SmallWeightless(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = 16;
    def.shapeCapacity = 64;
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
        {0.0f, 58.0f, 2.0f, 0.05f, m2_kinematicBody, 1.97},
    };
    for (size_t i = 0; i < sizeof(shots) / sizeof(shots[0]); ++i)
    {
        CHECK(Hits(shots[i]) == SHOTS, "no small target slips by");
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
        m2World* world = SmallWeightless();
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
    m2World* world = SmallWeightless();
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

// A bullet whose rotation is locked goes along without turning.
static void TestLockHoldsTheRotation(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rod = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBox(world, rod, 0.02f, 0.3f);
        m2MotionLocks locks = {.angularZ = i == 1};
        m2Body_SetMotionLocks(world, bullet, locks);
        Mover plate = {m2_kinematicBody, {-1.0, -1.0}, {60.0f, 60.0f}, 20.0f, false};
        AddBox(world, plate, 0.3f, 0.3f);
        for (int32_t k = 0; k < 4; ++k)
        {
            Step(world, s_step, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        m2Rot q = m2Body_GetRotation(world, bullet);
        CHECK(p.x != 0.0 && p.y != 0.0, "the bullet goes along");
        CHECK((q.s == 0.0f) == (i == 1), "a lock holds its rotation");
        m2DestroyWorld(world);
    }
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
        m2World* world = SmallWeightless();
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
    m2World* world = SmallWeightless();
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

// A bullet at rest goes along to the end of the step with a body that has its
// mass or more, and the next step's contact gives what momentum says.
static void TestHeavierBodyTakesTheBullet(void)
{
    static const struct
    {
        float bullet; // radii
        float target;
        float speed;
        m2BodyType type;
    } cases[] = {
        {0.05f, 1.0f, 30.0f, m2_dynamicBody},
        {0.3f, 0.3f, 30.0f, m2_dynamicBody},
        {0.3f, 0.27f, 60.0f, m2_dynamicBody}, // four fifths of its mass
        {0.05f, 0.5f, 30.0f, m2_kinematicBody},
    };
    uint32_t seed = 13;
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        double most = 0.0;
        double way = (double)cases[i].speed / 60.0;
        for (int32_t k = 0; k < SHOTS; ++k)
        {
            m2World* world = SmallWeightless();
            Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
            m2BodyId bullet = AddBall(world, rest, cases[i].bullet);
            double start = (double)(cases[i].bullet + cases[i].target) + (3.0 + Next(&seed)) * way;
            Mover mover = {cases[i].type, {-start, 0.0}, {cases[i].speed, 0.0f}, 0.0f, false};
            m2BodyId target = AddBall(world, mover, cases[i].target);
            double mine = (double)m2Body_GetMass(world, bullet);
            double theirs = (double)m2Body_GetMass(world, target);
            double jump = Jump(world, bullet);
            double apart =
                m2Body_GetPosition(world, bullet).x - m2Body_GetPosition(world, target).x;
            CHECK(fabs(apart - (double)(cases[i].bullet + cases[i].target)) < 0.006,
                  "the two touch after the step");
            CHECK(jump > -1.0e-6 && jump <= way + 1.0e-5,
                  "the bullet goes no further than the body");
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
        CHECK(most > 0.7 * way, "and some go nearly that far");
    }
}

// A chain on a body that moves stops a bullet from its solid side only.
static void TestMovingChainIsOneSided(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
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
            m2World* world = SmallWeightless();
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

// The higher dominance takes a bullet along whatever the masses, the lower one
// and the lighter body do not: those end their way as if no bullet were there,
// and the bullet where the substeps leave it.
static void TestWhoTakesTheBullet(void)
{
    static const struct
    {
        float radius; // the target's; the bullet has 0.3 m
        int8_t dominance;
        bool takes;
    } cases[] = {
        {0.3f, 0, true}, {0.3f, 1, true}, {0.1f, 1, true}, {0.3f, -1, false}, {0.2f, 0, false}};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.3f);
        double gap = 0.3 + (double)cases[i].radius + 0.4;
        Mover mover = {m2_dynamicBody, {-gap, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        m2BodyId target = AddBall(world, mover, cases[i].radius);
        m2Body_SetDominance(world, target, cases[i].dominance);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(cases[i].takes ? fabs(x - 0.6) < 0.006 : x == 0.0, "the bullet is taken or stays");
        CHECK(fabs(m2Body_GetPosition(world, target).x - (1.0 - gap)) < 1.0e-6,
              "the other body goes its whole way");
        m2DestroyWorld(world);
    }
}

// What a bullet and its target do not touch stays where it is, to the bit.
static void TestNothingElseMoves(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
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
        double before =
            m2Body_GetPosition(world, bricks[0]).x - m2Body_GetPosition(world, bullet).x;
        CHECK(before > 0.24 && before < 0.3, "and the last one pushes the bricks");
        m2DestroyWorld(world);
    }
}

// With something that stands in the way of the two, a wall, a kinematic door
// that rests or a crate that sleeps, they do not go together: the substeps
// decide, as for any bullet, and the other body goes its whole way.
static void TestWhatStandsKeepsThemApart(void)
{
    static const m2BodyType types[] = {m2_staticBody, m2_kinematicBody, m2_dynamicBody};
    for (int32_t i = 0; i < 6; ++i)
    {
        m2World* world = SmallWeightless();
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
        CHECK(m2Body_GetPosition(world, bullet).x == 0.0, "it stays where it was");
        // A fast dynamic body stops at a static wall by itself.
        double end = i == 0 ? 0.0 : 1.0;
        CHECK(fabs(m2Body_GetPosition(world, target).x - end) < 0.01, "the body goes on");
        m2DestroyWorld(world);
    }
}

// A bullet on a joint is swept in its substeps against what moves: it does
// not fly through a thin plate that comes toward it.
static void TestJointedBulletMeetsInItsSubsteps(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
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

// A bullet that a joint holds is not free, and one that is locked against the
// axis of the way does not go it: a body that comes fast does not take them
// along. A lock against the other axis does not matter.
static void TestHeldBulletIsNotTaken(void)
{
    for (int32_t i = 0; i < 3; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        if (i != 1)
        {
            m2MotionLocks locks = {.linearX = i == 0, .linearY = i == 2};
            m2Body_SetMotionLocks(world, bullet, locks);
        }
        else
        {
            rest.position.y = 5.0;
            rest.bullet = false;
            m2BodyId partner = AddBall(world, rest, 0.05f);
            m2WeldJointDef jd = m2DefaultWeldJointDef();
            jd.bodyIdA = partner;
            jd.bodyIdB = bullet;
            jd.localAnchorA = (m2Vec2){0.0f, -5.0f};
            m2JointId joint;
            CHECK(m2CreateWeldJoint(world, &jd, &joint) == m2_success, "they are one");
        }
        Mover comes = {m2_kinematicBody, {-0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.2f);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(i == 2 ? x > 0.7 : fabs(x) < 1.0e-6, "it stays where it is held");
        m2DestroyWorld(world);
    }
}

// Bodies whose filters let each other pass do not meet. Sensors, the bullet's
// own and one that it lies in, change nothing. A slow plate that is far from
// the bullet's own way, but not from the body's, keeps them apart.
static void TestWhatTheWayMeets(void)
{
    for (int32_t i = 0; i < 4; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        if (i == 1)
        {
            m2ShapeDef sd = m2DefaultShapeDef();
            sd.isSensor = true;
            m2Circle wide = {{0.0f, 0.0f}, 0.3f};
            NewCircleShape(world, bullet, &sd, &wide);
        }
        Mover comes = {m2_kinematicBody, {-0.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        m2BodyId other = AddMover(world, comes);
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.maskBits = i == 0 ? 0 : sd.maskBits;
        m2Circle circle = {{0.0f, 0.0f}, 0.1f};
        NewCircleShape(world, other, &sd, &circle);
        if (i == 2)
        {
            Mover slow = {m2_kinematicBody, {0.5, 0.0}, {0.0f, 0.1f}, 0.0f, false};
            AddBox(world, slow, 0.02f, 0.3f);
        }
        if (i == 3)
        {
            Mover zone = {m2_staticBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, false};
            m2ShapeDef zd = m2DefaultShapeDef();
            zd.isSensor = true;
            m2Polygon box = m2MakeBox(2.0f, 2.0f);
            NewPolygonShape(world, AddMover(world, zone), &zd, &box);
        }
        Step(world, s_step, 4);
        // Taken along from the first meeting, it ends 0.15 m before the ball.
        double x = m2Body_GetPosition(world, bullet).x;
        static const double ends[4] = {0.0, 0.655, 0.0, 0.655};
        CHECK(fabs(x - ends[i]) < 0.003, "it goes as far as it should");
        m2DestroyWorld(world);
    }
}

// A long bullet that spins, and a small body that its tip meets.
static void TestTipOfASpinningBulletMeets(void)
{
    int32_t hits = 0;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rod = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 90.0f, true};
        AddBox(world, rod, 0.5f, 0.01f);
        double angle = 0.3 + 0.9 * i / SHOTS;
        Mover small = {
            m2_dynamicBody, {0.45 * cos(angle), 0.45 * sin(angle)}, {0.01f, 0.0f}, 0.0f, false};
        m2BodyId ball = AddBall(world, small, 0.1f); // heavier than the rod
        for (int32_t k = 0; k < 2; ++k)
        {
            Step(world, s_step, 4);
        }
        hits += fabsf(m2Body_GetLinearVelocity(world, ball).y) > 0.5f ? 1 : 0;
        m2DestroyWorld(world);
    }
    CHECK(hits == SHOTS, "no tip goes through a ball");
}

// A slow bullet comes to a plate as a fast body hits it from behind: it is not
// taken through the plate, awake, asleep, kinematic or static, wherever in the
// step the two are.
static void TestPlateStopsAnArrival(void)
{
    static const float speeds[] = {0.4f, 2.0f, 8.0f};
    static const m2BodyType types[] = {m2_dynamicBody, m2_dynamicBody, m2_kinematicBody,
                                       m2_staticBody};
    for (int32_t i = 0; i < 24 * SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        float speed = speeds[i % 3];
        double part = 0.1 + 0.8 * (i / 6 % SHOTS) / SHOTS;
        double gap = 0.001 * (i / 6 % 8) + (double)speed * part / 60.0;
        gap = gap > 0.021 ? gap : 0.021; // no contact as the step begins
        Mover flies = {m2_dynamicBody, {0.0, 0.0}, {speed, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, flies, 0.05f);
        int32_t kind = i / (6 * SHOTS);
        Mover stands = {types[kind], {0.05 + gap + 0.02, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        m2BodyId plate = AddBox(world, stands, 0.02f, 0.5f);
        if (kind == 1)
        {
            m2Body_SetAwake(world, plate, false);
        }
        double behind = 0.25 + (80.0 - (double)speed) * part / 60.0;
        Mover comes = {i / 3 % 2 == 0 ? m2_kinematicBody : m2_dynamicBody,
                       {-behind, 0.0},
                       {80.0f, 0.0f},
                       0.0f,
                       false};
        AddBall(world, comes, 0.2f);
        Step(world, s_step, 4);
        double between = m2Body_GetPosition(world, plate).x - m2Body_GetPosition(world, bullet).x;
        CHECK(between > 0.05, "it stays before the plate");
        m2DestroyWorld(world);
    }
}

// A bullet just too slow for the sweep of a substep gets into a plate in one
// step, as deep as its center. A fast body does not take it from there.
static void TestDeepArrivalStays(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        double ends[2];
        for (int32_t k = 0; k < 2; ++k)
        {
            m2World* world = SmallWeightless();
            Mover flies = {m2_dynamicBody, {0.0, 0.0}, {5.0f, 0.0f}, 0.0f, true};
            m2BodyId bullet = AddBall(world, flies, 0.05f);
            Mover stands = {m2_staticBody, {0.091, 0.0}, {0.0f, 0.0f}, 0.0f, false};
            AddBox(world, stands, 0.02f, 0.5f);
            if (k == 1)
            {
                double part = 0.86 + 0.12 * i / SHOTS;
                double x = -0.25 - 75.0 * part / 60.0;
                Mover comes = {m2_kinematicBody, {x, 0.0}, {80.0f, 0.0f}, 0.0f, false};
                AddBall(world, comes, 0.2f);
            }
            Step(world, s_step, 4);
            ends[k] = m2Body_GetPosition(world, bullet).x;
            m2DestroyWorld(world);
        }
        CHECK(ends[0] == ends[1], "it stays where its own way ends");
    }
}

// A bullet comes to a wall in the step, and a body that it would take from
// there moves behind the wall: it stays before the wall.
static void TestWallBeforeTheMeeting(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover shot = {m2_dynamicBody, {0.0, 0.0}, {200.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        Mover wall = {m2_staticBody, {0.5 + 0.02 * i, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, wall, 0.02f, 3.0f);
        Mover plate = {m2_kinematicBody, {2.0, 0.0}, {0.0f, 40.0f}, 0.0f, false};
        AddBox(world, plate, 0.05f, 2.0f);
        Step(world, s_step, 4);
        CHECK(m2Body_GetPosition(world, bullet).x < wall.position.x, "it stays before the wall");
        m2DestroyWorld(world);
    }
}

// A long rod turns about its middle. In the middle of the step its end is
// further out than at either end of it, and out of the box that a tree holds.
static void TestEndOfATurningRod(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        float half = 0.2f + 0.2f * (float)i / SHOTS; // of its turn in the step
        Mover rod = {m2_kinematicBody, {0.0, 0.0}, {0.0f, 0.0f}, 2.0f * half / s_step, false};
        m2BodyId turning = AddBox(world, rod, 10.0f, 0.05f);
        m2Body_SetTransform(world, turning, (m2Pos2){0.0, 0.0}, m2MakeRot(-half));
        Mover shot = {m2_dynamicBody, {9.94, 1.7}, {0.0f, -200.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        Step(world, s_step, 4);
        CHECK(m2Body_GetPosition(world, bullet).y > 0.5, "it goes up with the rod's end");
        m2DestroyWorld(world);
    }
}

// Above 10 km a step no part of it is told apart finely enough: the two do not
// meet, and the bullet stays where it is.
static void TestNoMeetingOnTooLongAWay(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        double step = 0.2; // at 60 Hz no body is fast enough
        double way = i == 0 ? 9000.0 : 11000.0;
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover fast = {
            m2_kinematicBody, {-0.5 * way, 0.0}, {(float)(way / step), 0.0f}, 0.0f, false};
        AddBox(world, fast, 0.5f, 0.5f);
        Step(world, (float)step, 4);
        bool met = m2Body_GetPosition(world, bullet).x > 1.0;
        CHECK(met == (i == 0), "only the shorter way takes it along");
        m2DestroyWorld(world);
    }
}

// A bullet that touches a particle does not fly free.
static void TestParticleHoldsTheBullet(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        def.particleCapacity = 4;
        m2World* world = NewWorld(&def);
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        EmitParticle(world, (m2Pos2){0.0, i == 0 ? 0.08 : 3.0}, (m2Vec2){0.0f, 0.0f}, 0);
        Mover plate = {m2_kinematicBody, {-1.5, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBox(world, plate, 0.05f, 0.5f);
        Step(world, s_step, 4);
        Step(world, s_step, 4);
        bool met = m2Body_GetPosition(world, bullet).x > 0.3;
        CHECK(met == (i == 1), "only the bullet that touches none goes along");
        m2DestroyWorld(world);
    }
}

// A ball that rolls on a floor takes the bullet along its way, and its turn
// does not take it round into the floor.
static void TestRollingBallTakesTheBullet(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover floor = {m2_staticBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, floor, 20.0f, 0.5f);
        double height = 0.2 + 0.6 * i / SHOTS;
        Mover rest = {m2_dynamicBody, {0.0, height}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover ball = {m2_kinematicBody, {-0.8, 0.5}, {40.0f, 0.0f}, -80.0f, false};
        AddBall(world, ball, 0.5f);
        Step(world, s_step, 4);
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        CHECK(p.x > 0.05 && fabs(p.y - height) < 1.0e-6, "it goes along, and only along");
        m2DestroyWorld(world);
    }
}

typedef enum Held
{
    LOADED_TRAIN, // kinematic, and a crate touches it
    ON_A_ROAD,    // dynamic, and slides along a wall
    IN_A_CHAIN,   // a link between two others
    WITH_A_FOOT,  // jointed to a bar close under the bullet, which goes along
    TURNING,      // the same, and the two turn as one
    HELD_KINDS
} Held;

// A plate that goes up at 60 m/s with something that holds or touches it.
static m2BodyId AddHeldPlate(m2World* world, Held kind, double y)
{
    float spin = kind == TURNING ? 2.0f : 0.0f;
    Mover plate = {kind == LOADED_TRAIN ? m2_kinematicBody : m2_dynamicBody,
                   {0.0, y},
                   {0.0f, 60.0f},
                   spin,
                   false};
    m2BodyId id = AddBox(world, plate, 0.1f, 0.5f);
    plate.type = m2_dynamicBody;
    if (kind == LOADED_TRAIN)
    {
        plate.position.x = 0.2;
        AddBall(world, plate, 0.1f);
    }
    else if (kind == ON_A_ROAD)
    {
        Mover road = {m2_staticBody, {0.6, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, road, 0.5f, 20.0f);
    }
    else if (kind == WITH_A_FOOT || kind == TURNING)
    {
        plate.position.y = y - 0.41;
        plate.velocity.x = 0.41f * spin;
        m2WeldJointDef jd = m2DefaultWeldJointDef();
        jd.bodyIdA = id;
        jd.bodyIdB = AddBox(world, plate, 0.3f, 0.05f);
        jd.localAnchorA = (m2Vec2){0.0f, -0.41f};
        m2JointId joint;
        CHECK(m2CreateWeldJoint(world, &jd, &joint) == m2_success, "they are one");
    }
    else
    {
        for (int32_t side = -1; side < 2; side += 2)
        {
            plate.position.y = y + side;
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.bodyIdA = id;
            jd.bodyIdB = AddBox(world, plate, 0.1f, 0.5f);
            jd.localAnchorA = (m2Vec2){0.0f, 0.5f * (float)side};
            jd.localAnchorB = (m2Vec2){0.0f, -0.5f * (float)side};
            m2JointId joint;
            CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "two links");
        }
    }
    return id;
}

// A body that is held, and no lighter than the bullet, goes its whole way to
// the bit, and the bullet with it.
static void TestHeldBodyGoesItsWay(void)
{
    uint32_t seed = 79;
    for (int32_t i = 0; i < HELD_KINDS * SHOTS; ++i)
    {
        Held kind = (Held)(i % HELD_KINDS);
        double time = (2.1 + 0.8 * Next(&seed)) / 60.0; // in the third step
        double off = 0.6 * Next(&seed) - 0.3;
        off = kind == WITH_A_FOOT || kind == TURNING ? 0.29 + off / 30.0 : off;
        m2World* worlds[2] = {SmallWeightless(), SmallWeightless()};
        m2BodyId plates[2];
        for (int32_t k = 0; k < 2; ++k)
        {
            plates[k] = AddHeldPlate(worlds[k], kind, off - 60.0 * time);
        }
        Mover shot = {m2_dynamicBody, {-0.15 - 200.0 * time, 0.0}, {200.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(worlds[0], shot, 0.05f);
        for (int32_t k = 0; k < 3; ++k)
        {
            Step(worlds[0], s_step, 4);
            Step(worlds[1], s_step, 4);
        }
        m2Pos2 with = m2Body_GetPosition(worlds[0], plates[0]);
        m2Pos2 without = m2Body_GetPosition(worlds[1], plates[1]);
        CHECK(with.x == without.x && with.y == without.y, "the body does not wait");
        CHECK(m2Body_GetPosition(worlds[0], bullet).x < with.x - 0.05, "it takes the bullet");
        m2DestroyWorld(worlds[0]);
        m2DestroyWorld(worlds[1]);
    }
}

// What a bullet comes to first stops it: a heavy plate, or the two light balls before it,
// though it takes two substeps to go farther than half its width.
static void TestFirstThingDecides(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
        Mover heavy = {m2_dynamicBody, {0.0, 0.0}, {40.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, heavy, 0.5f);
        Mover plate = {m2_kinematicBody, {0.9, 0.0}, {0.0f, 1.0f}, 0.0f, false};
        AddBox(world, plate, 0.1f, 3.0f);
        if (i == 1)
        {
            Mover light = {m2_dynamicBody, {0.65, 0.0}, {0.0f, 1.0f}, 0.0f, false};
            AddBall(world, light, 0.04f);
            light.position.y = 0.08;
            AddBall(world, light, 0.04f);
        }
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(x > 0.1 && x < (i == 0 ? 0.31 : 0.17), "the first thing stops it");
        m2DestroyWorld(world);
    }
}

// A restore in every step beside a world that runs on, with long bodies that
// spin and cross, half of them bullets: what a restore clears must not show.
static void TestRestoreKeepsTheMeetings(void)
{
    m2World* worlds[2] = {Weightless(), Weightless()};
    for (int32_t w = 0; w < 2; ++w)
    {
        uint32_t seed = 67;
        for (int32_t i = 0; i < SHOTS; ++i)
        {
            Mover stick = {m2_dynamicBody,
                           {1.5 * (i % 8), 1.5 * (i / 8)},
                           {(float)(60.0 * Next(&seed) - 30.0), (float)(60.0 * Next(&seed) - 30.0)},
                           (float)(60.0 * Next(&seed) - 30.0),
                           i % 2 == 0};
            AddBox(worlds[w], stick, 0.4f, 0.03f);
        }
    }
    for (int32_t k = 0; k < 40; ++k)
    {
        int64_t size = SnapshotBytes(worlds[1]);
        void* bytes = malloc((size_t)size);
        CHECK(bytes != NULL && Snapshot(worlds[1], bytes, size) > 0 &&
                  Restore(worlds[1], bytes, size),
              "it restores");
        free(bytes);
        Step(worlds[0], s_step, 4);
        Step(worlds[1], s_step, 4);
        CHECK(m2World_Hash(worlds[0]) == m2World_Hash(worlds[1]), "both go on alike");
    }
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// A bullet that rests on a free crate is not free: when a heavy ball comes
// down on it, its substeps hold it on the crate.
static void TestCrateHoldsItsBullet(void)
{
    uint32_t seed = 73;
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, -0.05}, {0.0f, 0.0f}, 0.0f, false};
        m2BodyId crate = AddBox(world, rest, 0.5f, 0.05f);
        rest.position.y = 0.05;
        rest.bullet = true;
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        double away = 0.4 + 30.0 * (6.0 + Next(&seed)) / 60.0;
        Mover falls = {m2_dynamicBody, {0.0, away}, {0.0f, -30.0f}, 0.0f, false};
        AddBall(world, falls, 0.3f);
        for (int32_t k = 0; k < 20; ++k)
        {
            Step(world, s_step, 4);
            CHECK(m2Body_GetPosition(world, bullet).y > m2Body_GetPosition(world, crate).y + 0.05,
                  "it stays on the crate");
        }
        m2DestroyWorld(world);
    }
}

// A thin plate that comes toward the bullet from its far side keeps it from
// going with a body: one that it would pass on the way, and one that reaches it
// only after the two have gone their share.
static void TestComingPlateStopsTheWay(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover comes = {
            i == 0 ? m2_kinematicBody : m2_dynamicBody, {-0.16, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBall(world, comes, 0.05f);
        Mover plate = {m2_kinematicBody, {i == 0 ? 0.5 : 1.4, 0.0}, {-66.0f, 0.0f}, 0.0f, false};
        AddBox(world, plate, 0.02f, 0.5f);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(x == 0.0, "it stays where it was");
        m2DestroyWorld(world);
    }
}

// A bullet that a plate struck stays in front of it, though the plate goes further in
// a substep than it is thick.
static void TestStruckBulletStaysInFront(void)
{
    static const float halves[] = {0.01f, 0.02f, 0.1f};
    static const float speeds[] = {40.0f, 80.0f};
    for (int32_t i = 0; i < 24; ++i)
    {
        float half = halves[i % 3];
        float speed = speeds[(i / 3) % 2];
        float own = i % 12 < 6 ? 0.0f : 200.0f; // toward the plate
        for (int32_t shot = 0; shot < 10; ++shot)
        {
            double time = (2.0 + 0.1 * shot) / 60.0;
            m2World* world = SmallWeightless();
            Mover comes = {m2_kinematicBody,
                           {-(double)half - (double)speed * time, 0.0},
                           {speed, 0.0f},
                           0.0f,
                           false};
            m2BodyId plate = AddBox(world, comes, half, 0.5f);
            Mover ball = {
                m2_dynamicBody, {0.05 + (double)own * time, 0.0}, {-own, 0.0f}, 0.0f, true};
            m2BodyId bullet =
                i < 12 ? AddBall(world, ball, 0.05f) : AddBox(world, ball, 0.05f, 0.05f);
            for (int32_t k = 0; k < 12; ++k)
            {
                Step(world, s_step, 4);
            }
            m2Vec2 at = m2Body_GetLocalPoint(world, plate, m2Body_GetPosition(world, bullet));
            CHECK(at.x > half + 0.03f && at.x < half + 0.5f, "the plate pushes it along");
            m2DestroyWorld(world);
        }
    }
}

static m2BodyId AddPill(m2World* world, Mover mover, float half, float radius)
{
    m2BodyId body = AddMover(world, mover);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Capsule pill = {{-half, 0.0f}, {half, 0.0f}, radius};
    NewCapsuleShape(world, body, &sd, &pill);
    return body;
}

// The same for bullets with corners and long ones, at any angle. A blow off their middle
// turns them fast and gives them only a part of the plate's speed, so that it comes
// after them within the step.
static void TestStruckCornersStayInFront(void)
{
    static const float speeds[] = {5.0f, 20.0f, 80.0f};
    static const float owns[] = {0.0f, 50.0f, 200.0f};
    int32_t behind = 0;
    for (int32_t i = 0; i < 18 * SHOTS / 2; ++i)
    {
        uint32_t seed = (uint32_t)i + 1u;
        float speed = speeds[i % 3];
        float own = owns[(i / 3) % 3];
        float half = i / 18 % 2 == 0 ? 0.01f : 0.05f;
        double reach = 0.1 + (double)half + (double)(speed + own) / 60.0 * Next(&seed);
        m2World* world = SmallWeightless();
        Mover comes = {m2_kinematicBody, {0.0, 0.0}, {speed, 0.0f}, 0.0f, false};
        m2BodyId plate = AddBox(world, comes, half, 20.0f);
        Mover flies = {m2_dynamicBody, {reach, 0.0}, {-own, 0.0f}, 0.0f, true};
        m2BodyId bullet = i / 9 % 2 == 0 ? AddBox(world, flies, 0.05f, 0.05f)
                                         : AddPill(world, flies, 0.05f, 0.03f);
        m2Body_SetTransform(world, bullet, (m2Pos2){reach, 0.0},
                            m2MakeRot(6.0f * (float)Next(&seed)));
        for (int32_t k = 0; k < 14; ++k)
        {
            Step(world, s_step, 4);
        }
        m2Vec2 at = m2Body_GetLocalPoint(world, plate, m2Body_GetPosition(world, bullet));
        behind += at.x < 0.0f ? 1 : 0;
        m2DestroyWorld(world);
    }
    printf("struck bullets behind the plate: %d of %d\n", behind, 18 * SHOTS / 2);
    CHECK(behind == 0, "every struck bullet stays in front");
}

// A bullet that a plate takes along goes no farther than a wall that stands in its way.
static void TestPushedBulletStopsAtAWall(void)
{
    for (int32_t i = 0; i < 2 * SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover comes = {
            m2_kinematicBody, {-0.3, 0.0}, {i % 2 == 0 ? 20.0f : 60.0f, 0.0f}, 0.0f, false};
        AddBox(world, comes, 0.1f, 5.0f);
        Mover stands = {m2_staticBody, {0.5, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, stands, 0.005f, 5.0f);
        Mover rests = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBox(world, rests, 0.05f, 0.05f);
        m2Body_SetTransform(world, bullet, (m2Pos2){0.0, 0.0}, m2MakeRot(0.04f * (float)i));
        bool before = true;
        // Until the plate leaves it no room.
        for (int32_t k = 0; k < (i % 2 == 0 ? 1 : 0) + 1; ++k)
        {
            Step(world, s_step, 4);
            before = before && m2Body_GetPosition(world, bullet).x < 0.5;
        }
        CHECK(before, "the wall holds what the plate pushes");
        m2DestroyWorld(world);
    }
}

// A chain of three links, solid on its upper side at y = 0, for a floor.
static void AddChainFloor(m2World* world, m2BodyId body)
{
    static const m2Vec2 points[] = {{30.0f, 0.0f}, {20.0f, 0.0f},  {0.5f, 0.0f},
                                    {-0.5f, 0.0f}, {-20.0f, 0.0f}, {-30.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = points;
    cd.count = 6;
    m2ChainId chain;
    CHECK(m2CreateChain(world, body, &cd, &chain) == m2_success, "a floor");
}

// A press comes down on bullets that lie on a chain floor or fly along it, and halts
// where they still have room. None is pushed through the floor and out of the level.
static void TestPressKeepsBulletsOnAChain(void)
{
    int32_t under = 0;
    for (int32_t i = 0; i < 12 * SHOTS / 2; ++i)
    {
        uint32_t seed = (uint32_t)i + 1u;
        float speed = i % 3 == 0 ? 5.0f : (i % 3 == 1 ? 20.0f : 60.0f);
        m2World* world = SmallWeightless();
        Mover stands = {m2_staticBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        AddChainFloor(world, AddMover(world, stands));
        double lower = 0.2 + (double)speed / 60.0 * (1.0 + Next(&seed));
        Mover falls = {m2_kinematicBody, {0.0, lower + 0.1}, {0.0f, -speed}, 0.0f, false};
        m2BodyId press = AddBox(world, falls, 15.0f, 0.1f);
        float own = i / 6 % 2 == 0 ? 0.0f : 60.0f;
        Mover flies = {m2_dynamicBody, {0.0, 0.06 + 0.1 * Next(&seed)}, {own, 0.0f}, 0.0f, true};
        m2BodyId bullet =
            i / 3 % 2 == 0 ? AddBall(world, flies, 0.05f) : AddBox(world, flies, 0.05f, 0.05f);
        for (int32_t k = 0; k < 12; ++k)
        {
            // Its lower edge halts 15 cm over the floor, or up to a step's way less.
            double edge = m2Body_GetPosition(world, press).y - 0.1;
            float left = (float)(edge - 0.15);
            float next = left > speed * s_step ? speed : (left > 0.0f ? left / s_step : 0.0f);
            m2Body_SetLinearVelocity(world, press, (m2Vec2){0.0f, -next});
            Step(world, s_step, 4);
        }
        under += m2Body_GetPosition(world, bullet).y < 0.0 ? 1 : 0;
        m2DestroyWorld(world);
    }
    CHECK(under == 0, "nothing is pressed through the floor");
}

// A press that comes right down to the floor leaves a ball no room. Its middle stays on
// its side of the chain, which would let it go from the other.
static void TestCarryStopsAtAChain(void)
{
    int32_t under = 0;
    for (int32_t i = 0; i < 2 * SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover stands = {m2_staticBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, false};
        AddChainFloor(world, AddMover(world, stands));
        // Its lower edge ends the only step this far over the floor.
        double end = 0.005 + 0.001 * i;
        Mover falls = {m2_kinematicBody, {0.0, end + 0.1 + 0.16}, {0.0f, -9.6f}, 0.0f, false};
        AddBox(world, falls, 15.0f, 0.1f);
        Mover flies = {m2_dynamicBody, {0.0, 0.06}, {90.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, flies, 0.05f);
        Step(world, s_step, 1);
        under += m2Body_GetPosition(world, bullet).y < 0.0 ? 1 : 0;
        m2DestroyWorld(world);
    }
    CHECK(under == 0, "the floor holds what the press takes along");
}

// A floor of a chain that rises takes bullets along on its upper side, as a box does.
static void TestRisingChainKeepsItsBullets(void)
{
    static const float speeds[] = {5.0f, 20.0f, 80.0f};
    int32_t under = 0;
    for (int32_t i = 0; i < 12 * SHOTS / 2; ++i)
    {
        uint32_t seed = (uint32_t)i + 1u;
        float speed = speeds[i % 3];
        float own = i / 3 % 2 == 0 ? 0.0f : 50.0f;
        m2World* world = SmallWeightless();
        Mover rises = {m2_kinematicBody, {0.0, 0.0}, {0.0f, speed}, 0.0f, false};
        m2BodyId floor = AddMover(world, rises);
        AddChainFloor(world, floor);
        double height = 0.1 + (double)(speed + own) / 60.0 * Next(&seed);
        Mover flies = {m2_dynamicBody, {0.0, height}, {0.0f, -own}, 0.0f, true};
        m2BodyId bullet = i / 6 % 2 == 0 ? AddBox(world, flies, 0.05f, 0.05f)
                                         : AddPill(world, flies, 0.05f, 0.03f);
        m2Body_SetTransform(world, bullet, (m2Pos2){0.0, height},
                            m2MakeRot(6.0f * (float)Next(&seed)));
        for (int32_t k = 0; k < 14; ++k)
        {
            Step(world, s_step, 4);
        }
        under += m2Body_GetLocalPoint(world, floor, m2Body_GetPosition(world, bullet)).y < 0.0f;
        m2DestroyWorld(world);
    }
    printf("bullets under the rising chain: %d of %d\n", under, 12 * SHOTS / 2);
    CHECK(under == 0, "every bullet stays on the chain");
}

// A bullet locked against an axis is not taken along it.
static void TestLockedBulletIsNotTakenAlong(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover comes = {m2_kinematicBody, {0.0, 0.4 + 0.04 * (i / 4)}, {0.0f, -20.0f}, 0.0f, false};
        AddBox(world, comes, 20.0f, 0.1f);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.enableBullet = true;
        bd.linearVelocity = (m2Vec2){i % 2 == 0 ? 0.0f : 60.0f, 0.0f};
        bd.motionLocks.linearY = true;
        m2BodyId bullet = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle ball = {{0.0f, 0.0f}, 0.05f};
        m2Polygon box = m2MakeBox(0.05f, 0.05f);
        (void)(i % 4 < 2 ? NewCircleShape(world, bullet, &sd, &ball)
                         : NewPolygonShape(world, bullet, &sd, &box));
        for (int32_t k = 0; k < 6; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).y == 0.0, "the lock holds it");
        m2DestroyWorld(world);
    }
}

// A bullet that passes a moving plate closely goes its own way: the plate neither stops
// it nor takes it along.
static void TestPassedPlateTakesNothing(void)
{
    static const m2Vec2 ways[] = {{20.0f, 0.0f}, {-20.0f, 0.0f}, {0.0f, -20.0f}, {150.0f, 0.0f}};
    for (int32_t i = 0; i < 4 * SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover flies = {m2_dynamicBody, {-1.0, 0.0}, {100.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet =
            i % 2 == 0 ? AddBall(world, flies, 0.05f) : AddBox(world, flies, 0.05f, 0.05f);
        // Its top lies this far under the bullet's way.
        double gap = 0.0055 + 0.001 * (i / 8); // from just past where a sweep stops
        m2Vec2 way = ways[i / 2 % 4];
        Mover passes = {m2_kinematicBody, {0.0, -0.05 - gap - 0.1}, way, 0.0f, false};
        AddBox(world, passes, 0.8f, 0.1f);
        for (int32_t k = 0; k < 3; ++k)
        {
            Step(world, s_step, 4);
        }
        m2Pos2 at = m2Body_GetPosition(world, bullet);
        m2Vec2 v = m2Body_GetLinearVelocity(world, bullet);
        CHECK(fabs(at.x - 4.0) < 0.001 && fabs(at.y) < 0.001, "it goes its own way");
        CHECK(fabsf(v.x - 100.0f) < 0.01f && fabsf(v.y) < 0.01f, "at its own speed");
        m2DestroyWorld(world);
    }
}

// A wall with the bullet flag, from a def used for bullets before, is a wall: static,
// or kinematic and at rest, or on its way.
static void TestWallWithTheFlagIsAWall(void)
{
    for (int32_t i = 0; i < 30; ++i)
    {
        m2World* world = SmallWeightless();
        float comes = i % 3 == 2 ? 30.0f : 0.0f;
        Mover wall = {i % 3 == 0 ? m2_staticBody : m2_kinematicBody,
                      {3.0 + 6.0 * (double)comes / 60.0, 0.0},
                      {-comes, 0.0f},
                      0.0f,
                      true};
        AddBox(world, wall, 0.02f, 0.5f);
        Mover shot = {m2_dynamicBody, {0.05 * (i / 3), 0.0}, {100.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        for (int32_t k = 0; k < 6; ++k)
        {
            Step(world, s_step, 4);
        }
        CHECK(m2Body_GetPosition(world, bullet).x < 3.0, "the wall stops the bullet");
        m2DestroyWorld(world);
    }
}

// A shot that a fast car fires ahead flies off, though the car goes further in a
// substep than the shot is ahead of it; one that is slower than the car is hit.
static void TestShotFromAFastCar(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
        Mover car = {m2_dynamicBody, {0.0, 0.0}, {60.0f, 0.0f}, 0.0f, false};
        AddBox(world, car, 0.1f, 0.5f);
        Mover shot = {m2_dynamicBody, {0.2, 0.0}, {i == 0 ? 70.0f : 50.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        for (int32_t k = 0; k < 4; ++k)
        {
            Step(world, s_step, 4);
        }
        double flown = m2Body_GetPosition(world, bullet).x - 0.2;
        float speed = m2Body_GetLinearVelocity(world, bullet).x;
        CHECK(i == 0 ? fabs(flown - 70.0 * 4.0 / 60.0) < 1.0e-3 && speed == 70.0f
                     : speed > 55.0f && flown > 3.4,
              "only the slower one meets the car");
        m2DestroyWorld(world);
    }
}

// A block comes from far off the way of the bullet, and of the plate that takes it
// along, and ends the step where the plate would put the bullet.
static void TestBlockFromFarStopsTheWay(void)
{
    for (int32_t k = 0; k < 2; ++k)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover plate = {m2_kinematicBody, {-0.3, 0.0}, {90.0f, 0.0f}, 0.0f, false};
        AddBox(world, plate, 0.02f, 0.2f);
        double off = k == 0 ? 0.0 : 3.0; // beside the way
        Mover block = {m2_kinematicBody, {1.2 + off, 6.0}, {0.0f, -360.0f}, 0.0f, false};
        AddBox(world, block, 0.4f, 0.1f);
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(k == 0 ? fabs(x) < 0.01 : x > 1.1, "it goes only where no block comes");
        m2DestroyWorld(world);
    }
}

// Two bullets in flight never stop each other, but none is put into one that rests,
// sleeps or hangs on a joint, or behind it.
static void TestRestingBulletIsInTheWay(void)
{
    enum
    {
        RESTS,
        SLEEPS,
        HANGS,
        FLIES,
        WAYS
    };
    for (int32_t way = 0; way < WAYS; ++way)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        Mover plate = {m2_kinematicBody, {-0.3, 0.0}, {90.0f, 0.0f}, 0.0f, false};
        AddBox(world, plate, 0.02f, 0.2f);
        Mover crate = {m2_dynamicBody, {0.9, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId held = AddBox(world, crate, 0.1f, 0.5f);
        Mover floor = {m2_staticBody, {0.9, way == RESTS ? -0.6 : -5.0}, {0.0f, 0.0f}, 0.0f, false};
        m2BodyId ground = AddBox(world, floor, 0.1f, 0.1f);
        if (way == SLEEPS)
        {
            m2Body_SetAwake(world, held, false);
        }
        if (way == HANGS)
        {
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.bodyIdA = ground;
            jd.bodyIdB = held;
            jd.localAnchorA = (m2Vec2){0.0f, 5.0f};
            NewRevoluteJoint(world, &jd);
        }
        Step(world, s_step, 4);
        double x = m2Body_GetPosition(world, bullet).x;
        CHECK(way == FLIES ? x > 1.1 : x < 0.8, "a bullet that rests is in the way");
        m2DestroyWorld(world);
    }
}

// A shot fired ahead of a long bar that turns, which goes further there in a substep
// than it is thick.
static void TestShotAheadOfATurningBar(void)
{
    for (int32_t i = 0; i < 10; ++i)
    {
        m2World* world = SmallWeightless();
        Mover bar = {m2_kinematicBody, {0.0, 0.0}, {0.0f, 0.0f}, 20.0f, false};
        AddBox(world, bar, 2.0f, 0.02f);
        Mover shot = {m2_dynamicBody, {1.5, 0.08 + 0.005 * i}, {0.0f, 60.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, shot, 0.05f);
        Step(world, s_step, 4);
        Step(world, s_step, 4);
        double flown = m2Body_GetPosition(world, bullet).y - shot.position.y;
        CHECK(fabs(flown - 2.0) < 1.0e-3, "it flies off");
        m2DestroyWorld(world);
    }
}

// A plate meets a bullet in flight where it passes another that lies on the floor.
// Overlapped from the start, that one does not hold it back.
static void TestMetWhileItPassesAnother(void)
{
    for (int32_t i = 0; i < 5; ++i)
    {
        m2World* world = SmallWeightless();
        Mover ground = {m2_staticBody, {0.0, -0.1}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, ground, 0.02f, 0.05f);
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        AddBall(world, rest, 0.05f);
        Mover flies = {m2_dynamicBody, {-0.2, 0.06}, {20.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, flies, 0.05f);
        Mover comes = {m2_kinematicBody, {-1.01 + 0.03 * i, 0.3}, {90.0f, 0.0f}, 0.0f, false};
        m2BodyId plate = AddBox(world, comes, 0.02f, 0.28f);
        Step(world, s_step, 4);
        CHECK(m2Body_GetPosition(world, bullet).x > m2Body_GetPosition(world, plate).x,
              "the plate takes it along");
        m2DestroyWorld(world);
    }
}

// One that the same plate already takes along is not in the way of the next, though
// it slides toward its place.
static void TestNextShotMeetsThePlateToo(void)
{
    m2World* world = SmallWeightless();
    Mover plate = {m2_kinematicBody, {-0.02, 0.0}, {90.0f, 0.0f}, 0.0f, false};
    AddBox(world, plate, 0.02f, 0.5f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.enableBullet = true;
    bd.position = (m2Pos2){0.05, 0.19};
    bd.linearVelocity = (m2Vec2){90.0f, -3.0f};
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.0f;
    m2Circle circle = {{0.0f, 0.0f}, 0.05f};
    m2BodyId rides = NewBody(world, &bd);
    NewCircleShape(world, rides, &sd, &circle);
    Mover rest = {m2_dynamicBody, {2.3, 0.0}, {0.0f, 0.0f}, 0.0f, true};
    m2BodyId bullet = AddBall(world, rest, 0.05f);
    Step(world, s_step, 4);
    Step(world, s_step, 4);
    CHECK(m2Body_GetPosition(world, rides).y < 0.1, "the first slides on");
    CHECK(m2Body_GetPosition(world, bullet).x > 2.9, "the plate takes the second along");
    m2DestroyWorld(world);
}

// A block that a wall stops, and then a bullet meets, wherever the three stand
// among the slots.
static void TestStoppedBodyMeetsAlikeInAnySlot(void)
{
    m2Pos2 ends[6];
    static const int32_t orders[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2},
                                         {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    for (int32_t k = 0; k < 6; ++k)
    {
        m2World* world = SmallWeightless();
        m2BodyId bullet = m2_nullBodyId;
        for (int32_t n = 0; n < 3; ++n)
        {
            if (orders[k][n] == 0)
            {
                Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 12.0f}, 0.0f, true};
                bullet = AddBall(world, rest, 0.05f);
            }
            else if (orders[k][n] == 1)
            {
                Mover block = {m2_dynamicBody, {-0.5, 0.1}, {90.0f, 0.0f}, 0.0f, false};
                AddBox(world, block, 0.1f, 0.3f);
            }
            else
            {
                Mover wall = {m2_staticBody, {0.6, 0.36}, {0.0f, 0.0f}, 0.0f, false};
                AddBox(world, wall, 0.05f, 0.03f); // above the bullet's way
            }
        }
        Step(world, s_step, 4);
        ends[k] = m2Body_GetPosition(world, bullet);
        CHECK(ends[k].x == ends[0].x && ends[k].y == ends[0].y, "each order ends alike");
        m2DestroyWorld(world);
    }
    CHECK(ends[0].x > 0.1, "the block takes the bullet along");
}

// A kinematic body without a velocity is a wall like any other.
static void TestStandingPlateIsAWall(void)
{
    for (int32_t i = 0; i < SHOTS; ++i)
    {
        m2Pos2 end[2];
        for (int32_t k = 0; k < 2; ++k)
        {
            m2World* world = SmallWeightless();
            Mover plate = {
                k == 0 ? m2_staticBody : m2_kinematicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, false};
            AddBox(world, plate, 0.02f, 0.5f);
            Mover other = {m2_kinematicBody, {50.0, 0.0}, {1.0f, 0.0f}, 0.0f, false};
            AddBall(world, other, 0.1f); // so that something moves
            Mover shot = {
                m2_dynamicBody, {-0.1 - 1.5 * i / SHOTS, 0.0}, {100.0f, 1.0f}, 0.0f, true};
            m2BodyId bullet = AddBall(world, shot, 0.05f);
            Step(world, s_step, 4);
            end[k] = m2Body_GetPosition(world, bullet);
            m2DestroyWorld(world);
        }
        CHECK(end[0].x == end[1].x && end[0].y == end[1].y, "both stop it at the same place");
    }
}

// A plate from any side finds the bullet, also when only one of its ends is far.
static void TestPlateFromAnySide(void)
{
    static const m2Vec2 sides[] = {{1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f}};
    for (int32_t i = 0; i < 4 * SHOTS; ++i)
    {
        m2World* world = SmallWeightless();
        Mover rest = {m2_dynamicBody, {0.0, 0.0}, {0.0f, 0.0f}, 0.0f, true};
        m2BodyId bullet = AddBall(world, rest, 0.05f);
        m2Vec2 d = sides[i % 4];
        double start = 0.2 + 0.6 * (i / 4) / SHOTS; // of a way of 1 m
        Mover plate = {m2_kinematicBody,
                       {-start * (double)d.x, -start * (double)d.y},
                       {60.0f * d.x, 60.0f * d.y},
                       0.0f,
                       false};
        AddBox(world, plate, 0.05f, 0.05f);
        Step(world, s_step, 4);
        m2Pos2 p = m2Body_GetPosition(world, bullet);
        double gone = p.x * (double)d.x + p.y * (double)d.y;
        CHECK(fabs(gone - (1.0 - start + 0.1025)) < 0.004, "it goes along to the end");
        m2DestroyWorld(world);
    }
}

// A body that touches more than the solver has colors for leaves some of its
// contacts without one. A bullet a centimeter above it has a contact all the same.
static void TestCrowdedBodyHoldsItsBullets(void)
{
    enum
    {
        CROWD = 40
    };
    m2World* worlds[2];
    m2BodyId bullets[2][CROWD];
    for (int32_t k = 0; k < 2; ++k)
    {
        worlds[k] = Weightless();
        Mover table = {m2_dynamicBody, {0.0, -0.5}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(worlds[k], table, 10.0f, 0.5f);
        for (int32_t i = 0; i < CROWD; ++i)
        {
            Mover rest = {m2_dynamicBody, {-9.75 + 0.5 * i, 0.06}, {0.0f, 0.0f}, 0.0f, true};
            bullets[k][i] = AddBall(worlds[k], rest, 0.05f);
        }
        Mover plate = {
            m2_kinematicBody, {-10.5, k == 0 ? 0.08 : 50.0}, {1230.0f, 0.0f}, 0.0f, false};
        AddBox(worlds[k], plate, 0.02f, 0.04f); // passes over the table, past all of them
        Step(worlds[k], s_step, 4);
    }
    int32_t overflow = m2World_GetCounters(worlds[0]).overflowCount;
    CHECK(overflow > 0, "some contacts have no color");
    for (int32_t i = 0; i < CROWD; ++i)
    {
        double x = m2Body_GetPosition(worlds[0], bullets[0][i]).x;
        double alone = m2Body_GetPosition(worlds[1], bullets[1][i]).x;
        CHECK(fabs(x - alone) < 0.01, "none is taken along");
    }
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// Nor does a joint that the solver has no color for let its bullet go.
static void TestCrowdedHubHoldsItsBullets(void)
{
    enum
    {
        CROWD = 40
    };
    m2World* worlds[2];
    m2BodyId bullets[2][CROWD];
    for (int32_t k = 0; k < 2; ++k)
    {
        worlds[k] = Weightless();
        Mover hub = {m2_dynamicBody, {0.0, -5.0}, {0.0f, 0.0f}, 0.0f, false};
        m2BodyId held = AddBox(worlds[k], hub, 10.0f, 0.5f);
        for (int32_t i = 0; i < CROWD; ++i)
        {
            Mover rest = {m2_dynamicBody, {-9.75 + 0.5 * i, 0.0}, {0.0f, 0.0f}, 0.0f, true};
            bullets[k][i] = AddBall(worlds[k], rest, 0.05f);
            m2DistanceJointDef jd = m2DefaultDistanceJointDef();
            jd.bodyIdA = held;
            jd.bodyIdB = bullets[k][i];
            jd.localAnchorA = (m2Vec2){(float)rest.position.x, 0.0f};
            jd.length = 5.0f;
            NewDistanceJoint(worlds[k], &jd);
        }
        Mover plate = {
            m2_kinematicBody, {-10.5, k == 0 ? 0.0 : 50.0}, {1230.0f, 0.0f}, 0.0f, false};
        AddBox(worlds[k], plate, 0.02f, 0.04f);
        Step(worlds[k], s_step, 4);
    }
    CHECK(m2World_GetCounters(worlds[0]).overflowCount > 0, "some joints have no color");
    for (int32_t i = 0; i < CROWD; ++i)
    {
        double x = m2Body_GetPosition(worlds[0], bullets[0][i]).x;
        double alone = m2Body_GetPosition(worlds[1], bullets[1][i]).x;
        CHECK(fabs(x - alone) < 0.01, "none is taken along");
    }
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// A joint that only filters holds nothing: its bullet goes along as a free
// one does, to the bit.
static void TestFilterJointHoldsNothing(void)
{
    m2Pos2 ends[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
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

// A joint that only filters keeps a bullet from meeting the other body.
static void TestFilteredBodyIsNotMet(void)
{
    m2World* world = SmallWeightless();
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

// A target that turns a rod toward a wall stops turning it there.
static void TestWallStopsTheTurn(void)
{
    m2World* world = SmallWeightless();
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

// Two bullets on one target: each goes along from its own impact, and neither
// knows of the other.
static void TestOneTargetTakesTwoBullets(void)
{
    m2Pos2 ends[2][3];
    for (int32_t i = 0; i < 2; ++i)
    {
        m2World* world = SmallWeightless();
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
static uint64_t RunPen(m2WorldDef def)
{
    m2World* world = NewWorld(&def);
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

static void TestWorkersMoveThePenTheSame(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    uint64_t usual = RunPen(def);
    int32_t workers = 4;
    TpUseWorkers(&def, &workers);
    CHECK(RunPen(def) == usual, "four workers, the same motion");
}

// Plates that sweep through boxes with the bullet flag, some between two plates at once
// and all against each other and a standing wall; the hash after every step.
static uint64_t RunPlates(m2WorldDef def)
{
    enum
    {
        ROWS = 12,
        EACH = 8
    };
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    uint32_t seed = 11;
    for (int32_t r = 0; r < ROWS; ++r)
    {
        double y = 8.0 * r;
        float speed = 10.0f + 3.0f * (float)r;
        Mover left = {m2_kinematicBody, {-3.0, y}, {speed, 0.0f}, 0.0f, false};
        Mover right = {
            r % 2 == 0 ? m2_kinematicBody : m2_dynamicBody, {3.0, y}, {-speed, 0.0f}, 0.0f, false};
        Mover stands = {m2_staticBody, {8.0, y}, {0.0f, 0.0f}, 0.0f, false};
        AddBox(world, left, 0.02f, 3.0f);
        AddBox(world, right, 0.02f, 3.0f);
        AddBox(world, stands, 0.02f, 3.0f);
        for (int32_t k = 0; k < EACH; ++k)
        {
            Mover flies = {m2_dynamicBody,
                           {4.0 * Next(&seed) - 2.0, y + 4.0 * Next(&seed) - 2.0},
                           {(float)(200.0 * Next(&seed) - 100.0), 0.0f},
                           20.0f,
                           true};
            AddBox(world, flies, 0.05f, 0.05f);
        }
    }
    uint64_t hash = 0;
    for (int32_t k = 0; k < 30; ++k)
    {
        Step(world, s_step, 4);
        hash = hash * 31u + m2World_Hash(world);
    }
    m2DestroyWorld(world);
    return hash;
}

static void TestWorkersPushTheSame(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    uint64_t usual = RunPlates(def);
    int32_t workers = 8;
    TpUseWorkers(&def, &workers);
    CHECK(RunPlates(def) == usual, "eight workers, the same motion");
}

int main(void)
{
    TestEveryAimedShotHits();
    TestSmallFastTargets();
    TestWallStopsACarriedBullet();
    TestLongBulletTurnsWithItsTarget();
    TestHeavierBodyTakesTheBullet();
    TestMovingChainIsOneSided();
    TestEachBulletFindsItsTarget();
    TestWhoTakesTheBullet();
    TestNothingElseMoves();
    TestWhatStandsKeepsThemApart();
    TestJointedBulletMeetsInItsSubsteps();
    TestDeepNeighborsDoNotHoldTheBullet();
    TestHeldBulletIsNotTaken();
    TestWhatTheWayMeets();
    TestTipOfASpinningBulletMeets();
    TestPlateStopsAnArrival();
    TestDeepArrivalStays();
    TestWallBeforeTheMeeting();
    TestRollingBallTakesTheBullet();
    TestEndOfATurningRod();
    TestNoMeetingOnTooLongAWay();
    TestParticleHoldsTheBullet();
    TestHeldBodyGoesItsWay();
    TestFirstThingDecides();
    TestRestoreKeepsTheMeetings();
    TestCrateHoldsItsBullet();
    TestComingPlateStopsTheWay();
    TestFilteredBodyIsNotMet();
    TestStruckBulletStaysInFront();
    TestStruckCornersStayInFront();
    TestPushedBulletStopsAtAWall();
    TestPressKeepsBulletsOnAChain();
    TestCarryStopsAtAChain();
    TestRisingChainKeepsItsBullets();
    TestLockedBulletIsNotTakenAlong();
    TestPassedPlateTakesNothing();
    TestWallWithTheFlagIsAWall();
    TestShotFromAFastCar();
    TestBlockFromFarStopsTheWay();
    TestRestingBulletIsInTheWay();
    TestShotAheadOfATurningBar();
    TestMetWhileItPassesAnother();
    TestNextShotMeetsThePlateToo();
    TestStoppedBodyMeetsAlikeInAnySlot();
    TestStandingPlateIsAWall();
    TestPlateFromAnySide();
    TestCrowdedBodyHoldsItsBullets();
    TestCrowdedHubHoldsItsBullets();
    TestFilterJointHoldsNothing();
    TestWallStopsTheTurn();
    TestOneTargetTakesTwoBullets();
    TestLockHoldsTheRotation();
    TestLowerSlotDecidesATie();
    TestBulletBehindAFasterFloor();
    TestSlowBulletsIgnoreAFastNeighbor();
    TestWorkersMoveThePenTheSame();
    TestWorkersPushTheSame();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
