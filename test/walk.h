// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The seeded API walk: random sessions over the whole public API
// (creates, destroys, setters, chains, joints, particles, water volumes,
// teleports, type flips), each checked for the three promises:
//   1. a journal of the walk replays onto the recorded hash,
//   2. snapshot, a divergent future and restore return the exact bits,
//      and a re-snapshot is byte-equal,
//   3. a twin of the same seed, with or without a journal and with three
//      task-system workers, reaches the same hash.
// test_walk.c runs it over the regression bank and the nightly seeds;
// test_golden.c pins the hash of its ten canonical seeds; fuzz_walk.c
// drives it from fuzzer input.

#ifndef MAUL2D_TEST_WALK_H
#define MAUL2D_TEST_WALK_H

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"

#include "maul2d/maul2d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// xorshift64: fixed seeds, no libc rand, identical draws everywhere.
static uint64_t s_rng;

// The bytes of every tape the walk recorded, hashed in order: the
// journal format is pinned with the world's bits.
static uint64_t s_walkTapeHash = M2_HASH_INIT;

// The size of the last tape the walk recorded.
static int64_t s_walkTapeSize = 0;

// A state format's bytes as the golden lines pin them: everything after
// the prefix's ABI word (offset 4), with the ABI word of a header embedded
// at `embedded` (0 for none) zeroed in a copy, so a release bump moves no
// line. Each ABI word must be this release's.
static uint64_t HashStateBytes(uint64_t hash, const uint8_t* bytes, int64_t size, int32_t embedded)
{
    uint8_t* copy = malloc((size_t)size);
    if (copy == NULL || size < 16 || embedded + 16 > size)
    {
        CHECK(false, "state bytes to hash");
        free(copy);
        return hash;
    }
    memcpy(copy, bytes, (size_t)size);
    uint32_t abi = 0;
    memcpy(&abi, copy + 4, sizeof(abi));
    CHECK(abi == M2_ABI_VERSION, "a state header carries this release's ABI version");
    if (embedded > 0)
    {
        memcpy(&abi, copy + embedded + 4, sizeof(abi));
        CHECK(abi == M2_ABI_VERSION, "an embedded header carries this release's ABI version");
        memset(copy + embedded + 4, 0, sizeof(abi));
    }
    hash = m2Hash64(hash, copy + 8, (int32_t)(size - 8));
    free(copy);
    return hash;
}

// A tape's bytes as the golden lines pin them: the embedded snapshot
// starts where the tape's header ends (headerBytes, offset 12). A tape
// whose records restore would carry more snapshots; the walk restores
// none while it records.
static uint64_t HashTapeBytes(uint64_t hash, const uint8_t* tape, int64_t size)
{
    uint32_t headerBytes = 0;
    if (size >= 16)
    {
        memcpy(&headerBytes, tape + 12, sizeof(headerBytes));
    }
    return HashStateBytes(hash, tape, size, (int32_t)headerBytes);
}

// A fuzz target drives the walk from its input instead: each draw takes
// the next eight bytes, and the seed's xorshift takes over when they run
// out. A walk from a seed has no bytes and draws exactly as before.
static const uint8_t* s_walkBytes;
static size_t s_walkByteCount;
static size_t s_walkByteAt;

static uint64_t NextU64(void)
{
    if (s_walkByteAt < s_walkByteCount)
    {
        uint64_t drawn = 0;
        for (int32_t k = 0; k < 8 && s_walkByteAt < s_walkByteCount; ++k)
        {
            drawn |= (uint64_t)s_walkBytes[s_walkByteAt++] << (8 * k);
        }
        return drawn;
    }
    uint64_t x = s_rng;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    s_rng = x;
    return x;
}

static uint32_t Pick(uint32_t n)
{
    return (uint32_t)(NextU64() % (uint64_t)n);
}

// Quantized draws: every value is an exact float, so all platforms
// construct identical worlds from identical seeds.
static float PickUnit(void)
{
    return (float)Pick(101) * 0.01f;
}

static double PickCoord(void)
{
    return ((double)Pick(241) - 120.0) * 0.1;
}

static m2BodyId RandomBody(m2World* world)
{
    m2BodyId ids[16];
    int32_t n = m2World_GetBodies(world, ids, 16);
    // The total can exceed the buffer (the enumeration contract);
    // only pick from what we actually received.
    if (n > 16)
    {
        n = 16;
    }
    if (n == 0)
    {
        m2BodyId nil = {0, 0};
        return nil;
    }
    return ids[Pick((uint32_t)n)];
}

static m2JointId RandomJoint(m2World* world)
{
    m2JointId ids[8];
    int32_t n = m2World_GetJoints(world, ids, 8);
    if (n > 8)
    {
        n = 8;
    }
    if (n == 0)
    {
        m2JointId nil = {0, 0};
        return nil;
    }
    return ids[Pick((uint32_t)n)];
}

static m2ShapeId RandomShape(m2World* world)
{
    m2BodyId body = RandomBody(world);
    m2ShapeId nil = {0, 0};
    if (body.index1 == 0)
    {
        return nil;
    }
    m2ShapeId ids[16];
    int32_t n = m2Body_GetShapes(world, body, ids, 16);
    if (n > 16)
    {
        n = 16; // a chain body can hold more shapes than the buffer
    }
    if (n == 0)
    {
        return nil;
    }
    return ids[Pick((uint32_t)n)];
}

// The pool RunScenario makes; the walk never destroys it.
static m2WaterVolumeId s_walkPool;

// The writers 1.3.0 added, one draw in ten of every walk, the canonical
// seeds of M2_JOURNAL_HASH included.
static void DoLateWriterOp(m2World* world)
{
    uint32_t which = Pick(5);
    if (which == 0)
    {
        m2BodyId body = RandomBody(world);
        if (body.index1 != 0)
        {
            static const float thresholds[5] = {0.0f, 0.02f, 0.05f, 0.2f, 0.6f};
            m2Body_SetSleepThreshold(world, body, thresholds[Pick(5)]);
        }
        return;
    }
    if (which == 1)
    {
        if (m2World_GetCounters(world).bodyCount >= 15)
        {
            return;
        }
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        double px = PickCoord();
        double py = (double)Pick(80) * 0.1;
        bd.position = (m2Pos2){px, py};
        bd.sleepThreshold = (float)Pick(16) * 0.04f; // 0 is the default
        NewBody(world, &bd);
        return;
    }
    if (which == 2)
    {
        m2ChainId ids[8];
        int32_t n = m2World_GetChains(world, ids, 8);
        n = n < 8 ? n : 8;
        if (n == 0)
        {
            return;
        }
        m2ChainId chain = ids[Pick((uint32_t)n)];
        float value = PickUnit() * 0.9f;
        if (Pick(2) == 0)
        {
            m2Chain_SetFriction(world, chain, value);
        }
        else
        {
            m2Chain_SetRestitution(world, chain, value);
        }
        return;
    }
    if (which == 3)
    {
        m2WaterVolume_SetUserData(world, s_walkPool, (uint64_t)Pick(1000));
        return;
    }
    // A motor joint, picked among the motor joints alone; with none, one
    // is made that pulls its bodies 2 m apart, so its budgets bind.
    m2JointId ids[8];
    int32_t n = m2World_GetJoints(world, ids, 8);
    n = n < 8 ? n : 8;
    int32_t motors = 0;
    for (int32_t i = 0; i < n; ++i)
    {
        if (m2Joint_GetType(world, ids[i]) == m2_motorJoint)
        {
            ids[motors++] = ids[i];
        }
    }
    if (motors == 0)
    {
        m2BodyId a = RandomBody(world);
        m2BodyId b = RandomBody(world);
        if (m2World_GetCounters(world).jointCount >= 7 || a.index1 == 0 || b.index1 == 0 ||
            a.index1 == b.index1)
        {
            return;
        }
        m2MotorJointDef jd = m2DefaultMotorJointDef();
        jd.bodyIdA = a;
        jd.bodyIdB = b;
        jd.linearOffset = (m2Vec2){2.0f, 0.0f};
        jd.maxForce = 20.0f;
        jd.maxTorque = 5.0f;
        NewMotorJoint(world, &jd);
        return;
    }
    m2JointId joint = ids[Pick((uint32_t)motors)];
    static const float budgets[5] = {0.0f, 1.0f, 5.0f, 50.0f, 400.0f};
    float budget = budgets[Pick(5)];
    if (Pick(2) == 0)
    {
        m2MotorJoint_SetMaxForce(world, joint, budget);
    }
    else
    {
        m2MotorJoint_SetMaxTorque(world, joint, budget * 0.25f);
    }
}

static void DoRandomOp(m2World* world)
{
    if (Pick(10) == 0)
    {
        DoLateWriterOp(world);
        return;
    }
    m2Counters counters = m2World_GetCounters(world);
    uint32_t roll = Pick(100);

    if (roll < 24)
    {
        float dt = Pick(2) == 0 ? 1.0f / 60.0f : 1.0f / 120.0f;
        int32_t substeps = 2 << Pick(2); // 2, 4, or 8
        Step(world, dt, substeps);
        return;
    }
    if (roll < 30)
    {
        // Water ops: emit, fill (the jelly road: op 57 and its nets
        // must live under all four promises), retarget, destroy.
        uint32_t which = Pick(4);
        if (which == 3)
        {
            float half = 0.08f + (float)Pick(3) * 0.04f;
            double fx = PickCoord();
            double fy = (double)Pick(50) * 0.1;
            uint32_t kind = Pick(6);
            uint32_t flags = kind == 1   ? m2_tensileParticle
                             : kind == 2 ? m2_viscousParticle
                             : kind == 3 ? m2_powderParticle
                             : kind == 4 ? m2_springParticle
                             : kind == 5 ? (m2_springParticle | m2_elasticParticle)
                                         : 0;
            m2Polygon tub = m2MakeBox(half, half);
            FillParticles(world, &tub, (m2Pos2){fx, fy}, (m2Vec2){0.0f, 0.0f}, flags);
            return;
        }
        if (which == 0)
        {
            double px = PickCoord();
            double py = (double)Pick(60) * 0.1;
            float vx = (float)((int32_t)Pick(7) - 3);
            float vy = (float)((int32_t)Pick(7) - 3);
            uint32_t kind = Pick(5);
            uint32_t flags =
                kind == 0 ? m2_tensileParticle
                          : (kind == 1 ? m2_viscousParticle : (kind == 2 ? m2_powderParticle : 0));
            EmitParticle(world, (m2Pos2){px, py}, (m2Vec2){vx, vy}, flags);
            return;
        }
        m2ParticleId targets[128];
        int32_t live = m2World_GetParticles(world, targets, 128);
        if (live == 0)
        {
            return;
        }
        uint32_t victim = Pick((uint32_t)live);
        if (which == 1)
        {
            float vx = (float)((int32_t)Pick(9) - 4);
            float vy = (float)((int32_t)Pick(9) - 4);
            m2Particle_SetVelocity(world, targets[victim], (m2Vec2){vx, vy});
            return;
        }
        DestroyParticle(world, targets[victim]);
        return;
    }
    if (roll < 35)
    {
        if (counters.bodyCount >= 15)
        {
            return;
        }
        m2BodyDef bd = m2DefaultBodyDef();
        uint32_t kind = Pick(100);
        bd.type = kind < 60 ? m2_dynamicBody : (kind < 85 ? m2_staticBody : m2_kinematicBody);
        // One draw per statement: evaluation order inside initializer
        // lists and argument lists is indeterminately sequenced in C,
        // and the fuzzer's first CI run proved compilers disagree.
        double px = PickCoord();
        double py = (double)Pick(80) * 0.1;
        bd.position = (m2Pos2){px, py};
        if (bd.type == m2_dynamicBody)
        {
            bd.enableBullet = Pick(7) == 0;
            bd.gravityScale = 0.5f + (float)Pick(11) * 0.1f;
            float vx = (float)((int32_t)Pick(9) - 4);
            float vy = (float)((int32_t)Pick(9) - 4);
            bd.linearVelocity = (m2Vec2){vx, vy};
        }
        NewBody(world, &bd);
        return;
    }
    if (roll < 45)
    {
        if (counters.shapeCount >= 26)
        {
            return;
        }
        m2BodyId body = RandomBody(world);
        if (body.index1 == 0)
        {
            return;
        }
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.density = (float)(Pick(3) + 1) * 0.75f;
        sd.friction = PickUnit() * 0.9f;
        sd.restitution = PickUnit() * 0.8f;
        sd.rollingResistance = sd.restitution * 0.25f; // no draw of its own
        sd.isSensor = Pick(10) == 0;
        sd.oneWay.y = !sd.isSensor && sd.restitution < 0.15f ? 1.0f : 0.0f; // nor here
        sd.categoryBits = 1ull << Pick(4);
        sd.maskBits = Pick(5) == 0 ? 0x5u : UINT64_MAX;
        sd.groupIndex = (int32_t)Pick(5) - 2;
        uint32_t kind = Pick(3);
        if (kind == 0)
        {
            float cx = (float)((int32_t)Pick(11) - 5) * 0.1f;
            float cy = (float)((int32_t)Pick(11) - 5) * 0.1f;
            float radius = 0.2f + (float)Pick(25) * 0.01f;
            m2Circle circle = {{cx, cy}, radius};
            NewCircleShape(world, body, &sd, &circle);
        }
        else if (kind == 1)
        {
            float half = 0.15f + (float)Pick(30) * 0.01f;
            m2Capsule capsule = {{-half, 0.0f}, {half, 0.0f}, 0.1f + (float)Pick(20) * 0.01f};
            NewCapsuleShape(world, body, &sd, &capsule);
        }
        else
        {
            float halfW = 0.15f + (float)Pick(40) * 0.01f;
            float halfH = 0.15f + (float)Pick(40) * 0.01f;
            m2Polygon box = m2MakeBox(halfW, halfH);
            NewPolygonShape(world, body, &sd, &box);
        }
        return;
    }
    if (roll < 50)
    {
        if (counters.jointCount >= 7)
        {
            return;
        }
        m2BodyId a = RandomBody(world);
        m2BodyId b = RandomBody(world);
        if (a.index1 == 0 || b.index1 == 0 || (a.index1 == b.index1))
        {
            return;
        }
        float aax = (float)((int32_t)Pick(5) - 2) * 0.1f;
        float aay = (float)((int32_t)Pick(5) - 2) * 0.1f;
        float abx = (float)((int32_t)Pick(5) - 2) * 0.1f;
        float aby = (float)((int32_t)Pick(5) - 2) * 0.1f;
        m2Vec2 anchorA = {aax, aay};
        m2Vec2 anchorB = {abx, aby};
        m2JointId made = {0, 0};
        bool collide = Pick(4) == 0;
        uint32_t type = Pick(11);
        if (type == 10)
        {
            m2RatchetJointDef jd = m2DefaultRatchetJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.enableConnectedCollision = collide;
            float tooth = 0.2f + (float)Pick(5) * 0.1f;
            jd.toothAngle = Pick(2) == 0 ? tooth : -tooth;
            NewRatchetJoint(world, &jd);
            return;
        }
        if (type == 9)
        {
            m2PulleyJointDef jd = m2DefaultPulleyJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.enableConnectedCollision = collide;
            m2Pos2 pa = m2Body_GetPosition(world, a);
            m2Pos2 pb = m2Body_GetPosition(world, b);
            float sideA = (float)Pick(5) - 2.0f;
            float riseA = 2.0f + (float)Pick(4);
            float sideB = (float)Pick(5) - 2.0f;
            float riseB = 2.0f + (float)Pick(4);
            jd.groundAnchorA = (m2Pos2){pa.x + (double)sideA, pa.y + (double)riseA};
            jd.groundAnchorB = (m2Pos2){pb.x + (double)sideB, pb.y + (double)riseB};
            jd.ratio = 0.5f + (float)Pick(4) * 0.5f;
            NewPulleyJoint(world, &jd);
            return;
        }
        if (type == 8)
        {
            m2GearJointDef jd = m2DefaultGearJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.enableConnectedCollision = collide;
            float ratio = 0.5f + (float)Pick(4) * 0.5f;
            jd.ratio = Pick(2) == 0 ? ratio : -ratio;
            NewGearJoint(world, &jd);
            return;
        }
        if (type == 6)
        {
            m2MotorJointDef jd = m2DefaultMotorJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.enableConnectedCollision = collide;
            float ox = (float)((int32_t)Pick(7) - 3) * 0.5f;
            float oy = (float)((int32_t)Pick(7) - 3) * 0.5f;
            jd.linearOffset = (m2Vec2){ox, oy};
            jd.angularOffset = (float)((int32_t)Pick(5) - 2) * 0.2f;
            jd.maxForce = 10.0f + (float)Pick(50);
            jd.maxTorque = 5.0f + (float)Pick(20);
            NewMotorJoint(world, &jd);
            return;
        }
        if (type == 7)
        {
            m2MouseJointDef jd = m2DefaultMouseJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.enableConnectedCollision = collide;
            m2Pos2 bp = m2Body_GetPosition(world, b);
            double tx = (double)((int32_t)Pick(9) - 4) * 0.5;
            double ty = (double)((int32_t)Pick(9) - 4) * 0.5;
            jd.target = (m2Pos2){bp.x + tx, bp.y + ty};
            jd.maxForce = 20.0f + (float)Pick(60);
            NewMouseJoint(world, &jd);
            return;
        }
        if (type == 5)
        {
            m2FilterJointDef jd = m2DefaultFilterJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            NewFilterJoint(world, &jd);
            return;
        }
        if (type == 0)
        {
            m2DistanceJointDef jd = m2DefaultDistanceJointDef();
            jd.enableConnectedCollision = collide;
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = anchorA;
            jd.localAnchorB = anchorB;
            jd.springHertz = (float)Pick(3) * 2.0f;
            jd.springDampingRatio = PickUnit();
            jd.enableSpring = jd.springHertz > 0.0f;
            made = NewDistanceJoint(world, &jd);
        }
        else if (type == 1)
        {
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.enableConnectedCollision = collide;
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = anchorA;
            jd.localAnchorB = anchorB;
            uint32_t springOn = Pick(2);
            jd.enableSpring = springOn == 1;
            jd.springHertz = springOn == 1 ? 2.0f : 0.0f;
            jd.springDampingRatio = 0.5f;
            jd.enableMotor = Pick(2) == 0;
            jd.motorSpeed = (float)((int32_t)Pick(7) - 3);
            jd.maxMotorEffort = 5.0f + (float)Pick(20);
            jd.enableLimit = Pick(2) == 0;
            jd.lowerAngle = -0.1f - (float)Pick(10) * 0.05f;
            jd.upperAngle = 0.1f + (float)Pick(10) * 0.05f;
            jd.limitHertz = jd.lowerAngle < -0.3f ? 3.0f : 0.0f; // no draw of its own
            jd.limitDampingRatio = 0.4f;
            made = NewRevoluteJoint(world, &jd);
        }
        else if (type == 2)
        {
            m2PrismaticJointDef jd = m2DefaultPrismaticJointDef();
            jd.enableConnectedCollision = collide;
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = anchorA;
            jd.localAnchorB = anchorB;
            jd.localAxisA = Pick(2) == 0 ? (m2Vec2){0.0f, 1.0f} : (m2Vec2){1.0f, 0.0f};
            jd.enableLimit = true;
            jd.lowerTranslation = -0.5f - (float)Pick(10) * 0.1f;
            jd.upperTranslation = 0.5f + (float)Pick(10) * 0.1f;
            jd.enableSpring = Pick(2) == 0;
            jd.springHertz = (float)Pick(8);
            jd.springDampingRatio = (float)Pick(3) * 0.5f;
            jd.limitHertz = jd.upperTranslation > 1.0f ? 4.0f : 0.0f; // no draw of its own
            jd.limitDampingRatio = jd.springDampingRatio;
            made = NewPrismaticJoint(world, &jd);
        }
        else if (type == 3)
        {
            m2WeldJointDef jd = m2DefaultWeldJointDef();
            jd.enableConnectedCollision = collide;
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = anchorA;
            jd.localAnchorB = anchorB;
            jd.linearSpringHertz = (float)Pick(3) * 2.0f;
            jd.linearSpringDampingRatio = PickUnit();
            jd.angularSpringHertz = (float)Pick(3) * 3.0f;
            jd.angularSpringDampingRatio = PickUnit();
            made = NewWeldJoint(world, &jd);
        }
        else
        {
            m2WheelJointDef jd = m2DefaultWheelJointDef();
            jd.enableConnectedCollision = collide;
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = anchorA;
            jd.localAnchorB = anchorB;
            jd.localAxisA = (m2Vec2){0.0f, 1.0f};
            jd.enableSpring = Pick(2) == 0;
            jd.springHertz = 1.0f + (float)Pick(4);
            jd.springDampingRatio = PickUnit();
            jd.enableMotor = Pick(3) == 0;
            jd.motorSpeed = (float)((int32_t)Pick(9) - 4);
            jd.maxMotorEffort = 5.0f + (float)Pick(15);
            made = NewWheelJoint(world, &jd);
        }
        if (made.index1 != 0 && Pick(5) == 0)
        {
            float bf = 10.0f + (float)Pick(60);
            float bt = 5.0f + (float)Pick(30);
            m2Joint_SetBreakLimits(world, made, bf, bt);
        }
        return;
    }
    if (roll < 54)
    {
        if (m2World_GetChains(world, NULL, 0) >= 5 || counters.shapeCount >= 24)
        {
            return;
        }
        m2BodyId body = RandomBody(world);
        if (body.index1 == 0)
        {
            return;
        }
        m2ChainDef cd = m2DefaultChainDef();
        cd.friction = 0.3f + PickUnit() * 0.6f;
        float y = (float)((int32_t)Pick(9) - 4);
        float x = (float)((int32_t)Pick(9) - 4);
        if (Pick(3) == 0)
        {
            m2Vec2 loop[4] = {{x, y - 1.0f}, {x + 1.0f, y}, {x, y + 1.0f}, {x - 1.0f, y}};
            cd.points = loop;
            cd.count = 4;
            cd.isLoop = true;
            NewChain(world, body, &cd);
        }
        else
        {
            m2Vec2 open[5] = {{x + 4.0f, y}, {x + 2.0f, y}, {x, y}, {x - 2.0f, y}, {x - 4.0f, y}};
            m2SurfaceMaterial links[2] = {m2DefaultSurfaceMaterial(), m2DefaultSurfaceMaterial()};
            links[0].friction = cd.friction;
            links[1].friction = 1.2f - cd.friction;
            links[1].tangentSpeed = 0.5f;
            links[1].materialId = 4;
            cd.points = open;
            cd.count = 5;
            cd.materials = links;
            cd.materialCount = 2;
            NewChain(world, body, &cd);
        }
        return;
    }
    if (roll < 58)
    {
        m2BodyId body = RandomBody(world);
        if (body.index1 != 0)
        {
            DestroyBody(world, body);
        }
        return;
    }
    if (roll < 62)
    {
        m2ShapeId shape = RandomShape(world);
        if (shape.index1 != 0)
        {
            DestroyShape(world, shape); // chain links included: partial chains must survive
        }
        return;
    }
    if (roll < 65)
    {
        m2JointId joint = RandomJoint(world);
        if (joint.index1 != 0)
        {
            DestroyJoint(world, joint);
        }
        return;
    }
    if (roll < 67)
    {
        m2ChainId ids[8];
        int32_t n = m2World_GetChains(world, ids, 8);
        if (n > 0)
        {
            DestroyChain(world, ids[Pick((uint32_t)n)]);
        }
        return;
    }
    if (roll < 75)
    {
        m2BodyId body = RandomBody(world);
        if (body.index1 == 0)
        {
            return;
        }
        uint32_t which = Pick(13);
        if (which == 0)
        {
            float vx = (float)((int32_t)Pick(9) - 4);
            float vy = (float)((int32_t)Pick(9) - 4);
            m2Body_SetLinearVelocity(world, body, (m2Vec2){vx, vy});
        }
        else if (which == 1)
        {
            m2Body_SetAngularVelocity(world, body, (float)((int32_t)Pick(9) - 4));
        }
        else if (which == 2)
        {
            if (m2Body_GetType(world, body) == m2_dynamicBody)
            {
                m2Pos2 at = m2Body_GetPosition(world, body);
                float jx = (float)((int32_t)Pick(5) - 2);
                float jy = (float)((int32_t)Pick(5) - 2);
                m2Body_ApplyLinearImpulseAtPoint(world, body, (m2Vec2){jx, jy}, at);
            }
        }
        else if (which == 3)
        {
            m2Rot identity = {1.0f, 0.0f};
            double tx = PickCoord();
            double ty = (double)Pick(60) * 0.1;
            m2Body_SetTransform(world, body, (m2Pos2){tx, ty}, identity);
        }
        else if (which == 4)
        {
            m2Body_SetType(world, body, (m2BodyType)Pick(3));
        }
        else if (which == 5)
        {
            if (m2Body_GetType(world, body) == m2_dynamicBody)
            {
                float fx = (float)((int32_t)Pick(9) - 4) * 3.0f;
                float fy = (float)((int32_t)Pick(9) - 4) * 3.0f;
                if (fy < 0.0f)
                {
                    m2Body_ApplyForceKeepAsleep(world, body, (m2Vec2){fx, fy});
                }
                else
                {
                    m2Body_ApplyForce(world, body, (m2Vec2){fx, fy});
                }
            }
        }
        else if (which == 6)
        {
            if (m2Body_GetType(world, body) == m2_dynamicBody)
            {
                float torque = (float)((int32_t)Pick(9) - 4) * 2.0f;
                m2Body_ApplyTorque(world, body, torque);
            }
        }
        else if (which == 7)
        {
            m2MotionLocks locks = m2Body_GetMotionLocks(world, body);
            locks.angularZ = Pick(2) == 0;
            m2Body_SetMotionLocks(world, body, locks);
        }
        else if (which == 8)
        {
            float damping = (float)Pick(6) * 0.1f;
            m2Body_SetLinearDamping(world, body, damping);
        }
        else if (which == 9)
        {
            m2Body_EnableSleep(world, body, Pick(4) != 0);
        }
        else if (which == 10)
        {
            m2Body_SetAwake(world, body, Pick(3) != 0);
        }
        else if (which == 11)
        {
            int8_t dom = (int8_t)((int32_t)Pick(5) - 2);
            m2Body_SetDominance(world, body, dom);
        }
        else
        {
            uint64_t data = (uint64_t)Pick(1000);
            m2Body_SetUserData(world, body, data);
        }
        return;
    }
    if (roll == 75)
    {
        m2BodyId body = RandomBody(world);
        if (body.index1 != 0)
        {
            if (Pick(2) == 0)
            {
                m2Body_Enable(world, body, false);
            }
            else
            {
                m2Body_Enable(world, body, true);
            }
        }
        return;
    }
    if (roll == 76)
    {
        m2ExplosionDef boom = m2DefaultExplosionDef();
        double ex = PickCoord();
        double ey = (double)Pick(60) * 0.1;
        boom.position = (m2Pos2){ex, ey};
        boom.radius = 0.5f + (float)Pick(20) * 0.1f;
        boom.falloff = 0.5f + (float)Pick(10) * 0.1f;
        boom.impulse = (float)Pick(30) * 0.2f;
        m2World_Explode(world, &boom);
        return;
    }
    if (roll < 79)
    {
        float gx = (float)((int32_t)Pick(5) - 2) * 0.5f;
        float gy = -10.0f + (float)((int32_t)Pick(9) - 4) * 0.5f;
        m2World_SetGravity(world, (m2Vec2){gx, gy});
        return;
    }
    if (roll < 90)
    {
        m2ShapeId shape = RandomShape(world);
        if (shape.index1 == 0)
        {
            return;
        }
        uint32_t which = Pick(4);
        if (which == 0)
        {
            m2Shape_SetFriction(world, shape, PickUnit() * 0.9f);
            float belt = (float)((int32_t)Pick(5) - 2) * 0.5f;
            m2Shape_SetTangentSpeed(world, shape, belt);
        }
        else if (which == 1)
        {
            float restitution = PickUnit() * 0.8f;
            m2Shape_SetRestitution(world, shape, restitution);
            m2Shape_SetRollingResistance(world, shape, restitution * 0.25f);
            m2Shape_SetMaterialId(world, shape, (uint64_t)(restitution * 10.0f));
            if (!m2Shape_IsSensor(world, shape) &&
                m2Shape_GetType(world, shape) != m2_chainSegmentShape)
            {
                m2Vec2 way = {restitution - 0.4f, restitution < 0.4f ? 1.0f : 0.0f};
                m2Shape_SetOneWay(world, shape, way, 0.05f + 0.1f * restitution);
            }
        }
        else if (which == 3)
        {
            float density = 0.5f + (float)Pick(4) * 0.5f;
            m2Shape_SetDensity(world, shape, density);
        }
        else
        {
            uint64_t category = 1ull << Pick(4);
            uint64_t mask = Pick(4) == 0 ? 0x3u : UINT64_MAX;
            int32_t group = (int32_t)Pick(5) - 2;
            m2Shape_SetFilter(world, shape, category, mask, group);
        }
        return;
    }
    if (roll == 90)
    {
        m2ShapeId shape = RandomShape(world);
        if (shape.index1 != 0 && m2Shape_GetType(world, shape) != m2_chainSegmentShape)
        {
            if (Pick(2) == 0)
            {
                float radius = 0.2f + (float)Pick(25) * 0.01f;
                m2Circle c = {{0.0f, 0.0f}, radius};
                m2Shape_SetCircle(world, shape, &c);
            }
            else
            {
                float halfW = 0.15f + (float)Pick(30) * 0.01f;
                float halfH = 0.15f + (float)Pick(30) * 0.01f;
                m2Polygon box = m2MakeBox(halfW, halfH);
                m2Shape_SetPolygon(world, shape, &box);
            }
        }
        return;
    }
    {
        m2JointId joint = RandomJoint(world);
        if (joint.index1 == 0)
        {
            return;
        }
        uint32_t which = Pick(9);
        if (which == 0)
        {
            m2Joint_SetMotorSpeed(world, joint, (float)((int32_t)Pick(9) - 4));
        }
        else if (which == 1)
        {
            m2Joint_EnableMotor(world, joint, Pick(2) == 0);
        }
        else if (which == 2)
        {
            float lower = -0.2f - (float)Pick(8) * 0.1f;
            m2Joint_SetLimits(world, joint, lower, lower + 0.4f + (float)Pick(8) * 0.1f);
        }
        else if (which == 3)
        {
            float bf = 20.0f + (float)Pick(80);
            float bt = 10.0f + (float)Pick(40);
            m2Joint_SetBreakLimits(world, joint, bf, bt);
        }
        else if (which == 4)
        {
            float ox = (float)((int32_t)Pick(7) - 3) * 0.5f;
            float oy = (float)((int32_t)Pick(7) - 3) * 0.5f;
            float oa = (float)((int32_t)Pick(5) - 2) * 0.2f;
            if (m2Joint_GetType(world, joint) == m2_motorJoint)
            {
                m2MotorJoint_SetOffsets(world, joint, (m2Vec2){ox, oy}, oa);
            }
        }
        else if (which == 5)
        {
            double tx = (double)((int32_t)Pick(9) - 4) * 0.5;
            double ty = (double)((int32_t)Pick(9) - 4) * 0.5;
            if (m2Joint_GetType(world, joint) == m2_mouseJoint)
            {
                m2Pos2 base = m2Body_GetPosition(world, m2Joint_GetBodyB(world, joint));
                m2MouseJoint_SetTarget(world, joint, (m2Pos2){base.x + tx, base.y + ty});
            }
        }
        else if (which == 6)
        {
            uint64_t data = (uint64_t)Pick(1000);
            m2Joint_SetUserData(world, joint, data);
        }
        else if (which == 7)
        {
            float hertz = (float)Pick(30) * 0.5f;
            m2JointType type = m2Joint_GetType(world, joint);
            if (type == m2_distanceJoint || type == m2_prismaticJoint)
            {
                // A distance or prismatic joint the walk tunes is a spring
                // exactly while it has a frequency.
                m2Joint_EnableSpring(world, joint, hertz > 0.0f);
                m2Joint_SetSpringHertz(world, joint, hertz);
            }
            else if (type == m2_wheelJoint || type == m2_mouseJoint)
            {
                m2Joint_SetSpringHertz(world, joint, hertz);
            }
            else if (type == m2_weldJoint)
            {
                m2WeldJoint_SetLinearSpringHertz(world, joint, hertz);
            }
            else if (type != m2_motorJoint && type != m2_filterJoint)
            {
                m2Joint_SetConstraintHertz(world, joint, hertz);
            }
        }
        else
        {
            float lo = 0.2f + (float)Pick(10) * 0.1f;
            float hi = lo + 0.2f + (float)Pick(15) * 0.1f;
            if (m2Joint_GetType(world, joint) == m2_distanceJoint)
            {
                m2DistanceJoint_SetLengthRange(world, joint, lo, hi);
            }
        }
    }
}

// One full walk. With a journal the walk is recorded and must replay
// onto its own bits; the rollback identity is enforced either way.
static int32_t s_walkWorkers;

// The def every walk's world is made from, so its tape replays onto the
// same world.
static m2WorldDef WalkWorldDef(int32_t workerCount)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.jointCapacity = 8;
    def.particleCapacity = 128; // the walks drive water too
    def.waterVolumeCapacity = 2;
    s_walkWorkers = workerCount;
    if (workerCount > 1)
    {
        def.enqueueTask = TpEnqueue;
        def.finishTask = TpFinish;
        def.userTaskContext = &s_walkWorkers;
    }
    return def;
}

static uint64_t RunScenario(uint64_t seed, uint8_t* journal, int32_t journalCapacity,
                            int32_t workerCount)
{
    s_rng = seed;
    s_walkByteAt = 0;
    m2WorldDef def = WalkWorldDef(workerCount);
    m2World* world = NewWorld(&def);
    if (journal != NULL)
    {
        StartJournal(world, journal, journalCapacity);
    }

    // A floor first, so the chaos has something to land on.
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -2.0};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(14.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    // A pool the chaos falls into, so buoyancy rides every promise.
    m2WaterVolumeDef pool = m2DefaultWaterVolumeDef();
    pool.bounds = (m2WorldAabb){{-14.0, -3.0}, {14.0, 2.0}};
    pool.surface = 0.0;
    pool.flow = (m2Vec2){0.3f, 0.0f};
    s_walkPool = NewWaterVolume(world, &pool);

    for (int32_t i = 0; i < 300; ++i)
    {
        DoRandomOp(world);
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    uint64_t endHash = m2World_Hash(world);

    if (journal != NULL)
    {
        int64_t bytes = StopJournal(world);
        CHECK(bytes > 0, "the walk fits the journal");
        s_walkTapeHash = HashTapeBytes(s_walkTapeHash, journal, bytes);
        s_walkTapeSize = bytes;
        m2World* fresh = NewWorld(&def);
        CHECK(ReplayJournal(fresh, journal, bytes), "the walk replays");
        CHECK(m2World_Hash(fresh) == endHash, "replay lands on the recorded bits");
        // The world hash leaves out what the step never reads, such as
        // the pool's game data.
        CHECK(m2WaterVolume_GetUserData(fresh, s_walkPool) ==
                  m2WaterVolume_GetUserData(world, s_walkPool),
              "replay restores the pool's game data");
        m2DestroyWorld(fresh);
    }

    // Rollback identity from a randomized world: restore returns the
    // exact bits and a re-snapshot is byte-equal.
    int64_t size = m2World_GetSnapshotSize(world);
    void* snapA = malloc((size_t)size);
    void* snapB = malloc((size_t)size);
    CHECK(Snapshot(world, snapA, size) == size, "snapshot");
    for (int32_t i = 0; i < 15; ++i)
    {
        Step(world, 1.0f / 60.0f, 4); // a future to roll back from
    }
    CHECK(Restore(world, snapA, size), "restore");
    CHECK(m2World_Hash(world) == endHash, "restore returns the exact bits");
    CHECK(Snapshot(world, snapB, size) == size, "re-snapshot");
    CHECK(memcmp(snapA, snapB, (size_t)size) == 0, "re-snapshot is byte-equal");
    free(snapA);
    free(snapB);
    m2DestroyWorld(world);
    return endHash;
}

// The ten canonical seeds whose combined hash test_golden.c pins.
static const uint64_t s_walkSeeds[10] = {
    0x0000000000C0FFEEull, 0x00000000BADC0DE5ull, 0x0000000012345678ull, 0x00000000DEADBEA7ull,
    0x00000000CAFEF00Dull, 0x00000000A11C0DE5ull, 0x000000005EED5EEDull, 0x00000000B16B00B5ull,
    0x00000000F005BA11ull, 0x000000007E57AB1Eull,
};

enum
{
    WALK_JOURNAL_CAPACITY = 1 << 21
};

// One seed through every promise: journaled, an unjournaled twin and a
// threaded twin must agree. Returns the recorded end hash.
static uint64_t WalkSeed(uint64_t seed, uint8_t* journal)
{
    uint64_t recorded = RunScenario(seed, journal, WALK_JOURNAL_CAPACITY, 1);
    uint64_t twin = RunScenario(seed, NULL, 0, 1);
    uint64_t threaded = RunScenario(seed, NULL, 0, 3);
    CHECK(recorded == twin, "the unjournaled twin reaches the same bits");
    CHECK(recorded == threaded, "the threaded twin reaches the same bits");
    return recorded;
}

#endif // MAUL2D_TEST_WALK_H
