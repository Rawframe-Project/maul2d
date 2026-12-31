// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The contact coloring (src/graph_color.h) against the plain rule it stands
// for: in pair order, each contact takes the lowest color that neither of
// its dynamic bodies has yet. Two contacts of one color that shared a body
// would have two workers write it at once. Then the joints that share a color
// (src/joint_kernel.h): in lanes each comes out with the bits it gets alone.

#include "graph_color.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    BODIES = 48,
    PAIRS = 600
};

typedef struct Pair
{
    int32_t a; // BODIES for a body that is not dynamic
    int32_t b;
    int32_t points; // 0 for a pair that is not solved
} Pair;

static uint32_t s_seed;

static int32_t Random(int32_t below)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return (int32_t)((s_seed >> 8) % (uint32_t)below);
}

// Runs of one first body, as a list sorted by shape has them, that come
// back to a body of several shapes later on. The first bodies of the list
// meet in so many pairs that they run out of colors.
static void FillPairs(Pair* pairs, int32_t bodies)
{
    int32_t a = 0;
    for (int32_t i = 0; i < PAIRS; ++i)
    {
        if (Random(4) == 0)
        {
            a = Random(6) == 0 ? BODIES : Random(bodies);
        }
        int32_t b = a;
        while (b == a)
        {
            b = a != BODIES && Random(6) == 0 ? BODIES : Random(bodies);
        }
        pairs[i] = (Pair){a, b, Random(3)};
    }
}

// The plain rule. Lists the pairs color by color, two-point ones first,
// and the overflow in pair order; returns how many are solved.
static int32_t ColorPlainly(const Pair* pairs, const uint32_t* taken, int32_t* order,
                            int32_t* colorStart)
{
    uint32_t used[BODIES + 1];
    int32_t colors[PAIRS];
    memcpy(used, taken, sizeof(used));
    for (int32_t i = 0; i < PAIRS; ++i)
    {
        uint32_t both = (pairs[i].a == BODIES ? 0u : used[pairs[i].a]) |
                        (pairs[i].b == BODIES ? 0u : used[pairs[i].b]);
        colors[i] = -1;
        for (int32_t c = 0; pairs[i].points > 0 && c <= M2_GRAPH_COLORS && colors[i] < 0; ++c)
        {
            colors[i] = c == M2_GRAPH_COLORS || (both & (1u << c)) == 0 ? c : -1;
        }
        if (colors[i] >= 0 && colors[i] < M2_GRAPH_COLORS)
        {
            used[pairs[i].a] |= 1u << colors[i];
            used[pairs[i].b] |= 1u << colors[i];
        }
    }
    int32_t count = 0;
    for (int32_t c = 0; c <= M2_GRAPH_COLORS; ++c)
    {
        colorStart[c] = count;
        for (int32_t pass = 0; pass < 2; ++pass)
        {
            for (int32_t i = 0; i < PAIRS; ++i)
            {
                int32_t mine = c == M2_GRAPH_COLORS ? 0 : 2 - pairs[i].points;
                if (colors[i] == c && mine == pass)
                {
                    order[count] = i;
                    count += 1;
                }
            }
        }
    }
    colorStart[M2_GRAPH_COLORS + 1] = count;
    return count;
}

// Where a pair of the test stands in the pair list: others, which sleep, lie
// between them.
static int32_t PlaceOf(int32_t pair)
{
    return pair + pair / 7;
}

static void TestContactsTakeTheLowestFreeColor(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = BODIES;
    def.shapeCapacity = 256;
    m2World* world = NewWorld(&def);
    CHECK(world->contacts.pairCapacity >= PlaceOf(PAIRS), "the world has room for the pairs");
    int32_t overflowed = 0;
    int32_t wrong = 0;
    for (int32_t round = 0; round < 200; ++round)
    {
        s_seed = (uint32_t)round + 1u;
        Pair pairs[PAIRS];
        FillPairs(pairs, round % 2 == 0 ? BODIES : 12);
        uint32_t taken[BODIES + 1] = {0}; // the joints' colors
        for (int32_t i = 0; i < BODIES; ++i)
        {
            taken[i] = Random(5) == 0 ? 1u << Random(M2_GRAPH_COLORS) : 0u;
        }
        memcpy(world->solver.colorMasks, taken, sizeof(taken));
        for (int32_t i = 0; i < PAIRS; ++i)
        {
            world->contacts.pairScratch[i] =
                pairs[i].points == 0 ? 0 : m2ContactEdge(pairs[i].a, pairs[i].b, pairs[i].points);
            world->contacts.busyPairs[i] = PlaceOf(i);
        }
        world->contacts.busyCount = PAIRS;
        int32_t colorStart[M2_GRAPH_COLORS + 2];
        int32_t twoCount[M2_GRAPH_COLORS + 1];
        int32_t count = m2ColorContacts(world, colorStart, twoCount);

        int32_t order[PAIRS];
        int32_t starts[M2_GRAPH_COLORS + 2];
        int32_t expected = ColorPlainly(pairs, taken, order, starts);
        bool same = count == expected && memcmp(colorStart, starts, sizeof(starts)) == 0;
        for (int32_t k = 0; same && k < expected; ++k)
        {
            same = world->solver.colorOrder[k] == PlaceOf(order[k]);
        }
        for (int32_t c = 0; same && c < M2_GRAPH_COLORS; ++c)
        {
            int32_t twos = 0;
            for (int32_t k = starts[c]; k < starts[c + 1]; ++k)
            {
                twos += pairs[order[k]].points == 2 ? 1 : 0;
            }
            same = twoCount[c] == twos;
        }
        wrong += same ? 0 : 1;
        overflowed += starts[M2_GRAPH_COLORS + 1] > starts[M2_GRAPH_COLORS] ? 1 : 0;
    }
    CHECK(wrong == 0, "every contact has the color and the place of the plain rule");
    CHECK(overflowed > 0 && overflowed < 200, "with some rounds past the last color");
    world->contacts.busyCount = 0;
    m2DestroyWorld(world);
}

// What joins the net's bodies.
typedef enum NetKind
{
    NET_PINS = 0,
    NET_TURNS = 1, // revolute joints, most with a spring, a motor, a limit or several
    NET_ROPES = 2, // distance joints of every sort
    NET_MIXED = 3, // all of them
    NET_KINDS
} NetKind;

// A distance joint of the net: a rod, a spring, a slack rope, a strut or one with a
// range, some of them between anchors that meet, where the line has no direction.
static void AddRope(m2World* world, m2BodyId a, m2BodyId b, int32_t i, float apart)
{
    m2DistanceJointDef jd = m2DefaultDistanceJointDef();
    jd.bodyIdA = a;
    jd.bodyIdB = b;
    jd.localAnchorA = (m2Vec2){0.0f, i % 2 == 0 ? 0.15f : 0.0f};
    jd.localAnchorB = (m2Vec2){i % 3 == 0 ? 0.1f : 0.0f, 0.0f};
    jd.length = i % 11 == 0 ? 0.01f : apart * (0.8f + 0.1f * (float)(i % 5));
    jd.enableSpring = i % 5 > 1;
    jd.springHertz = i % 5 == 2 ? 0.0f : 2.0f * (float)(i % 5);
    jd.springDampingRatio = 0.25f * (float)(i % 4);
    jd.minLength = i % 4 == 1 ? 0.7f * jd.length : 0.0f;
    jd.maxLength = i % 3 == 1 ? 1.1f * jd.length : 0.0f;
    m2JointId joint;
    CHECK(m2CreateDistanceJoint(world, &jd, &joint) == m2_success, "a rope of the net");
}

// A net of joints: rows of balls hung between a static, a
// kinematic and long-armed bodies, some joints soft, one body in more
// joints than there are graph colors. Turning, most have a spring, a motor, a
// limit, soft or not, or several, some of them that nothing can meet or that
// are met at once. Returns the number of bodies.
static int32_t BuildNet(m2World* world, m2BodyId* bodies, NetKind kind)
{
    enum
    {
        SIDE = 9,
        SPOKES = 30
    };
    int32_t count = 0;
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < SIDE * SIDE + SPOKES; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = i == 0 ? m2_staticBody : (i == SIDE - 1 ? m2_kinematicBody : m2_dynamicBody);
        bd.position = i < SIDE * SIDE ? (m2Pos2){(double)(i % SIDE), -(double)(i / SIDE)}
                                      : (m2Pos2){20.0 + 0.5 * (double)(i % 7), (double)(i % 11)};
        bd.linearVelocity = i == SIDE - 1 ? (m2Vec2){0.5f, 0.1f} : (m2Vec2){0.0f, 0.0f};
        bd.angularVelocity = i == SIDE - 1 ? 1.0f : 0.0f;
        bodies[count] = NewBody(world, &bd);
        sd.density = i % 5 == 3 ? 20.0f : 1.0f;
        NewCircleShape(world, bodies[count], &sd, &ball);
        count += 1;
    }
    for (int32_t i = 1; i < count; ++i)
    {
        bool spoke = i >= SIDE * SIDE;
        for (int32_t side = 0; side < (spoke ? 1 : 2); ++side)
        {
            int32_t other = spoke ? SIDE * SIDE : (side == 0 ? i - 1 : i - SIDE);
            if (other < 0 || other == i || (!spoke && side == 0 && i % SIDE == 0))
            {
                continue;
            }
            m2Pos2 a = m2Body_GetPosition(world, bodies[other]);
            m2Pos2 b = m2Body_GetPosition(world, bodies[i]);
            float x = (float)(a.x - b.x);
            float y = (float)(a.y - b.y);
            if (kind == NET_ROPES || (kind == NET_MIXED && i % 5 < 2))
            {
                AddRope(world, bodies[other], bodies[i], i + side, sqrtf(x * x + y * y));
                continue;
            }
            bool turning = kind == NET_TURNS || (kind == NET_MIXED && i % 5 < 4);
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.bodyIdA = bodies[other];
            jd.bodyIdB = bodies[i];
            jd.localAnchorA = (m2Vec2){0.0f, 0.1f};
            jd.localAnchorB = (m2Vec2){x, y + 0.1f};
            jd.constraintHertz = i % 4 == 2 ? 3.0f : 0.0f;
            jd.constraintDampingRatio = 0.7f;
            jd.enableSpring = turning && i % 4 != 1;
            jd.springHertz = 1.5f * (float)(i % 5); // for some without a stiffness
            jd.springDampingRatio = 0.2f * (float)(i % 3);
            jd.limitHertz = i % 7 < 3 ? 2.0f * (float)(i % 7) : 0.0f;
            jd.limitDampingRatio = 0.5f;
            jd.enableMotor = turning && i % 3 != 0;
            jd.motorSpeed = (float)(i % 7 - 3);
            jd.maxMotorEffort = i % 5 == 0 ? 0.0f : 0.3f * (float)(i % 11);
            jd.enableLimit = turning && i % 3 != 1;
            jd.lowerAngle = i % 13 == 0 ? 0.0f : -0.05f * (float)(i % 9);
            jd.upperAngle = i % 13 == 0 ? 0.0f : 0.06f * (float)(i % 8);
            if (turning && i % 6 == 5)
            {
                // Fast between limits at nearly half a turn, so that angles wrap.
                jd.motorSpeed = i % 4 == 1 ? 30.0f : -30.0f;
                jd.maxMotorEffort = 200.0f;
                jd.enableMotor = true;
                jd.lowerAngle = -3.14f;
                jd.upperAngle = 3.14f;
            }
            m2JointId joint;
            CHECK(m2CreateRevoluteJoint(world, &jd, &joint) == m2_success, "a joint of the net");
        }
    }
    return count;
}

// The lanes give each joint the bits the scalar solver gives it: its bodies' ways
// and the impulses it keeps, which the hash covers.
static void CompareLanesWithSlots(NetKind kind)
{
    enum
    {
        MOST = 128
    };
    m2WorldDef def = m2DefaultWorldDef();
    m2World* worlds[2] = {NewWorld(&def), NewWorld(&def)};
    m2BodyId bodies[2][MOST];
    int32_t count = BuildNet(worlds[0], bodies[0], kind);
    CHECK(BuildNet(worlds[1], bodies[1], kind) == count, "the same net twice");
    worlds[1]->solver.jointsOneByOne = true;
    for (int32_t i = 83; kind != NET_PINS && i < count; i += 6)
    {
        // Half a turn from where the joint was made, to the bit.
        for (int32_t w = 0; w < 2; ++w)
        {
            m2Pos2 at = m2Body_GetPosition(worlds[w], bodies[w][i]);
            m2Body_SetTransform(worlds[w], bodies[w][i], at, (m2Rot){-1.0f, 0.0f});
        }
    }
    bool same = true;
    int32_t overflow = 0;
    for (int32_t s = 0; s < 60; ++s)
    {
        Step(worlds[0], 1.0f / 60.0f, 4);
        Step(worlds[1], 1.0f / 60.0f, 4);
        overflow = m2World_GetCounters(worlds[0]).overflowCount;
        same = same && m2World_Hash(worlds[0]) == m2World_Hash(worlds[1]);
    }
    CHECK(overflow > 0, "the hub's joints overflow the colors");
    CHECK(same, "the lanes and the scalar solver give the same bits");
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

static void TestJointLanesMatchTheScalarSolver(void)
{
    for (int32_t kind = 0; kind < NET_KINDS; ++kind)
    {
        CompareLanesWithSlots((NetKind)kind);
    }
}

// Ropes at what the net does not hold still: anchors that meet to the bit, where +y
// stands in for the line, and a spring that loses its stiffness, which lets go of what
// it held.
static void TestRopesAtTheEdge(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* worlds[2] = {NewWorld(&def), NewWorld(&def)};
    m2JointId springs[2];
    for (int32_t w = 0; w < 2; ++w)
    {
        m2BodyId last = m2_nullBodyId;
        for (int32_t i = 0; i < 12; ++i)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = i % 2 == 0 ? m2_staticBody : m2_dynamicBody;
            bd.position = (m2Pos2){(double)(i / 2), i % 2 != 0 && i >= 6 ? 0.5 : 0.0};
            bd.enableSleep = false;
            m2BodyId body = NewBody(worlds[w], &bd);
            m2ShapeDef sd = m2DefaultShapeDef();
            m2Circle ball = {{0.0f, 0.0f}, 0.1f};
            NewCircleShape(worlds[w], body, &sd, &ball);
            if (i % 2 != 0)
            {
                m2DistanceJointDef jd = m2DefaultDistanceJointDef();
                jd.bodyIdA = last;
                jd.bodyIdB = body;
                jd.length = 0.5f;
                jd.enableSpring = i >= 6;
                jd.springHertz = i == 7 ? 4.0f : 0.0f;
                jd.maxLength = i == 9 ? 0.4f : (i == 11 ? 2.0f : 0.0f);
                jd.length = i == 7 ? 0.3f : jd.length;
                m2JointId joint;
                CHECK(m2CreateDistanceJoint(worlds[w], &jd, &joint) == m2_success, "a rope");
                springs[w] = i == 7 ? joint : springs[w];
            }
            last = body;
        }
        worlds[w]->solver.jointsOneByOne = w == 1;
    }
    bool same = true;
    for (int32_t s = 0; s < 60; ++s)
    {
        for (int32_t w = 0; w < 2; ++w)
        {
            if (s == 5)
            {
                m2Joint_SetSpringHertz(worlds[w], springs[w], 0.0f);
            }
            Step(worlds[w], 1.0f / 60.0f, 4);
        }
        same = same && m2World_Hash(worlds[0]) == m2World_Hash(worlds[1]);
    }
    CHECK(same, "ropes at the edge get the same bits");
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// A motor, a limit or a spring turned on and off moves a joint between the blocks that turn
// and those that do not while it holds a load. The hash covers every impulse, so a world that is
// restored before each step goes on as one that is not.
static void TestJointsChangeBetweenBlocks(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* worlds[2] = {NewWorld(&def), NewWorld(&def)};
    m2JointId joints[2][40];
    for (int32_t w = 0; w < 2; ++w)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        m2BodyId last = NewBody(worlds[w], &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.2f, 0.05f);
        for (int32_t i = 0; i < 40; ++i)
        {
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){0.4 * (double)i + 0.2, 0.0};
            m2BodyId link = NewBody(worlds[w], &bd);
            NewPolygonShape(worlds[w], link, &sd, &box);
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.bodyIdA = last;
            jd.bodyIdB = link;
            jd.localAnchorA = (m2Vec2){i == 0 ? 0.0f : 0.2f, 0.0f};
            jd.localAnchorB = (m2Vec2){-0.2f, 0.0f};
            jd.lowerAngle = -0.3f;
            jd.upperAngle = 0.2f;
            jd.maxMotorEffort = 5.0f;
            jd.motorSpeed = 1.0f;
            m2DistanceJointDef rope = m2DefaultDistanceJointDef();
            rope.bodyIdA = last;
            rope.bodyIdB = link;
            rope.localAnchorA = (m2Vec2){0.1f, 0.0f};
            rope.length = 0.2f;
            rope.springHertz = 2.0f;
            m2Result made = i % 4 == 3 ? m2CreateDistanceJoint(worlds[w], &rope, &joints[w][i])
                                       : m2CreateRevoluteJoint(worlds[w], &jd, &joints[w][i]);
            CHECK(made == m2_success, "a link");
            last = link;
        }
    }
    int64_t size = m2World_GetSnapshotSize(worlds[1]);
    void* bytes = malloc((size_t)size);
    int32_t differ = 0;
    for (int32_t s = 0; s < 80; ++s)
    {
        for (int32_t w = 0; w < 2; ++w)
        {
            m2JointId joint = joints[w][(s * 7) % 40];
            if (m2Joint_GetType(worlds[w], joint) == m2_distanceJoint)
            {
                float most = s % 3 == 0 ? 0.0f : 0.1f * (float)(s % 7 + 1);
                m2DistanceJoint_SetLengthRange(worlds[w], joint, s % 4 == 0 ? 0.05f : 0.0f, most);
                m2Joint_EnableSpring(worlds[w], joint, s % 2 == 0);
                Step(worlds[w], 1.0f / 60.0f, 4);
                continue;
            }
            switch (s % 5)
            {
            case 0:
                m2Joint_EnableMotor(worlds[w], joint, s % 2 == 0);
                break;
            case 1:
                m2Joint_EnableLimit(worlds[w], joint, s % 2 == 0);
                break;
            case 2:
                m2Joint_EnableSpring(worlds[w], joint, s % 3 == 0);
                break;
            case 3:
                m2Joint_SetLimits(worlds[w], joint, -0.1f, 0.1f * (float)(s % 4));
                break;
            default:
                break;
            }
            Step(worlds[w], 1.0f / 60.0f, 4);
        }
        differ += m2World_Hash(worlds[0]) != m2World_Hash(worlds[1]) ? 1 : 0;
        int64_t written = 0;
        CHECK(m2World_Snapshot(worlds[1], bytes, size, &written) == m2_success, "it is saved");
        CHECK(m2World_Restore(worlds[1], bytes, written) == m2_success, "and restored");
    }
    CHECK(differ == 0, "each step ends alike");
    free(bytes);
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

int main(void)
{
    TestContactsTakeTheLowestFreeColor();
    TestJointLanesMatchTheScalarSolver();
    TestRopesAtTheEdge();
    TestJointsChangeBetweenBlocks();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
