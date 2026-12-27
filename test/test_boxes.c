// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The fat boxes of the broadphase only say which pairs are looked at: how
// far they go past their shapes never changes which contacts a step has.
// No body here is a bullet, whose sweep asks the boxes for moving shapes.

#include "helpers.h"
#include "proxies.h"
#include "test_harness.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <stdio.h>

enum
{
    WALLS = 4,
    BODIES = 200,
    STEPS = 240
};

typedef struct Run
{
    uint64_t motion; // of every body after every step
    int64_t pairs;   // held, summed over the steps
} Run;

// A number in [0, 1), the next of its seed.
static double Next(uint32_t* seed)
{
    *seed = *seed * 1664525u + 1013904223u;
    return (double)(*seed >> 8) / 16777216.0;
}

static void FillPen(m2World* world, float restitution, uint32_t seed)
{
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.restitution = restitution;
    static const m2Pos2 centers[WALLS] = {{0.0, 0.0}, {0.0, 20.0}, {-10.0, 10.0}, {10.0, 10.0}};
    for (int32_t i = 0; i < WALLS; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = centers[i];
        m2Polygon wall = i < 2 ? m2MakeBox(10.0f, 0.5f) : m2MakeBox(0.5f, 10.0f);
        NewPolygonShape(world, NewBody(world, &bd), &sd, &wall);
    }
    for (int32_t i = 0; i < BODIES; ++i)
    {
        int32_t column = i % 16;
        int32_t row = i / 16;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position.x = -8.8 + 1.1 * (double)column + 0.1 * Next(&seed);
        bd.position.y = 1.2 + 1.1 * (double)row;
        bd.linearVelocity.x = (float)(8.0 * Next(&seed) - 4.0);
        bd.linearVelocity.y = (float)(8.0 * Next(&seed) - 4.0);
        m2BodyId body = NewBody(world, &bd);
        if (i % 3 == 0)
        {
            m2Circle ball = {{0.0f, 0.0f}, 0.3f};
            NewCircleShape(world, body, &sd, &ball);
        }
        else if (i % 3 == 1)
        {
            m2Polygon box = m2MakeBox(0.4f, 0.25f);
            NewPolygonShape(world, body, &sd, &box);
        }
        else
        {
            m2Capsule capsule = {{-0.3f, 0.0f}, {0.3f, 0.0f}, 0.15f};
            NewCapsuleShape(world, body, &sd, &capsule);
        }
    }
}

static Run RunPen(double margin, bool weightless, uint32_t seed)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = WALLS + BODIES;
    def.shapeCapacity = WALLS + BODIES;
    def.gravity.y = weightless ? 0.0f : def.gravity.y;
    m2World* world = NewWorld(&def);
    world->broadphase.boxMargin = margin;
    FillPen(world, weightless ? 0.8f : 0.0f, seed);
    Run run = {M2_HASH_INIT, 0};
    int32_t count = WALLS + BODIES;
    for (int32_t i = 0; i < STEPS; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        run.motion = m2Hash64(run.motion, world->bodies.transforms,
                              count * (int32_t)sizeof(world->bodies.transforms[0]));
        run.motion = m2Hash64(run.motion, world->bodies.linearVelocities,
                              count * (int32_t)sizeof(world->bodies.linearVelocities[0]));
        run.pairs += world->contacts.pairCount;
    }
    m2DestroyWorld(world);
    return run;
}

static void TestMarginChangesNoContact(void)
{
    static const double margins[] = {0.025, 0.05, 0.3};
    for (uint32_t seed = 1; seed <= 6; ++seed)
    {
        bool weightless = seed % 2 == 0;
        Run usual = RunPen(M2_BOX_MARGIN, weightless, seed);
        for (int32_t i = 0; i < 3; ++i)
        {
            Run other = RunPen(margins[i], weightless, seed);
            CHECK(other.motion == usual.motion,
                  "with boxes of another size every body moves the same");
            CHECK((other.pairs > usual.pairs) == (margins[i] > M2_BOX_MARGIN),
                  "though wider ones hold more pairs");
        }
    }
}

// Far out, where a double tells places only meters apart, two circles that
// overlap are a pair as they are at the origin. Each lies beside its body,
// toward the other: a bound of its box is then rounded twice, and at 2e16 m
// both times down to the body's own place.
static void TestOverlapsFarOut(void)
{
    static const struct
    {
        double place;
        double apart; // of the bodies, a multiple of the space between doubles
        float beside; // of each circle's center from its body
        float radius;
    } cases[] = {
        {0.0, 4.0, 1.9f, 1.9f},             // 3.6 m deep
        {2.0e16, 4.0, 1.9f, 1.9f},          // the same, where doubles are 4 m apart
        {2.0e16, 12.0, 0.0f, 5.995f},       // apart, and near enough for a contact
        {2.0e16, 8.0, 1.9f, 1.9f},          // 0.4 m apart
        {1.0e21, 131072.0, 6.5e4f, 6.5e4f}, // where they are 131072 m apart
        {2.0e21, 262144.0, 9.9e4f, 6.5e4f}, // and 262144 m
        {2.0e21, 262144.0, 6.5e4f, 6.5e4f}, // 2144 m apart
        {1.0e300, 0.0, 1.0f, 1.5f},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2ShapeDef sd = m2DefaultShapeDef();
        for (int32_t k = 0; k < 2; ++k)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position.x = cases[i].place + (double)k * cases[i].apart;
            float toward = k == 0 ? cases[i].beside : -cases[i].beside;
            m2Circle circle = {{toward, 0.0f}, cases[i].radius};
            NewCircleShape(world, NewBody(world, &bd), &sd, &circle);
        }
        double apart = world->bodies.transforms[1].p.x - world->bodies.transforms[0].p.x;
        CHECK(apart == cases[i].apart, "a double holds both places");
        double reach = 2.0 * ((double)cases[i].beside + (double)cases[i].radius);
        Step(world, 1.0f / 60.0f, 4);
        bool touch = world->contacts.pairCount == 1 && world->contacts.manifolds[0].pointCount == 1;
        CHECK(touch == (apart < reach + 0.02), "two circles meet however far out they are");
        CHECK(m2World_Validate(world), "and their world is valid");
        m2DestroyWorld(world);
    }
}

int main(void)
{
    TestMarginChangesNoContact();
    TestOverlapsFarOut();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
