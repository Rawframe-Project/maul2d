// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Two worlds with one hash step on to the same bits. The shape of the broadphase's trees is
// the one thing that the hash leaves out, as it decides only the order that a query finds
// shapes in. So here two worlds get the same bodies, and then each has all of them carried
// away and back in an order of its own: one hash, other trees. Whatever takes the first of
// several things it finds, and not the lowest or the nearest, sets them apart.
//
// test_trees [first seed] [seeds]: each seed is one scene of each kind.

#include "helpers.h"
#include "test_harness.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct Kind
{
    const char* name;
    float wide; // the bodies lie in a box so wide to each side, and so high
    float high;
    int32_t bodies;
    int32_t walls; // one body in so many stands
    bool hasChain;
    bool hasFluid;
} Kind;

static const Kind s_kinds[] = {
    {"heap", 9.0f, 14.0f, 200, 29, true, false}, // on a chain
    {"crush", 1.2f, 1.5f, 200, 9, false, false}, // most of them in each other
    {"fluid", 4.0f, 5.0f, 60, 9, true, true},
};
#define KINDS  ((int32_t)(sizeof(s_kinds) / sizeof(s_kinds[0])))
#define BODIES 201

typedef struct Scene
{
    m2World* world;
    m2BodyId bodies[BODIES];
    int32_t count;
} Scene;

static uint32_t s_seed;

static float Draw(float low, float high)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return low + (high - low) * (float)(s_seed >> 8) / 16777216.0f;
}

static void AddShape(m2World* world, m2BodyId body, int32_t i, bool isOneWay)
{
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.isSensor = i % 23 == 9;
    sd.oneWay = (m2Vec2){0.0f, isOneWay ? 1.0f : 0.0f};
    m2Circle ball = {{0.0f, 0.0f}, Draw(0.1f, 0.4f)};
    m2Capsule capsule = {{-0.3f, 0.0f}, {0.3f, 0.0f}, Draw(0.1f, 0.25f)};
    m2Polygon box = m2MakeBox(Draw(0.1f, 0.5f), Draw(0.1f, 0.4f));
    if (i % 3 == 0 || i % 13 == 0)
    {
        NewCircleShape(world, body, &sd, &ball);
    }
    if (i % 3 == 1)
    {
        NewCapsuleShape(world, body, &sd, &capsule);
    }
    if (i % 3 == 2 || i % 13 == 0)
    {
        NewPolygonShape(world, body, &sd, &box);
    }
}

static void AddBody(Scene* scene, const Kind* kind, int32_t i)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = i % 31 == 7 ? m2_kinematicBody : m2_dynamicBody;
    bd.type = i % kind->walls == 5 ? m2_staticBody : bd.type;
    bd.position =
        (m2Pos2){(double)Draw(-kind->wide, kind->wide), 3.5 + (double)Draw(0, kind->high)};
    bd.rotation = m2MakeRot(Draw(-3.0f, 3.0f));
    bd.enableBullet = i % 11 == 3;
    bd.linearVelocity = (m2Vec2){Draw(-3.0f, 3.0f), Draw(-3.0f, 3.0f)};
    if (bd.enableBullet || i % 7 == 1)
    {
        bd.linearVelocity = (m2Vec2){Draw(-90.0f, 90.0f), -60.0f};
    }
    if (bd.type == m2_staticBody)
    {
        bd.linearVelocity = (m2Vec2){0.0f, 0.0f};
    }
    m2BodyId body = NewBody(scene->world, &bd);
    AddShape(scene->world, body, i, bd.type == m2_staticBody && i % 2 == 0);
    if (i % 17 == 4)
    {
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = scene->bodies[scene->count - 1];
        jd.bodyIdB = body;
        jd.localAnchorB = (m2Vec2){0.5f, 0.0f};
        m2JointId joint;
        CHECK(m2CreateRevoluteJoint(scene->world, &jd, &joint) == m2_success, "a joint");
    }
    scene->bodies[scene->count++] = body;
}

static void Build(Scene* scene, const Kind* kind, uint32_t seed)
{
    s_seed = seed * 2654435761u;
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = BODIES;
    def.shapeCapacity = 4000; // room for the pairs of all
    def.particleCapacity = kind->hasFluid ? 2000 : 0;
    scene->world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    scene->bodies[0] = NewBody(scene->world, &bd);
    scene->count = 1;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon floor = m2MakeBox(30.0f, 0.5f);
    NewPolygonShape(scene->world, scene->bodies[0], &sd, &floor);
    if (kind->hasChain)
    {
        m2Vec2 points[24];
        for (int32_t i = 0; i < 24; ++i)
        {
            points[i] = (m2Vec2){12.0f - (float)i, 2.0f + Draw(0.0f, 0.6f)};
        }
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = points;
        cd.count = 24;
        NewChain(scene->world, scene->bodies[0], &cd);
    }
    for (int32_t i = 0; i < kind->bodies; ++i)
    {
        AddBody(scene, kind, i);
    }
    if (kind->hasFluid)
    {
        m2Polygon pool = m2MakeBox(2.0f, 1.0f);
        int32_t made = FillParticles(scene->world, &pool, (m2Pos2){0.0, 5.0}, (m2Vec2){0}, 0);
        CHECK(made > 100, "there is fluid");
    }
}

// Carries every body far away and back, in an order of this world's own.
static void CarryAround(Scene* scene, int32_t stride)
{
    m2Pos2 places[BODIES];
    for (int32_t i = 0; i < scene->count; ++i)
    {
        places[i] = m2Body_GetPosition(scene->world, scene->bodies[i]);
    }
    for (int32_t away = 1; away >= 0; --away)
    {
        for (int32_t k = 0; k < scene->count; ++k)
        {
            int32_t i = (k * stride) % scene->count;
            m2Pos2 to = places[i];
            to.x += away != 0 ? 200.0 + 70.0 * (double)k : 0.0;
            m2Rot q = m2Body_GetRotation(scene->world, scene->bodies[i]);
            m2Body_SetTransform(scene->world, scene->bodies[i], to, q);
        }
    }
}

static uint64_t Mix(uint64_t hash, const void* data, size_t size)
{
    return m2Hash64(hash, data, (int32_t)size);
}

// Asks each kind of query, with lists that hold all there is and ones that do not.
static uint64_t Ask(const m2World* world, uint32_t seed)
{
    enum
    {
        MOST = 64
    };
    s_seed = seed;
    uint64_t hash = M2_HASH_INIT;
    m2QueryFilter filter = m2DefaultQueryFilter();
    for (int32_t i = 0; i < 8; ++i)
    {
        int32_t capacity = i % 2 == 0 ? MOST : 3;
        m2Transform at = {{(double)Draw(-6.0f, 6.0f), (double)Draw(0.0f, 9.0f)}, {1.0f, 0.0f}};
        m2Vec2 way = {Draw(-12.0f, 12.0f), Draw(-12.0f, 12.0f)};
        CastResult ray = RayClosest(world, at.p, way, filter);
        hash = Mix(hash, &ray.shapeId, sizeof(ray.shapeId));
        hash = Mix(hash, &ray.fraction, sizeof(ray.fraction));
        m2CastHit hits[MOST];
        int32_t count = m2World_CastRayAll(world, at.p, way, filter, hits, capacity);
        hash = Mix(hash, &count, sizeof(count));
        for (int32_t k = 0; k < count && k < capacity; ++k)
        {
            hash = Mix(hash, &hits[k].shapeId, sizeof(hits[k].shapeId));
        }
        m2ShapeId ids[MOST];
        m2Circle ball = {{0.0f, 0.0f}, 1.5f};
        count = m2World_OverlapCircle(world, &ball, at, filter, ids, capacity);
        hash = Mix(hash, &count, sizeof(count));
        hash = Mix(hash, ids, sizeof(ids[0]) * (size_t)(count < capacity ? count : capacity));
        m2MoverPlane planes[MOST];
        m2Capsule mover = {{0.0f, -0.4f}, {0.0f, 0.4f}, 0.8f};
        count = m2World_CollideMover(world, &mover, at, filter, planes, capacity);
        count = count < capacity ? count : capacity;
        m2MoverMove move = m2SolveMover(way, planes, count);
        hash = Mix(hash, &count, sizeof(count));
        hash = Mix(hash, &move.translation, sizeof(move.translation));
    }
    return hash;
}

// Whether the two go on alike, and answer alike.
M2_NODISCARD static bool GoAlike(const Kind* kind, uint32_t seed)
{
    Scene one;
    Scene two;
    Build(&one, kind, seed);
    Build(&two, kind, seed);
    bool isAlike = true;
    for (int32_t i = 0; i < 24 && isAlike; ++i)
    {
        if (i % 12 == 0)
        {
            CarryAround(&one, 1);
            CarryAround(&two, 97); // no part of any scene's count
            CHECK(m2World_Hash(one.world) == m2World_Hash(two.world), "they begin with one hash");
        }
        bool answer = Ask(one.world, seed + (uint32_t)i) == Ask(two.world, seed + (uint32_t)i);
        Step(one.world, 1.0f / 60.0f, 4);
        Step(two.world, 1.0f / 60.0f, 4);
        bool go = m2World_Hash(one.world) == m2World_Hash(two.world);
        if (!answer || !go)
        {
            printf("%s %u: step %d, %s\n", kind->name, (unsigned)seed, (int)i,
                   go ? "a query answers otherwise" : "the two worlds part");
        }
        isAlike = answer && go;
    }
    CHECK(m2World_GetCounters(one.world).pairsDropped == 0, "there is room for all");
    m2DestroyWorld(one.world);
    m2DestroyWorld(two.world);
    return isAlike;
}

int main(int argc, char** argv)
{
    uint32_t first = argc > 1 ? (uint32_t)atoi(argv[1]) : 1;
    int32_t seeds = argc > 2 ? atoi(argv[2]) : 8;
    for (int32_t k = 0; k < KINDS; ++k)
    {
        int32_t parted = 0;
        for (int32_t i = 0; i < seeds; ++i)
        {
            parted += GoAlike(&s_kinds[k], first + (uint32_t)i) ? 0 : 1;
        }
        printf("%s: %d of %d scenes part\n", s_kinds[k].name, (int)parted, (int)seeds);
        CHECK(parted == 0, "one hash, the same bits");
    }
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
