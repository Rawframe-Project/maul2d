// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Random levels of chains with bodies thrown at them, against three laws:
//
//   through  a center that came from outside a closed chain never gets inside it, and one
//            thrown inside an arena never gets out;
//   hangs    nothing that has a speed stays in its place for steps on end;
//   free     what never comes near a chain flies as in a world without one.
//
// test_levels [first seed] [seeds]. A few bodies are still pressed through a corner, most
// of them between two chains at once. FORGIVEN says how many in a thousand seeds, which
// throw about 13,600 bodies: it may only fall. The levels come from the library's own rotations and
// plain arithmetic, so every platform throws the same bodies.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define MOST_CHAINS 3
#define MOST_POINTS 12
#define MOST_BODIES 20
#define FORGIVEN    21 // in a thousand seeds
#define HANGS_FOR   30 // steps in its place

static uint64_t s_seed;

// In [low, high).
static float Draw(float low, float high)
{
    s_seed = s_seed * 6364136223846793005u + 1442695040888963407u;
    return low + (high - low) * (float)(s_seed >> 40) / 16777216.0f;
}

// Small ones are as likely as large ones.
static float DrawSkewed(float low, float high)
{
    float u = Draw(0.0f, 1.0f);
    return low + (high - low) * u * u * u;
}

static m2Vec2 DrawWay(float length)
{
    m2Rot q = m2MakeRot(Draw(-3.1f, 3.1f));
    return (m2Vec2){length * q.c, length * q.s};
}

typedef struct Chain
{
    m2BodyId body;
    m2Pos2 at;
    m2Vec2 v;
    float w;
    bool moves;
    bool isLoop;
    bool isArena; // a loop that holds what is inside it
    int32_t count;
    m2Vec2 points[MOST_POINTS];
} Chain;

typedef struct Thrown
{
    m2BodyId body;
    m2BodyId twin; // the same in the world without chains
    bool isBullet;
    bool met;  // came near a chain
    bool done; // broke a law, or was pressed between two chains
    float size;
    int32_t still; // steps in its place
    m2Pos2 last;
} Thrown;

typedef struct Level
{
    m2World* world;
    m2World* empty;
    float hertz;
    int32_t substeps;
    int32_t chainCount;
    Chain chains[MOST_CHAINS];
    int32_t bodyCount;
    Thrown bodies[MOST_BODIES];
} Level;

static int32_t s_thrown = 0;
static int32_t s_through = 0;
static int32_t s_hangs = 0;
static int32_t s_notFree = 0;

static void DrawPoints(Chain* c)
{
    if (!c->isLoop)
    {
        c->count = 5 + (int32_t)Draw(0.0f, 7.0f);
        m2Vec2 p = {10.0f, 0.0f};
        for (int32_t i = 0; i < c->count; ++i)
        {
            c->points[i] = p;
            p.x -= Draw(0.6f, 4.0f);
            p.y += Draw(-1.5f, 1.5f);
        }
        return;
    }
    c->count = 4 + (int32_t)Draw(0.0f, 9.0f);
    float radius = c->isArena ? Draw(8.0f, 14.0f) : Draw(1.5f, 6.0f);
    for (int32_t i = 0; i < c->count; ++i)
    {
        // Against the clock the solid side is the outer one.
        m2Rot q = m2MakeRot(6.2831853f * (float)i / (float)c->count);
        float r = radius * Draw(0.55f, 1.0f);
        c->points[c->isArena ? c->count - 1 - i : i] = (m2Vec2){r * q.c, r * q.s};
    }
}

static void AddChain(Level* level, int32_t index)
{
    Chain* c = &level->chains[index];
    *c = (Chain){.isLoop = Draw(0.0f, 1.0f) < 0.6f, .moves = Draw(0.0f, 1.0f) < 0.4f};
    c->isArena = c->isLoop && index == 0 && Draw(0.0f, 1.0f) < 0.3f;
    c->at = (m2Pos2){c->isArena ? 0.0 : 30.0 * (double)index - 30.0, (double)Draw(-3.0f, 3.0f)};
    if (c->moves && !c->isArena)
    {
        c->v = DrawWay(DrawSkewed(1.0f, 30.0f));
        c->w = Draw(-4.0f, 4.0f);
    }
    DrawPoints(c);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = c->moves ? m2_kinematicBody : m2_staticBody;
    bd.position = c->at;
    bd.linearVelocity = c->v;
    bd.angularVelocity = c->w;
    c->body = NewBody(level->world, &bd);
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = c->points;
    cd.count = c->count;
    cd.isLoop = c->isLoop;
    NewChain(level->world, c->body, &cd);
}

// How far a point in the chain's frame lies from it.
static float Away(const Chain* c, m2Vec2 q)
{
    float best = 1.0e9f;
    for (int32_t i = 0; i + (c->isLoop ? 0 : 1) < c->count; ++i)
    {
        m2Vec2 a = c->points[i];
        m2Vec2 b = c->points[i + 1 < c->count ? i + 1 : 0];
        m2Vec2 e = {b.x - a.x, b.y - a.y};
        float t = ((q.x - a.x) * e.x + (q.y - a.y) * e.y) / (e.x * e.x + e.y * e.y);
        t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
        float x = a.x + t * e.x - q.x;
        float y = a.y + t * e.y - q.y;
        float d = sqrtf(x * x + y * y);
        best = d < best ? d : best;
    }
    return best;
}

static bool IsInside(const Chain* c, m2Vec2 q)
{
    bool inside = false;
    for (int32_t i = 0; i < c->count; ++i)
    {
        m2Vec2 a = c->points[i];
        m2Vec2 b = c->points[i + 1 < c->count ? i + 1 : 0];
        if ((a.y > q.y) != (b.y > q.y) && q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x)
        {
            inside = !inside;
        }
    }
    return inside;
}

static bool OnWrongSide(const Chain* c, m2Vec2 q)
{
    return c->isLoop && IsInside(c, q) != c->isArena;
}

static m2BodyId AddShape(m2World* world, const m2BodyDef* bd, int32_t kind, m2Vec2 size,
                         m2Vec2 offset)
{
    m2BodyId body = NewBody(world, bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.groupIndex = -1; // they pass each other
    sd.friction = 0.3f;
    if (kind == 0)
    {
        m2Circle ball = {offset, size.x};
        NewCircleShape(world, body, &sd, &ball);
    }
    else if (kind == 1)
    {
        m2Polygon box = m2MakeBox(size.x, size.y);
        for (int32_t i = 0; i < box.count; ++i)
        {
            box.vertices[i].x += offset.x;
            box.vertices[i].y += offset.y;
        }
        NewPolygonShape(world, body, &sd, &box);
    }
    else
    {
        m2Capsule pill = {{offset.x - size.x, offset.y}, {offset.x + size.x, offset.y}, size.y};
        NewCapsuleShape(world, body, &sd, &pill);
    }
    return body;
}

// A place on the solid side of every chain, with room around it.
static bool FindPlace(const Level* level, float room, m2BodyDef* bd)
{
    for (int32_t draw = 0; draw < 40; ++draw)
    {
        const Chain* c = &level->chains[(int32_t)Draw(0.0f, (float)level->chainCount)];
        m2Vec2 from = DrawWay(c->isArena ? Draw(0.0f, 4.0f) : Draw(3.0f, 16.0f));
        bd->position = (m2Pos2){c->at.x + (double)from.x, c->at.y + (double)from.y};
        float speed = DrawSkewed(1.0f, 245.0f);
        float length = sqrtf(from.x * from.x + from.y * from.y) + 0.001f;
        m2Vec2 beside = DrawWay(0.6f * speed);
        bd->linearVelocity =
            (m2Vec2){beside.x - speed * from.x / length, beside.y - speed * from.y / length};
        bool isFree = true;
        for (int32_t k = 0; k < level->chainCount; ++k)
        {
            const Chain* o = &level->chains[k];
            m2Vec2 q = {(float)(bd->position.x - o->at.x), (float)(bd->position.y - o->at.y)};
            isFree = isFree && Away(o, q) > room && !OnWrongSide(o, q);
        }
        if (isFree)
        {
            return true;
        }
    }
    return false;
}

static void AddBody(Level* level)
{
    float a = DrawSkewed(0.02f, 0.5f);
    int32_t kind = (int32_t)Draw(0.0f, 3.0f);
    m2Vec2 size = {a, a * Draw(0.3f, 0.95f)};
    size.y = kind == 1 && size.y < 0.006f ? 0.006f : size.y;
    m2Vec2 offset = {0.0f, 0.0f};
    if (Draw(0.0f, 1.0f) < 0.25f)
    {
        offset.x = a * Draw(-2.0f, 2.0f);
        offset.y = a * Draw(-2.0f, 2.0f);
    }
    Thrown* t = &level->bodies[level->bodyCount];
    *t =
        (Thrown){.isBullet = Draw(0.0f, 1.0f) < 0.5f, .size = kind == 0 ? size.x : size.x + size.y};
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.enableBullet = t->isBullet;
    bd.enableSleep = false;
    bd.rotation = m2MakeRot(Draw(-3.0f, 3.0f));
    bd.angularVelocity = Draw(0.0f, 1.0f) < 0.5f ? 0.0f : Draw(-60.0f, 60.0f);
    if (!FindPlace(level, 3.0f * t->size + 2.0f * a + 0.15f, &bd))
    {
        return;
    }
    t->body = AddShape(level->world, &bd, kind, size, offset);
    t->twin = AddShape(level->empty, &bd, kind, size, offset);
    t->last = m2Body_GetWorldCenterOfMass(level->world, t->body);
    level->bodyCount += 1;
    s_thrown += 1;
}

static void Report(const char* law, uint64_t seed, int32_t step, const Level* level, int32_t i)
{
    printf("seed %llu, step %d, body %d (%s, %.3f m): %s\n", (unsigned long long)seed, (int)step,
           (int)i, level->bodies[i].isBullet ? "bullet" : "plain", (double)level->bodies[i].size,
           law);
}

// Looks where the body lies to each chain. Says whether it got to a wrong side; between two
// chains that press it there is no right one.
static bool GotThrough(Level* level, Thrown* t, m2Pos2 center, float step)
{
    bool wrong = false;
    int32_t pressing = 0;
    for (int32_t k = 0; k < level->chainCount; ++k)
    {
        const Chain* c = &level->chains[k];
        m2Vec2 q = m2Body_GetLocalPoint(level->world, c->body, center);
        float away = Away(c, q);
        pressing += away < t->size + 0.05f ? 1 : 0;
        t->met = t->met || away < t->size + step + 0.5f;
        // A plain body meets what stands only.
        if (OnWrongSide(c, q))
        {
            t->done = t->done || (c->moves && !t->isBullet);
            wrong = true;
        }
    }
    t->done = t->done || (wrong && pressing > 1);
    return wrong && !t->done;
}

static void CheckBody(Level* level, uint64_t seed, int32_t step, int32_t i)
{
    Thrown* t = &level->bodies[i];
    if (t->done)
    {
        return;
    }
    m2Pos2 p = m2Body_GetWorldCenterOfMass(level->world, t->body);
    m2Pos2 q = m2Body_GetWorldCenterOfMass(level->empty, t->twin);
    m2Vec2 v = m2Body_GetLinearVelocity(level->world, t->body);
    float speed = sqrtf(v.x * v.x + v.y * v.y);
    float x = (float)(p.x - t->last.x);
    float y = (float)(p.y - t->last.y);
    t->last = p;
    if (GotThrough(level, t, p, (speed + 90.0f) / level->hertz))
    {
        s_through += 1;
        t->done = true;
        Report("through the chain", seed, step, level, i);
        return;
    }
    float least = 0.1f * speed / level->hertz;
    t->still = speed > 1.0f && x * x + y * y < least * least ? t->still + 1 : 0;
    if (t->still >= HANGS_FOR)
    {
        s_hangs += 1;
        t->done = true;
        Report("hangs in its place with a speed", seed, step, level, i);
    }
    if (!t->met && (fabs(p.x - q.x) > 1.0e-3 || fabs(p.y - q.y) > 1.0e-3))
    {
        s_notFree += 1;
        t->done = true;
        Report("met nothing, and flies otherwise", seed, step, level, i);
    }
}

static void RunLevel(uint64_t seed)
{
    s_seed = seed * 0x9E3779B97F4A7C15u;
    (void)Draw(0.0f, 1.0f);
    Level level = {.chainCount = 1 + (int32_t)Draw(0.0f, 3.0f)};
    level.hertz = Draw(0.0f, 1.0f) < 0.7f ? 60.0f : 30.0f;
    level.substeps = Draw(0.0f, 1.0f) < 0.7f ? 4 : (Draw(0.0f, 1.0f) < 0.5f ? 2 : 8);
    m2WorldDef wd = m2DefaultWorldDef();
    if (Draw(0.0f, 1.0f) < 0.4f)
    {
        wd.gravity = (m2Vec2){0.0f, 0.0f};
    }
    wd.bodyCapacity = 64;
    wd.shapeCapacity = 128;
    level.world = NewWorld(&wd);
    level.empty = NewWorld(&wd);
    for (int32_t k = 0; k < level.chainCount; ++k)
    {
        AddChain(&level, k);
    }
    int32_t throws = 8 + (int32_t)Draw(0.0f, 12.0f);
    for (int32_t i = 0; i < throws; ++i)
    {
        AddBody(&level);
    }
    for (int32_t step = 0; step < 2 * (int32_t)level.hertz; ++step)
    {
        Step(level.world, 1.0f / level.hertz, level.substeps);
        Step(level.empty, 1.0f / level.hertz, level.substeps);
        for (int32_t i = 0; i < level.bodyCount; ++i)
        {
            CheckBody(&level, seed, step, i);
        }
    }
    m2DestroyWorld(level.world);
    m2DestroyWorld(level.empty);
}

int main(int argc, char** argv)
{
    int32_t first = argc > 1 ? atoi(argv[1]) : 1;
    int32_t seeds = argc > 2 ? atoi(argv[2]) : 1000;
    for (int32_t i = 0; i < seeds; ++i)
    {
        RunLevel((uint64_t)first + (uint64_t)i);
    }
    printf("%d bodies in %d levels: %d through, %d hang, %d not free\n", (int)s_thrown, (int)seeds,
           (int)s_through, (int)s_hangs, (int)s_notFree);
    CHECK(s_thrown > 5 * seeds, "the levels have bodies");
    CHECK(s_notFree == 0, "what meets nothing flies free");
    CHECK(s_through + s_hangs <= FORGIVEN * seeds / 1000, "no more break a law than today");
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
