// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Random levels of chains with bodies thrown at them, against four laws:
//
//   through  a center that came from outside a closed chain never gets inside it, and one
//            thrown inside an arena never gets out;
//   hangs    nothing that has a speed stays in its place for steps on end;
//   free     what never comes near a chain flies as in a world without one;
//   locked   nothing moves along an axis that it is locked against.
//
// A fifth of the bodies has damping, a fifth gets its speed from the game in every step,
// and a tenth is locked against an axis. A chain is made before the bodies or after them. And
// crowds of plates and bullets between walls, against a fifth: the same motion on one thread, on
// three and on eight.
//
// test_levels [first seed] [seeds]. A few bodies are still pressed through a corner, most
// of them between two chains at once. FIRST_BREAK says how many break a law in the first
// thousand seeds, which are the same each time: no change may add one without a word.
// FORGIVEN says how many do in any thousand, by the count over 20,000, and other seeds may
// pass it by chance, by three deviations. Both may only fall.
// The levels come from the library's own rotations and plain arithmetic, so every platform
// throws the same bodies.

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define MOST_CHAINS 3
#define MOST_POINTS 12
#define MOST_BODIES 20
#define FIRST_BREAK 21 // in seeds 1 to 1000
#define FORGIVEN    31 // in a thousand seeds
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
    bool isLate;  // made after the bodies
    int32_t count;
    m2Vec2 points[MOST_POINTS];
} Chain;

typedef struct Thrown
{
    m2BodyId body;
    m2BodyId twin; // the same in the world without chains
    bool isBullet;
    bool isDamped;
    bool lockedX;
    bool lockedY;
    m2Vec2 drive; // the speed the game gives it in every step, if any
    bool met;     // came near a chain
    bool done;    // broke a law, or was pressed between two chains
    float size;
    int32_t still; // steps in its place
    m2Pos2 last;
    m2Pos2 first;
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
static int32_t s_notLocked = 0;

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
    c->isLate = Draw(0.0f, 1.0f) < 0.5f;
}

// Makes the links of the chains that come before the bodies, or after them.
static void AddLinks(const Level* level, bool isLate)
{
    for (int32_t k = 0; k < level->chainCount; ++k)
    {
        const Chain* c = &level->chains[k];
        if (c->isLate == isLate)
        {
            m2ChainDef cd = m2DefaultChainDef();
            cd.points = c->points;
            cd.count = c->count;
            cd.isLoop = c->isLoop;
            NewChain(level->world, c->body, &cd);
        }
    }
}

// How far a point in the chain's frame lies from the link that begins at point i.
static float AwayFromLink(const Chain* c, int32_t i, m2Vec2 q)
{
    m2Vec2 a = c->points[i];
    m2Vec2 b = c->points[i + 1 < c->count ? i + 1 : 0];
    m2Vec2 e = {b.x - a.x, b.y - a.y};
    float t = ((q.x - a.x) * e.x + (q.y - a.y) * e.y) / (e.x * e.x + e.y * e.y);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float x = a.x + t * e.x - q.x;
    float y = a.y + t * e.y - q.y;
    return sqrtf(x * x + y * y);
}

static int32_t LinkCount(const Chain* c)
{
    return c->isLoop ? c->count : c->count - 1;
}

// And how far from the whole chain.
static float Away(const Chain* c, m2Vec2 q)
{
    float best = 1.0e9f;
    for (int32_t i = 0; i < LinkCount(c); ++i)
    {
        float d = AwayFromLink(c, i, q);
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
    float way = Draw(0.0f, 1.0f);
    bd.linearDamping = way < 0.2f ? DrawSkewed(0.1f, 20.0f) : 0.0f;
    t->isDamped = bd.linearDamping > 0.0f;
    float lock = Draw(0.0f, 1.0f);
    t->lockedX = lock < 0.05f;
    t->lockedY = lock >= 0.05f && lock < 0.1f;
    bd.motionLocks.linearX = t->lockedX;
    bd.motionLocks.linearY = t->lockedY;
    if (!FindPlace(level, 3.0f * t->size + 2.0f * a + 0.15f, &bd))
    {
        return;
    }
    if (way > 0.8f)
    {
        t->drive.x = t->lockedX ? 0.0f : bd.linearVelocity.x;
        t->drive.y = t->lockedY ? 0.0f : bd.linearVelocity.y;
    }
    t->body = AddShape(level->world, &bd, kind, size, offset);
    t->twin = AddShape(level->empty, &bd, kind, size, offset);
    t->last = m2Body_GetWorldCenterOfMass(level->world, t->body);
    t->first = t->last;
    level->bodyCount += 1;
    s_thrown += 1;
}

static bool IsDriven(const Thrown* t)
{
    return t->drive.x != 0.0f || t->drive.y != 0.0f;
}

static void Report(const char* law, uint64_t seed, int32_t step, const Level* level, int32_t i)
{
    const Thrown* t = &level->bodies[i];
    printf("seed %llu, step %d, body %d (%s%s%s%s, %.3f m): %s\n", (unsigned long long)seed,
           (int)step, (int)i, t->isBullet ? "bullet" : "plain", IsDriven(t) ? " driven" : "",
           t->isDamped ? " damped" : "", t->lockedX || t->lockedY ? " locked" : "", (double)t->size,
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
        // A plain body meets what stands only, and a locked one cannot make way.
        if (OnWrongSide(c, q))
        {
            t->done = t->done || (c->moves && (!t->isBullet || t->lockedX || t->lockedY));
            wrong = true;
        }
    }
    t->done = t->done || (wrong && pressing > 1);
    return wrong && !t->done;
}

// How fast a body should get on at least, if it does not hang. One that the game drives:
// with what the standing links it lies at, and their friction, leave of the drive. In a
// corner that is nothing.
static float FreeSpeed(const Level* level, const Thrown* t, m2Pos2 center)
{
    m2Vec2 v = m2Body_GetLinearVelocity(level->world, t->body);
    if (!IsDriven(t))
    {
        return sqrtf(v.x * v.x + v.y * v.y);
    }
    v = t->drive;
    float into = 0.0f;
    float pressed = 0.0f;
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        for (int32_t k = 0; k < level->chainCount; ++k)
        {
            const Chain* c = &level->chains[k];
            m2Vec2 q = m2Body_GetLocalPoint(level->world, c->body, center);
            m2Rot turn = m2Body_GetRotation(level->world, c->body);
            for (int32_t i = 0; i < LinkCount(c); ++i)
            {
                if (AwayFromLink(c, i, q) > t->size + 0.05f)
                {
                    continue;
                }
                if (c->moves || t->lockedX || t->lockedY)
                {
                    return 0.0f; // it may take the body anywhere, or wedge it
                }
                m2Vec2 a = c->points[i];
                m2Vec2 b = c->points[i + 1 < c->count ? i + 1 : 0];
                m2Vec2 d = {b.x - a.x, b.y - a.y};
                m2Vec2 e = {turn.c * d.x - turn.s * d.y, turn.s * d.x + turn.c * d.y};
                float length = sqrtf(e.x * e.x + e.y * e.y);
                m2Vec2 n = {e.y / length, -e.x / length};
                float in = v.x * n.x + v.y * n.y;
                into = pass == 1 && in < into ? in : into;
                pressed -= in < 0.0f ? in : 0.0f;
                v.x -= in < 0.0f ? in * n.x : 0.0f;
                v.y -= in < 0.0f ? in * n.y : 0.0f;
            }
        }
    }
    float left = sqrtf(v.x * v.x + v.y * v.y) - 0.6f * pressed;
    return into < -0.5f || left < 0.0f ? 0.0f : left;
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
    float freely = FreeSpeed(level, t, p);
    float least = 0.1f * freely / level->hertz;
    t->still = freely > 1.0f && x * x + y * y < least * least ? t->still + 1 : 0;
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
    if ((t->lockedX && fabs(p.x - t->first.x) > 1.0e-4) ||
        (t->lockedY && fabs(p.y - t->first.y) > 1.0e-4))
    {
        s_notLocked += 1;
        t->done = true;
        Report("moves along its locked axis", seed, step, level, i);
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
    AddLinks(&level, false);
    for (int32_t i = 0; i < throws; ++i)
    {
        AddBody(&level);
    }
    AddLinks(&level, true);
    for (int32_t step = 0; step < 2 * (int32_t)level.hertz; ++step)
    {
        for (int32_t i = 0; i < level.bodyCount; ++i)
        {
            const Thrown* t = &level.bodies[i];
            if (IsDriven(t))
            {
                m2Body_SetLinearVelocity(level.world, t->body, t->drive);
                m2Body_SetLinearVelocity(level.empty, t->twin, t->drive);
            }
        }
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

#define CROWD       240
#define CROWD_STEPS 10

static m2BodyId AddOfCrowd(m2World* world, int32_t i)
{
    bool isPlate = i % 4 == 0;
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.enableSleep = false;
    bd.enableBullet = !isPlate;
    float x = Draw(-15.0f, 15.0f);
    float y = Draw(-10.0f, 10.0f);
    bd.position = (m2Pos2){(double)x, (double)y};
    bd.rotation = m2MakeRot(Draw(-3.0f, 3.0f));
    bd.angularVelocity = Draw(-30.0f, 30.0f);
    if (i % 4 != 1) // a quarter of the bullets lies still
    {
        bd.linearVelocity.x = isPlate ? Draw(-200.0f, 200.0f) : Draw(-60.0f, 60.0f);
        bd.linearVelocity.y = Draw(-60.0f, 60.0f);
    }
    return NewBody(world, &bd);
}

// Heavy fast plates and hollow crates, which walls stop while bullets lie at them.
static uint64_t RunCrowd(uint64_t seed, int32_t workers)
{
    s_seed = seed * 0x9E3779B97F4A7C15u;
    (void)Draw(0.0f, 1.0f);
    m2WorldDef wd = m2DefaultWorldDef();
    wd.gravity = (m2Vec2){0.0f, 0.0f};
    wd.bodyCapacity = 2 * CROWD;
    wd.shapeCapacity = 4 * CROWD;
    if (workers > 1)
    {
        TpUseWorkers(&wd, &workers);
    }
    m2World* world = NewWorld(&wd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon wall = m2MakeBox(0.05f, 12.0f);
    for (int32_t i = 0; i < 9; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){4.0 * (double)i - 16.0, 0.0};
        bd.rotation = m2MakeRot(Draw(-0.3f, 0.3f));
        NewPolygonShape(world, NewBody(world, &bd), &sd, &wall);
    }
    for (int32_t i = 0; i < CROWD; ++i)
    {
        m2BodyId body = AddOfCrowd(world, i);
        sd.density = i % 4 == 0 ? 200.0f : 1.0f;
        float size = Draw(0.03f, 0.2f);
        m2Polygon box = m2MakeBox(size, 0.05f);
        m2Polygon plate = m2MakeBox(0.05f, 5.0f * size);
        m2Circle ball = {{0.0f, 0.0f}, size};
        if (i % 4 != 0 && i % 3 == 0)
        {
            NewCircleShape(world, body, &sd, &ball);
        }
        else
        {
            NewPolygonShape(world, body, &sd, i % 4 == 0 ? &plate : &box);
        }
    }
    uint64_t hash = M2_HASH_INIT;
    for (int32_t i = 0; i < CROWD_STEPS; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        uint64_t now = m2World_Hash(world);
        hash = m2Hash64(hash, &now, (int32_t)sizeof(now));
    }
    m2DestroyWorld(world);
    return hash;
}

int main(int argc, char** argv)
{
    int32_t first = argc > 1 ? atoi(argv[1]) : 1;
    int32_t seeds = argc > 2 ? atoi(argv[2]) : 1000;
    for (int32_t i = 0; i < seeds; ++i)
    {
        RunLevel((uint64_t)first + (uint64_t)i);
    }
    printf("%d bodies in %d levels: %d through, %d hang, %d not free, %d not locked\n",
           (int)s_thrown, (int)seeds, (int)s_through, (int)s_hangs, (int)s_notFree,
           (int)s_notLocked);
    int32_t crowds = 4 + seeds / 100;
    int32_t parted = 0;
    for (int32_t i = 0; i < crowds; ++i)
    {
        uint64_t seed = (uint64_t)first + (uint64_t)i;
        uint64_t serial = RunCrowd(seed, 1);
        bool same = RunCrowd(seed, 3) == serial && RunCrowd(seed, 8) == serial;
        if (!same)
        {
            printf("crowd %llu goes otherwise with more workers\n", (unsigned long long)seed);
        }
        parted += same ? 0 : 1;
    }
    CHECK(parted == 0, "three and eight workers, the same motion");
    CHECK(s_thrown > 5 * seeds, "the levels have bodies");
    CHECK(s_notFree == 0, "what meets nothing flies free");
    CHECK(s_notLocked == 0, "a lock holds");
    float usual = (float)FORGIVEN * (float)seeds / 1000.0f;
    bool isFirst = first == 1 && seeds == 1000;
    float most = isFirst ? (float)FIRST_BREAK : usual + 3.0f * sqrtf(usual);
    CHECK((float)(s_through + s_hangs) <= most, "no more break a law than today");
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
