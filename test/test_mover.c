// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A mover over a floor and along a wall of tiles, as a game moves a character.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>

#define SCENES 600

static uint64_t s_seed;

// In [low, high).
static float Draw(float low, float high)
{
    s_seed = s_seed * 6364136223846793005u + 1442695040888963407u;
    return low + (high - low) * (float)(s_seed >> 40) / 16777216.0f;
}

static m2World* SmallWorld(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    return NewWorld(&def);
}

typedef struct Walker
{
    m2Capsule shape;
    m2Transform at;
    m2Vec2 speed;
} Walker;

static Walker NewWalker(float half, float radius, float x, float foot)
{
    Walker walker = {.shape = {{0.0f, -half}, {0.0f, half}, radius},
                     .at = {{(double)x, (double)(foot + half + radius)}, {1.0f, 0.0f}}};
    return walker;
}

static float FootOf(const Walker* walker)
{
    return (float)walker->at.p.y + walker->shape.point1.y - walker->shape.radius;
}

// As a game moves a character: planes, the move they allow, the speed they leave, some
// passes a tick.
static void Walk(const m2World* world, Walker* walker, float along, int32_t ticks)
{
    for (int32_t t = 0; t < ticks; ++t)
    {
        walker->speed.x = along;
        walker->speed.y -= 10.0f / 60.0f;
        m2Vec2 wish = {walker->speed.x / 60.0f, walker->speed.y / 60.0f};
        for (int32_t pass = 0; pass < 4; ++pass)
        {
            m2MoverPlane planes[16];
            int32_t count = m2World_CollideMover(world, &walker->shape, walker->at,
                                                 m2DefaultQueryFilter(), planes, 16);
            count = count < 16 ? count : 16;
            m2MoverMove move = m2SolveMover(wish, planes, count);
            walker->at.p.x += (double)move.translation.x;
            walker->at.p.y += (double)move.translation.y;
            walker->speed = m2ClipMoverVelocity(walker->speed, planes, count, move.pressed);
            wish = (m2Vec2){0.0f, 0.0f};
        }
    }
}

// A mover that runs over level tiles, or falls along a wall of them, meets no corner at
// their joints: nor at a gap its foot does not sink into, a lip of some millimeters, tiles of
// one body far from the origin or tiles that are solid from above only.
static void TestOverTheJointsOfTiles(void)
{
    int32_t hops = 0;
    for (int32_t i = 0; i < SCENES; ++i)
    {
        s_seed = (uint64_t)i * 0x9E3779B97F4A7C15u;
        (void)Draw(0.0f, 1.0f);
        m2World* world = SmallWorld();
        int32_t kind = i % 6;
        float radius = Draw(0.1f, 0.5f);
        float half = Draw(0.0f, 0.6f);
        float width = Draw(0.25f, 1.0f);
        float gap = kind == 1 ? Draw(0.0f, 0.025f) : 0.0f;
        float lip = kind == 2 ? 0.004f : 0.0f;
        bool isWall = kind == 5;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){kind == 3 ? 100000.3 : 0.0, 0.0};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.oneWay = (m2Vec2){0.0f, kind == 4 ? 1.0f : 0.0f};
        for (int32_t k = 0; k < 40; ++k)
        {
            float low = (float)(k - 3) * (width + gap);
            float top = Draw(0.0f, lip);
            m2Vec2 floorTile[4] = {
                {low, top - 1.0f}, {low + width, top - 1.0f}, {low + width, top}, {low, top}};
            m2Vec2 wallTile[4] = {
                {0.0f, -low - width}, {1.0f, -low - width}, {1.0f, -low}, {0.0f, -low}};
            m2Polygon tile;
            CHECK(m2MakePolygon(isWall ? wallTile : floorTile, 4, 0.0f, &tile) == m2_success,
                  "a tile");
            m2ShapeId shape = NewPolygonShape(world, body, &sd, &tile);
            CHECK(m2Shape_IsValid(world, shape), "the scene has its tile");
        }
        Walker walker = NewWalker(half, radius, isWall ? -radius : 0.0f, 0.01f);
        walker.at.p.x += bd.position.x;
        float speed = Draw(1.0f, 12.0f);
        int32_t ticks = (int32_t)(30.0f * width / speed * 60.0f);
        double off = 0.0;
        for (int32_t t = 0; t < ticks && t < 150; ++t)
        {
            walker.speed.y = isWall ? -speed : walker.speed.y;
            Walk(world, &walker, isWall ? 0.5f : speed, 1);
            double away = isWall ? -walker.at.p.x - (double)radius : (double)FootOf(&walker);
            off = t > 10 ? fmax(off, away) : off;
        }
        hops += off > (double)lip + 0.001 ? 1 : 0;
        m2DestroyWorld(world);
    }
    CHECK(hops == 0, "nobody hops at the joints of tiles");
}

// A tile that is solid from above only, beside one that is solid, makes no ceiling with it:
// a mover that rises below their joint goes round the corner of the solid one.
static void TestUpThroughAOneWayTile(void)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon tile;
    m2Vec2 solid[4] = {{-1.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 1.0f}, {-1.0f, 1.0f}};
    CHECK(m2MakePolygon(solid, 4, 0.0f, &tile) == m2_success, "a tile");
    CHECK(m2Shape_IsValid(world, NewPolygonShape(world, body, &sd, &tile)), "the solid tile");
    sd.oneWay = (m2Vec2){0.0f, 1.0f};
    m2Vec2 open[4] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}};
    CHECK(m2MakePolygon(open, 4, 0.0f, &tile) == m2_success, "a tile");
    CHECK(m2Shape_IsValid(world, NewPolygonShape(world, body, &sd, &tile)), "the one-way tile");
    for (int32_t i = 1; i < 5; ++i)
    {
        Walker walker = NewWalker(0.4f, 0.3f, 0.025f * (float)i, -1.9f);
        for (int32_t t = 0; t < 120; ++t)
        {
            walker.speed.y = 3.0f;
            Walk(world, &walker, 0.0f, 1);
        }
        CHECK(FootOf(&walker) > 1.0f, "it rises round the solid tile, through the one-way one");
    }
    m2DestroyWorld(world);
}

// A one-way tile that stands on a floor of tiles is no step to a mover that walks inside it.
static void TestThroughAOneWayTileOnTheFloor(void)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < 24; ++i)
    {
        float low = (float)(i - 2);
        float bottom = -1.0f;
        if (i >= 20)
        {
            sd.oneWay = (m2Vec2){0.0f, 1.0f};
            low = 2.0f + 3.0f * (float)(i - 20);
            bottom = 0.0f;
        }
        m2Vec2 corners[4] = {
            {low, bottom}, {low + 1.0f, bottom}, {low + 1.0f, bottom + 1.0f}, {low, bottom + 1.0f}};
        m2Polygon tile;
        CHECK(m2MakePolygon(corners, 4, 0.0f, &tile) == m2_success, "a tile");
        CHECK(m2Shape_IsValid(world, NewPolygonShape(world, body, &sd, &tile)), "the tile is in");
    }
    float highest = 0.0f;
    for (int32_t i = 0; i < 40; ++i)
    {
        Walker walker = NewWalker(0.5f, 0.3f, 0.01f * (float)i, 0.0f);
        float speed = 2.0f + 0.25f * (float)i;
        for (int32_t t = 0; t < 120 && walker.at.p.x < 15.0; ++t)
        {
            Walk(world, &walker, speed, 1);
            highest = fmaxf(highest, FootOf(&walker));
        }
    }
    CHECK(highest < 0.002f, "nobody hops on the way out of a one-way tile");
    m2DestroyWorld(world);
}

int main(void)
{
    TestOverTheJointsOfTiles();
    TestUpThroughAOneWayTile();
    TestThroughAOneWayTileOnTheFloor();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
