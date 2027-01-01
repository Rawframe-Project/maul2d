// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A mover over a floor and along a wall of tiles, as a game moves a character.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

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

M2_NODISCARD static bool IsBefore(const m2MoverPlane* a, const m2MoverPlane* b)
{
    if (a->normal.x != b->normal.x)
    {
        return a->normal.x < b->normal.x;
    }
    if (a->normal.y != b->normal.y)
    {
        return a->normal.y < b->normal.y;
    }
    return a->separation != b->separation ? a->separation < b->separation : a->point.x < b->point.x;
}

// The planes at a mover by where they are. The library lists them by shape, and so in the
// order that a level was built in.
static int32_t PlanesAt(const m2World* world, const Walker* walker, m2MoverPlane planes[16])
{
    int32_t count =
        m2World_CollideMover(world, &walker->shape, walker->at, m2DefaultQueryFilter(), planes, 16);
    CHECK(count <= 16, "the planes have room");
    count = count < 16 ? count : 16;
    for (int32_t i = 1; i < count; ++i)
    {
        m2MoverPlane plane = planes[i];
        int32_t k = i;
        for (; k > 0 && IsBefore(&plane, &planes[k - 1]); --k)
        {
            planes[k] = planes[k - 1];
        }
        planes[k] = plane;
    }
    return count;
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
            int32_t count = PlanesAt(world, walker, planes);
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

// One row of one-way tiles, tops at 1 m, or the same row as one tile.
static m2World* OneWayRow(float thick, bool isOne)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.oneWay = (m2Vec2){0.0f, 1.0f};
    for (int32_t i = 0; i < (isOne ? 1 : 20); ++i)
    {
        float low = (float)(i - 10);
        float high = isOne ? 10.0f : low + 1.0f;
        m2Vec2 corners[4] = {{low, 1.0f - thick}, {high, 1.0f - thick}, {high, 1.0f}, {low, 1.0f}};
        m2Polygon tile;
        CHECK(m2MakePolygon(corners, 4, 0.0f, &tile) == m2_success, "a tile");
        CHECK(m2Shape_IsValid(world, NewPolygonShape(world, body, &sd, &tile)), "the tile is in");
    }
    return world;
}

// A mover that rises through a row of one-way tiles, starts inside it or falls onto it goes
// the way it goes over the same row in one piece.
static void TestInARowOfOneWayTiles(void)
{
    int32_t parted = 0;
    for (int32_t i = 0; i < SCENES; ++i)
    {
        s_seed = (uint64_t)i * 0x9E3779B97F4A7C15u;
        (void)Draw(0.0f, 1.0f);
        float thick = i % 2 == 0 ? 0.3f : 1.0f;
        float half = Draw(0.0f, 0.5f);
        float radius = Draw(0.15f, 0.45f);
        float along = Draw(-6.0f, 6.0f);
        float foot = Draw(0.0f, 1.0f); // inside it
        float up = 0.0f;
        if (i % 3 == 1)
        {
            foot -= 2.0f;
            up = Draw(6.0f, 9.0f);
        }
        else if (i % 3 == 2)
        {
            foot += 1.0f;
        }
        Walker walkers[2];
        float start = Draw(-0.5f, 0.5f);
        for (int32_t k = 0; k < 2; ++k)
        {
            m2World* world = OneWayRow(thick, k == 1);
            walkers[k] = NewWalker(half, radius, start, foot);
            walkers[k].speed.y = up;
            Walk(world, &walkers[k], along, 60);
            m2DestroyWorld(world);
        }
        bool isSame = fabs(walkers[0].at.p.x - walkers[1].at.p.x) < 0.001 &&
                      fabs(walkers[0].at.p.y - walkers[1].at.p.y) < 0.001;
        parted += isSame ? 0 : 1;
    }
    CHECK(parted == 0, "a row of one-way tiles is one platform");
}

#define HILL 24 // no multiple of 7

typedef enum Ground
{
    ground_solid,
    ground_oneWay,
    ground_chain,
    ground_mixed, // each piece of another kind
} Ground;

// The place in the building order of the k-th of `count` pieces: as they lie, backward, and
// from the middle in leaps of seven, which has to be no part of the count.
static int32_t InOrder(int32_t k, int32_t count, int32_t order)
{
    if (order == 0)
    {
        return k;
    }
    return order == 1 ? count - 1 - k : (count / 2 + 7 * k) % count;
}

// A piece of a surface from a to b that is solid from above: a tile, or one link of a chain.
static void AddPiece(m2World* world, m2BodyId body, Ground kind, m2Vec2 a, m2Vec2 b)
{
    if (kind == ground_chain)
    {
        m2Vec2 points[4] = {{2.0f * b.x - a.x, 2.0f * b.y - a.y}, b, a, a};
        points[3] = (m2Vec2){2.0f * a.x - b.x, 2.0f * a.y - b.y};
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = points;
        cd.count = 4; // the first and the last are no part of it
        m2ChainId chain;
        CHECK(m2CreateChain(world, body, &cd, &chain) == m2_success, "the link is in");
        return;
    }
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.oneWay = (m2Vec2){0.0f, kind == ground_oneWay ? 1.0f : 0.0f};
    m2Vec2 corners[4] = {{a.x, a.y - 1.0f}, {b.x, b.y - 1.0f}, b, a};
    m2Polygon tile;
    CHECK(m2MakePolygon(corners, 4, 0.0f, &tile) == m2_success, "a tile");
    CHECK(m2Shape_IsValid(world, NewPolygonShape(world, body, &sd, &tile)), "the tile is in");
}

// A way of straight pieces over hills, from left to right.
static m2World* Hills(const m2Vec2 way[HILL + 1], Ground ground, int32_t order)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    if (ground == ground_chain)
    {
        // Solid on the left of the way along it. The first and the last point only lead on.
        m2Vec2 back[HILL + 3];
        for (int32_t i = 0; i <= HILL; ++i)
        {
            back[i + 1] = way[HILL - i];
        }
        m2Vec2 a = way[0];
        m2Vec2 b = way[HILL];
        back[0] = (m2Vec2){2.0f * b.x - way[HILL - 1].x, 2.0f * b.y - way[HILL - 1].y};
        back[HILL + 2] = (m2Vec2){2.0f * a.x - way[1].x, 2.0f * a.y - way[1].y};
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = back;
        cd.count = HILL + 3;
        m2ChainId chain;
        CHECK(m2CreateChain(world, body, &cd, &chain) == m2_success, "the chain is in");
        return world;
    }
    for (int32_t k = 0; k < HILL; ++k)
    {
        int32_t i = InOrder(k, HILL, order);
        Ground kind = ground == ground_mixed ? (Ground)(i * i % 7 % 3) : ground;
        AddPiece(world, body, kind, way[i], way[i + 1]);
    }
    return world;
}

static float OffWay(const m2Vec2 way[HILL + 1], const Walker* walker)
{
    m2Vec2 p = {(float)walker->at.p.x + walker->shape.point1.x,
                (float)walker->at.p.y + walker->shape.point1.y};
    float least = 1.0e9f;
    for (int32_t i = 0; i < HILL; ++i)
    {
        m2Vec2 e = {way[i + 1].x - way[i].x, way[i + 1].y - way[i].y};
        m2Vec2 d = {p.x - way[i].x, p.y - way[i].y};
        float t = (d.x * e.x + d.y * e.y) / (e.x * e.x + e.y * e.y);
        t = fminf(1.0f, fmaxf(0.0f, t));
        float x = d.x - t * e.x;
        float y = d.y - t * e.y;
        least = fminf(least, sqrtf(x * x + y * y));
    }
    return least - walker->shape.radius;
}

// Draws a way: level, or over crests and hollows with bends to 30 degrees. Its pieces are a
// tenth of a foot's radius long up to ten times it; no hollow is narrower than the foot.
static void DrawWay(m2Vec2 way[HILL + 1], float radius, bool isLevel)
{
    float scale = radius * powf(10.0f, Draw(-1.0f, 1.0f));
    float slope = 0.0f;
    way[0] = (m2Vec2){-0.5f * HILL * scale, 0.0f};
    for (int32_t k = 0; k < HILL; ++k)
    {
        float length = scale * Draw(0.7f, 1.3f);
        way[k + 1].x = way[k].x + length * cosf(slope);
        way[k + 1].y = way[k].y + length * sinf(slope);
        float bend = isLevel ? 0.0f : fminf(0.5f, 0.35f * scale / radius);
        float next = slope + Draw(-bend, bend);
        slope = fabsf(next) < 0.6f ? next : slope;
    }
}

static Walker OverHills(const m2Vec2 way[HILL + 1], Ground ground, int32_t order, Walker walker,
                        float speed, float* lift, float* off)
{
    m2World* world = Hills(way, ground, order);
    for (int32_t n = 0; n < 100; ++n)
    {
        walker.at.p.y -= (double)OffWay(way, &walker); // down onto the ground
    }
    m2Pos2 from = walker.at.p;
    Walk(world, &walker, 0.0f, 1);
    *lift = (float)(walker.at.p.y - from.y);
    walker.at.p = from;
    walker.speed = (m2Vec2){0.0f, 0.0f};
    *off = 0.0f;
    float end = 0.3f * (way[HILL].x - way[0].x);
    for (int32_t n = 0; n < 60 && fabs(walker.at.p.x) < (double)end; ++n)
    {
        Walk(world, &walker, speed, 1);
        *off = fmaxf(*off, OffWay(way, &walker));
    }
    m2DestroyWorld(world);
    return walker;
}

// The most that a foot is lifted on a way, once. Where it stands on the corner before a short
// piece and the ground turns up behind that, it gets the plane of the piece after it, drawn
// through the corner. Nothing turns up on a level way, and a long piece is out of reach.
static float MostLift(const m2Vec2 way[HILL + 1], float radius)
{
    float reach = fminf(sqrtf(8.0f * 0.001f * radius), 0.05f); // as in src/mover_seam.c
    float most = 0.0f;
    for (int32_t i = 0; i < HILL - 2; ++i)
    {
        float slope = atan2f(way[i + 1].y - way[i].y, way[i + 1].x - way[i].x);
        for (int32_t k = i + 2; k < HILL; ++k)
        {
            m2Vec2 gap = {way[k].x - way[i + 1].x, way[k].y - way[i + 1].y};
            if (sqrtf(gap.x * gap.x + gap.y * gap.y) > reach)
            {
                break;
            }
            float turn = atan2f(way[k + 1].y - way[k].y, way[k + 1].x - way[k].x) - slope;
            most = fmaxf(most, turn > 0.0f ? radius * (1.0f - cosf(turn)) : 0.0f);
        }
    }
    return most + 0.0002f;
}

// A mover that stands near a bend is lifted no more than that, one that walks either way
// stays at the ground, tiles carry it as a chain does, and it does not matter in which order
// they were made.
static void TestOverHills(int64_t first, int64_t count)
{
    int32_t lifted = 0;
    int32_t left = 0;
    int32_t parted = 0;
    int32_t reordered = 0;
    for (int64_t i = first; i < first + count; ++i)
    {
        s_seed = (uint64_t)i * 0x9E3779B97F4A7C15u;
        (void)Draw(0.0f, 1.0f);
        float radius = Draw(0.15f, 0.45f);
        float half = Draw(0.0f, 0.4f);
        bool isLevel = i % 3 == 0;
        m2Vec2 way[HILL + 1];
        DrawWay(way, radius, isLevel);
        float start = 0.1f * Draw(-1.0f, 1.0f) * (way[HILL].x - way[0].x);
        float speed = (i % 2 == 0 ? 1.0f : -1.0f) * (isLevel ? Draw(2.0f, 8.0f) : 0.8f);
        Walker atStart = NewWalker(half, radius, start, 80.0f);
        float most = MostLift(way, radius);
        float chainLift;
        float chainOff;
        Walker onChain =
            OverHills(way, ground_chain, 0, atStart, speed, &chainLift, &chainOff);
        int32_t before = lifted + left + parted + reordered;
        for (int32_t k = 0; k < 10; ++k)
        {
            Walker walker = onChain;
            float lift = chainLift;
            float off = chainOff;
            if (k < 9)
            {
                Ground ground = k < 6 ? (Ground)(k / 3) : ground_mixed;
                walker = OverHills(way, ground, k % 3, atStart, speed, &lift, &off);
            }
            lifted += lift > most ? 1 : 0;
            left += off > 0.02f ? 1 : 0;
            parted += fabs(walker.at.p.x - onChain.at.p.x) > 0.001 ? 1 : 0;
            parted += fabs(walker.at.p.y - onChain.at.p.y) > 0.001 ? 1 : 0;
            static Walker asTheyLie;
            asTheyLie = k % 3 == 0 ? walker : asTheyLie;
            bool isSame = walker.at.p.x == asTheyLie.at.p.x && walker.at.p.y == asTheyLie.at.p.y;
            reordered += isSame ? 0 : 1;
        }
        if (lifted + left + parted + reordered != before)
        {
            printf("hills %lld\n", (long long)i);
        }
    }
    CHECK(lifted == 0, "nobody that stands near a bend is lifted by more than the bend does");
    CHECK(left == 0, "nobody that walks leaves the ground");
    CHECK(parted == 0, "tiles carry a mover as a chain does");
    CHECK(reordered == 0, "the order that tiles were made in does not matter");
}

// A floor of pieces, and one more piece that begins at a joint of it, or at its end. All of
// it is turned by a tilt about the joint, which is at the origin.
typedef struct Joint
{
    Ground floor;
    Ground piece;
    float from; // where the piece begins
    m2Vec2 to;  // from there to the piece's other end
    bool isEnd;
    float tilt;
} Joint;

static m2Vec2 Tilted(const Joint* joint, m2Vec2 p)
{
    float c = cosf(joint->tilt);
    float s = sinf(joint->tilt);
    return (m2Vec2){c * p.x - s * p.y, s * p.x + c * p.y};
}

typedef enum Parts
{
    part_floor = 1,
    part_piece = 2,
} Parts;

static m2World* AtJoint(const Joint* joint, int32_t parts, int32_t order)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    float side = joint->to.x > 0.0f ? 1.0f : -1.0f; // the floor ends on the piece's side
    for (int32_t k = 0; k < 11; ++k)
    {
        int32_t at = InOrder(k, 11, order);
        if (at == 10)
        {
            bool isRight = side > 0.0f;
            m2Vec2 from = Tilted(joint, (m2Vec2){joint->from, 0.0f});
            m2Vec2 to = Tilted(joint, (m2Vec2){joint->from + joint->to.x, joint->to.y});
            if ((parts & (int32_t)part_piece) != 0)
            {
                AddPiece(world, body, joint->piece, isRight ? from : to, isRight ? to : from);
            }
            continue;
        }
        bool isBeyond = side * ((float)(at - 5) + 0.5f) > 0.0f;
        if ((parts & (int32_t)part_floor) != 0 && !(joint->isEnd && isBeyond))
        {
            m2Vec2 a = Tilted(joint, (m2Vec2){(float)(at - 5), 0.0f});
            m2Vec2 b = Tilted(joint, (m2Vec2){(float)(at - 4), 0.0f});
            AddPiece(world, body, joint->floor, a, b);
        }
    }
    return world;
}

M2_NODISCARD static bool IsSame(const m2World* a, const m2World* b, const Walker* walker)
{
    m2MoverPlane planesA[16];
    m2MoverPlane planesB[16];
    int32_t count = PlanesAt(a, walker, planesA);
    bool isSame = PlanesAt(b, walker, planesB) == count;
    for (int32_t k = 0; isSame && k < count; ++k)
    {
        isSame = !IsBefore(&planesA[k], &planesB[k]) && !IsBefore(&planesB[k], &planesA[k]);
    }
    return isSame;
}

// A mover near a joint: on the floor or the piece, a little off or in, or anywhere beside.
static Walker NearJoint(const Joint* joint, float radius, float half)
{
    float length = sqrtf(joint->to.x * joint->to.x + joint->to.y * joint->to.y);
    m2Vec2 on = {joint->to.x / length, joint->to.y / length};
    float off = radius + Draw(-0.004f, 0.015f);
    m2Vec2 p = {Draw(-1.0f, 1.0f) * radius, off}; // on the floor, so under a piece that rises
    float kind = Draw(0.0f, 3.0f);
    if (kind < 1.0f) // on the piece
    {
        float side = on.x > 0.0f ? 1.0f : -1.0f;
        float along = Draw(0.0f, 1.2f) * length;
        p = (m2Vec2){joint->from + along * on.x - side * off * on.y,
                     along * on.y + side * off * on.x};
    }
    else if (kind < 2.0f)
    {
        p = (m2Vec2){Draw(-1.5f, 1.5f) * radius, Draw(-0.5f, 1.5f) * radius};
    }
    p = Tilted(joint, p);
    return NewWalker(half, radius, p.x, p.y - radius);
}

// Whether a piece does not hold a mover. Over a gap the floor before it and the piece carry the
// mover together, and there the piece may be a little farther off than a query sees.
M2_NODISCARD static bool IsFreeOf(const m2World* piece, const Walker* walker, bool hasGap)
{
    m2MoverPlane planes[16];
    Walker wide = *walker;
    wide.shape.radius += hasGap ? 0.01f : 0.0f;
    return PlanesAt(piece, walker, planes) == 0 && PlanesAt(piece, &wide, planes) == 0;
}

// Every kind of piece at a joint of every kind of floor: a tile, a one-way tile and a link,
// that rises, goes on or falls, short or long, at the joint or a little past it, on level
// ground and on slopes, with the mover on it, under it or beside.
static void TestAtEveryJoint(int64_t first, int64_t count)
{
    int64_t reordered = 0;
    int64_t moved = 0;
    int64_t asked = 0;
    for (int64_t i = first; i < first + count; ++i)
    {
        s_seed = (uint64_t)i * 0x9E3779B97F4A7C15u;
        (void)Draw(0.0f, 1.0f);
        float radius = Draw(0.15f, 0.45f);
        float half = Draw(0.0f, 0.4f);
        int32_t slope = (int32_t)(i / 9 % 3) - 1;
        float angle = (float)slope * Draw(0.1f, 0.78f);
        float length = radius * (i / 27 % 2 == 0 ? Draw(0.1f, 1.0f) : Draw(1.0f, 10.0f));
        float side = i % 4 < 2 ? 1.0f : -1.0f;
        Joint joint = {.floor = (Ground)(i % 3),
                       .piece = (Ground)(i / 3 % 3),
                       .from = i / 108 % 2 == 1 ? side * Draw(0.0f, 0.05f) : 0.0f,
                       .to = {side * length * cosf(angle), length * sinf(angle)},
                       .isEnd = i / 54 % 2 == 1,
                       .tilt = i / 216 % 2 == 1 ? Draw(-0.5f, 0.5f) : 0.0f};
        float steepest = fmaxf(fabsf(joint.tilt), fabsf(joint.tilt + side * angle));
        // The end of a one-way floor is none where one more one-way piece goes on: a mover that
        // the piece lets by is inside the row, and the floor lets it by too. A piece steeper than
        // 45 degrees holds nobody and is no part of it.
        bool isRow = joint.isEnd && joint.floor == ground_oneWay && joint.piece == ground_oneWay &&
                     steepest < 0.25f * M2_PI;
        m2World* worlds[3];
        for (int32_t order = 0; order < 3; ++order)
        {
            worlds[order] = AtJoint(&joint, (int32_t)part_floor | (int32_t)part_piece, order);
        }
        m2World* floor = AtJoint(&joint, (int32_t)part_floor, 0);
        m2World* piece = AtJoint(&joint, (int32_t)part_piece, 0);
        int64_t before = reordered + moved;
        for (int32_t n = 0; n < 60; ++n)
        {
            Walker walker = NearJoint(&joint, radius, half);
            reordered += IsSame(worlds[0], worlds[1], &walker) ? 0 : 1;
            reordered += IsSame(worlds[0], worlds[2], &walker) ? 0 : 1;
            if (!isRow && IsFreeOf(piece, &walker, joint.from != 0.0f))
            {
                asked += 1;
                moved += IsSame(worlds[0], floor, &walker) ? 0 : 1;
            }
        }
        if (reordered + moved != before)
        {
            printf("joint %lld\n", (long long)i);
        }
        for (int32_t order = 0; order < 3; ++order)
        {
            m2DestroyWorld(worlds[order]);
        }
        m2DestroyWorld(floor);
        m2DestroyWorld(piece);
    }
    CHECK(asked > count * 10, "many places are out of the piece's hold");
    CHECK(reordered == 0, "the planes at a joint do not ask what was made first");
    CHECK(moved == 0, "a piece that does not hold a mover changes nothing for it");
}

// With two numbers only the ways over hills and the joints, as many from the first: for the
// nightly.
int main(int argc, char** argv)
{
    if (argc > 2)
    {
        int64_t first = strtoll(argv[1], NULL, 10);
        int64_t count = strtoll(argv[2], NULL, 10);
        TestOverHills(first, count / 50);
        TestAtEveryJoint(first, count);
    }
    else
    {
        TestOverTheJointsOfTiles();
        TestUpThroughAOneWayTile();
        TestThroughAOneWayTileOnTheFloor();
        TestInARowOfOneWayTiles();
        TestOverHills(0, SCENES / 2);
        TestAtEveryJoint(0, (int64_t)54 * 12);
    }
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
