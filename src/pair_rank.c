// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "pair_rank.h"

#include "distance.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>

enum
{
    RANK_HELD = 0,    // touched a body that does not give way
    RANK_TOUCHED = 1, // touched, or is in a sensor
    RANK_MEETS = 2,   // comes within a contact's reach of a body that does not give way
    RANK_REACHES = 3, // comes within a contact's reach, or a sensor's
    RANK_NEAR = 4,    // and above, by the gap
};

// Steps of a gap's rank in a meter, and the widest gap that is told from a wider one.
#define GAP_STEPS 100000.0f
#define GAP_MOST  100.0f

// Past so many times as many dropped pairs as the table holds, one that no gap could bring in
// is dropped without a look at its gap: thousands of bodies may be made in one place.
#define MOST_LOOKS 8

// A dropped pair that may come near sooner than after this way is looked for in every step.
#define LEAST_REST 0.001f

// The place of a pair in the old list, or -1.
static int32_t OldPlace(const m2World* world, uint64_t key)
{
    const uint64_t* old = world->contacts.oldPairScratch;
    int32_t count = world->contacts.oldPairCount;
    int32_t from = 0;
    int32_t to = count;
    while (from < to)
    {
        int32_t middle = from + (to - from) / 2;
        bool isBelow = old[middle] < key;
        from = isBelow ? middle + 1 : from;
        to = isBelow ? to : middle;
    }
    return from < count && old[from] == key ? from : -1;
}

bool m2WasPair(const m2World* world, uint64_t key)
{
    return OldPlace(world, key) >= 0;
}

// Whether the pair touched in the last step.
M2_NODISCARD static bool Touched(const m2World* world, uint64_t key)
{
    int32_t place = OldPlace(world, key);
    return place >= 0 && world->solver.touchingScratch[place] != 0;
}

// What is left between two shapes when their bodies go on as they do for the step.
static float GapAhead(const m2World* world, int32_t a, int32_t b, float dt)
{
    int32_t bodyA = world->shapes.shapeBody[a];
    int32_t bodyB = world->shapes.shapeBody[b];
    m2Transform xfA = world->bodies.transforms[bodyA];
    m2Transform xfB = world->bodies.transforms[bodyB];
    m2DistanceProxy proxyA = m2GeometryProxy(&world->shapes.shapeGeometry[a]);
    m2DistanceProxy proxyB = m2GeometryProxy(&world->shapes.shapeGeometry[b]);
    m2Vec2 off = {(float)(xfB.p.x - xfA.p.x), (float)(xfB.p.y - xfA.p.y)};
    for (int32_t i = 0; i < proxyA.count; ++i)
    {
        proxyA.points[i] = m2RotateVec2(xfA.q, proxyA.points[i]);
    }
    for (int32_t i = 0; i < proxyB.count; ++i)
    {
        m2Vec2 p = m2RotateVec2(xfB.q, proxyB.points[i]);
        proxyB.points[i] = (m2Vec2){off.x + p.x, off.y + p.y};
    }
    m2DistanceResult d = m2ShapeDistance(&proxyA, &proxyB);
    m2Vec2 vA = world->bodies.linearVelocities[bodyA];
    m2Vec2 vB = world->bodies.linearVelocities[bodyB];
    float closing = (vA.x - vB.x) * d.normal.x + (vA.y - vB.y) * d.normal.y;
    return d.distance - proxyA.radius - proxyB.radius - dt * m2MaxF(closing, 0.0f);
}

// Whether a pair goes before another. Of equal ranks the higher key goes.
M2_NODISCARD static bool IsBehind(uint32_t rank, uint64_t key, uint32_t ofRank, uint64_t ofKey)
{
    return rank > ofRank || (rank == ofRank && key > ofKey);
}

void m2StartShape(m2PairChoice* choice)
{
    const m2Contacts* c = &choice->world->contacts;
    choice->isLate =
        choice->count == c->pairCapacity && choice->dropped > (int64_t)MOST_LOOKS * c->pairCapacity;
    if (choice->isLate)
    {
        choice->topRank = c->pairRanks[0];
        choice->topKey = c->pairKeys[0];
    }
}

static uint32_t RankOf(const m2PairChoice* choice, uint64_t key)
{
    const m2World* world = choice->world;
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    const uint8_t* types = world->bodies.types;
    bool isSensor = world->shapes.shapeSensor[a] != 0 || world->shapes.shapeSensor[b] != 0;
    bool isHeld = !isSensor && (types[world->shapes.shapeBody[a]] != (uint8_t)m2_dynamicBody ||
                                types[world->shapes.shapeBody[b]] != (uint8_t)m2_dynamicBody);
    if (Touched(world, key))
    {
        return isHeld ? RANK_HELD : RANK_TOUCHED;
    }
    uint32_t reaches = isHeld ? RANK_MEETS : RANK_REACHES;
    if (choice->isLate && IsBehind(reaches, key, choice->topRank, choice->topKey))
    {
        return reaches;
    }
    float gap = GapAhead(world, a, b, choice->dt);
    if (gap <= M2_SPECULATIVE_DISTANCE)
    {
        return reaches;
    }
    return RANK_NEAR + (uint32_t)(m2MinF(m2MaxF(gap, 0.0f), GAP_MOST) * GAP_STEPS);
}

// Whether the pair at one place goes before the one at another.
M2_NODISCARD static bool GoesFirst(const m2Contacts* c, int32_t a, int32_t b)
{
    return IsBehind(c->pairRanks[a], c->pairKeys[a], c->pairRanks[b], c->pairKeys[b]);
}

static void SiftDown(m2Contacts* c, int32_t count, int32_t slot)
{
    for (;;)
    {
        int32_t left = 2 * slot + 1;
        int32_t right = left + 1;
        int32_t high = left < count && GoesFirst(c, left, slot) ? left : slot;
        high = right < count && GoesFirst(c, right, high) ? right : high;
        if (high == slot)
        {
            return;
        }
        uint64_t key = c->pairKeys[slot];
        uint32_t rank = c->pairRanks[slot];
        c->pairKeys[slot] = c->pairKeys[high];
        c->pairRanks[slot] = c->pairRanks[high];
        c->pairKeys[high] = key;
        c->pairRanks[high] = rank;
        slot = high;
    }
}

// The gap that a rank tells of, at most the true one.
static float GapOfRank(uint32_t rank)
{
    return rank > RANK_NEAR ? (float)(rank - RANK_NEAR) / GAP_STEPS : 0.0f;
}

// How far a shape's farthest point lies from its body's center of mass.
static float Extent(const m2World* world, int32_t shape)
{
    m2Vec2 center = world->bodies.localCenters[world->shapes.shapeBody[shape]];
    m2DistanceProxy proxy = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    float square = 0.0f;
    for (int32_t i = 0; i < proxy.count; ++i)
    {
        m2Vec2 d = {proxy.points[i].x - center.x, proxy.points[i].y - center.y};
        square = m2MaxF(square, d.x * d.x + d.y * d.y);
    }
    return sqrtf(square) + proxy.radius;
}

M2_NODISCARD static bool Stands(const m2World* world, int32_t shape)
{
    return world->bodies.types[world->shapes.shapeBody[shape]] == (uint8_t)m2_staticBody;
}

// Lets a shape rest for a way, if it does not rest for less already.
static void LetRest(m2World* world, int32_t shape, float way)
{
    float* rest = &world->contacts.rests[shape];
    *rest = *rest == 0.0f || way < *rest ? way : *rest;
}

// How far a shape goes in the step as its body moves now.
static float WayAhead(const m2PairChoice* choice, int32_t shape)
{
    const m2World* world = choice->world;
    int32_t body = world->shapes.shapeBody[shape];
    m2Vec2 v = world->bodies.linearVelocities[body];
    float turning = m2AbsF(world->bodies.angularVelocities[body]) * Extent(world, shape);
    return choice->dt * (sqrtf(v.x * v.x + v.y * v.y) + turning);
}

// Lets the shapes of a dropped pair rest until together they may have come within a
// contact's reach: each may go half the way, or the whole against one that stands. Where
// they may be there already, one of them looks for the other in the next step.
static void Drop(m2PairChoice* choice, uint64_t key, uint32_t rank)
{
    m2World* world = choice->world;
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    bool standsA = Stands(world, a);
    bool standsB = Stands(world, b);
    choice->dropped += 1;
    float way = GapOfRank(rank) - M2_SPECULATIVE_DISTANCE;
    way *= standsA || standsB ? 1.0f : 0.5f;
    if (way <= LEAST_REST || (!standsA && way <= WayAhead(choice, a)) ||
        (!standsB && way <= WayAhead(choice, b)))
    {
        LetRest(world, standsA ? b : a, -1.0f);
        return;
    }
    if (!standsA)
    {
        LetRest(world, a, way);
    }
    if (!standsB)
    {
        LetRest(world, b, way);
    }
}

bool m2MustLook(const m2World* world)
{
    const float* rests = world->contacts.rests;
    const uint8_t* alive = world->shapes.shapeAlive;
    int32_t due = 0;
    for (int32_t s = 0; s < world->shapes.maxShapeIndex; ++s)
    {
        due |= (int32_t)(rests[s] < 0.0f) & (int32_t)(alive[s] != 0);
    }
    return due != 0;
}

void m2EndRests(m2World* world, int32_t body)
{
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (world->contacts.rests[s] > 0.0f)
        {
            world->contacts.rests[s] = -1.0f;
        }
    }
}

void m2SpendRests(m2World* world)
{
    float* rests = world->contacts.rests;
    for (int32_t s = 0; s < world->shapes.maxShapeIndex; ++s)
    {
        if (!(rests[s] > 0.0f) || world->shapes.shapeAlive[s] == 0)
        {
            continue;
        }
        int32_t body = world->shapes.shapeBody[s];
        if (world->bodies.asleep[body] != 0)
        {
            continue; // it has not moved, and the solver holds nothing of it
        }
        const m2BodyState* state = &world->solver.bodyStates[body];
        m2Vec2 turn = {state->dq.c - 1.0f, state->dq.s};
        float way = sqrtf(state->dp.x * state->dp.x + state->dp.y * state->dp.y) +
                    sqrtf(turn.x * turn.x + turn.y * turn.y) * Extent(world, s);
        rests[s] -= way;
        rests[s] = rests[s] > way ? rests[s] : -1.0f; // it may go as far before the next look
    }
}

void m2OfferPair(m2PairChoice* choice, uint64_t key)
{
    m2World* world = choice->world;
    m2Contacts* c = &world->contacts;
    uint32_t rank = RankOf(choice, key);
    if (choice->count < c->pairCapacity)
    {
        c->pairKeys[choice->count] = key;
        c->pairRanks[choice->count] = rank;
        choice->count += 1;
        for (int32_t i = c->pairCapacity / 2 - 1; i >= 0 && choice->count == c->pairCapacity; --i)
        {
            SiftDown(c, choice->count, i);
        }
        return;
    }
    if (IsBehind(rank, key, c->pairRanks[0], c->pairKeys[0]))
    {
        Drop(choice, key, rank);
        return;
    }
    Drop(choice, c->pairKeys[0], c->pairRanks[0]);
    c->pairKeys[0] = key;
    c->pairRanks[0] = rank;
    SiftDown(c, choice->count, 0);
}

bool m2ChoiceHurts(const m2PairChoice* choice)
{
    return choice->dropped > 0 && choice->world->contacts.pairRanks[0] < RANK_NEAR;
}
