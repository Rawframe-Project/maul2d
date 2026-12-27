// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box2D)
//
// Kept contacts in lanes: the arithmetic of m2ContactGoesOn in its order,
// none of it fused, for contacts far within its limits.
//
// Follows the contact recycling in Box2D v3.2's physics_world.c, as
// kept_contact.c does.
// Theirs: the measure of how far the shapes have moved, and the new
// separation.
// Ours: the lanes, and the bound that spares the exact measure.
// Their license is in LICENSES/MIT-box2d.txt.

#include "kept_lanes.h"

#include "kept_contact.h"
#include "simd.h"
#include "solver_base.h"

#include "maul2d/base.h"

typedef struct Vec
{
    m2f8 x;
    m2f8 y;
} Vec;

// What a group is measured by, a row of four floats a lane.
typedef struct Sources
{
    const float* anchors0[M2_KEPT_LANES];  // the first point's, A's and B's
    const float* anchors1[M2_KEPT_LANES];  // the second point's
    const float* rotations[M2_KEPT_LANES]; // at the last full test, A's and B's
    const float* now[M2_KEPT_LANES];       // the rotations now
    const float* ways[M2_KEPT_LANES];      // from A's origin to B's, the separations kept
    const float* shapes[M2_KEPT_LANES];    // the manifold's normal, the reach of A and of B
    float copies[3][M2_KEPT_LANES][4];
} Sources;

static void ReadLane(const m2World* world, const m2Manifold* manifold, const m2KeptContact* kept,
                     int32_t shapeA, int32_t shapeB, Sources* from, int32_t lane)
{
    const m2Transform* a = &world->bodies.transforms[world->shapes.shapeBody[shapeA]];
    const m2Transform* b = &world->bodies.transforms[world->shapes.shapeBody[shapeB]];
    float* now = from->copies[0][lane];
    now[0] = a->q.c;
    now[1] = a->q.s;
    now[2] = b->q.c;
    now[3] = b->q.s;
    float* way = from->copies[1][lane];
    way[0] = (float)(b->p.x - a->p.x);
    way[1] = (float)(b->p.y - a->p.y);
    way[2] = kept->separations[0];
    way[3] = kept->separations[1];
    float* shape = from->copies[2][lane];
    shape[0] = manifold->normal.x;
    shape[1] = manifold->normal.y;
    shape[2] = world->shapes.sweepSizes[shapeA].reach;
    shape[3] = world->shapes.sweepSizes[shapeB].reach;
    from->anchors0[lane] = &manifold->points[0].anchorA.x;
    from->anchors1[lane] = &manifold->points[1].anchorA.x;
    from->rotations[lane] = &kept->rotationA.c;
    from->now[lane] = now;
    from->ways[lane] = way;
    from->shapes[lane] = shape;
}

static m2f8 Abs(m2f8 x)
{
    return m2F8Max(x, m2F8Neg(x));
}

// v turned by the rotation (c, s).
static Vec Rotate(m2f8 c, m2f8 s, m2f8 x, m2f8 y)
{
    return (Vec){m2F8Sub(m2F8Mul(c, x), m2F8Mul(s, y)), m2F8Add(m2F8Mul(s, x), m2F8Mul(c, y))};
}

// The rotation from one to another, its cosine in x and its sine in y.
static Vec Between(m2f8 fromC, m2f8 fromS, m2f8 toC, m2f8 toS)
{
    return (Vec){m2F8Add(m2F8Mul(fromC, toC), m2F8Mul(fromS, toS)),
                 m2F8Sub(m2F8Mul(fromC, toS), m2F8Mul(fromS, toC))};
}

// How far a point's two anchors lie apart now.
static Vec Apart(const m2f8 now[4], const m2f8 way[4], const m2f8 anchors[4])
{
    Vec a = Rotate(now[0], now[1], anchors[0], anchors[1]);
    Vec b = Rotate(now[2], now[3], anchors[2], anchors[3]);
    return (Vec){m2F8Sub(m2F8Add(way[0], b.x), a.x), m2F8Sub(m2F8Add(way[1], b.y), a.y)};
}

static m2f8 TurnedLittle(Vec turn)
{
    return m2F8And(m2F8GT(turn.x, m2F8Zero()), m2F8LT(Abs(turn.y), m2F8Set1(M2_KEEP_TURN)));
}

static m2f8 Middle(m2f8 a, m2f8 b)
{
    return m2F8Mul(m2F8Set1(0.5f), m2F8Add(a, b));
}

// Whether for sure no corner of one of the shapes has moved
// M2_KEEP_DISTANCE against the other. None lies further from the middle
// between the points than that middle and the shape's reach lie from its
// body's origin. The margin covers the rounding. False when the shape is
// not measured yet.
static m2f8 MovedLittle(m2f8 size, Vec middle, Vec moved, Vec twist)
{
    m2f8 zero = m2F8Zero();
    m2f8 reach = m2F8Add(size, m2F8Add(Abs(middle.x), Abs(middle.y)));
    m2f8 room = m2F8Sub(m2F8Set1(0.99f * M2_KEEP_DISTANCE), m2F8Mul(reach, Abs(twist.y)));
    m2f8 far2 = m2F8Add(m2F8Mul(moved.x, moved.x), m2F8Mul(moved.y, moved.y));
    m2f8 within = m2F8And(m2F8GT(room, zero), m2F8LT(far2, m2F8Mul(room, room)));
    return m2F8And(m2F8GT(size, zero), within);
}

// The separations of both points now, and 1 in the lanes that go on.
static void Measure(const Sources* from, float separations[2][M2_KEPT_LANES],
                    float goesOn[M2_KEPT_LANES])
{
    m2f8 first[4];
    m2f8 second[4];
    m2f8 then[4];
    m2f8 now[4];
    m2f8 way[4];
    m2f8 shape[4];
    m2F8LoadRows4(from->anchors0, first);
    m2F8LoadRows4(from->anchors1, second);
    m2F8LoadRows4(from->rotations, then);
    m2F8LoadRows4(from->now, now);
    m2F8LoadRows4(from->ways, way);
    m2F8LoadRows4(from->shapes, shape);
    Vec turnA = Between(then[0], then[1], now[0], now[1]);
    Vec turnB = Between(then[2], then[3], now[2], now[3]);
    Vec apart0 = Apart(now, way, first);
    Vec apart1 = Apart(now, way, second);
    Vec moved = {Middle(apart0.x, apart1.x), Middle(apart0.y, apart1.y)};
    Vec twist = Between(turnA.x, turnA.y, turnB.x, turnB.y);
    Vec middleA = {Middle(first[0], second[0]), Middle(first[1], second[1])};
    Vec middleB = {Middle(first[2], second[2]), Middle(first[3], second[3])};
    m2f8 littleA = MovedLittle(shape[2], middleA, moved, twist);
    m2f8 littleB = MovedLittle(shape[3], middleB, moved, twist);

    Vec n = Rotate(then[0], then[1], shape[0], shape[1]);
    m2f8 s0 = m2F8Add(way[2], m2F8Add(m2F8Mul(apart0.x, n.x), m2F8Mul(apart0.y, n.y)));
    m2f8 s1 = m2F8Add(way[3], m2F8Add(m2F8Mul(apart1.x, n.x), m2F8Mul(apart1.y, n.y)));
    m2F8Store(separations[0], s0);
    m2F8Store(separations[1], s1);

    m2f8 one = m2F8Set1(1.0f);
    m2f8 none = m2F8Zero();
    m2f8 margin = m2F8Set1(M2_SPECULATIVE_DISTANCE);
    m2f8 little = m2F8Max(m2F8Select(littleA, one, none), m2F8Select(littleB, one, none));
    m2f8 turned = m2F8And(TurnedLittle(turnA), TurnedLittle(turnB));
    m2f8 close = m2F8And(m2F8LT(s0, margin), m2F8LT(s1, margin));
    m2F8Store(goesOn, m2F8Select(m2F8And(turned, close), little, none));
}

M2_NODISCARD static bool Asleep(const m2World* world, int32_t shape)
{
    return world->bodies.asleep[world->shapes.shapeBody[shape]] != 0;
}

#ifndef NDEBUG
// Whether the two manifolds, copies of one, still are alike in what
// m2ContactGoesOn writes.
M2_NODISCARD static bool SameSeparations(const m2Manifold* a, const m2Manifold* b)
{
    bool same = true;
    for (int32_t k = 0; k < 2; ++k)
    {
        const m2ManifoldPoint* p = &a->points[k];
        const m2ManifoldPoint* q = &b->points[k];
        same = same && p->separation == q->separation && p->flags == q->flags;
    }
    return same;
}
#endif

void m2KeptGroupGoesOn(m2World* world, const m2KeptGroup* group, bool done[M2_KEPT_LANES])
{
    Sources from;
    for (int32_t lane = 0; lane < M2_KEPT_LANES; ++lane)
    {
        // The lanes past the group's end repeat its first pair.
        int32_t k = lane < group->count ? lane : 0;
        uint64_t key = world->contacts.pairKeys[group->pairs[k]];
        ReadLane(world, &world->contacts.manifoldScratch[group->old[k]],
                 &world->contacts.keptScratch[group->old[k]], (int32_t)(key >> 32),
                 (int32_t)(key & 0xFFFFFFFFu), &from, lane);
    }
    float separations[2][M2_KEPT_LANES];
    float goesOn[M2_KEPT_LANES];
    Measure(&from, separations, goesOn);
    for (int32_t lane = 0; lane < group->count; ++lane)
    {
        int32_t pair = group->pairs[lane];
        uint64_t key = world->contacts.pairKeys[pair];
        int32_t shapeA = (int32_t)(key >> 32);
        int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
        done[lane] = goesOn[lane] != 0.0f && !Asleep(world, shapeA) && !Asleep(world, shapeB);
        if (!done[lane])
        {
            continue;
        }
        m2Manifold* manifold = &world->contacts.manifolds[pair];
        *manifold = world->contacts.manifoldScratch[group->old[lane]];
        world->contacts.keptContacts[pair] = world->contacts.keptScratch[group->old[lane]];
#ifndef NDEBUG
        m2Manifold alone = *manifold;
        M2_ASSERT(m2ContactGoesOn(world, shapeA, shapeB, &world->contacts.keptContacts[pair],
                                  &alone) == m2_keepContact);
#endif
        for (int32_t k = 0; k < 2; ++k)
        {
            manifold->points[k].separation = separations[k][lane];
            manifold->points[k].flags |= 1; // persisted
        }
        m2MarkUnchanged(world, pair, shapeA, shapeB);
#ifndef NDEBUG
        M2_ASSERT(SameSeparations(manifold, &alone));
#endif
    }
}
