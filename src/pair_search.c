// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The candidate pairs of the shapes that moved: which pairs may form, and
// the search for them. The trees are walked against each other, so shapes
// that moved near each other share the way down, where a query for each
// starts at the root again. Only branches with a moved leaf are entered.
//
// The method is in Ericson's Real-Time Collision Detection, 6.3: two nodes
// whose boxes meet are opened, down to the leaves. That marks above the
// moved leaves let the walk skip the rest is an idea of Box2D v3.2.

#include "pair_search.h"

#include "dynamic_tree.h"
#include "joint_edges.h"
#include "pair_rank.h"
#include "parallel.h"
#include "proxies.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <string.h>

static uint64_t PairKey(int32_t a, int32_t b)
{
    uint64_t lo = (uint64_t)(a < b ? a : b);
    uint64_t hi = (uint64_t)(a < b ? b : a);
    return (lo << 32) | hi;
}

m2PairSide m2ShapePairSide(const m2World* world, int32_t shapeIndex)
{
    m2PairSide side = {world->shapes.shapeCategory[shapeIndex],
                       world->shapes.shapeMask[shapeIndex],
                       world->shapes.shapeGroup[shapeIndex],
                       world->shapes.shapeGeometry[shapeIndex].type,
                       world->shapes.shapeSensor[shapeIndex] != 0,
                       world->bodies.types[world->shapes.shapeBody[shapeIndex]]};
    return side;
}

// Two shapes on static bodies never pair, a sensor among them or not: a
// static mover queries only the dynamic tree. Two non-dynamic shapes pair
// only through a sensor, and two sensors never detect each other. Two
// shapes without area, a segment or a chain segment against another, never
// hold each other: two lines have no inside to push each other out of, so a
// body that meets one faster than the contact margin per step passes
// through it. A sensor among them still pairs. Then the filters: one group
// decides alone, a negative one keeping the two apart and a positive one
// pairing them; otherwise each shape's category must be in the other's
// mask.
bool m2SidesMayPair(const m2PairSide* a, const m2PairSide* b)
{
    if ((a->sensor && b->sensor) ||
        (a->bodyType == (uint8_t)m2_staticBody && b->bodyType == (uint8_t)m2_staticBody))
    {
        return false;
    }
    bool dynamic = a->bodyType == (uint8_t)m2_dynamicBody || b->bodyType == (uint8_t)m2_dynamicBody;
    bool lineA = a->type == (int32_t)m2_segmentShape || a->type == (int32_t)m2_chainSegmentShape;
    bool lineB = b->type == (int32_t)m2_segmentShape || b->type == (int32_t)m2_chainSegmentShape;
    if (!a->sensor && !b->sensor && (!dynamic || (lineA && lineB)))
    {
        return false;
    }
    if (a->group != 0 && a->group == b->group)
    {
        return a->group > 0;
    }
    return (a->category & b->mask) != 0 && (b->category & a->mask) != 0;
}

// Which trees a moved shape queries: dynamic and kinematic movers sweep
// every tree, static movers (teleports) only the dynamic one.
M2_NODISCARD static bool MoverSeesTree(const m2World* world, int32_t shapeIndex, int32_t tree)
{
    return world->bodies.types[world->shapes.shapeBody[shapeIndex]] != (uint8_t)m2_staticBody ||
           tree == (int32_t)m2_dynamicBody;
}

// Where a moving shape looks for pairs: its fat box and the trees it
// queries. Dynamic and kinematic movers sweep every tree: a kinematic
// character walking through a static trigger zone is the most ordinary
// sensor story there is. Static movers only exist via teleport and keep
// the narrow scan.
typedef struct MoverQuery
{
    m2Aabb fat;
    m2PairSide side;
    int32_t firstTree;
    int32_t lastTree;
} MoverQuery;

// False when the moved shape is gone or has no proxy to look from.
M2_NODISCARD static bool BeginMover(const m2World* world, int32_t shapeIndex, MoverQuery* q)
{
    if (world->shapes.shapeAlive[shapeIndex] == 0 ||
        world->broadphase.proxyIds[shapeIndex] == M2_NULL_NODE)
    {
        return false;
    }
    int32_t treeIndex = m2ShapeTreeIndex(world, shapeIndex);
    q->fat = world->broadphase.treeNodes[treeIndex][world->broadphase.proxyIds[shapeIndex]].aabb;
    q->side = m2ShapePairSide(world, shapeIndex);
    bool sweeps = q->side.bodyType != (uint8_t)m2_staticBody;
    q->firstTree = sweeps ? 0 : m2_dynamicBody;
    q->lastTree = sweeps ? M2_TREE_COUNT - 1 : m2_dynamicBody;
    return true;
}

// Whether a moving shape records its pair with a shape found in its fat
// box.
M2_NODISCARD static bool RecordsPair(const m2World* world, int32_t shapeIndex,
                                     const m2PairSide* moverSide, int32_t other)
{
    if (other == shapeIndex || world->shapes.shapeAlive[other] == 0)
    {
        return false;
    }
    if (world->broadphase.inMoved[other] != 0 && other < shapeIndex &&
        MoverSeesTree(world, other, m2ShapeTreeIndex(world, shapeIndex)))
    {
        return false; // both moved and both see each other: the lower slot recorded it
    }
    if (world->shapes.shapeBody[other] == world->shapes.shapeBody[shapeIndex])
    {
        return false; // same-body shapes never pair
    }
    m2PairSide otherSide = m2ShapePairSide(world, other);
    if (!m2SidesMayPair(moverSide, &otherSide))
    {
        return false; // their kinds or their filters keep them apart
    }
    // Connected without enableConnectedCollision: no pair.
    return !m2JointsForbidPair(world, world->shapes.shapeBody[shapeIndex],
                               world->shapes.shapeBody[other]);
}

typedef void TakePair(uint64_t key, void* context);

// Hands over the pairs that a moved shape records, a query for each tree.
static void SearchShape(const m2World* world, int32_t shape, TakePair* take, void* context)
{
    MoverQuery q;
    if (!BeginMover(world, shape, &q))
    {
        return;
    }
    for (int32_t t = q.firstTree; t <= q.lastTree; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         q.fat);
        int32_t other;
        while (m2TreeNextQuery(&cursor, &other))
        {
            if (RecordsPair(world, shape, &q.side, other))
            {
                take(PairKey(shape, other), context);
            }
        }
    }
}

// Below this many moved shapes the walk stays on the calling thread: handing
// it out costs more than it takes.
#define M2_PARALLEL_MOVERS 128
// Candidates a thread gathers before it claims room for them.
#define M2_PAIR_STAGING 64
// The most meetings the walk is parted into for the threads, and the most
// openings spent on that.
#define M2_WALK_PARTS   64
#define M2_PART_ROUNDS  128
#define M2_OPENED_COUNT 4

// Two nodes whose leaves are to be paired with each other. A node of a tree
// that meets itself holds every pair among its own leaves.
typedef struct Meeting
{
    int32_t a;
    int32_t b;
} Meeting;

// Two trees that meet, or one that meets itself.
typedef struct TreesMet
{
    const m2TreeNode* nodesA;
    const m2TreeNode* nodesB;
    const uint8_t* marksA;
    const uint8_t* marksB;
    int32_t treeA;
    int32_t treeB;
} TreesMet;

// A part of the walk: a meeting and whose nodes they are.
typedef struct Part
{
    int32_t treeA;
    int32_t treeB;
    Meeting meeting;
} Part;

typedef struct PairWalk
{
    m2World* world;
    Part parts[M2_WALK_PARTS];
    int32_t partCount;
    volatile long nextPart; // parts claimed
    volatile long found;    // pairScratch slots claimed, past capacity once full
} PairWalk;

// One thread's candidates that have no room in pairScratch yet.
typedef struct Staging
{
    PairWalk* walk;
    int32_t count;
    bool full; // the table is: nothing more is looked for
    uint64_t keys[M2_PAIR_STAGING];
} Staging;

static void Flush(Staging* staged)
{
    if (staged->count == 0)
    {
        return;
    }
    const m2World* world = staged->walk->world;
    int32_t at = m2ClaimSlots(&staged->walk->found, staged->count, world->contacts.pairCapacity);
    if (at >= 0)
    {
        memcpy(world->contacts.pairScratch + at, staged->keys,
               (size_t)staged->count * sizeof(uint64_t));
    }
    staged->full = at < 0;
    staged->count = 0;
}

// Stages the pair of two leaves whose boxes meet when the first one moved
// and records it.
static void StageFor(Staging* staged, int32_t mover, int32_t other, int32_t otherTree)
{
    const m2World* world = staged->walk->world;
    if (world->broadphase.inMoved[mover] == 0 || !MoverSeesTree(world, mover, otherTree))
    {
        return;
    }
    m2PairSide side = m2ShapePairSide(world, mover);
    if (!RecordsPair(world, mover, &side, other))
    {
        return;
    }
    staged->keys[staged->count] = PairKey(mover, other);
    staged->count += 1;
    if (staged->count == M2_PAIR_STAGING)
    {
        Flush(staged);
    }
}

static TreesMet MeetTrees(const m2World* world, int32_t treeA, int32_t treeB)
{
    return (TreesMet){world->broadphase.treeNodes[treeA],
                      world->broadphase.treeNodes[treeB],
                      world->broadphase.movedNodes[treeA],
                      world->broadphase.movedNodes[treeB],
                      treeA,
                      treeB};
}

// Writes a meeting and returns 1 when it can hold a candidate, else 0: a
// leaf under one of the two moved, and their boxes meet. Every bound is
// compared, so that nothing branches.
static inline int32_t Place(const TreesMet* met, int32_t nodeA, int32_t nodeB, Meeting* out)
{
    const m2Aabb* a = &met->nodesA[nodeA].aabb;
    const m2Aabb* b = &met->nodesB[nodeB].aabb;
    int32_t moved = met->marksA[nodeA] | met->marksB[nodeB];
    int32_t x = (int32_t)(a->lowerBound.x <= b->upperBound.x) &
                (int32_t)(b->lowerBound.x <= a->upperBound.x);
    int32_t y = (int32_t)(a->lowerBound.y <= b->upperBound.y) &
                (int32_t)(b->lowerBound.y <= a->upperBound.y);
    out->a = nodeA;
    out->b = nodeB;
    return moved & x & y;
}

// The same for a node that is to meet itself: a leaf has no pair within.
static int32_t PlaceWithin(const TreesMet* met, int32_t node, Meeting* out)
{
    out->a = node;
    out->b = node;
    return met->marksA[node] != 0 && met->nodesA[node].height > 0 ? 1 : 0;
}

// Levels of nodes under the two: 0 for two leaves.
static int32_t LevelsUnder(const TreesMet* met, Meeting m)
{
    return met->nodesA[m.a].height + met->nodesB[m.b].height;
}

// Writes the meetings one step down that can hold a candidate, and returns
// how many. A node that meets itself holds the pairs within each child and
// those between the two; of two nodes both are opened, or the one that is
// no leaf.
static int32_t Open(const TreesMet* met, Meeting m, Meeting out[M2_OPENED_COUNT])
{
    const m2TreeNode* a = met->nodesA + m.a;
    const m2TreeNode* b = met->nodesB + m.b;
    M2_ASSERT(a->height + b->height > 0);
    int32_t count = 0;
    if (a == b)
    {
        count += PlaceWithin(met, a->child1, out + count);
        count += PlaceWithin(met, a->child2, out + count);
        return count + Place(met, a->child1, a->child2, out + count);
    }
    if (a->height > 0 && b->height > 0)
    {
        count += Place(met, a->child1, b->child1, out + count);
        count += Place(met, a->child2, b->child1, out + count);
        count += Place(met, a->child1, b->child2, out + count);
        return count + Place(met, a->child2, b->child2, out + count);
    }
    if (a->height > 0)
    {
        count += Place(met, a->child1, m.b, out + count);
        return count + Place(met, a->child2, m.b, out + count);
    }
    count += Place(met, m.a, b->child1, out + count);
    return count + Place(met, m.a, b->child2, out + count);
}

// Stages the candidates of a part. An opening leaves at most three others
// waiting, once for each level of the higher tree, and no tree has 64.
static void WalkPart(Staging* staged, const Part* part)
{
    TreesMet met = MeetTrees(staged->walk->world, part->treeA, part->treeB);
    Meeting waiting[M2_TREE_STACK_CAPACITY + M2_OPENED_COUNT];
    int32_t count = 1;
    waiting[0] = part->meeting;
    while (count > 0 && !staged->full)
    {
        count -= 1;
        Meeting m = waiting[count];
        if (LevelsUnder(&met, m) > 0)
        {
            M2_ASSERT(count <= M2_TREE_STACK_CAPACITY);
            count += Open(&met, m, waiting + count);
            continue;
        }
        int32_t a = met.nodesA[m.a].userData;
        int32_t b = met.nodesB[m.b].userData;
        StageFor(staged, a, b, met.treeB);
        StageFor(staged, b, a, met.treeA);
    }
}

// Walks parts until none is left. A host may hand out a range in a few large
// pieces, and the parts weigh unlike each other, so each thread claims the
// next one whatever its own range is.
static void WalkParts(int32_t begin, int32_t end, void* context)
{
    (void)begin;
    (void)end;
    PairWalk* walk = (PairWalk*)context;
    Staging staged;
    staged.walk = walk;
    staged.count = 0;
    staged.full = false;
    int32_t i = m2ClaimSlots(&walk->nextPart, 1, walk->partCount);
    while (i >= 0)
    {
        WalkPart(&staged, &walk->parts[i]);
        i = m2ClaimSlots(&walk->nextPart, 1, walk->partCount);
    }
    Flush(&staged);
}

// Marks each moved shape's leaf and the nodes above it.
static void MarkMoved(m2World* world)
{
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        int32_t shape = world->broadphase.moved[m];
        if (world->shapes.shapeAlive[shape] == 0)
        {
            continue;
        }
        int32_t tree = m2ShapeTreeIndex(world, shape);
        uint8_t* marks = world->broadphase.movedNodes[tree];
        int32_t node = world->broadphase.proxyIds[shape];
        while (node != M2_NULL_NODE && marks[node] == 0)
        {
            marks[node] = 1;
            node = world->broadphase.treeNodes[tree][node].parent;
        }
    }
}

// Clears every tree with a mark whole: quicker than going up from each moved
// leaf again.
static void ClearMarks(m2World* world)
{
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        const m2DynamicTree* tree = &world->broadphase.trees[t];
        if (tree->root != M2_NULL_NODE && world->broadphase.movedNodes[t][tree->root] != 0)
        {
            memset(world->broadphase.movedNodes[t], 0, (size_t)tree->nodesUsed);
        }
    }
}

// The walk's first parts: each tree with itself, but for the static one,
// whose shapes never look for each other, and with each other tree.
static void MeetRoots(PairWalk* walk)
{
    const m2DynamicTree* trees = walk->world->broadphase.trees;
    for (int32_t a = 0; a < M2_TREE_COUNT; ++a)
    {
        for (int32_t b = a; b < M2_TREE_COUNT; ++b)
        {
            bool still = a == b && a == (int32_t)m2_staticBody;
            if (still || trees[a].root == M2_NULL_NODE || trees[b].root == M2_NULL_NODE)
            {
                continue;
            }
            TreesMet met = MeetTrees(walk->world, a, b);
            Part* part = &walk->parts[walk->partCount];
            part->treeA = a;
            part->treeB = b;
            walk->partCount += a == b ? PlaceWithin(&met, trees[a].root, &part->meeting)
                                      : Place(&met, trees[a].root, trees[b].root, &part->meeting);
        }
    }
}

// Opens the part with the most levels under it again and again, the lower
// one of equals, so that no thread is left with most of the work: two leaves
// or a small tree stay whole while a large one is opened further.
static void SplitParts(PairWalk* walk)
{
    int32_t levels[M2_WALK_PARTS];
    for (int32_t i = 0; i < walk->partCount; ++i)
    {
        TreesMet met = MeetTrees(walk->world, walk->parts[i].treeA, walk->parts[i].treeB);
        levels[i] = LevelsUnder(&met, walk->parts[i].meeting);
    }
    for (int32_t round = 0; round < M2_PART_ROUNDS && walk->partCount > 0 &&
                            walk->partCount + M2_OPENED_COUNT - 1 <= M2_WALK_PARTS;
         ++round)
    {
        int32_t at = 0;
        for (int32_t i = 1; i < walk->partCount; ++i)
        {
            at = levels[i] > levels[at] ? i : at;
        }
        if (levels[at] == 0)
        {
            return;
        }
        Part part = walk->parts[at];
        TreesMet met = MeetTrees(walk->world, part.treeA, part.treeB);
        Meeting opened[M2_OPENED_COUNT] = {0};
        int32_t count = Open(&met, part.meeting, opened);
        walk->partCount -= 1;
        walk->parts[at] = walk->parts[walk->partCount];
        levels[at] = levels[walk->partCount];
        for (int32_t i = 0; i < count; ++i)
        {
            walk->parts[walk->partCount] = (Part){part.treeA, part.treeB, opened[i]};
            levels[walk->partCount] = LevelsUnder(&met, opened[i]);
            walk->partCount += 1;
        }
    }
}

// Returns how many candidates it found, or more than the table holds when
// they do not fit.
static long WalkTrees(m2World* world)
{
    PairWalk walk;
    walk.world = world;
    walk.partCount = 0;
    walk.nextPart = 0;
    walk.found = 0;
    MeetRoots(&walk);
    if (world->broadphase.movedCount < M2_PARALLEL_MOVERS || world->enqueueTask == NULL)
    {
        WalkParts(0, walk.partCount, &walk);
        return walk.found;
    }
    SplitParts(&walk);
    m2RunParallel(world, WalkParts, &walk, walk.partCount, 1);
    return walk.found;
}

#ifndef NDEBUG
// The sum of scrambled keys.
typedef struct Scrambled
{
    uint64_t sum;
    int64_t count;
} Scrambled;

static void Scramble(uint64_t key, void* context)
{
    Scrambled* to = (Scrambled*)context;
    uint64_t a = key * 0x9E3779B97F4A7C15u;
    to->sum += a ^ (a >> 32);
    to->count += 1;
}

// Whether the walk's candidates are those a query for each shape finds.
// Neither list holds a pair twice, so two lists of one length that differ
// have equal sums of scrambled keys only by a rare chance.
M2_NODISCARD static bool LikeSearch(const m2World* world, int32_t count)
{
    Scrambled walked = {0};
    Scrambled searched = {0};
    for (int32_t i = 0; i < count; ++i)
    {
        Scramble(world->contacts.pairScratch[i], &walked);
    }
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        SearchShape(world, world->broadphase.moved[m], Scramble, &searched);
    }
    return searched.count == walked.count && searched.sum == walked.sum;
}
#endif

bool m2CollectCandidates(m2World* world, int32_t* count)
{
    MarkMoved(world);
    long found = WalkTrees(world);
    ClearMarks(world);
    if (found > (long)world->contacts.pairCapacity)
    {
        return false;
    }
#ifndef NDEBUG
    M2_ASSERT(LikeSearch(world, (int32_t)found));
#endif
    *count = (int32_t)found;
    return true;
}

static void Offer(uint64_t key, void* context)
{
    m2OfferPair((m2PairChoice*)context, key);
}

void m2OfferCandidates(m2PairChoice* choice)
{
    const m2World* world = choice->world;
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        m2StartShape(choice);
        SearchShape(world, world->broadphase.moved[m], Offer, choice);
    }
}

// Of the dropped pairs so many times as many as the table holds are looked for in a step.
#define LOOKS_A_STEP 8

enum
{
    LOOK_NO = 0,
    LOOK_DONE = 1, // its dropped pairs were looked for in this step
    LOOK_DUE = 2,
};

void m2ListLost(m2World* world)
{
    m2Contacts* c = &world->contacts;
    for (int32_t s = 0; s < world->shapes.maxShapeIndex; ++s)
    {
        if (c->rests[s] < 0.0f && world->shapes.shapeAlive[s] != 0)
        {
            c->rests[s] = 0.0f;
            c->lookedFor[s] = LOOK_DUE;
            c->lookedCount += 1;
        }
    }
}

// Offers the pairs of a shape that the old list lacks. Those with a moved shape were found
// with it, and those with a shape looked for before with that one.
static int64_t OfferLostOf(m2PairChoice* choice, int32_t shape)
{
    m2World* world = choice->world;
    MoverQuery q;
    if (!BeginMover(world, shape, &q))
    {
        return 0;
    }
    m2StartShape(choice);
    int64_t met = 0;
    for (int32_t t = q.firstTree; t <= q.lastTree; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         q.fat);
        int32_t other;
        while (m2TreeNextQuery(&cursor, &other))
        {
            met += 1;
            if (world->broadphase.inMoved[other] == 0 &&
                world->contacts.lookedFor[other] != LOOK_DONE &&
                RecordsPair(world, shape, &q.side, other) &&
                !m2WasPair(world, PairKey(shape, other)))
            {
                m2OfferPair(choice, PairKey(shape, other));
            }
        }
    }
    return met;
}

void m2OfferLost(m2PairChoice* choice)
{
    m2World* world = choice->world;
    m2Contacts* c = &world->contacts;
    int32_t slots = world->shapes.maxShapeIndex;
    int64_t met = 0;
    // Each step starts elsewhere, at the golden ratio's multiples of the whole, which leave no
    // wide gap: where there are too many for a step every shape has its turn.
    uint32_t turn = (uint32_t)world->stepCount * 2654435769u;
    uint32_t first = (uint32_t)(((uint64_t)turn * (uint64_t)slots) >> 32);
    for (int32_t k = 0; k < (c->lookedCount > 0 ? slots : 0); ++k)
    {
        int32_t s = (int32_t)(((uint64_t)first + (uint64_t)k) % (uint64_t)slots);
        if (c->lookedFor[s] != LOOK_DUE)
        {
            continue;
        }
        if (met < (int64_t)LOOKS_A_STEP * c->pairCapacity)
        {
            met += OfferLostOf(choice, s);
            c->lookedFor[s] = LOOK_DONE;
        }
        else
        {
            c->lookedFor[s] = LOOK_NO;
            c->rests[s] = -1.0f;
        }
    }
}
