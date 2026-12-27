// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box2D)
//
// The candidate pairs of the shapes that moved: which pairs may form, and
// the search for them. The trees are walked against each other, so shapes
// that moved near each other share the way down, where a query for each
// starts at the root again. Only branches with a moved leaf are entered.
//
// Follows Box2D v3.2's broad_phase.c; the method is in Ericson's Real-Time
// Collision Detection, 6.3.2.
// Theirs: marking what lies above the moved leaves, and parting the walk of
// two trees at seeds found breadth first.
// Ours: the marks beside the tree, a tree with itself parted the same way,
// one box tested at a time, the pair rules, and the search shape by shape
// when the table is full.
// Their license is in LICENSES/MIT-box2d.txt.

#include "pair_search.h"

#include "dynamic_tree.h"
#include "joint_edges.h"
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

// The candidates of the moved set in moved order, a query for each shape,
// into keys up to the table's capacity; returns how many landed and counts
// the rest in dropped.
static int32_t SearchEach(const m2World* world, uint64_t* keys, int64_t* dropped)
{
    int32_t collected = 0;
    for (int32_t m = 0; m < world->broadphase.movedCount; ++m)
    {
        int32_t shapeIndex = world->broadphase.moved[m];
        MoverQuery q;
        if (!BeginMover(world, shapeIndex, &q))
        {
            continue;
        }
        for (int32_t t = q.firstTree; t <= q.lastTree; ++t)
        {
            m2TreeCursor cursor;
            m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                             q.fat);
            int32_t other;
            while (m2TreeNextQuery(&cursor, &other))
            {
                if (!RecordsPair(world, shapeIndex, &q.side, other))
                {
                    continue;
                }
                if (collected >= world->contacts.pairCapacity)
                {
                    *dropped += 1;
                    continue;
                }
                keys[collected] = PairKey(shapeIndex, other);
                collected += 1;
            }
        }
    }
    return collected;
}

// Below this many moved shapes the walk stays on the calling thread: handing
// it out costs more than it takes.
#define M2_PARALLEL_MOVERS 128
// Below this many moved shapes the walk stays on the calling thread: handing
// it out costs more than it takes.
#define M2_PARALLEL_MOVERS 128
// Candidates a range of the walk gathers before it claims room for them.
#define M2_PAIR_STAGING 64
// The most pairs of nodes that the walk is parted into, and the room to find
// them in.
#define M2_WALK_SEEDS 64
#define M2_SEED_QUEUE (4 * M2_WALK_SEEDS)
// Each tree with itself and with each other one.
#define M2_TREE_PAIRS (M2_TREE_COUNT * (M2_TREE_COUNT + 1) / 2)

typedef struct NodePair
{
    int32_t a;
    int32_t b;
} NodePair;

// Two trees whose nodes are walked against each other, or one with itself.
typedef struct WalkedTrees
{
    int32_t treeA;
    int32_t treeB;
    const m2TreeNode* nodesA;
    const m2TreeNode* nodesB;
    const uint8_t* marksA;
    const uint8_t* marksB;
} WalkedTrees;

// A part of the walk: everything under a pair of nodes.
typedef struct Seed
{
    int32_t trees; // which of the walk's
    NodePair pair;
} Seed;

typedef struct TreeWalk
{
    m2World* world;
    volatile long* cursor; // pairScratch slots claimed, past capacity once full
    const Seed* seeds;
    int32_t seedCount;
    volatile long* nextSeed; // seeds claimed
    WalkedTrees trees[M2_TREE_PAIRS];
} TreeWalk;

// One range's candidates.
typedef struct Staging
{
    const TreeWalk* walk;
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
    int32_t at = m2ClaimSlots(staged->walk->cursor, staged->count, world->contacts.pairCapacity);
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

// 1 when two boxes meet, else 0: m2Aabb_Overlaps with every bound compared,
// so that nothing branches.
static inline int32_t BoxesMeet(const m2Aabb* a, const m2Aabb* b)
{
    uint32_t x = (uint32_t)(a->lowerBound.x <= b->upperBound.x) &
                 (uint32_t)(b->lowerBound.x <= a->upperBound.x);
    uint32_t y = (uint32_t)(a->lowerBound.y <= b->upperBound.y) &
                 (uint32_t)(b->lowerBound.y <= a->upperBound.y);
    return (int32_t)(x & y);
}

M2_NODISCARD static bool IsLeafPair(const WalkedTrees* trees, NodePair pair)
{
    return trees->nodesA[pair.a].height == 0 && trees->nodesB[pair.b].height == 0;
}

// Whether a pair of nodes can hold a candidate: one of the two has a moved
// leaf, and their boxes meet.
static inline int32_t IsWorthwhile(const WalkedTrees* trees, int32_t a, int32_t b)
{
    return (int32_t)(trees->marksA[a] | trees->marksB[b]) &
           BoxesMeet(&trees->nodesA[a].aabb, &trees->nodesB[b].aabb);
}

// Writes a pair of nodes and returns 1 when it is worthwhile, else 0. The
// boxes are found by the indices in hand: read back from the pair just
// written, they would wait for the write.
static inline int32_t Place(const WalkedTrees* trees, int32_t a, int32_t b, NodePair* out)
{
    out->a = a;
    out->b = b;
    return IsWorthwhile(trees, a, b);
}

// A node of a tree with itself holds the pairs within each of its children
// and those between the two.
static int32_t ExpandWithin(const WalkedTrees* trees, int32_t node, NodePair out[4])
{
    int32_t child1 = trees->nodesA[node].child1;
    int32_t child2 = trees->nodesA[node].child2;
    int32_t count = 0;
    out[count] = (NodePair){child1, child1};
    count += trees->marksA[child1] != 0 && trees->nodesA[child1].height > 0 ? 1 : 0;
    out[count] = (NodePair){child2, child2};
    count += trees->marksA[child2] != 0 && trees->nodesA[child2].height > 0 ? 1 : 0;
    return count + Place(trees, child1, child2, out + count);
}

// Writes the worthwhile pairs among the children of a pair of nodes, a leaf
// standing for itself, to out, which has room for four. Returns how many.
static int32_t Expand(const WalkedTrees* trees, NodePair pair, NodePair out[4])
{
    if (pair.a == pair.b && trees->treeA == trees->treeB)
    {
        return ExpandWithin(trees, pair.a, out);
    }
    const m2TreeNode* a = trees->nodesA + pair.a;
    const m2TreeNode* b = trees->nodesB + pair.b;
    bool splitA = a->height > 0;
    bool splitB = b->height > 0;
    int32_t firstA = splitA ? a->child1 : pair.a;
    int32_t firstB = splitB ? b->child1 : pair.b;
    int32_t count = 0;
    count += Place(trees, firstA, firstB, out + count);
    if (splitA)
    {
        count += Place(trees, a->child2, firstB, out + count);
    }
    if (splitB)
    {
        count += Place(trees, firstA, b->child2, out + count);
    }
    if (splitA && splitB)
    {
        count += Place(trees, a->child2, b->child2, out + count);
    }
    return count;
}

// Stages the candidates among the leaves under a worthwhile pair of nodes.
// The stack holds at most three waiting pairs for each level of the deeper
// tree and the four in hand, and no tree has 64 levels.
static void WalkPair(const WalkedTrees* trees, Staging* staged, NodePair from)
{
    NodePair stack[M2_TREE_STACK_CAPACITY];
    int32_t top = 0;
    stack[top++] = from;
    while (top > 0 && !staged->full)
    {
        NodePair pair = stack[--top];
        if (IsLeafPair(trees, pair))
        {
            int32_t a = trees->nodesA[pair.a].userData;
            int32_t b = trees->nodesB[pair.b].userData;
            StageFor(staged, a, b, trees->treeB);
            StageFor(staged, b, a, trees->treeA);
            continue;
        }
        M2_ASSERT(top + 4 <= M2_TREE_STACK_CAPACITY);
        top += Expand(trees, pair, stack + top);
    }
}

// Walks seeds until none is left. A host may hand out the range in a few
// large pieces, and the seeds weigh unlike each other, so each thread claims
// the next one whatever its own range is.
static void WalkSeeds(int32_t begin, int32_t end, void* context)
{
    (void)begin;
    (void)end;
    const TreeWalk* walk = (const TreeWalk*)context;
    Staging staged;
    staged.walk = walk;
    staged.count = 0;
    staged.full = false;
    int32_t i = m2ClaimSlots(walk->nextSeed, 1, walk->seedCount);
    while (i >= 0)
    {
        WalkPair(&walk->trees[walk->seeds[i].trees], &staged, walk->seeds[i].pair);
        i = m2ClaimSlots(walk->nextSeed, 1, walk->seedCount);
    }
    Flush(&staged);
}

// Parts the walk under the first count seeds of the queue: from there down,
// breadth first, to at most M2_WALK_SEEDS. Returns how many, which it leaves
// in the queue from first on.
static int32_t PartSeeds(const TreeWalk* walk, Seed queue[M2_SEED_QUEUE], int32_t count,
                         int32_t* first)
{
    int32_t at = 0;
    // Each round takes one out and puts at most four in.
    while (at < count && count + 4 <= M2_SEED_QUEUE && count - at + 3 <= M2_WALK_SEEDS)
    {
        Seed seed = queue[at];
        const WalkedTrees* trees = &walk->trees[seed.trees];
        if (IsLeafPair(trees, seed.pair))
        {
            break;
        }
        at += 1;
        NodePair under[4];
        int32_t found = Expand(trees, seed.pair, under);
        for (int32_t i = 0; i < found; ++i)
        {
            queue[count] = (Seed){seed.trees, under[i]};
            count += 1;
        }
    }
    *first = at;
    return count - at;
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
        const m2TreeNode* nodes = world->broadphase.treeNodes[tree];
        uint8_t* marks = world->broadphase.movedNodes[tree];
        int32_t node = world->broadphase.proxyIds[shape];
        while (node != M2_NULL_NODE && marks[node] == 0)
        {
            marks[node] = 1;
            node = nodes[node].parent;
        }
    }
}

// Clears every tree with a mark whole: quicker than going up from each moved
// leaf again.
static void ClearMarks(m2World* world)
{
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        int32_t root = world->broadphase.trees[t].root;
        if (root != M2_NULL_NODE && world->broadphase.movedNodes[t][root] != 0)
        {
            memset(world->broadphase.movedNodes[t], 0, (size_t)world->broadphase.treeNodeCapacity);
        }
    }
}

// Fills in the pairs of trees and a seed for each two roots that can hold a
// candidate. Returns how many seeds.
static int32_t SeedRoots(TreeWalk* walk, Seed queue[M2_SEED_QUEUE])
{
    const m2Broadphase* broadphase = &walk->world->broadphase;
    int32_t count = 0;
    int32_t at = 0;
    for (int32_t a = 0; a < M2_TREE_COUNT; ++a)
    {
        for (int32_t b = a; b < M2_TREE_COUNT; ++b)
        {
            WalkedTrees* trees = &walk->trees[at];
            *trees = (WalkedTrees){a,
                                   b,
                                   broadphase->treeNodes[a],
                                   broadphase->treeNodes[b],
                                   broadphase->movedNodes[a],
                                   broadphase->movedNodes[b]};
            NodePair roots = {broadphase->trees[a].root, broadphase->trees[b].root};
            bool still = a == b && a == (int32_t)m2_staticBody; // no static shape looks for another
            if (!still && roots.a != M2_NULL_NODE && roots.b != M2_NULL_NODE)
            {
                queue[count] = (Seed){at, roots};
                count += IsWorthwhile(trees, roots.a, roots.b);
            }
            at += 1;
        }
    }
    return count;
}

static void WalkTrees(m2World* world, volatile long* cursor)
{
    Seed queue[M2_SEED_QUEUE];
    TreeWalk walk;
    walk.world = world;
    walk.cursor = cursor;
    walk.seeds = queue;
    volatile long nextSeed = 0;
    walk.nextSeed = &nextSeed;
    walk.seedCount = SeedRoots(&walk, queue);
    if (world->broadphase.movedCount < M2_PARALLEL_MOVERS || world->enqueueTask == NULL)
    {
        WalkSeeds(0, walk.seedCount, &walk);
        return;
    }
    int32_t first = 0;
    walk.seedCount = PartSeeds(&walk, queue, walk.seedCount, &first);
    walk.seeds = queue + first;
    m2RunParallel(world, WalkSeeds, &walk, walk.seedCount, 1);
}

#ifndef NDEBUG
// Whether the walk's candidates are those a query for each shape finds.
// Neither list holds a pair twice, so equal counts and equal sums of the
// scrambled keys leave no other way.
M2_NODISCARD static bool LikeSearch(const m2World* world, int32_t count)
{
    uint64_t* keys = world->contacts.pairMergeScratch;
    int64_t dropped = 0;
    int32_t searched = SearchEach(world, keys, &dropped);
    uint64_t difference = 0;
    for (int32_t i = 0; i < count && searched == count; ++i)
    {
        uint64_t a = world->contacts.pairScratch[i] * 0x9E3779B97F4A7C15u;
        uint64_t b = keys[i] * 0x9E3779B97F4A7C15u;
        difference += (a ^ (a >> 32)) - (b ^ (b >> 32));
    }
    return searched == count && dropped == 0 && difference == 0;
}
#endif

int32_t m2CollectCandidates(m2World* world, int64_t* dropped)
{
    volatile long cursor = 0;
    MarkMoved(world);
    WalkTrees(world, &cursor);
    ClearMarks(world);
    if (cursor > (long)world->contacts.pairCapacity)
    {
        return SearchEach(world, world->contacts.pairScratch, dropped);
    }
#ifndef NDEBUG
    M2_ASSERT(LikeSearch(world, (int32_t)cursor));
#endif
    return (int32_t)cursor;
}
