// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2023, 2026 Erin Catto (Box2D)
//
// Contact constraints: one per touching manifold that can move, selected
// fresh every step, colored, laid out in lane blocks, then prepared block
// by block. Every stage runs the one kernel in contact_kernel.c: colored
// blocks in parallel, and the overflow, whose constraints may share
// bodies, one constraint at a time through a single-lane block.
//
// Follows Box2D v3's contact_solver.c and solver.c.
// Theirs: twice the stiffness against a body that is not dynamic, and
// contacts laid out by color for the lanes, with an overflow solved one by
// one.
// Ours: choosing the contacts at every step, and blocks by point count.
// Their license is in LICENSES/MIT-box2d.txt.

#include "contact_solver.h"

#include "contact_kernel.h"
#include "contact_prepare.h"
#include "graph_color.h"
#include "joint_solver.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stdckdint.h>
#include <stdint.h>
#include <string.h>

size_t m2ConstraintScratchBytes(int32_t pairCapacity, int32_t jointCapacity)
{
    // Saturates instead of wrapping on 32-bit targets, so the world's
    // checked allocation refuses it.
    size_t contacts = 0;
    size_t joints = 0;
    size_t bytes = 0;
    bool over = ckd_mul(&contacts, (size_t)pairCapacity, sizeof(m2ContactConstraint));
    over = ckd_mul(&joints, (size_t)jointCapacity, sizeof(m2JointConstraint)) || over;
    over = ckd_add(&bytes, contacts, joints) || over;
    return over ? SIZE_MAX : bytes;
}

// The pairs a block's lanes were prepared from, by key; 0 past the last lane.
// No pair has the key 0, since its shapes differ.
typedef struct BlockPairs
{
    uint64_t keys[M2_LANES];
} BlockPairs;

_Static_assert(sizeof(m2ContactBlock) % sizeof(uint64_t) == 0,
               "the pairs after the blocks must be aligned");

// Full blocks, plus one partial block per color and point count.
static size_t BlockCapacity(int32_t pairCapacity)
{
    return (size_t)(pairCapacity / M2_LANES) + (size_t)(2 * M2_GRAPH_COLORS);
}

static BlockPairs* PairsOfBlocks(const m2World* world)
{
    m2ContactBlock* blocks = (m2ContactBlock*)world->solver.contactBlocks;
    void* pairs = blocks + BlockCapacity(world->contacts.pairCapacity);
    return (BlockPairs*)pairs;
}

size_t m2ContactBlockScratchBytes(int32_t pairCapacity)
{
    // Saturates instead of wrapping on 32-bit targets, so the world's
    // checked allocation refuses it.
    size_t bytes = 0;
    size_t each = sizeof(m2ContactBlock) + sizeof(BlockPairs);
    return ckd_mul(&bytes, BlockCapacity(pairCapacity), each) ? SIZE_MAX : bytes;
}

M2_NODISCARD static bool IsDynamic(const m2World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m2_dynamicBody;
}

// The pair's masses. Between dynamic bodies of different dominance the
// stronger side acts as if it were static; statics outrank everything.
static void PairMasses(const m2World* world, m2ContactConstraint* c)
{
    int32_t rankA = IsDynamic(world, c->bodyA) ? (int32_t)world->bodies.dominances[c->bodyA] : 128;
    int32_t rankB = IsDynamic(world, c->bodyB) ? (int32_t)world->bodies.dominances[c->bodyB] : 128;
    bool keepA = rankA <= rankB;
    bool keepB = rankB <= rankA;
    c->invMassA = keepA ? world->bodies.invMass[c->bodyA] : 0.0f;
    c->invIA = keepA ? world->bodies.invInertia[c->bodyA] : 0.0f;
    c->invMassB = keepB ? world->bodies.invMass[c->bodyB] : 0.0f;
    c->invIB = keepB ? world->bodies.invInertia[c->bodyB] : 0.0f;
}

// True when the pair is solved this step: no sensor, something can move,
// and at least one side is awake.
M2_NODISCARD static bool PairSolves(const m2World* world, int32_t shapeA, int32_t shapeB)
{
    if (world->shapes.shapeSensor[shapeA] != 0 || world->shapes.shapeSensor[shapeB] != 0)
    {
        return false;
    }
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    bool awakeA = IsDynamic(world, bodyA) && world->bodies.asleep[bodyA] == 0;
    bool awakeB = IsDynamic(world, bodyB) && world->bodies.asleep[bodyB] == 0;
    return awakeA || awakeB;
}

void m2SelectContacts(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t k = begin; k < end; ++k)
    {
        int32_t i = world->contacts.busyPairs[k];
        // The flag of a solid pair says whether its contact has a point, and a sensor's
        // is not solved: most pairs are passed over without a look at their contacts.
        if (world->contacts.pairTouching[i] == 0)
        {
            world->contacts.pairScratch[k] = 0;
            continue;
        }
        const m2Manifold* manifold = &world->contacts.manifolds[i];
        int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        if (manifold->pointCount == 0 || !PairSolves(world, shapeA, shapeB))
        {
            world->contacts.pairScratch[k] = 0;
            continue;
        }
        int32_t bodyA = world->shapes.shapeBody[shapeA];
        int32_t bodyB = world->shapes.shapeBody[shapeB];
        int32_t dummy = world->bodies.bodyCapacity;
        world->contacts.pairScratch[k] =
            m2ContactEdge(IsDynamic(world, bodyA) ? bodyA : dummy,
                          IsDynamic(world, bodyB) ? bodyB : dummy, manifold->pointCount);
    }
}

// The pair, bodies, masses and point count of a solved pair's constraint. Made only
// where a constraint is prepared: most contacts at rest go on without.
static void Identify(const m2World* world, int32_t pair, m2ContactConstraint* c)
{
    uint64_t key = world->contacts.pairKeys[pair];
    c->pairIndex = pair;
    c->bodyA = world->shapes.shapeBody[(int32_t)(key >> 32)];
    c->bodyB = world->shapes.shapeBody[(int32_t)(key & 0xFFFFFFFFu)];
    PairMasses(world, c);
    // A solving pair has a dynamic body. Its int8 dominance ranks below
    // the 128 of a static or kinematic body, and the lower side keeps
    // its mass, so a dynamic body always does, and a dynamic body's
    // inverse mass is positive: the contact always has something to
    // move.
    M2_ASSERT(c->invMassA + c->invMassB > 0.0f);
    c->pointCount = world->contacts.manifolds[pair].pointCount;
}

// Lays out count constraints of one point count, from colorOrder[first],
// in full blocks and one partial tail. Returns the new block count.
static int32_t AddBlocks(m2World* world, int32_t first, int32_t count, int32_t pointCount,
                         int32_t blockCount)
{
    m2ContactBlock* blocks = (m2ContactBlock*)world->solver.contactBlocks;
    for (int32_t offset = 0; offset < count; offset += M2_LANES)
    {
        m2ContactBlock* block = blocks + blockCount;
        blockCount += 1;
        block->first = first + offset;
        block->lanes = count - offset < M2_LANES ? count - offset : M2_LANES;
        block->pointCount = pointCount;
    }
    return blockCount;
}

void m2PlanContacts(m2World* world, m2ContactPlan* plan, float h)
{
    // Against what stands a contact is twice as stiff.
    plan->soft[0] =
        m2MakeStiff(M2_CONTACT_HERTZ, M2_CONTACT_DAMPING_RATIO, h, M2_CONTACT_RATE_SHARE);
    plan->soft[1] = m2MakeStiff(2.0f * M2_CONTACT_HERTZ, M2_CONTACT_DAMPING_RATIO, h,
                                2.0f * M2_CONTACT_RATE_SHARE);
    int32_t twoCount[M2_GRAPH_COLORS + 1];
    plan->count = m2ColorContacts(world, plan->colorStart, twoCount);
    int32_t blockCount = 0;
    for (int32_t color = 0; color < M2_GRAPH_COLORS; ++color)
    {
        plan->blockStart[color] = blockCount;
        int32_t begin = plan->colorStart[color];
        int32_t end = plan->colorStart[color + 1];
        int32_t twos = begin + twoCount[color];
        blockCount = AddBlocks(world, begin, twos - begin, 2, blockCount);
        blockCount = AddBlocks(world, twos, end - twos, 1, blockCount);
    }
    plan->blockStart[M2_GRAPH_COLORS] = blockCount;
    plan->reusable = world->solver.preparedStep == h ? world->solver.preparedBlocks : 0;
    world->solver.preparedBlocks = blockCount;
    world->solver.preparedStep = h;
}

// Notes the pairs of a block's lanes, and returns whether all of them were
// there at the last step and their contacts went on whole since.
M2_NODISCARD static bool SamePairs(const m2World* world, const m2ContactBlock* block,
                                   BlockPairs* made)
{
    const int32_t* order = world->solver.colorOrder + block->first;
    bool same = true;
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        uint64_t key = lane < block->lanes ? world->contacts.pairKeys[order[lane]] : 0;
        bool whole = lane >= block->lanes || world->contacts.unchangedPairs[order[lane]] != 0;
        same = same && whole && made->keys[lane] == key;
        made->keys[lane] = key;
    }
    return same;
}

static void PrepareBlock(const m2World* world, const m2ContactPlan* plan, m2ContactBlock* block)
{
    m2ContactConstraint lanes[M2_LANES];
    for (int32_t lane = 0; lane < block->lanes; ++lane)
    {
        Identify(world, world->solver.colorOrder[block->first + lane], &lanes[lane]);
    }
    m2PrepareContactLanes(world, lanes, plan->soft, block->lanes, block->pointCount, block);
    for (int32_t lane = block->lanes; lane < M2_LANES; ++lane)
    {
        m2PadContactLane(world, block, lane, world->bodies.bodyCapacity);
    }
    m2MarkContactBlock(block);
}

#ifndef NDEBUG
// Whether a block brought up to this step is the one prepared anew, but for
// the approach speeds, which only a block that bounces reads.
M2_NODISCARD static bool LikePrepared(const m2World* world, const m2ContactPlan* plan,
                                      const m2ContactBlock* block)
{
    m2ContactBlock anew = *block;
    PrepareBlock(world, plan, &anew);
    for (int32_t k = 0; k < block->pointCount; ++k)
    {
        memcpy(anew.points[k].approach, block->points[k].approach, sizeof(anew.points[k].approach));
    }
    // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
    return memcmp(&anew, block, sizeof(anew)) == 0;
}
#endif

void m2PrepareContactBlocks(m2World* world, const m2ContactPlan* plan, int32_t begin, int32_t end)
{
    m2ContactBlock* blocks = (m2ContactBlock*)world->solver.contactBlocks;
    BlockPairs* made = PairsOfBlocks(world);
    for (int32_t b = begin; b < end; ++b)
    {
        m2ContactBlock* block = blocks + b;
        if (!SamePairs(world, block, made + b) || b >= plan->reusable || block->bounces)
        {
            PrepareBlock(world, plan, block);
            continue;
        }
        m2RefreshContactLanes(world, world->solver.colorOrder + block->first, block);
        for (int32_t lane = block->lanes; lane < M2_LANES; ++lane)
        {
            m2PadContactLane(world, block, lane, world->bodies.bodyCapacity);
        }
#ifndef NDEBUG
        M2_ASSERT(LikePrepared(world, plan, block));
#endif
    }
}

// The overflow's constraints run one at a time from their own records:
// they are prepared in lanes, which share nothing here, and read back whole.
void m2PrepareContactOverflow(m2World* world, const m2ContactPlan* plan, int32_t begin, int32_t end)
{
    int32_t start = plan->colorStart[M2_GRAPH_COLORS];
    m2ContactBlock block;
    for (int32_t k = start + begin; k < start + end; k += M2_LANES)
    {
        const int32_t* order = world->solver.colorOrder + k;
        int32_t lanes = start + end - k < M2_LANES ? start + end - k : M2_LANES;
        m2ContactConstraint made[M2_LANES];
        for (int32_t lane = 0; lane < lanes; ++lane)
        {
            Identify(world, order[lane], &made[lane]);
        }
        m2PrepareContactLanes(world, made, plan->soft, lanes, 2, &block);
        for (int32_t lane = 0; lane < lanes; ++lane)
        {
            plan->constraints[order[lane]] = made[lane];
            m2ReadContactLane(&block, lane, plan->constraints + order[lane]);
        }
    }
}

void m2RunContactBlocks(m2World* world, const m2ContactPlan* plan, m2ContactStage stage,
                        int32_t begin, int32_t end)
{
    m2ContactBlock* blocks = (m2ContactBlock*)world->solver.contactBlocks;
    for (int32_t b = begin; b < end; ++b)
    {
        m2RunContactBlock(world, blocks + b, stage, plan->invH, plan->reversed);
    }
}

// The overflow in pair order, each constraint alone in lane 0 of a block
// whose other lanes stay inert.
void m2RunContactOverflow(m2World* world, const m2ContactPlan* plan, m2ContactStage stage)
{
    int32_t begin = plan->colorStart[M2_GRAPH_COLORS];
    int32_t end = plan->colorStart[M2_GRAPH_COLORS + 1];
    if (begin == end)
    {
        return;
    }
    m2ContactBlock block;
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        m2PadContactLane(world, &block, lane, world->bodies.bodyCapacity);
    }
    block.lanes = 1;
    block.first = begin;
    for (int32_t k = begin; k < end; ++k)
    {
        m2ContactConstraint* c = plan->constraints + world->solver.colorOrder[k];
        block.pointCount = c->pointCount;
        m2PackContactLane(world, &block, 0, c);
        m2MarkContactBlock(&block);
        m2RunContactBlock(world, &block, stage, plan->invH, plan->reversed);
        m2UnpackContactLane(&block, 0, c);
    }
}
