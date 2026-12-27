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

size_t m2ContactBlockScratchBytes(int32_t pairCapacity)
{
    // Full blocks, plus one partial block per color and point count.
    // Saturates instead of wrapping on 32-bit targets, so the world's
    // checked allocation refuses it.
    size_t blocks = (size_t)(pairCapacity / M2_LANES) + (size_t)(2 * M2_GRAPH_COLORS);
    size_t bytes = 0;
    return ckd_mul(&bytes, blocks, sizeof(m2ContactBlock)) ? SIZE_MAX : bytes;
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

void m2SelectContacts(m2World* world, m2ContactConstraint* constraints, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        const m2Manifold* manifold = &world->contacts.manifolds[i];
        int32_t shapeA = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t shapeB = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        if (manifold->pointCount == 0 || !PairSolves(world, shapeA, shapeB))
        {
            world->contacts.pairScratch[i] = 0;
            continue;
        }
        m2ContactConstraint* c = constraints + i;
        c->pairIndex = i;
        c->bodyA = world->shapes.shapeBody[shapeA];
        c->bodyB = world->shapes.shapeBody[shapeB];
        PairMasses(world, c);
        // A solving pair has a dynamic body. Its int8 dominance ranks below
        // the 128 of a static or kinematic body, and the lower side keeps
        // its mass, so a dynamic body always does, and a dynamic body's
        // inverse mass is positive: the contact always has something to
        // move.
        M2_ASSERT(c->invMassA + c->invMassB > 0.0f);
        c->pointCount = manifold->pointCount;
        int32_t dummy = world->bodies.bodyCapacity;
        world->contacts.pairScratch[i] =
            m2ContactEdge(IsDynamic(world, c->bodyA) ? c->bodyA : dummy,
                          IsDynamic(world, c->bodyB) ? c->bodyB : dummy, c->pointCount);
    }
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
    plan->soft[0] = m2MakeSoft(M2_CONTACT_HERTZ, M2_CONTACT_DAMPING_RATIO, h);
    plan->soft[1] = m2MakeSoft(2.0f * M2_CONTACT_HERTZ, M2_CONTACT_DAMPING_RATIO, h);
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
}

void m2PrepareContactBlocks(m2World* world, const m2ContactPlan* plan, int32_t begin, int32_t end)
{
    m2ContactBlock* blocks = (m2ContactBlock*)world->solver.contactBlocks;
    for (int32_t b = begin; b < end; ++b)
    {
        m2ContactBlock* block = blocks + b;
        m2PrepareContactLanes(world, plan->constraints, plan->soft,
                              world->solver.colorOrder + block->first, block->lanes,
                              block->pointCount, block);
        for (int32_t lane = block->lanes; lane < M2_LANES; ++lane)
        {
            m2PadContactLane(world, block, lane, world->bodies.bodyCapacity);
        }
        m2MarkContactBlock(block);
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
        m2PrepareContactLanes(world, plan->constraints, plan->soft, order, lanes, 2, &block);
        for (int32_t lane = 0; lane < lanes; ++lane)
        {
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
