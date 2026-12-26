// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contact constraints: one per touching manifold that can move, selected
// fresh every step, colored, laid out in lane blocks, then prepared block
// by block. Every stage runs the one kernel in contact_kernel.c: colored
// blocks in parallel, and the overflow, whose constraints may share
// bodies, one constraint at a time through a single-lane block.

#include "contact_solver.h"

#include "contact_kernel.h"
#include "graph_color.h"
#include "joint_solver.h"
#include "kept_contact.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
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

// Inverse effective mass of a row along dir through the arms; zero mass
// marks a row that cannot move.
static float RowMass(const m2ContactConstraint* c, m2Vec2 armA, m2Vec2 armB, m2Vec2 dir)
{
    float turnA = m2Cross2(armA, dir);
    float turnB = m2Cross2(armB, dir);
    float k = c->invMassA + c->invMassB + c->invIA * turnA * turnA + c->invIB * turnB * turnB;
    return k > 0.0f ? 1.0f / k : 0.0f;
}

static m2Vec2 PointVelocity(const m2World* world, int32_t body, m2Vec2 arm)
{
    m2Vec2 v = world->bodies.linearVelocities[body];
    float w = world->bodies.angularVelocities[body];
    return (m2Vec2){v.x - w * arm.y, v.y + w * arm.x};
}

// Fills point k of a lane from its manifold point, whose arms qA and qB
// turn into the world.
static void PreparePoint(const m2World* world, const m2ContactConstraint* c, m2Vec2 n, m2Rot qA,
                         m2Rot qB, const m2ManifoldPoint* mp, m2LanePoint* point, int32_t lane)
{
    m2Vec2 centerA = world->bodies.localCenters[c->bodyA];
    m2Vec2 centerB = world->bodies.localCenters[c->bodyB];
    m2Vec2 armA = m2RotateVec2(qA, (m2Vec2){mp->anchorA.x - centerA.x, mp->anchorA.y - centerA.y});
    m2Vec2 armB = m2RotateVec2(qB, (m2Vec2){mp->anchorB.x - centerB.x, mp->anchorB.y - centerB.y});
    point->armAX[lane] = armA.x;
    point->armAY[lane] = armA.y;
    point->armBX[lane] = armB.x;
    point->armBY[lane] = armB.y;
    // The solver measures separation as gap + n.(dB + armB' - dA - armA')
    // with the arms turned by the rotation since the step began, so the
    // prepare-time arm offset is taken out of the gap here once.
    m2Vec2 armGap = {armB.x - armA.x, armB.y - armA.y};
    point->gap[lane] = mp->separation - (armGap.x * n.x + armGap.y * n.y);
    point->normalImpulse[lane] = mp->normalImpulse;
    point->tangentImpulse[lane] = mp->tangentImpulse;
    point->normalMass[lane] = RowMass(c, armA, armB, n);
    point->tangentMass[lane] = RowMass(c, armA, armB, (m2Vec2){-n.y, n.x});
    m2Vec2 vA = PointVelocity(world, c->bodyA, armA);
    m2Vec2 vB = PointVelocity(world, c->bodyB, armB);
    point->approach[lane] = (vB.x - vA.x) * n.x + (vB.y - vA.y) * n.y;
}

// A shape's rounding: the radius a rolling resistance acts through.
static float ShapeRadius(const m2ShapeGeometry* g)
{
    switch (g->type)
    {
    case m2_circleShape:
        return g->circle.radius;
    case m2_capsuleShape:
        return g->capsule.radius;
    case m2_polygonShape:
        return g->polygon.radius;
    default:
        return 0.0f;
    }
}

// Surface mixing: friction by geometric mean, restitution by maximum,
// belt speeds add, rolling resistance by maximum, through the larger
// radius. Contacts with a static or kinematic body use the
// stiffer softness: a soft ground row stores energy under a tall stack.
static void PrepareMaterial(const m2World* world, const m2ContactConstraint* c, int32_t shapeA,
                            int32_t shapeB, const m2Softness soft[2], m2ContactBlock* block,
                            int32_t lane)
{
    block->friction[lane] =
        sqrtf(world->shapes.shapeFriction[shapeA] * world->shapes.shapeFriction[shapeB]);
    block->restitution[lane] =
        m2MaxF(world->shapes.shapeRestitution[shapeA], world->shapes.shapeRestitution[shapeB]);
    block->beltSpeed[lane] =
        world->shapes.shapeTangentSpeed[shapeA] + world->shapes.shapeTangentSpeed[shapeB];
    float radius = m2MaxF(ShapeRadius(&world->shapes.shapeGeometry[shapeA]),
                          ShapeRadius(&world->shapes.shapeGeometry[shapeB]));
    block->rollingResistance[lane] = m2MaxF(world->shapes.shapeRollingResistance[shapeA],
                                            world->shapes.shapeRollingResistance[shapeB]) *
                                     radius;
    bool anchored = !IsDynamic(world, c->bodyA) || !IsDynamic(world, c->bodyB);
    m2Softness softness = soft[anchored ? 1 : 0];
    block->pushRate[lane] = softness.massScale * softness.biasRate;
    block->massScale[lane] = softness.massScale;
    block->impulseScale[lane] = softness.impulseScale;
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

// Fills lane of block from a selected constraint and its manifold.
static void PrepareLane(const m2World* world, const m2ContactConstraint* c,
                        const m2Softness soft[2], m2ContactBlock* block, int32_t lane)
{
    const m2Manifold* manifold = &world->contacts.manifolds[c->pairIndex];
    int32_t shapeA = (int32_t)(world->contacts.pairKeys[c->pairIndex] >> 32);
    int32_t shapeB = (int32_t)(world->contacts.pairKeys[c->pairIndex] & 0xFFFFFFFFu);
    block->bodyA[lane] = c->bodyA;
    block->bodyB[lane] = c->bodyB;
    block->writeA[lane] = IsDynamic(world, c->bodyA) ? 1 : 0;
    block->writeB[lane] = IsDynamic(world, c->bodyB) ? 1 : 0;
    block->pairIndex[lane] = c->pairIndex;
    block->invMassA[lane] = c->invMassA;
    block->invIA[lane] = c->invIA;
    block->invMassB[lane] = c->invMassB;
    block->invIB[lane] = c->invIB;
    PrepareMaterial(world, c, shapeA, shapeB, soft, block, lane);
    m2Rot qA = m2ContactRotationA(world, c->pairIndex, c->bodyA);
    m2Rot qB = m2ContactRotationB(world, c->pairIndex, c->bodyB);
    m2Vec2 n = m2RotateVec2(qA, manifold->normal);
    block->normalX[lane] = n.x;
    block->normalY[lane] = n.y;
    float spin = c->invIA + c->invIB;
    block->rollingMass[lane] = spin > 0.0f ? 1.0f / spin : 0.0f;
    block->rollingImpulse[lane] =
        block->rollingResistance[lane] > 0.0f ? manifold->rollingImpulse : 0.0f;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        PreparePoint(world, c, n, qA, qB, &manifold->points[k], &block->points[k], lane);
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
        for (int32_t lane = 0; lane < block->lanes; ++lane)
        {
            const m2ContactConstraint* c =
                plan->constraints + world->solver.colorOrder[block->first + lane];
            PrepareLane(world, c, plan->soft, block, lane);
        }
        for (int32_t lane = block->lanes; lane < M2_LANES; ++lane)
        {
            m2PadContactLane(world, block, lane, world->bodies.bodyCapacity);
        }
    }
}

// The overflow's constraints run one at a time from their own records:
// each is prepared in lane 0 of a block and read back whole.
void m2PrepareContactOverflow(m2World* world, const m2ContactPlan* plan, int32_t begin, int32_t end)
{
    int32_t start = plan->colorStart[M2_GRAPH_COLORS];
    m2ContactBlock block;
    for (int32_t k = start + begin; k < start + end; ++k)
    {
        m2ContactConstraint* c = plan->constraints + world->solver.colorOrder[k];
        PrepareLane(world, c, plan->soft, &block, 0);
        m2ReadContactLane(&block, 0, c);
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
        m2RunContactBlock(world, &block, stage, plan->invH, plan->reversed);
        m2UnpackContactLane(&block, 0, c);
    }
}
