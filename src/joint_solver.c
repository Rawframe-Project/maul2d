// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2023 Erin Catto (Box2D)
//
// The joint solver's stages. Prepare fills what every joint shares and
// hands the rest to its kind. Each pass then loads the two bodies,
// works out where the substep has taken the joint, lets the kind solve
// its rows against that pose, and stores the dynamic bodies back.
// Joints run by graph color, beside the contacts of their color; a
// color's joints share no dynamic body, so they run in any order. A
// color's plain revolute joints run eight at a time in blocks
// (joint_kernel.c), to the bits this path would give them.
//
// Follows Box2D v3's joint.c and its joints.
// Theirs: what is worked out of a joint before the substeps, how a pose is
// brought up to the substep, and the two limits, one after the other.
// Ours: joints by kind, the choice of plain ones for the lanes, and soft
// limits.
// Their license is in LICENSES/MIT-box2d.txt.

#include "joint_solver.h"

#include "math_functions.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stdckdint.h>
#include <stdint.h>
#include <string.h>

static const m2JointKind* const s_kinds[] = {
    [m2_distanceJoint] = &m2_distanceJointKind,   [m2_revoluteJoint] = &m2_revoluteJointKind,
    [m2_prismaticJoint] = &m2_prismaticJointKind, [m2_weldJoint] = &m2_weldJointKind,
    [m2_wheelJoint] = &m2_wheelJointKind,         [m2_filterJoint] = &m2_filterJointKind,
    [m2_motorJoint] = &m2_motorJointKind,         [m2_mouseJoint] = &m2_mouseJointKind,
    [m2_gearJoint] = &m2_gearJointKind,           [m2_pulleyJoint] = &m2_pulleyJointKind,
    [m2_ratchetJoint] = &m2_ratchetJointKind,
};

m2Softness m2StiffJointSoftness(float h)
{
    return m2MakeStiff(M2_JOINT_HERTZ, M2_JOINT_DAMPING_RATIO, h, M2_JOINT_RATE_SHARE);
}

M2_NODISCARD static bool Awake(const m2World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m2_dynamicBody && world->bodies.asleep[body] == 0;
}

// True when the joint has rows to solve this step.
M2_NODISCARD static bool JointSolves(const m2World* world, int32_t j)
{
    int32_t bodyA = world->joints.jointBodyA[j];
    int32_t bodyB = world->joints.jointBodyB[j];
    if (world->joints.jointAlive[j] == 0 || s_kinds[world->joints.jointType[j]]->prepare == NULL)
    {
        return false; // gone, or a kind without rows (the filter joint)
    }
    if (world->bodies.disabled[bodyA] != 0 || world->bodies.disabled[bodyB] != 0)
    {
        return false; // a dormant end pauses the whole joint
    }
    if (world->joints.jointType[j] == (uint8_t)m2_mouseJoint)
    {
        return Awake(world, bodyB); // a mouse joint only ever moves body B
    }
    return Awake(world, bodyA) || Awake(world, bodyB);
}

static m2Vec2 WorldArm(const m2World* world, int32_t body, m2Vec2 localAnchor)
{
    m2Vec2 center = world->bodies.localCenters[body];
    m2Vec2 arm = {localAnchor.x - center.x, localAnchor.y - center.y};
    return m2RotateVec2(world->bodies.transforms[body].q, arm);
}

// Anchor B minus anchor A, the body origins subtracted in double first.
static m2Vec2 AnchorGap(const m2World* world, int32_t bodyA, int32_t bodyB, m2Vec2 armA,
                        m2Vec2 armB)
{
    m2Transform tA = world->bodies.transforms[bodyA];
    m2Transform tB = world->bodies.transforms[bodyB];
    m2Vec2 centerA = m2RotateVec2(tA.q, world->bodies.localCenters[bodyA]);
    m2Vec2 centerB = m2RotateVec2(tB.q, world->bodies.localCenters[bodyB]);
    return (m2Vec2){m2WorldOffset(tB.p.x - tA.p.x) + (centerB.x - centerA.x) + (armB.x - armA.x),
                    m2WorldOffset(tB.p.y - tA.p.y) + (centerB.y - centerA.y) + (armB.y - armA.y)};
}

// The joint's own softness, or the stiff one when it gives none.
static m2Softness PointSoftness(const m2World* world, int32_t j, float h)
{
    float hertz = world->joints.jointHertz[j];
    return hertz > 0.0f ? m2MakeSoft(hertz, world->joints.jointDamping[j], h)
                        : m2StiffJointSoftness(h);
}

static void PrepareCommon(const m2World* world, m2JointConstraint* c, int32_t j, float h)
{
    const m2Joints* joints = &world->joints;
    c->jointIndex = j;
    c->bodyA = joints->jointBodyA[j];
    c->bodyB = joints->jointBodyB[j];
    c->type = joints->jointType[j];
    c->flags = joints->jointFlags[j];
    c->soft = PointSoftness(world, j, h);
    c->spring = c->soft;
    c->softLimit = joints->jointLimitHertz[j] > 0.0f;
    c->limitSoft = c->softLimit
                       ? m2MakeSoft(joints->jointLimitHertz[j], joints->jointLimitDamping[j], h)
                       : c->soft;
    c->linearSpring = false;
    c->angularSpring = false;
    c->motorSpeed = joints->jointMotorSpeed[j];
    c->maxMotorImpulse = h * joints->jointMaxMotor[j];
    c->lower = joints->jointLower[j];
    c->upper = joints->jointUpper[j];
    c->impulse = joints->jointImpulse[j];
    c->motorImpulse = joints->jointMotorImpulse[j];
    c->lowerImpulse = joints->jointLowerImpulse[j];
    c->upperImpulse = joints->jointUpperImpulse[j];
    c->springImpulse = joints->jointSpringImpulse[j];
    c->armA = WorldArm(world, c->bodyA, joints->jointLocalAnchorA[j]);
    c->armB = WorldArm(world, c->bodyB, joints->jointLocalAnchorB[j]);
    c->gap = AnchorGap(world, c->bodyA, c->bodyB, c->armA, c->armB);
    m2Rot qA = world->bodies.transforms[c->bodyA].q;
    m2Rot qB = world->bodies.transforms[c->bodyB].q;
    c->angle = m2UnwindAngleWork(m2RelativeJointAngle(qA, qB) - joints->jointRefAngle[j]);
}

// A revolute joint with no motor, limit or spring, and no impulse left
// from one: the point pair alone holds it, so a block can.
M2_NODISCARD static bool IsPlain(const m2World* world, int32_t joint)
{
    const m2Joints* joints = &world->joints;
    return joints->jointType[joint] == (uint8_t)m2_revoluteJoint &&
           joints->jointFlags[joint] == 0 && joints->jointSpringImpulse[joint] == 0.0f &&
           joints->jointMotorImpulse[joint] == 0.0f && joints->jointLowerImpulse[joint] == 0.0f &&
           joints->jointUpperImpulse[joint] == 0.0f;
}

void m2SelectJoints(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t j = begin; j < end; ++j)
    {
        uint32_t marks = 0;
        if (JointSolves(world, j))
        {
            marks = M2_JOINT_SOLVED | (IsPlain(world, j) ? M2_JOINT_PLAIN : 0u);
        }
        world->solver.jointColors[j] = (uint8_t)marks;
    }
}

void m2PrepareJointSlots(m2World* world, m2JointConstraint* joints, int32_t begin, int32_t end,
                         float h)
{
    for (int32_t s = begin; s < end; ++s)
    {
        m2JointConstraint* c = joints + s;
        int32_t j = c->jointIndex;
        PrepareCommon(world, c, j, h);
        m2JointFrame frame = {j, h, world->bodies.transforms[c->bodyA].q,
                              world->bodies.transforms[c->bodyB].q};
        s_kinds[c->type]->prepare(world, c, &frame);
    }
}

size_t m2JointBlockScratchBytes(int32_t jointCapacity)
{
    // Full blocks, plus one partial block per color. Saturates instead of
    // wrapping on 32-bit targets, so the world's checked allocation refuses
    // it.
    size_t blocks = (size_t)(jointCapacity / M2_JOINT_LANES) + (size_t)M2_GRAPH_COLORS;
    size_t bytes = 0;
    return ckd_mul(&bytes, blocks, sizeof(m2JointBlock)) ? SIZE_MAX : bytes;
}

static void PrepareJointLane(const m2World* world, m2JointBlock* block, int32_t lane, float h)
{
    int32_t j = block->jointIndex[lane];
    int32_t bodyA = world->joints.jointBodyA[j];
    int32_t bodyB = world->joints.jointBodyB[j];
    block->bodyA[lane] = bodyA;
    block->bodyB[lane] = bodyB;
    block->writeA[lane] = world->bodies.types[bodyA] == (uint8_t)m2_dynamicBody ? 1 : 0;
    block->writeB[lane] = world->bodies.types[bodyB] == (uint8_t)m2_dynamicBody ? 1 : 0;
    block->invMassA[lane] = world->bodies.invMass[bodyA];
    block->invIA[lane] = world->bodies.invInertia[bodyA];
    block->invMassB[lane] = world->bodies.invMass[bodyB];
    block->invIB[lane] = world->bodies.invInertia[bodyB];
    m2Vec2 armA = WorldArm(world, bodyA, world->joints.jointLocalAnchorA[j]);
    m2Vec2 armB = WorldArm(world, bodyB, world->joints.jointLocalAnchorB[j]);
    m2Vec2 gap = AnchorGap(world, bodyA, bodyB, armA, armB);
    block->armAX[lane] = armA.x;
    block->armAY[lane] = armA.y;
    block->armBX[lane] = armB.x;
    block->armBY[lane] = armB.y;
    block->gapX[lane] = gap.x;
    block->gapY[lane] = gap.y;
    m2Softness soft = PointSoftness(world, j, h);
    block->biasRate[lane] = soft.biasRate;
    block->massScale[lane] = soft.massScale;
    block->impulseScale[lane] = soft.impulseScale;
    block->impulseX[lane] = world->joints.jointImpulse[j].x;
    block->impulseY[lane] = world->joints.jointImpulse[j].y;
}

void m2PrepareJointBlocks(m2World* world, int32_t begin, int32_t end, float h)
{
    m2JointBlock* blocks = (m2JointBlock*)world->solver.jointBlocks;
    for (int32_t k = begin; k < end; ++k)
    {
        m2JointBlock* block = blocks + k;
        if (block->lanes < M2_JOINT_LANES)
        {
            // The padding lanes: no mass, no impulse, nothing written back.
            m2JointBlock empty = {.lanes = block->lanes};
            memcpy(empty.jointIndex, block->jointIndex, (size_t)block->lanes * sizeof(int32_t));
            *block = empty;
        }
        for (int32_t lane = 0; lane < block->lanes; ++lane)
        {
            PrepareJointLane(world, block, lane, h);
        }
        for (int32_t lane = block->lanes; lane < M2_JOINT_LANES; ++lane)
        {
            block->bodyA[lane] = world->bodies.bodyCapacity;
            block->bodyB[lane] = world->bodies.bodyCapacity;
        }
    }
}

void m2WarmStartJointBlocks(m2World* world, int32_t begin, int32_t end)
{
    const m2JointBlock* blocks = (const m2JointBlock*)world->solver.jointBlocks;
    for (int32_t k = begin; k < end; ++k)
    {
        m2WarmStartJointBlock(world, blocks + k);
    }
}

void m2SolveJointBlocks(m2World* world, int32_t begin, int32_t end, bool biased)
{
    m2JointBlock* blocks = (m2JointBlock*)world->solver.jointBlocks;
    for (int32_t k = begin; k < end; ++k)
    {
        m2SolveJointBlock(world, blocks + k, biased);
    }
}

void m2StoreJointBlocks(m2World* world, int32_t begin, int32_t end)
{
    const m2JointBlock* blocks = (const m2JointBlock*)world->solver.jointBlocks;
    for (int32_t k = begin; k < end; ++k)
    {
        const m2JointBlock* block = blocks + k;
        for (int32_t lane = 0; lane < block->lanes; ++lane)
        {
            world->joints.jointImpulse[block->jointIndex[lane]] =
                (m2Vec2){block->impulseX[lane], block->impulseY[lane]};
        }
    }
}

static m2JointBodies LoadBodies(const m2World* world, const m2JointConstraint* c)
{
    const m2BodyState* a = &world->solver.bodyStates[c->bodyA];
    const m2BodyState* bb = &world->solver.bodyStates[c->bodyB];
    m2JointBodies b = {
        a->v,
        a->w,
        bb->v,
        bb->w,
        world->bodies.invMass[c->bodyA],
        world->bodies.invInertia[c->bodyA],
        world->bodies.invMass[c->bodyB],
        world->bodies.invInertia[c->bodyB],
    };
    return b;
}

static void StoreBodies(m2World* world, const m2JointConstraint* c, const m2JointBodies* b)
{
    if (world->bodies.types[c->bodyA] == (uint8_t)m2_dynamicBody)
    {
        world->solver.bodyStates[c->bodyA].v = b->vA;
        world->solver.bodyStates[c->bodyA].w = b->wA;
    }
    if (world->bodies.types[c->bodyB] == (uint8_t)m2_dynamicBody)
    {
        world->solver.bodyStates[c->bodyB].v = b->vB;
        world->solver.bodyStates[c->bodyB].w = b->wB;
    }
}

static m2JointPose CurrentPose(const m2World* world, const m2JointConstraint* c)
{
    m2JointPose pose;
    pose.moveA = world->solver.bodyStates[c->bodyA].dp;
    pose.moveB = world->solver.bodyStates[c->bodyB].dp;
    pose.turnA = world->solver.bodyStates[c->bodyA].dq;
    pose.turnB = world->solver.bodyStates[c->bodyB].dq;
    pose.armA = m2RotateVec2(pose.turnA, c->armA);
    pose.armB = m2RotateVec2(pose.turnB, c->armB);
    return pose;
}

void m2WarmStartJoints(m2World* world, m2JointConstraint* joints, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        m2JointConstraint* c = joints + i;
        m2JointPose pose = CurrentPose(world, c);
        m2JointBodies b = LoadBodies(world, c);
        s_kinds[c->type]->warmStart(c, &pose, &b);
        StoreBodies(world, c, &b);
    }
}

void m2SolveJoints(m2World* world, m2JointConstraint* joints, int32_t count, bool biased,
                   float invH)
{
    m2JointPass pass = {biased, invH};
    for (int32_t i = 0; i < count; ++i)
    {
        m2JointConstraint* c = joints + i;
        m2JointPose pose = CurrentPose(world, c);
        m2JointBodies b = LoadBodies(world, c);
        s_kinds[c->type]->solve(c, &pose, &b, &pass);
        StoreBodies(world, c, &b);
    }
}

void m2StoreJointImpulses(m2World* world, m2JointConstraint* joints, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t j = joints[i].jointIndex;
        world->joints.jointImpulse[j] = joints[i].impulse;
        world->joints.jointMotorImpulse[j] = joints[i].motorImpulse;
        world->joints.jointLowerImpulse[j] = joints[i].lowerImpulse;
        world->joints.jointUpperImpulse[j] = joints[i].upperImpulse;
        world->joints.jointSpringImpulse[j] = joints[i].springImpulse;
    }
}

void m2JointReactionMagnitudes(const m2World* world, int32_t j, float invH, float* force,
                               float* torque)
{
    *force = 0.0f;
    *torque = 0.0f;
    const m2JointKind* kind = s_kinds[world->joints.jointType[j]];
    if (kind->reaction != NULL)
    {
        kind->reaction(world, j, invH, force, torque);
    }
}

m2Vec2 m2PoseGap(const m2JointConstraint* c, const m2JointPose* pose)
{
    return (m2Vec2){c->gap.x + (pose->moveB.x - pose->moveA.x) + (pose->armB.x - c->armB.x) -
                        (pose->armA.x - c->armA.x),
                    c->gap.y + (pose->moveB.y - pose->moveA.y) + (pose->armB.y - c->armB.y) -
                        (pose->armA.y - c->armA.y)};
}

m2JointRow m2AxisRow(const m2JointPose* pose, m2Vec2 gap, m2Vec2 axis)
{
    m2Vec2 lever = {pose->armA.x + gap.x, pose->armA.y + gap.y};
    return m2LineRow(lever, pose->armB, axis);
}

float m2PoseAngle(const m2JointConstraint* c, const m2JointPose* pose)
{
    return m2UnwindAngleWork(c->angle + m2RelativeJointAngle(pose->turnA, pose->turnB));
}

void m2SolveLimits(m2JointConstraint* c, const m2JointRow* row, float value, m2Softness soft,
                   m2JointBodies* b, const m2JointPass* pass)
{
    m2RowDrive lower = c->softLimit
                           ? m2SoftLimitDrive(c->limitSoft, value - c->lower)
                           : m2LimitDrive(soft, value - c->lower, pass->invH, pass->biased);
    m2SolveRow(row, b, lower, &c->lowerImpulse, 0.0f, M2_ROW_FREE);
    m2JointRow back = m2ScaleRow(*row, -1.0f);
    m2RowDrive upper = c->softLimit
                           ? m2SoftLimitDrive(c->limitSoft, c->upper - value)
                           : m2LimitDrive(soft, c->upper - value, pass->invH, pass->biased);
    m2SolveRow(&back, b, upper, &c->upperImpulse, 0.0f, M2_ROW_FREE);
}

void m2WarmStartLimits(const m2JointConstraint* c, const m2JointRow* row, m2JointBodies* b)
{
    m2PushRow(row, b, c->lowerImpulse - c->upperImpulse);
}
