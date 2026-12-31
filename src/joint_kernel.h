// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint kernel: runs the solver's stages on eight revolute or eight
// distance joints at a time, giving each the bits the scalar solver
// (joint_revolute.c, joint_distance.c, joint_row.c) would.

#ifndef MAUL2D_SRC_JOINT_KERNEL_H
#define MAUL2D_SRC_JOINT_KERNEL_H

#include "world_internal.h"

#include <stdbool.h>
#include <stdint.h>

#define M2_JOINT_LANES 8

// What a block's joints are, and which of its rows count.
typedef enum m2JointBlockKind
{
    m2_pinBlock = 0,  // revolute joints without a spring, a motor or a limit
    m2_turnBlock = 1, // revolute joints with some of them (m2JointTurns)
    m2_ropeBlock = 2, // distance joints (m2JointRopes)
    m2_jointBlockKinds
} m2JointBlockKind;

// Up to M2_JOINT_LANES joints of one kind that share no dynamic body. Unused
// lanes point at the dummy body slot (index bodyCapacity) and carry no mass,
// so they solve nothing.
typedef struct m2JointBlock
{
    int32_t lanes;
    int32_t kind; // m2JointBlockKind
    bool springs; // some lane has a spring
    bool limits;  // some lane has a limit or a range
    int32_t jointIndex[M2_JOINT_LANES];
    int32_t bodyA[M2_JOINT_LANES];
    int32_t bodyB[M2_JOINT_LANES];
    uint8_t writeA[M2_JOINT_LANES]; // the body is dynamic, so the lane writes it back
    uint8_t writeB[M2_JOINT_LANES];
    float invMassA[M2_JOINT_LANES];
    float invIA[M2_JOINT_LANES];
    float invMassB[M2_JOINT_LANES];
    float invIB[M2_JOINT_LANES];
    float armAX[M2_JOINT_LANES]; // the arms and the gap at prepare
    float armAY[M2_JOINT_LANES];
    float armBX[M2_JOINT_LANES];
    float armBY[M2_JOINT_LANES];
    float gapX[M2_JOINT_LANES];
    float gapY[M2_JOINT_LANES];
    float biasRate[M2_JOINT_LANES]; // the softness of the point rows, or of a rod and a range
    float massScale[M2_JOINT_LANES];
    float impulseScale[M2_JOINT_LANES];
    float impulseX[M2_JOINT_LANES]; // a distance joint's is along its line
    float impulseY[M2_JOINT_LANES];
} m2JointBlock;

// The rows of the angle, for a block that turns.
typedef struct m2JointTurns
{
    float hasSpring[M2_JOINT_LANES]; // 1 or 0
    float hasMotor[M2_JOINT_LANES];
    float hasLimit[M2_JOINT_LANES];
    float limitIsSoft[M2_JOINT_LANES];
    float angle[M2_JOINT_LANES]; // past the joint's zero at prepare
    float lower[M2_JOINT_LANES];
    float upper[M2_JOINT_LANES];
    float motorSpeed[M2_JOINT_LANES];
    float maxMotorImpulse[M2_JOINT_LANES];
    float springPull[M2_JOINT_LANES]; // mass scale times bias rate
    float springMassScale[M2_JOINT_LANES];
    float springImpulseScale[M2_JOINT_LANES];
    float limitPull[M2_JOINT_LANES]; // of a soft limit
    float limitMassScale[M2_JOINT_LANES];
    float limitImpulseScale[M2_JOINT_LANES];
    float springImpulse[M2_JOINT_LANES];
    float motorImpulse[M2_JOINT_LANES];
    float lowerImpulse[M2_JOINT_LANES];
    float upperImpulse[M2_JOINT_LANES];
} m2JointTurns;

// The rows along the line of the anchors, for a block of distance joints.
typedef struct m2JointRopes
{
    float hasRest[M2_JOINT_LANES];  // 1 or 0: it is drawn to its length
    float isSpring[M2_JOINT_LANES]; // by a spring, which pulls in every pass
    float hasRange[M2_JOINT_LANES];
    float length[M2_JOINT_LANES];
    float lower[M2_JOINT_LANES];
    float upper[M2_JOINT_LANES];
    float springPull[M2_JOINT_LANES]; // mass scale times bias rate
    float springMassScale[M2_JOINT_LANES];
    float springImpulseScale[M2_JOINT_LANES];
    float lowerImpulse[M2_JOINT_LANES];
    float upperImpulse[M2_JOINT_LANES];
} m2JointRopes;

// What a block has beside its point rows, by its kind.
typedef union m2JointBlockRows
{
    m2JointTurns turns;
    m2JointRopes ropes;
} m2JointBlockRows;

// The rows are read as the block's kind says.
void m2WarmStartJointBlock(m2World* world, const m2JointBlock* block, const m2JointBlockRows* rows);
void m2SolveJointBlock(m2World* world, m2JointBlock* block, m2JointBlockRows* rows, bool biased,
                       float invH);

#endif // MAUL2D_SRC_JOINT_KERNEL_H
