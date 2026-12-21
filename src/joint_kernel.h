// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint kernel: runs the solver's stages on eight plain revolute
// joints at a time, giving each the bits the scalar solver
// (joint_revolute.c, joint_row.c) would.

#ifndef MAUL2D_SRC_JOINT_KERNEL_H
#define MAUL2D_SRC_JOINT_KERNEL_H

#include "world_internal.h"

#include <stdbool.h>
#include <stdint.h>

#define M2_JOINT_LANES 8

// Up to M2_JOINT_LANES revolute joints with no motor, limit or spring,
// that share no dynamic body. Unused lanes point at the dummy body slot
// (index bodyCapacity) and carry no mass, so they solve nothing.
typedef struct m2JointBlock
{
    int32_t lanes;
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
    float biasRate[M2_JOINT_LANES]; // the point rows' softness
    float massScale[M2_JOINT_LANES];
    float impulseScale[M2_JOINT_LANES];
    float impulseX[M2_JOINT_LANES];
    float impulseY[M2_JOINT_LANES];
} m2JointBlock;

void m2WarmStartJointBlock(m2World* world, const m2JointBlock* block);
void m2SolveJointBlock(m2World* world, m2JointBlock* block, bool biased);

#endif // MAUL2D_SRC_JOINT_KERNEL_H
