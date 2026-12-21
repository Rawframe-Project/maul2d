// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contact constraints: building them from the manifolds, grouping them
// into lane blocks by graph color, and running the solver stages.

#ifndef MAUL2D_SRC_CONTACT_SOLVER_H
#define MAUL2D_SRC_CONTACT_SOLVER_H

#include "contact_constraint.h"
#include "solver_base.h"
#include "world_internal.h"

#include <stddef.h>

// A step's contact work: the constraints, their colors and blocks.
typedef struct m2ContactPlan
{
    m2ContactConstraint* constraints;
    int32_t count;
    int32_t colorStart[M2_GRAPH_COLORS + 2]; // the last range is the overflow
    int32_t blockStart[M2_GRAPH_COLORS + 1];
    m2Softness soft[2]; // between dynamic bodies, and against an anchored one
    float invH;
    bool reversed; // points in reverse order this substep
} m2ContactPlan;

// Lists the pairs solved this step, in pair order, with their bodies,
// masses and point counts. Returns how many.
int32_t m2SelectContacts(m2World* world, m2ContactConstraint* constraints);

// Colors the selected constraints, after the joints, and lays out the
// colored ones in blocks; the blocks are filled by m2PrepareContactBlocks.
void m2PlanContacts(m2World* world, m2ContactPlan* plan, float h);

// Prepares the constraints of blocks [begin, end) and packs them.
void m2PrepareContactBlocks(m2World* world, const m2ContactPlan* plan, int32_t begin, int32_t end);

// Prepares the overflow's constraints [begin, end), counted from its start.
void m2PrepareContactOverflow(m2World* world, const m2ContactPlan* plan, int32_t begin,
                              int32_t end);

// Runs a stage over blocks [begin, end); blocks of one color share no
// dynamic body.
void m2RunContactBlocks(m2World* world, const m2ContactPlan* plan, m2ContactStage stage,
                        int32_t begin, int32_t end);

// Runs a stage over the overflow, serially in pair order.
void m2RunContactOverflow(m2World* world, const m2ContactPlan* plan, m2ContactStage stage);

// Bytes of the constraint scratch: a contact constraint per pair, then a
// joint constraint per joint.
size_t m2ConstraintScratchBytes(int32_t pairCapacity, int32_t jointCapacity);

// Bytes of the block scratch for a pair capacity.
size_t m2ContactBlockScratchBytes(int32_t pairCapacity);

#endif // MAUL2D_SRC_CONTACT_SOLVER_H
