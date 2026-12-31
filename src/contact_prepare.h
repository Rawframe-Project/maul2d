// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Preparing contacts for the solver, eight at a time.

#ifndef MAUL2D_SRC_CONTACT_PREPARE_H
#define MAUL2D_SRC_CONTACT_PREPARE_H

#include "contact_constraint.h"
#include "contact_kernel.h"
#include "solver_base.h"
#include "world_internal.h"

// Fills lanes [0, count) of a block from as many constraints, whose pairs,
// bodies, masses and point counts are set, and their manifolds. pointCount is the most points one
// of them has. The softness is soft[0] between dynamic bodies and soft[1] against an anchored one.
// What the lanes from count on hold is not defined.
void m2PrepareContactLanes(const m2World* world, const m2ContactConstraint* constraints,
                           const m2Softness soft[2], int32_t count, int32_t pointCount,
                           m2ContactBlock* block);

// Brings a block up to this step whose lanes held the same pairs, order, at
// the last one, when every one of their contacts went on whole
// (contacts.unchangedPairs) and none bounces: only the gaps and the impulses
// follow, which gives the bits m2PrepareContactLanes would.
void m2RefreshContactLanes(const m2World* world, const int32_t* order, m2ContactBlock* block);

#endif // MAUL2D_SRC_CONTACT_PREPARE_H
