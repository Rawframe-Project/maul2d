// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal declarations for graph_color.c.

#ifndef MAUL2D_SRC_GRAPH_COLOR_H
#define MAUL2D_SRC_GRAPH_COLOR_H

#include "contact_constraint.h"
#include "joint_solver.h"
#include "world_internal.h"

// Clears every body's colors; the step's coloring starts here.
void m2ClearColors(m2World* world);

// Colors the count joints listed in solver.jointOrder, in that order, and
// sets each slot's jointIndex so that a color's joints are contiguous:
// color c holds slots [colorStart[c], colorStart[c + 1]), and the range
// at M2_GRAPH_COLORS is the overflow.
void m2ColorJoints(m2World* world, int32_t count, m2JointConstraint* slots, int32_t* colorStart);

// Colors the contacts after the joints and lists them in solver.colorOrder
// by color, each color's two-point constraints first.
void m2ColorContacts(m2World* world, const m2ContactConstraint* constraints, int32_t count,
                     int32_t* colorStart);

#endif // MAUL2D_SRC_GRAPH_COLOR_H
