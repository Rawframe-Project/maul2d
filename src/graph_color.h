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

// Where a step's colored joints went: color c holds the plain joints in
// blocks [blockStart[c], blockStart[c + 1]) and the others in slots
// [slotStart[c], slotStart[c + 1]). The slot range at M2_GRAPH_COLORS is
// the overflow, plain joints included, in slot order.
typedef struct m2JointColors
{
    int32_t blockStart[M2_GRAPH_COLORS + 1];
    int32_t slotStart[M2_GRAPH_COLORS + 2];
} m2JointColors;

// Colors the count joints listed in solver.jointOrder, in that order, and
// sets the joint index of each block lane and slot.
void m2ColorJoints(m2World* world, int32_t count, m2JointConstraint* slots, m2JointColors* colors);

// Colors the contacts after the joints and lists them in solver.colorOrder
// by color, each color's two-point constraints first.
void m2ColorContacts(m2World* world, const m2ContactConstraint* constraints, int32_t count,
                     int32_t* colorStart);

#endif // MAUL2D_SRC_GRAPH_COLOR_H
