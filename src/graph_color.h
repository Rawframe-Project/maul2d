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

// Where a step's colored joints went: color c holds the joints that lanes take in
// blocks [blockStart[c], blockStart[c + 1]), each kind of them from kindStart[kind][c] on, and the
// others in slots [slotStart[c], slotStart[c + 1]). The slot range at M2_GRAPH_COLORS is the
// overflow, whatever lanes would take included, in slot order.
typedef struct m2JointColors
{
    int32_t blockStart[M2_GRAPH_COLORS + 1];
    int32_t kindStart[m2_jointBlockKinds][M2_GRAPH_COLORS];
    int32_t slotStart[M2_GRAPH_COLORS + 2];
} m2JointColors;

// Colors the joints m2SelectJoints marked, in slot order, and sets the
// joint index of each block lane and slot.
void m2ColorJoints(m2World* world, m2JointConstraint* slots, m2JointColors* colors);

// What the coloring needs of a pair, in one word: the bodies whose colors
// it takes, the padding slot at bodyCapacity standing for one that is not
// dynamic, and its 1 or 2 points. A pair that is not solved is 0. The
// selection leaves them in contacts.pairScratch, one a pair, where the
// coloring uses them up.
#define M2_EDGE_BODY_BITS 31

static inline uint64_t m2ContactEdge(int32_t bodyA, int32_t bodyB, int32_t pointCount)
{
    return (uint64_t)(uint32_t)bodyA | (uint64_t)(uint32_t)bodyB << M2_EDGE_BODY_BITS |
           (uint64_t)(uint32_t)pointCount << (2 * M2_EDGE_BODY_BITS);
}

// Colors the solved contacts after the joints, in pair order, and lists
// their pairs in solver.colorOrder by color, each color's two-point ones
// first: twoCount[c] of them. The overflow keeps pair order. Returns how
// many are solved.
int32_t m2ColorContacts(m2World* world, int32_t* colorStart, int32_t* twoCount);

// Above the colors' bits: the body has a contact or a joint that no color shows,
// since those in the overflow do not take one.
#define M2_TOUCHED_MARK (1u << 31)
_Static_assert(M2_GRAPH_COLORS < 31, "the mark must not be taken for a color");

// Whether the step solves a contact of a dynamic body, or a joint, once both are
// colored.
M2_NODISCARD static inline bool m2IsColored(const m2World* world, int32_t body)
{
    return world->solver.colorMasks[body] != 0;
}

#endif // MAUL2D_SRC_GRAPH_COLOR_H
