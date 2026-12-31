// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A walk through a tree along a straight way: the leaves whose boxes a segment meets,
// or a shape that moves along it, the nearer branch first. A caller that wants the
// closest hit shortens the way at each one, and what lies past it is not visited.

#ifndef MAUL2D_SRC_TREE_SWEEP_H
#define MAUL2D_SRC_TREE_SWEEP_H

#include "core.h"
#include "dynamic_tree.h"

#include <math.h>

typedef struct m2TreeSweep
{
    const m2TreeNode* nodes;
    m2Aabb box; // around what is left of the way, with the room beside it
    m2Pos2 origin;
    double dx; // the whole way
    double dy;
    double room; // how far beside the way a box still counts
    bool stout;  // the way is short beside the room: its box is all there is to test
    int32_t top;
    int32_t stack[M2_TREE_STACK_CAPACITY];
} m2TreeSweep;

// Leaves only the first `fraction` of the way.
static inline void m2TreeShortenSweep(m2TreeSweep* s, float fraction)
{
    double x = s->origin.x + (double)fraction * s->dx;
    double y = s->origin.y + (double)fraction * s->dy;
    s->box.lowerBound.x = (x < s->origin.x ? x : s->origin.x) - s->room;
    s->box.lowerBound.y = (y < s->origin.y ? y : s->origin.y) - s->room;
    s->box.upperBound.x = (x > s->origin.x ? x : s->origin.x) + s->room;
    s->box.upperBound.y = (y > s->origin.y ? y : s->origin.y) + s->room;
}

static inline void m2TreeBeginSweep(m2TreeSweep* s, const m2DynamicTree* tree,
                                    const m2TreeNode* nodes, m2Pos2 origin, m2Vec2 way, double room,
                                    float fraction)
{
    s->nodes = nodes;
    s->origin = origin;
    s->dx = (double)way.x;
    s->dy = (double)way.y;
    s->room = room;
    s->stout = fabs(s->dx) + fabs(s->dy) < 4.0 * room;
    s->top = 0;
    m2TreeShortenSweep(s, fraction);
    if (tree->root != M2_NULL_NODE)
    {
        s->stack[s->top++] = tree->root;
    }
}

// Whether a box lies apart from what is left of the way: a box axis or the normal of the
// way separates them (the separating axis test for a segment and a box). Everything runs
// in f64, so worlds far from the origin cull exactly.
M2_NODISCARD static inline bool m2TreeSweepMisses(const m2TreeSweep* s, m2Aabb box)
{
    if (!m2Aabb_Overlaps(s->box, box))
    {
        return true;
    }
    if (s->stout)
    {
        return false;
    }
    // Twice the box's center from the origin of the way, and its extents.
    double cx = (box.lowerBound.x - s->origin.x) + (box.upperBound.x - s->origin.x);
    double cy = (box.lowerBound.y - s->origin.y) + (box.upperBound.y - s->origin.y);
    double ex = (box.upperBound.x - box.lowerBound.x) + 2.0 * s->room;
    double ey = (box.upperBound.y - box.lowerBound.y) + 2.0 * s->room;
    return fabs(cx * s->dy - cy * s->dx) > ex * fabs(s->dy) + ey * fabs(s->dx);
}

// Orders boxes along the way by their centers.
static inline double m2TreeSweepAlong(const m2TreeSweep* s, m2Aabb box)
{
    return (box.lowerBound.x + box.upperBound.x) * s->dx +
           (box.lowerBound.y + box.upperBound.y) * s->dy;
}

// The next leaf that what is left of the way meets. Returns false at the end.
// The answer of a cast must not depend on the order of the leaves, which only decides
// how soon the way gets short.
M2_NODISCARD static inline bool m2TreeNextSweep(m2TreeSweep* s, int32_t* leaf)
{
    while (s->top > 0)
    {
        int32_t index = s->stack[--s->top];
        const m2TreeNode* node = s->nodes + index;
        if (m2TreeSweepMisses(s, node->aabb))
        {
            continue;
        }
        if (node->height == 0)
        {
            *leaf = index;
            return true;
        }
        M2_ASSERT(s->top + 2 <= M2_TREE_STACK_CAPACITY);
        bool swap = !s->stout && m2TreeSweepAlong(s, s->nodes[node->child2].aabb) <
                                     m2TreeSweepAlong(s, s->nodes[node->child1].aabb);
        s->stack[s->top++] = swap ? node->child1 : node->child2;
        s->stack[s->top++] = swap ? node->child2 : node->child1;
    }
    return false;
}

#endif // MAUL2D_SRC_TREE_SWEEP_H
