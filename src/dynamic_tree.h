// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase tree over fat leaf boxes: an index-based node pool,
// AVL balanced. Every field is POD and snapshot state: the tree shape
// depends on the operation history, so rollback restores these arrays
// byte for byte instead of rebuilding them.

#ifndef MAUL2D_SRC_DYNAMIC_TREE_H
#define MAUL2D_SRC_DYNAMIC_TREE_H

#include "maul2d/core_math.h"

#include <stdbool.h>

#define M2_NULL_NODE (-1)

// World-space AABB in f64.
typedef struct m2Aabb
{
    m2Pos2 lowerBound;
    m2Pos2 upperBound;
} m2Aabb;

typedef struct m2TreeNode
{
    m2Aabb aabb; // fat for leaves, union for interior nodes
    int32_t child1;
    int32_t child2;
    int32_t parent;   // the next free node while the node is free
    int32_t height;   // leaf = 0, free = -1
    int32_t userData; // leaf payload: the shape index; -1 on interior nodes
    int32_t pad;      // zero; keeps sizeof equal to the sum of the members
} m2TreeNode;

_Static_assert(sizeof(m2Aabb) == 32, "m2Aabb must be padding-free");
_Static_assert(sizeof(m2TreeNode) == 56, "m2TreeNode must be padding-free");

// POD scalars + caller-owned node array: the world snapshots this struct
// and the node block byte for byte.
typedef struct m2DynamicTree
{
    int32_t root;
    int32_t nodeCount;
    int32_t nodesUsed; // the lowest mark from which on every node is m2TreeFreshNode
    int32_t freeList;
} m2DynamicTree;

// Nodes are allocated by the world (snapshot block); the tree functions
// take (tree, nodes) explicitly so the struct stays flat POD.
// A node never taken, as the world's creation leaves it: free, and linked
// to the node after it. The free list ends in these, in ascending order.
static inline m2TreeNode m2TreeFreshNode(int32_t index, int32_t nodeCapacity)
{
    m2TreeNode node = {0};
    node.parent = index + 1 < nodeCapacity ? index + 1 : M2_NULL_NODE;
    node.height = -1;
    return node;
}

// Returns the new proxy (node) index, or M2_NULL_NODE when the pool is
// exhausted. The caller owns fattening: aabb passed here is stored as-is.
int32_t m2TreeInsert(m2DynamicTree* tree, m2TreeNode* nodes, m2Aabb aabb, int32_t userData);

void m2TreeRemove(m2DynamicTree* tree, m2TreeNode* nodes, int32_t proxy);

// Moves a leaf to a new box (the caller decided the tight box escaped
// the fat one): in place when the move stays near, by reinsertion
// otherwise. The proxy index stays the same.
void m2TreeMove(m2DynamicTree* tree, m2TreeNode* nodes, int32_t proxy, m2Aabb aabb);

// A query over the leaves overlapping an AABB: the cursor lives on the
// caller's stack and yields each leaf's userData once. The order follows
// the tree's shape, which depends on its history: a caller that keeps only
// some hits keeps them with m2TreeKeepLowest, so what it keeps depends
// only on which leaves overlap.
#define M2_TREE_STACK_CAPACITY 256
typedef struct m2TreeCursor
{
    const m2TreeNode* nodes;
    m2Aabb aabb;
    int32_t top;
    int32_t stack[M2_TREE_STACK_CAPACITY];
} m2TreeCursor;

void m2TreeBeginQuery(m2TreeCursor* cursor, const m2DynamicTree* tree, const m2TreeNode* nodes,
                      m2Aabb aabb);
// Writes the next overlapping leaf's userData and returns true, or
// returns false when the query is exhausted.
M2_NODISCARD bool m2TreeNextQuery(m2TreeCursor* cursor, int32_t* userData);

// Offers value to kept, the lowest values offered so far in ascending
// order, at most capacity of them (*count): a full set drops its largest
// for a lower value and ignores a higher one.
void m2TreeKeepLowest(int32_t* kept, int32_t* count, int32_t capacity, int32_t value);

M2_NODISCARD static inline bool m2Aabb_Overlaps(m2Aabb a, m2Aabb b)
{
    return a.lowerBound.x <= b.upperBound.x && a.lowerBound.y <= b.upperBound.y &&
           b.lowerBound.x <= a.upperBound.x && b.lowerBound.y <= a.upperBound.y;
}

M2_NODISCARD static inline m2Aabb m2Aabb_Union(m2Aabb a, m2Aabb b)
{
    m2Aabb c;
    c.lowerBound.x = a.lowerBound.x < b.lowerBound.x ? a.lowerBound.x : b.lowerBound.x;
    c.lowerBound.y = a.lowerBound.y < b.lowerBound.y ? a.lowerBound.y : b.lowerBound.y;
    c.upperBound.x = a.upperBound.x > b.upperBound.x ? a.upperBound.x : b.upperBound.x;
    c.upperBound.y = a.upperBound.y > b.upperBound.y ? a.upperBound.y : b.upperBound.y;
    return c;
}

M2_NODISCARD static inline bool m2Aabb_Contains(m2Aabb outer, m2Aabb inner)
{
    return outer.lowerBound.x <= inner.lowerBound.x && outer.lowerBound.y <= inner.lowerBound.y &&
           inner.upperBound.x <= outer.upperBound.x && inner.upperBound.y <= outer.upperBound.y;
}

#endif // MAUL2D_SRC_DYNAMIC_TREE_H
