// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Graph coloring: constraints of one color share no dynamic body, so a
// color can be solved in parallel. Joints take their colors first, in
// slot order, then contacts in pair order, from the same per-body masks:
// a color's joints and contacts share no dynamic body either. A color
// holds any number of constraints; only a body already in every color
// sends its next constraint to the serial overflow.

#include "graph_color.h"

#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <string.h>
#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
#endif

void m2ClearColors(m2World* world)
{
    memset(world->solver.colorMasks, 0, (size_t)world->bodies.maxBodyIndex * sizeof(uint32_t));
}

// The lowest color no bit of used marks: M2_GRAPH_COLORS when all are
// taken, since the bit above them is never set.
static int32_t LowestFree(uint32_t used)
{
#if defined(_MSC_VER) && !defined(__clang__)
    unsigned long index;
    (void)_BitScanForward(&index, ~used);
    return (int32_t)index;
#else
    return __builtin_ctz(~used);
#endif
}

// The lowest color neither dynamic body uses yet, M2_GRAPH_COLORS for the
// overflow; the color, or that there was none, is then marked on both.
static int32_t TakeColor(m2World* world, int32_t bodyA, int32_t bodyB)
{
    uint32_t* masks = world->solver.colorMasks;
    bool dynA = world->bodies.types[bodyA] == (uint8_t)m2_dynamicBody;
    bool dynB = world->bodies.types[bodyB] == (uint8_t)m2_dynamicBody;
    uint32_t used = (dynA ? masks[bodyA] : 0u) | (dynB ? masks[bodyB] : 0u);
    int32_t color = LowestFree(used);
    uint32_t mark = color < M2_GRAPH_COLORS ? 1u << color : M2_TOUCHED_MARK;
    if (dynA)
    {
        masks[bodyA] |= mark;
    }
    if (dynB)
    {
        masks[bodyB] |= mark;
    }
    return color;
}

_Static_assert(M2_GRAPH_COLORS < M2_JOINT_TURNS, "a color must leave the marks' bits free");

// The kind of block that takes a joint of these marks.
static int32_t BlockKind(const m2World* world, int32_t joint, uint32_t marks)
{
    bool rope = world->joints.jointType[joint] == (uint8_t)m2_distanceJoint;
    return rope ? m2_ropeBlock : ((marks & M2_JOINT_TURNS) != 0 ? m2_turnBlock : m2_pinBlock);
}

// Colors the solved joints in slot order, leaves the lane mark on those a
// block's lane takes, and lays out each color's blocks and slots.
static void LayOutJoints(m2World* world, m2JointColors* colors)
{
    int32_t laned[m2_jointBlockKinds][M2_GRAPH_COLORS + 1] = {{0}, {0}, {0}};
    int32_t others[M2_GRAPH_COLORS + 1] = {0};
    for (int32_t j = 0; j < world->joints.maxJointIndex; ++j)
    {
        uint32_t marks = world->solver.jointColors[j];
        if (marks == 0)
        {
            continue;
        }
        int32_t color = TakeColor(world, world->joints.jointBodyA[j], world->joints.jointBodyB[j]);
        bool lane = color < M2_GRAPH_COLORS && (marks & M2_JOINT_LANED) != 0;
        uint32_t kept = lane ? marks & (M2_JOINT_LANED | M2_JOINT_TURNS) : 0u;
        world->solver.jointColors[j] = (uint8_t)((uint32_t)color | M2_JOINT_SOLVED | kept);
        laned[BlockKind(world, j, kept)][color] += lane ? 1 : 0;
        others[color] += lane ? 0 : 1;
    }
    m2JointBlock* blocks = (m2JointBlock*)world->solver.jointBlocks;
    colors->blockStart[0] = 0;
    colors->slotStart[0] = 0;
    for (int32_t c = 0; c <= M2_GRAPH_COLORS; ++c)
    {
        colors->slotStart[c + 1] = colors->slotStart[c] + others[c];
    }
    for (int32_t c = 0; c < M2_GRAPH_COLORS; ++c)
    {
        int32_t next = colors->blockStart[c];
        for (int32_t kind = 0; kind < m2_jointBlockKinds; ++kind)
        {
            colors->kindStart[kind][c] = next;
            int32_t count = (laned[kind][c] + M2_JOINT_LANES - 1) / M2_JOINT_LANES;
            for (int32_t b = 0; b < count; ++b, ++next)
            {
                blocks[next].lanes = 0;
                blocks[next].kind = kind;
            }
        }
        colors->blockStart[c + 1] = next;
    }
}

void m2ColorJoints(m2World* world, m2JointConstraint* slots, m2JointColors* colors)
{
    LayOutJoints(world, colors);
    m2JointBlock* blocks = (m2JointBlock*)world->solver.jointBlocks;
    int32_t block[m2_jointBlockKinds][M2_GRAPH_COLORS];
    int32_t slot[M2_GRAPH_COLORS + 1];
    memcpy(block, colors->kindStart, sizeof(block));
    memcpy(slot, colors->slotStart, sizeof(slot));
    for (int32_t j = 0; j < world->joints.maxJointIndex; ++j)
    {
        uint32_t marks = world->solver.jointColors[j];
        if (marks == 0)
        {
            continue;
        }
        uint32_t color = marks & ~(M2_JOINT_SOLVED | M2_JOINT_LANED | M2_JOINT_TURNS);
        if ((marks & M2_JOINT_LANED) == 0)
        {
            slots[slot[color]].jointIndex = j;
            slot[color] += 1;
            continue;
        }
        int32_t* next = &block[BlockKind(world, j, marks)][color];
        m2JointBlock* into = &blocks[*next];
        into->jointIndex[into->lanes] = j;
        into->lanes += 1;
        *next += into->lanes == M2_JOINT_LANES ? 1 : 0;
    }
}

#define EDGE_BODY ((1u << M2_EDGE_BODY_BITS) - 1u)

int32_t m2ColorContacts(m2World* world, int32_t* colorStart, int32_t* twoCount)
{
    uint32_t* masks = world->solver.colorMasks;
    uint64_t* edges = world->contacts.pairScratch;
    const int32_t* pairs = world->contacts.busyPairs;
    int32_t pairCount = world->contacts.busyCount;
    int32_t dummy = world->bodies.bodyCapacity;
    int32_t counts[2][M2_GRAPH_COLORS + 1] = {{0}, {0}}; // of one point, of two
    int32_t count = 0;
    // The pairs come sorted by their first shape, so body A stays the same
    // for several in a row: its colors are held here and written back when
    // another follows. A body that is not dynamic takes no color. As body
    // B, its padding slot gathers colors that body A has too, until the
    // next body A clears it.
    uint32_t held = (uint32_t)dummy;
    uint32_t heldMask = 0;
    masks[dummy] = 0;
    for (int32_t i = 0; i < pairCount; ++i)
    {
        uint64_t edge = edges[i];
        if (edge == 0)
        {
            continue;
        }
        uint32_t a = (uint32_t)edge & EDGE_BODY;
        uint32_t b = (uint32_t)(edge >> M2_EDGE_BODY_BITS) & EDGE_BODY;
        if (a != held)
        {
            masks[held] = heldMask;
            masks[dummy] = 0;
            held = a;
            heldMask = masks[a];
        }
        int32_t color = LowestFree(heldMask | masks[b]);
        uint32_t mark = color < M2_GRAPH_COLORS ? 1u << color : M2_TOUCHED_MARK;
        heldMask |= a != (uint32_t)dummy ? mark : 0u;
        masks[b] |= mark;
        uint32_t two = (uint32_t)(edge >> (2 * M2_EDGE_BODY_BITS + 1));
        counts[two][color] += 1;
        // The solved pairs gather at the front, over edges already read:
        // the pair, its color and whether it has two points.
        edges[count] =
            (uint64_t)(uint32_t)pairs[i] | (uint64_t)(uint32_t)color << 32 | (uint64_t)two << 40;
        count += 1;
    }
    masks[held] = heldMask;
    int32_t cursors[2][M2_GRAPH_COLORS + 1];
    colorStart[0] = 0;
    for (int32_t c = 0; c <= M2_GRAPH_COLORS; ++c)
    {
        twoCount[c] = counts[1][c];
        colorStart[c + 1] = colorStart[c] + counts[0][c] + counts[1][c];
        cursors[1][c] = colorStart[c];
        cursors[0][c] = colorStart[c] + counts[1][c];
    }
    int32_t overflow = colorStart[M2_GRAPH_COLORS];
    for (int32_t k = 0; k < count; ++k)
    {
        uint32_t color = (uint32_t)(edges[k] >> 32) & 0xFFu;
        int32_t* cursor =
            color == M2_GRAPH_COLORS ? &overflow : &cursors[(edges[k] >> 40) & 1u][color];
        world->solver.colorOrder[*cursor] = (int32_t)(uint32_t)edges[k];
        *cursor += 1;
    }
    return count;
}
