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

void m2ClearColors(m2World* world)
{
    uint32_t* masks = world->solver.colorMasks;
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        masks[i] = 0;
    }
}

// The lowest color neither dynamic body uses yet, M2_GRAPH_COLORS for the
// overflow; the color is then marked on both.
static int32_t TakeColor(m2World* world, int32_t bodyA, int32_t bodyB)
{
    uint32_t* masks = world->solver.colorMasks;
    bool dynA = world->bodies.types[bodyA] == (uint8_t)m2_dynamicBody;
    bool dynB = world->bodies.types[bodyB] == (uint8_t)m2_dynamicBody;
    uint32_t used = (dynA ? masks[bodyA] : 0u) | (dynB ? masks[bodyB] : 0u);
    int32_t color = 0;
    while (color < M2_GRAPH_COLORS && (used & (1u << color)) != 0)
    {
        color += 1;
    }
    if (color < M2_GRAPH_COLORS)
    {
        if (dynA)
        {
            masks[bodyA] |= 1u << color;
        }
        if (dynB)
        {
            masks[bodyB] |= 1u << color;
        }
    }
    return color;
}

// Marks a joint in solver.jointColors that a block's lane takes.
#define PLAIN 0x80u

_Static_assert(M2_GRAPH_COLORS < PLAIN, "a color must leave the plain mark's bit free");

// Colors the joints and marks the plain ones, then lays out each color's
// blocks and slots.
static void LayOutJoints(m2World* world, int32_t count, m2JointColors* colors)
{
    int32_t plain[M2_GRAPH_COLORS + 1] = {0};
    int32_t others[M2_GRAPH_COLORS + 1] = {0};
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t j = world->solver.jointOrder[k];
        int32_t color = TakeColor(world, world->joints.jointBodyA[j], world->joints.jointBodyB[j]);
        bool lane = color < M2_GRAPH_COLORS && m2JointIsPlain(world, j);
        world->solver.jointColors[k] = (uint8_t)((uint32_t)color | (lane ? PLAIN : 0u));
        plain[color] += lane ? 1 : 0;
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
        int32_t used = (plain[c] + M2_JOINT_LANES - 1) / M2_JOINT_LANES;
        colors->blockStart[c + 1] = colors->blockStart[c] + used;
        for (int32_t b = 0; b < used; ++b)
        {
            blocks[colors->blockStart[c] + b].lanes = 0;
        }
    }
}

void m2ColorJoints(m2World* world, int32_t count, m2JointConstraint* slots, m2JointColors* colors)
{
    LayOutJoints(world, count, colors);
    m2JointBlock* blocks = (m2JointBlock*)world->solver.jointBlocks;
    int32_t block[M2_GRAPH_COLORS + 1];
    int32_t slot[M2_GRAPH_COLORS + 1];
    memcpy(block, colors->blockStart, sizeof(block));
    memcpy(slot, colors->slotStart, sizeof(slot));
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t j = world->solver.jointOrder[k];
        uint32_t color = world->solver.jointColors[k] & ~PLAIN;
        if ((world->solver.jointColors[k] & PLAIN) == 0)
        {
            slots[slot[color]].jointIndex = j;
            slot[color] += 1;
            continue;
        }
        m2JointBlock* into = &blocks[block[color]];
        into->jointIndex[into->lanes] = j;
        into->lanes += 1;
        block[color] += into->lanes == M2_JOINT_LANES ? 1 : 0;
    }
}

// Where each color's constraints start in colorOrder: a color's two-point
// constraints come before its one-point ones, so each packs into
// contiguous blocks. The overflow keeps pair order.
static void ContactCursors(const m2World* world, const m2ContactConstraint* constraints,
                           int32_t count, int32_t* colorStart, int32_t* twoPoint, int32_t* onePoint)
{
    int32_t counts[M2_GRAPH_COLORS + 1] = {0};
    int32_t twos[M2_GRAPH_COLORS + 1] = {0};
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t color = world->solver.constraintColors[i];
        counts[color] += 1;
        twos[color] += constraints[i].pointCount == 2 ? 1 : 0;
    }
    colorStart[0] = 0;
    for (int32_t c = 0; c <= M2_GRAPH_COLORS; ++c)
    {
        colorStart[c + 1] = colorStart[c] + counts[c];
        twoPoint[c] = colorStart[c];
        onePoint[c] = c < M2_GRAPH_COLORS ? colorStart[c] + twos[c] : colorStart[c];
    }
}

void m2ColorContacts(m2World* world, const m2ContactConstraint* constraints, int32_t count,
                     int32_t* colorStart)
{
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t color = TakeColor(world, constraints[i].bodyA, constraints[i].bodyB);
        world->solver.constraintColors[i] = (uint8_t)color;
    }
    int32_t twoPoint[M2_GRAPH_COLORS + 1];
    int32_t onePoint[M2_GRAPH_COLORS + 1];
    ContactCursors(world, constraints, count, colorStart, twoPoint, onePoint);
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t color = world->solver.constraintColors[i];
        bool first = color == M2_GRAPH_COLORS || constraints[i].pointCount == 2;
        int32_t* cursor = first ? &twoPoint[color] : &onePoint[color];
        world->solver.colorOrder[*cursor] = i;
        *cursor += 1;
    }
}
