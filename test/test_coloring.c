// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The contact coloring (src/graph_color.h) against the plain rule it stands
// for: in pair order, each contact takes the lowest color that neither of
// its dynamic bodies has yet. Two contacts of one color that shared a body
// would have two workers write it at once.

#include "graph_color.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    BODIES = 48,
    PAIRS = 600
};

typedef struct Pair
{
    int32_t a; // BODIES for a body that is not dynamic
    int32_t b;
    int32_t points; // 0 for a pair that is not solved
} Pair;

static uint32_t s_seed;

static int32_t Random(int32_t below)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return (int32_t)((s_seed >> 8) % (uint32_t)below);
}

// Runs of one first body, as a list sorted by shape has them, that come
// back to a body of several shapes later on. The first bodies of the list
// meet in so many pairs that they run out of colors.
static void FillPairs(Pair* pairs, int32_t bodies)
{
    int32_t a = 0;
    for (int32_t i = 0; i < PAIRS; ++i)
    {
        if (Random(4) == 0)
        {
            a = Random(6) == 0 ? BODIES : Random(bodies);
        }
        int32_t b = a;
        while (b == a)
        {
            b = a != BODIES && Random(6) == 0 ? BODIES : Random(bodies);
        }
        pairs[i] = (Pair){a, b, Random(3)};
    }
}

// The plain rule. Lists the pairs color by color, two-point ones first,
// and the overflow in pair order; returns how many are solved.
static int32_t ColorPlainly(const Pair* pairs, const uint32_t* taken, int32_t* order,
                            int32_t* colorStart)
{
    uint32_t used[BODIES + 1];
    int32_t colors[PAIRS];
    memcpy(used, taken, sizeof(used));
    for (int32_t i = 0; i < PAIRS; ++i)
    {
        uint32_t both = (pairs[i].a == BODIES ? 0u : used[pairs[i].a]) |
                        (pairs[i].b == BODIES ? 0u : used[pairs[i].b]);
        colors[i] = -1;
        for (int32_t c = 0; pairs[i].points > 0 && c <= M2_GRAPH_COLORS && colors[i] < 0; ++c)
        {
            colors[i] = c == M2_GRAPH_COLORS || (both & (1u << c)) == 0 ? c : -1;
        }
        if (colors[i] >= 0 && colors[i] < M2_GRAPH_COLORS)
        {
            used[pairs[i].a] |= 1u << colors[i];
            used[pairs[i].b] |= 1u << colors[i];
        }
    }
    int32_t count = 0;
    for (int32_t c = 0; c <= M2_GRAPH_COLORS; ++c)
    {
        colorStart[c] = count;
        for (int32_t pass = 0; pass < 2; ++pass)
        {
            for (int32_t i = 0; i < PAIRS; ++i)
            {
                int32_t mine = c == M2_GRAPH_COLORS ? 0 : 2 - pairs[i].points;
                if (colors[i] == c && mine == pass)
                {
                    order[count] = i;
                    count += 1;
                }
            }
        }
    }
    colorStart[M2_GRAPH_COLORS + 1] = count;
    return count;
}

// Where a pair of the test stands in the pair list: others, which sleep, lie
// between them.
static int32_t PlaceOf(int32_t pair)
{
    return pair + pair / 7;
}

static void TestContactsTakeTheLowestFreeColor(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = BODIES;
    def.shapeCapacity = 256;
    m2World* world = NewWorld(&def);
    CHECK(world->contacts.pairCapacity >= PlaceOf(PAIRS), "the world has room for the pairs");
    int32_t overflowed = 0;
    int32_t wrong = 0;
    for (int32_t round = 0; round < 200; ++round)
    {
        s_seed = (uint32_t)round + 1u;
        Pair pairs[PAIRS];
        FillPairs(pairs, round % 2 == 0 ? BODIES : 12);
        uint32_t taken[BODIES + 1] = {0}; // the joints' colors
        for (int32_t i = 0; i < BODIES; ++i)
        {
            taken[i] = Random(5) == 0 ? 1u << Random(M2_GRAPH_COLORS) : 0u;
        }
        memcpy(world->solver.colorMasks, taken, sizeof(taken));
        for (int32_t i = 0; i < PAIRS; ++i)
        {
            world->contacts.pairScratch[i] =
                pairs[i].points == 0 ? 0 : m2ContactEdge(pairs[i].a, pairs[i].b, pairs[i].points);
            world->contacts.busyPairs[i] = PlaceOf(i);
        }
        world->contacts.busyCount = PAIRS;
        int32_t colorStart[M2_GRAPH_COLORS + 2];
        int32_t twoCount[M2_GRAPH_COLORS + 1];
        int32_t count = m2ColorContacts(world, colorStart, twoCount);

        int32_t order[PAIRS];
        int32_t starts[M2_GRAPH_COLORS + 2];
        int32_t expected = ColorPlainly(pairs, taken, order, starts);
        bool same = count == expected && memcmp(colorStart, starts, sizeof(starts)) == 0;
        for (int32_t k = 0; same && k < expected; ++k)
        {
            same = world->solver.colorOrder[k] == PlaceOf(order[k]);
        }
        for (int32_t c = 0; same && c < M2_GRAPH_COLORS; ++c)
        {
            int32_t twos = 0;
            for (int32_t k = starts[c]; k < starts[c + 1]; ++k)
            {
                twos += pairs[order[k]].points == 2 ? 1 : 0;
            }
            same = twoCount[c] == twos;
        }
        wrong += same ? 0 : 1;
        overflowed += starts[M2_GRAPH_COLORS + 1] > starts[M2_GRAPH_COLORS] ? 1 : 0;
    }
    CHECK(wrong == 0, "every contact has the color and the place of the plain rule");
    CHECK(overflowed > 0 && overflowed < 200, "with some rounds past the last color");
    world->contacts.busyCount = 0;
    m2DestroyWorld(world);
}

int main(void)
{
    TestContactsTakeTheLowestFreeColor();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
