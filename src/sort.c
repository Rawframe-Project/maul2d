// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "sort.h"

// Heap sorts: the largest value left goes to the end of what is left.

static void SiftKeyDown(uint64_t* keys, int32_t size, int32_t i)
{
    uint64_t moved = keys[i];
    for (int32_t child = 2 * i + 1; child < size; child = 2 * i + 1)
    {
        if (child + 1 < size && keys[child] < keys[child + 1])
        {
            child += 1;
        }
        if (moved >= keys[child])
        {
            break;
        }
        keys[i] = keys[child];
        i = child;
    }
    keys[i] = moved;
}

void m2SortKeys(uint64_t* keys, int32_t count)
{
    for (int32_t i = count / 2 - 1; i >= 0; --i)
    {
        SiftKeyDown(keys, count, i);
    }
    for (int32_t last = count - 1; last > 0; --last)
    {
        uint64_t most = keys[0];
        keys[0] = keys[last];
        keys[last] = most;
        SiftKeyDown(keys, last, 0);
    }
}

static void SiftIndexDown(int32_t* indices, int32_t size, int32_t i)
{
    int32_t moved = indices[i];
    for (int32_t child = 2 * i + 1; child < size; child = 2 * i + 1)
    {
        if (child + 1 < size && indices[child] < indices[child + 1])
        {
            child += 1;
        }
        if (moved >= indices[child])
        {
            break;
        }
        indices[i] = indices[child];
        i = child;
    }
    indices[i] = moved;
}

void m2SortIndices(int32_t* indices, int32_t count)
{
    for (int32_t i = count / 2 - 1; i >= 0; --i)
    {
        SiftIndexDown(indices, count, i);
    }
    for (int32_t last = count - 1; last > 0; --last)
    {
        int32_t most = indices[0];
        indices[0] = indices[last];
        indices[last] = most;
        SiftIndexDown(indices, last, 0);
    }
}
