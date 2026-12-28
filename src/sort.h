// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Sorts in place. The C library's sort may take memory of its own, which a
// step and a restore must not.

#ifndef MAUL2D_SRC_SORT_H
#define MAUL2D_SRC_SORT_H

#include <stdint.h>

// Sort count values ascending. Equal ones are alike, so any sort gives the
// same array.
void m2SortKeys(uint64_t* keys, int32_t count);
void m2SortIndices(int32_t* indices, int32_t count);

#endif // MAUL2D_SRC_SORT_H
