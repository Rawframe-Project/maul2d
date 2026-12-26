// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Kept contacts (kept_contact.h) that go on unchanged but for their
// separations, eight at once. In a pile at rest nearly all of them do.

#ifndef MAUL2D_SRC_KEPT_LANES_H
#define MAUL2D_SRC_KEPT_LANES_H

#include "world_internal.h"

#define M2_KEPT_LANES 8

// Up to M2_KEPT_LANES pairs whose last contact was a kept one.
typedef struct m2KeptGroup
{
    int32_t count;
    int32_t pairs[M2_KEPT_LANES]; // their places in the pair list now
    int32_t old[M2_KEPT_LANES];   // and in the last step's
} m2KeptGroup;

// Lets those contacts of a group go on that do so for sure: writes the
// manifold and the kept contact m2ContactGoesOn would, to the bit, and
// sets a pair's done. The others are left as they were.
void m2KeptGroupGoesOn(m2World* world, const m2KeptGroup* group, bool done[M2_KEPT_LANES]);

#endif // MAUL2D_SRC_KEPT_LANES_H
