// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Which shapes may pair, and the search for the pairs of those that moved.

#ifndef MAUL2D_SRC_PAIR_SEARCH_H
#define MAUL2D_SRC_PAIR_SEARCH_H

#include "pair_rank.h"
#include "world_internal.h"

// What the pair rules read of one shape.
typedef struct m2PairSide
{
    uint64_t category;
    uint64_t mask;
    int32_t group;
    int32_t type; // m2ShapeType
    bool sensor;
    uint8_t bodyType; // m2BodyType of its body
} m2PairSide;

m2PairSide m2ShapePairSide(const m2World* world, int32_t shapeIndex);

// Whether the broadphase pairs two shapes of different bodies by their
// kinds, their bodies' types and their filters. The joints between their bodies have the last word
// (m2JointsForbidPair).
M2_NODISCARD bool m2SidesMayPair(const m2PairSide* a, const m2PairSide* b);

// The pairs of the moved shapes with every shape whose fat box meets theirs,
// into pairScratch in any order, each once, and how many. The set does not
// hang on the workers. False when they are more than the table holds, which
// leaves pairScratch without a meaning.
M2_NODISCARD bool m2CollectCandidates(m2World* world, int32_t* count);

// Offers the same pairs one by one, however many there are.
void m2OfferCandidates(m2PairChoice* choice);

// Lists the shapes whose rest is over, before any pair is offered: what is dropped from then on
// is looked for in the next step.
void m2ListLost(m2World* world);

// Offers the pairs that had no room, of the shapes listed: of all of them, or of some by turns
// where they are very many. A pair of two unmoved shapes that the table holds stays without.
void m2OfferLost(m2PairChoice* choice);

#endif // MAUL2D_SRC_PAIR_SEARCH_H
