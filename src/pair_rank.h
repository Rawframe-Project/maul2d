// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Which pairs stay when there are more than the table holds.

#ifndef MAUL2D_SRC_PAIR_RANK_H
#define MAUL2D_SRC_PAIR_RANK_H

#include "world_internal.h"

// The pairs that stay, in contacts.pairKeys with contacts.pairRanks beside them. Once full
// it is a heap with the pair that goes first on top.
typedef struct m2PairChoice
{
    m2World* world;
    float dt;
    int32_t count;
    int64_t dropped;
    // From the start of a shape's query on, what the table holds then: the pair that goes
    // first, once so many were dropped that one behind it is not looked at closer.
    bool isLate;
    uint32_t topRank;
    uint64_t topKey;
} m2PairChoice;

// Has to be called before the pairs that a shape's query finds are offered. They come in the
// order of the trees, which is no state, so nothing that hangs on it may be read among them.
void m2StartShape(m2PairChoice* choice);

// Offers a pair. The old list has to lie in contacts.oldPairScratch and solver.touchingScratch.
// Of all pairs offered, in whatever order, those stay that come first:
// 1. What touched in the last step, and of that what touches a body that does not give way.
// 2. What may touch in this step, again such a body first.
// 3. What else is nearest.
// A sensor and what is in it count as touching, and the sensor's body as one that gives way.
// Equal ones go by their keys. For a dropped pair contacts.rests tells when it is looked for
// again.
void m2OfferPair(m2PairChoice* choice, uint64_t key);

// Whether what touches or may touch in this step was dropped.
M2_NODISCARD bool m2ChoiceHurts(const m2PairChoice* choice);

// Whether the old list holds a pair.
M2_NODISCARD bool m2WasPair(const m2World* world, uint64_t key);

// Whether some shape's rest is over, so that the next step has to look for its dropped pairs.
M2_NODISCARD bool m2MustLook(const m2World* world);

// Ends the rest of a body's shapes, for one that was set elsewhere beside the solver.
void m2EndRests(m2World* world, int32_t body);

// Takes the way that each resting shape went in the step off its rest.
void m2SpendRests(m2World* world);

#endif // MAUL2D_SRC_PAIR_RANK_H
