// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets that fly free against the other bodies that move, once a step, after
// the solve and the sweep of the other fast bodies: every body's way is then
// the one it went. The substeps have swept each bullet already (ccd.c), against
// bodies where they are after each. What is found here takes the place of that,
// and where nothing is, that stands to the bit. Only bullets are ever placed.
//
// A bullet flies free when it has no contact as the step begins, with a shape
// or a particle, and no joint holds it.
//
// When one meets a body that is kinematic, dominates it, or has at least three
// quarters of its mass at the same dominance, it goes along with that body from
// there to the end of the step, as if fixed to it, whatever touches or holds
// the body. They do not meet when the bullet comes to something else first,
// when that way goes along an axis it is locked against, or when anything is in
// the way, which the body would press it through in the next step. Velocities
// stay, so the next step's contact gives the push.
//
// No bullet reads what another writes, so no order shows.

#ifndef MAUL2D_SRC_CROSSING_H
#define MAUL2D_SRC_CROSSING_H

#include "world_internal.h"

// Lists in solver.meetings the bullets that fly free as the step begins, of the
// bodies at the first movingCount places of solver.movingBodies, and says how
// many.
int32_t m2ListFreeBullets(m2World* world, int32_t movingCount);

// The moving shapes near the bullets' ways, in solver.crossers by the left
// edge of the box around each one's way, which is in broadphase.reachBoxes
// until the step sets those anew.
typedef struct m2Crossers
{
    int32_t count;
    double widest; // of those boxes
} m2Crossers;

// Lists the moving shapes near the ways of the listed bullets.
m2Crossers m2FindCrossers(m2World* world, int32_t movingCount, int32_t bulletCount);
// Finds what each bullet at places [begin, end) of the list meets. Ranges may
// run at once.
void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers);
// Puts the bullets that met something where they end the step, on the calling
// thread.
void m2SettleMeetings(m2World* world, int32_t movingCount, int32_t bulletCount);

#endif // MAUL2D_SRC_CROSSING_H
