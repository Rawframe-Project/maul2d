// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets that fly free against the other bodies that move, once a step, after
// the solve and the sweep of the other fast bodies: every body's way is then
// the one it went. The substeps have swept each bullet already (ccd.c), against
// bodies where they are after each. What is found here takes the place of that,
// and where nothing is, that stands.
//
// A body flies free when it has no contact as the step begins and no joint
// holds it. A bullet with a locked axis does not count as free.
//
// A bullet that meets a body at a part f of the step goes on with it as if
// fixed to it, along that body's own way:
// - to its end when the body is kinematic, dominates the bullet, or does not
//   fly free and is no lighter than the bullet: it goes its whole way;
// - by its mass over both masses of what is left when it flies free: that is
//   the share of the momentum that takes both, and it waits there, too;
// - not at all when the bullet dominates a body that flies free: both stay.
// A lighter body that does not fly free is not met here. A body that waits
// while something touches or holds it would tear that, or press the bullet
// through it.
//
// They do not meet when the bullet comes to something else first, or when
// anything is in its way with the body: the body would wait at a bullet with
// something behind it, and press it through that in the next step. Velocities
// stay, so the next step's contact gives the push.
//
// Three passes, so that no order shows: each bullet finds its impact and
// writes nothing else; each impact limits how far its body gets; then the
// bullets are placed, one that met a body later than that body gets at its
// impact, and the bodies last.

#ifndef MAUL2D_SRC_CROSSING_H
#define MAUL2D_SRC_CROSSING_H

#include "world_internal.h"

// Marks in solver.flies the bodies without a contact, as the step begins.
void m2MarkFreeBodies(m2World* world);

// The moving shapes near the bullets' ways, in solver.crossers by the left
// edge of the box around each one's way, which is in broadphase.reachBoxes
// until the step sets those anew.
typedef struct m2Crossers
{
    int32_t count;
    double widest; // of those boxes
} m2Crossers;

// Lists the moving shapes near the bullets' ways, for the bodies at the first
// movingCount places of solver.movingBodies.
m2Crossers m2FindCrossers(m2World* world, int32_t movingCount);
// Finds the first impact of each bullet at places [begin, end) into
// solver.impacts. Ranges may run at once.
void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers);
// Settles the impacts, on the calling thread.
void m2SettleImpacts(m2World* world, int32_t movingCount);

#endif // MAUL2D_SRC_CROSSING_H
