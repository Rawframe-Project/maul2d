// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets against bodies that move, once a step, after the solve and the
// sweep of the other fast bodies: every body's way is then the one it went.
//
// A bullet that meets a body at a part f of the step, before anything else
// that moves, goes on with it along that body's own way, by the share of the
// rest that the momentum it brings leaves the two:
// - all of it when the body is kinematic or dominates the bullet;
// - none when the bullet dominates it or has a locked axis that it pushes;
// - else its mass over both masses, and a dynamic body goes no further than
//   the bullet that it meets.
// A body on a joint goes on whatever the bullet does, since going back would
// tear the joint: it takes the bullet along when it is no lighter.
//
// The bullet keeps its pose in the body's frame. Nothing that holds it gives
// way: a bullet on a joint stays where it was met, one with a locked axis
// goes along the free ones, and what it finds in its way stops it, its turn
// as well as its move. A shape it had a contact with in the step, whether
// that moves or not, lets it no deeper in and keeps it from turning: with a
// body that goes on it slides along that shape, and any other stops with it.
// Velocities stay, so the next step's contact gives the push.
//
// Three passes, so that no order shows: each bullet finds its impact and
// writes nothing else; each impact limits how far its body gets; then the
// bullets are placed, one that met a body later than that body gets at its
// impact. Poses are written once all are known.

#ifndef MAUL2D_SRC_CROSSING_H
#define MAUL2D_SRC_CROSSING_H

#include "world_internal.h"

// The moving shapes near the bullets' ways, in solver.crossers by the left
// edge of the box around each one's way, which is in broadphase.reachBoxes
// until the step sets those anew.
typedef struct m2Crossers
{
    int32_t count;
    double widest; // of those boxes
} m2Crossers;

// Lists them for the bodies at the first movingCount places of
// solver.movingBodies.
m2Crossers m2FindCrossers(m2World* world, int32_t movingCount);
// Finds the first impact of each bullet at places [begin, end) into
// solver.impacts. Ranges may run at once.
void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers);
// Settles the impacts, on the calling thread.
void m2SettleImpacts(m2World* world, int32_t movingCount);

#endif // MAUL2D_SRC_CROSSING_H
