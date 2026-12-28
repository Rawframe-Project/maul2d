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
// carry.h has what holds the bullet on that way.
//
// A bullet on a joint does not take part. Whatever moved it here would tear
// it off, so its substeps sweep it against the bodies that move (ccd.c).
//
// Three passes, so that no order shows: each bullet finds its impact and
// writes nothing else; each impact limits how far its body gets; then the
// bullets are placed, one that met a body later than that body gets at its
// impact. Poses are written once all are known.

#ifndef MAUL2D_SRC_CROSSING_H
#define MAUL2D_SRC_CROSSING_H

#include "carry.h"
#include "world_internal.h"

// Lists the moving shapes near the bullets' ways, for the bodies at the first
// movingCount places of solver.movingBodies.
m2Crossers m2FindCrossers(m2World* world, int32_t movingCount);
// Finds the first impact of each bullet at places [begin, end) into
// solver.impacts. Ranges may run at once.
void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers);
// Settles the impacts, on the calling thread.
void m2SettleImpacts(m2World* world, int32_t movingCount);

#endif // MAUL2D_SRC_CROSSING_H
