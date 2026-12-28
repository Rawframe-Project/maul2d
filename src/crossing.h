// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bullets that fly free against other bodies that do, and against kinematic
// bodies, once a step, after the solve and the sweep of the other fast bodies:
// every body's way is then the one it went.
//
// A body flies free when it has no contact as the step begins and no joint
// holds it. A bullet with a locked axis does not count as free. Between any
// others the substeps sweep the bullet, against bodies where they are after
// each (ccd.c).
//
// A bullet that meets a body at a part f of the step, before anything else
// that moves, goes on with it as if fixed to it, along that body's own way,
// by the share of the rest that the momentum it brings leaves the two:
// - all of it when the body is kinematic or dominates the bullet;
// - none when the bullet dominates it;
// - else its mass over both masses.
// What lies in the way stops the bullet. A dynamic body goes no further than
// the bullet that it meets, and a kinematic one goes on alone. Velocities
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
// Whether a bullet and another body that moves meet here, so that the
// substeps leave them alone.
M2_NODISCARD bool m2MeetsOnceAStep(const m2World* world, int32_t bullet, int32_t other);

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
