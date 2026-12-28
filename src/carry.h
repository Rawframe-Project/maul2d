// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How a bullet goes on from where it met a body that moves (crossing.h), and
// how far that body gets with it.
//
// The bullet keeps its pose in the body's frame. Nothing that holds it gives
// way: a bullet on a joint goes its own way but for what of it goes into the
// body, one with a locked axis goes along the free ones, and what it finds in its way stops it, its
// turn as well as its move. A shape it had a contact with in the step, whether that moves or not,
// lets it no deeper in and keeps it from turning: with a body that goes on it slides along that
// shape, and any other stops with it. Velocities stay, so the next step's contact gives the push.
//
// Every such way goes through one function, GoOn in carry.c, which takes out
// the locked axes, asks the contacts and sweeps what is left. Nothing else
// moves a bullet after its substeps.

#ifndef MAUL2D_SRC_CARRY_H
#define MAUL2D_SRC_CARRY_H

#include "distance.h"
#include "sweep.h"
#include "world_internal.h"

// The moving shapes near the bullets' ways, in solver.crossers by the left
// edge of the box around each one's way, which is in broadphase.reachBoxes
// until the step sets those anew.
typedef struct m2Crossers
{
    int32_t count;
    double widest; // of those boxes
} m2Crossers;

// A bullet and what it meets.
typedef struct m2Meeting
{
    int32_t bullet; // bodies
    int32_t target;
    m2BodySweep bulletWay;
    m2BodySweep targetWay;
} m2Meeting;

// Where a bullet that met something ends the step, to *xf, and how far along
// its way the body it met gets with it. `settled` says that each body's place
// on its way is known, in solver.impacts.
float m2PlaceBullet(m2World* world, int32_t bullet, bool settled, m2Crossers movers,
                    m2Transform* xf);
// Whether the body goes on whatever the bullet does: a kinematic one, and one
// on a joint, which going back would tear.
M2_NODISCARD bool m2GoesOn(const m2World* world, int32_t body);

// What both finding an impact and going on from it ask.

// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most. Measures the shapes the first time.
m2SweepSize m2BodySize(m2World* world, int32_t body);
// The place up to which two shapes that near each other by `closing` along
// their gap in a whole way are surely apart; past every way when they do not.
float m2NextPlace(float t, float gap, float closing);
// Whether a shape that goes from one pose to another can stop a center that
// goes from one place to another: any but a chain segment met from behind.
M2_NODISCARD bool m2PassesChain(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from,
                                m2Transform after, m2Pos2 to);
// Whether a shape could stop a bullet with one of its own: the two could pair,
// and no joint keeps the bodies apart.
M2_NODISCARD bool m2MayStop(const m2World* world, int32_t bullet, int32_t bulletShape,
                            int32_t shape);
// The first place in the list of crossers whose box begins no further left
// than x.
int32_t m2FirstCrosser(const m2World* world, int32_t count, double x);

#endif // MAUL2D_SRC_CARRY_H
