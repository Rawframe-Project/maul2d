// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal declarations for proxies.c: a shape's broadphase box.

#ifndef MAUL2D_SRC_PROXIES_H
#define MAUL2D_SRC_PROXIES_H

#include "world_internal.h"

// How far a new fat box goes past its shape's reach box, in meters. It decides
// when a box is renewed and which pairs are looked at, never which contacts a
// step has. The sweeps of particles, and of bullets in the substeps, ask the
// trees as the step found them, so what they meet of a shape that moves can
// depend on it.
#define M2_BOX_MARGIN 0.1

// A shape's tight box, grown so that two shapes whose reach boxes are apart
// have no contact, given its body's origin.
m2Aabb m2ReachBox(m2Aabb tight, m2Pos2 origin);
m2Aabb m2ShapeTightAabb(const m2World* world, int32_t shapeIndex);
// Puts a shape without a proxy into its body's tree, at its body's pose.
void m2InsertProxy(m2World* world, int32_t shapeIndex);
// Sets a treed shape's reach box from its tight box.
void m2SetReachBox(m2World* world, int32_t shapeIndex, m2Aabb tight);
// Sets the reach boxes of the shapes no step moves, after a restore.
void m2ReachBoxesAtRest(m2World* world);
// Whether the reach box of every treed shape is the one of its pose and lies
// inside its fat box, for the assertion builds.
M2_NODISCARD bool m2BoxesFit(const m2World* world);
int32_t m2ShapeTreeIndex(const m2World* world, int32_t shapeIndex);
// Refits a treed shape's fat box around its reach box at its body's pose
// when its reach box has left it. Returns whether the box moved.
M2_NODISCARD bool m2RefitProxy(m2World* world, int32_t shapeIndex);
// Refits every treed shape of a body and marks the ones that moved.
void m2RefitBodyProxies(m2World* world, int32_t bodyIndex);
// Marks in solver.leftBoxes which of the body slots [begin, end) move and
// have a shape whose reach box is not inside its fat box. Reads the trees and writes each body's
// own mark, so ranges may run at once.
void m2MarkLeavers(m2World* world, int32_t begin, int32_t end);
// Refits the marked bodies: fixed body order, shape-list order within a
// body. A refit changes no other shape's fat box, so marking them all
// first marks the ones a refit in turn would find.
void m2RefitLeavers(m2World* world);
void m2PushMoved(m2World* world, int32_t shapeIndex);

#endif // MAUL2D_SRC_PROXIES_H
