// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal declarations for proxies.c: a shape's broadphase box.

#ifndef MAUL2D_SRC_PROXIES_H
#define MAUL2D_SRC_PROXIES_H

#include "world_internal.h"

m2Aabb m2Fatten(m2Aabb aabb);
m2Aabb m2ShapeTightAabb(const m2World* world, int32_t shapeIndex);
// Puts a shape without a proxy into its body's tree, at its body's pose.
void m2InsertProxy(m2World* world, int32_t shapeIndex);
// Sets a treed shape's reach box from its tight box.
void m2SetReachBox(m2World* world, int32_t shapeIndex, m2Aabb tight);
// Sets the reach boxes of the shapes no step moves, after a restore.
void m2ReachBoxesAtRest(m2World* world);
// Whether every treed shape lies inside its fat box and its reach box is the
// one of its pose, for the assertion builds.
M2_NODISCARD bool m2BoxesFit(const m2World* world);
int32_t m2ShapeTreeIndex(const m2World* world, int32_t shapeIndex);
// Refits a treed shape's fat box around its tight box at its body's pose
// when the tight box has left it. Returns whether the box moved.
M2_NODISCARD bool m2RefitProxy(m2World* world, int32_t shapeIndex);
// Refits every treed shape of a body and marks the ones that moved.
void m2RefitBodyProxies(m2World* world, int32_t bodyIndex);
// Marks in solver.leftBoxes which of the body slots [begin, end) move and
// have a shape outside its fat box. Reads the trees and writes each body's
// own mark, so ranges may run at once.
void m2MarkLeavers(m2World* world, int32_t begin, int32_t end);
// Refits the marked bodies: fixed body order, shape-list order within a
// body. A refit changes no other shape's fat box, so marking them all
// first marks the ones a refit in turn would find.
void m2RefitLeavers(m2World* world);
void m2PushMoved(m2World* world, int32_t shapeIndex);

#endif // MAUL2D_SRC_PROXIES_H
