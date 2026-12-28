// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A body's way over a step, and what the sweeps along it ask: poses on it,
// gaps between shapes at given poses, and the step's contacts.

#ifndef MAUL2D_SRC_SWEEP_H
#define MAUL2D_SRC_SWEEP_H

#include "distance.h"
#include "world_internal.h"

#define M2_TOI_ITERATIONS 20
#define M2_TOI_TARGET     0.005f // stop one slop short of the surface

// A body's way over a step: its center goes straight, and it turns evenly.
typedef struct m2BodySweep
{
    m2Pos2 center0; // where the center of mass began
    double moveX;   // the center's move
    double moveY;
    m2Rot q0;   // the rotation it began with
    float turn; // its turn, radians
    m2Vec2 localCenter;
} m2BodySweep;

// The way of a body that the solver has just moved, up to where it is.
m2BodySweep m2StepSweep(const m2World* world, int32_t body);
m2Transform m2SweepPose(const m2BodySweep* s, float t);
// The farthest of a shape's core points from c: a turn moves its surface
// toward anything no faster than that point, since the radius turns with
// the core.
float m2CoreReach(const m2ShapeGeometry* g, m2Vec2 c);
// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most. Measures the shapes the first time.
m2SweepSize m2BodySize(m2World* world, int32_t body);
// The gap between two proxies at their poses, and the way from the first to
// the second across it, in the world; (0, 0) when their cores overlap.
typedef struct m2Apart
{
    float gap;
    m2Vec2 normal;
} m2Apart;

m2Apart m2ApartAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                       m2Transform xfB);
// The gap alone.
float m2GapAtPoses(const m2DistanceProxy* a, m2Transform xfA, const m2DistanceProxy* b,
                   m2Transform xfB);
// The place of two shapes' pair whose contact has points this step, or -1.
int32_t m2TouchingPair(const m2World* world, int32_t a, int32_t b);
// How far a world point lies from the line of a chain segment whose body is
// at a pose: positive or zero on the solid side, negative on the ghost side.
float m2ChainSide(const m2ShapeGeometry* g, m2Transform xf, m2Pos2 wp);
// Whether the step does not move a body: it is static, asleep, or kinematic
// without a velocity.
M2_NODISCARD bool m2BodyStands(const m2World* world, int32_t body);

#endif // MAUL2D_SRC_SWEEP_H
