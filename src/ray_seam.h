// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at the place where two shapes meet. Each shape takes a ray into its own body's frame
// and rounds it there, so a ray at the very seam of two may pass both by a hair, one on its
// left and one on its right, and go through a floor that has no hole.
//
// A shape alone cannot tell: a ray that runs along a floor a hair above it passes each tile
// by a hair as well, and has to run on. What tells them apart is the neighbor. So a shape
// passed by a hair counts only where another is passed by a hair on the other side.

#ifndef MAUL2D_SRC_RAY_SEAM_H
#define MAUL2D_SRC_RAY_SEAM_H

#include "world_internal.h"

// A ray hit in one shape's frame (ray_cast.c).
typedef struct m2LocalHit
{
    m2Vec2 point; // body-local
    m2Vec2 normal;
    float fraction; // of the local ray length parameter (0..maxFraction)
    bool hit;
} m2LocalHit;
m2LocalHit m2RayCastGeometry(const m2ShapeGeometry* geometry, m2Vec2 p1, m2Vec2 d,
                             float maxFraction);

// A ray keeps the nearest so many that it passes by a hair on each side.
#define M2_NEAR_PASSES 16

// The part of the way, from 0 to 1, on which a ray is beside a shape that it misses by no
// more than it was rounded, or whose edge it misses so and then comes in by its side.
typedef struct m2NearPass
{
    float from;
    float to;
    m2Vec2 normal; // of the face that it would have come in by, in the body's frame
    bool isLeft;   // the shape is on the left of the ray
    bool stops;    // it comes to the shape from the front, and does not only run beside it
    bool isBehind; // a link of a chain that the ray comes to from behind
    bool isHit;    // the ray comes in farther on
    bool isSensor; // a sensor and a solid shape make no floor
    int32_t shape;
} m2NearPass;

typedef struct m2RaySeams
{
    int32_t counts[2];
    m2NearPass passes[2][M2_NEAR_PASSES];
} m2RaySeams;

static inline void m2ClearSeams(m2RaySeams* seams)
{
    seams->counts[0] = 0;
    seams->counts[1] = 0;
}

// Whether a ray passes a shape by a hair, or an edge of it before it hits (ray_cast.c).
M2_NODISCARD bool m2PassesNear(const m2ShapeGeometry* geometry, m2Vec2 p1, m2Vec2 d, m2LocalHit hit,
                               m2NearPass* pass);

// Keeps a pass, in whatever order they come.
void m2KeepPass(m2RaySeams* seams, m2NearPass pass);

// The next shape that stops a ray between two: the one of them that the ray comes to last.
// Each is given once, with the place where both are, and in no order. `*place` begins at 0.
// False after the last.
M2_NODISCARD bool m2NextSeam(const m2RaySeams* seams, int32_t* place, m2NearPass* hit);

#endif // MAUL2D_SRC_RAY_SEAM_H
