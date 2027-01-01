// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Corners that lie against another shape, as where two boxes of a floor meet.

#ifndef MAUL2D_SRC_MOVER_SEAM_H
#define MAUL2D_SRC_MOVER_SEAM_H

#include "distance.h"
#include "query.h"

#include "maul2d/base.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct m2SeamFace
{
    m2Vec2 normal;    // in the shape's body frame
    float separation; // from the face to the mover
} m2SeamFace;

// A mover that nears a corner gets a plane that leans, and is led over the corner by it. A
// corner at a seam is none: the surface goes on in the next shape. Where the nearest point
// of a shape is such a corner, this gives the face that goes on there. Both proxies are in
// the shape's body frame, d is between them. False where the corner is free, where no face
// beside it has the mover outside, and where the mover's middle line is in the shape.
M2_NODISCARD bool m2FaceAtSeam(const m2World* world, int32_t shape, m2QueryFilter filter,
                               const m2DistanceProxy* solid, const m2DistanceProxy* mover,
                               m2DistanceResult d, m2SeamFace* face);

#endif // MAUL2D_SRC_MOVER_SEAM_H
