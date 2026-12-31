// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// One-way shapes: what such a shape holds, asked alike by contacts, sweeps,
// water, casts and the mover. A shape holds what it would push within 45
// degrees of its direction and has not entered deeper than its margin.

#ifndef MAUL2D_SRC_ONE_WAY_H
#define MAUL2D_SRC_ONE_WAY_H

#include "distance.h"
#include "sweep.h"
#include "world_internal.h"

M2_NODISCARD static inline bool m2IsOneWay(const m2World* world, int32_t shape)
{
    m2Vec2 d = world->shapes.shapeOneWay[shape].direction;
    return d.x != 0.0f || d.y != 0.0f;
}

// What the def and the setter take, and the row they make of it.
m2Result m2CheckOneWay(m2Vec2 direction, float margin, bool sensor);
m2OneWay m2MakeOneWay(m2Vec2 direction, float margin);

// Whether shape holds against this push, of unit length: any, unless it is
// one-way. The push and the shape's rotation are in one frame.
M2_NODISCARD bool m2OneWayFaces(const m2World* world, int32_t shape, m2Rot q, m2Vec2 push);

// The same for both shapes of a pair, where push is a's on b.
M2_NODISCARD bool m2OneWayPairFaces(const m2World* world, int32_t a, m2Rot qA, int32_t b, m2Rot qB,
                                    m2Vec2 push);

// How deep the two may overlap for either to begin to hold the other: a
// separation, below zero.
float m2OneWayDepth(const m2World* world, int32_t a, int32_t b);

// Whether a sweep stops b, which nears a as fast as closing, where the two
// are apart like this. A pair of solid shapes stops always. The callers count
// the ways alone: an end that swings in while its body does not come closer is
// left to the contact.
M2_NODISCARD bool m2OneWayStops(const m2World* world, int32_t a, m2Rot qA, int32_t b, m2Rot qB,
                                m2Apart apart, float closing);

// Whether shape holds a proxy d apart from it, both in the shape's frame.
// Where the two overlap so far that no normal is left, the depth along the
// direction decides.
M2_NODISCARD bool m2OneWayHolds(const m2World* world, int32_t shape, const m2DistanceProxy* target,
                                const m2DistanceProxy* other, m2DistanceResult d);

#endif // MAUL2D_SRC_ONE_WAY_H
