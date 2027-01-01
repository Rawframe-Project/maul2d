// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Corners that lie against another shape, as where two boxes of a floor meet.

#include "mover_seam.h"

#include "distance.h"
#include "one_way.h"
#include "solver_base.h"

#include "maul2d/base.h"

#include <float.h>
#include <math.h>

// The highest lip that still makes one surface of two shapes.
#define LIP 0.005f

// How far off a corner a face has to be free to go on there.
#define OFF_THE_FACE 0.012f

// How deep a round foot may sink into a gap that is none to it.
#define SINK 0.001f

static float Dot(m2Vec2 a, m2Vec2 b)
{
    return a.x * b.x + a.y * b.y;
}

// Whether a shape can be a piece of a surface. A dynamic body gives way, and a chain sees to
// its own corners.
M2_NODISCARD static bool IsPiece(const m2World* world, int32_t shape)
{
    return world->bodies.types[world->shapes.shapeBody[shape]] != (uint8_t)m2_dynamicBody &&
           world->shapes.shapeGeometry[shape].type != m2_chainSegmentShape;
}

// Whether a one-way shape is solid on another side than the one that looks along n, a normal
// in the shape's body frame.
M2_NODISCARD static bool IsOpenTo(const m2World* world, int32_t shape, m2Vec2 n)
{
    return m2IsOneWay(world, shape) && Dot(n, world->shapes.shapeOneWay[shape].direction) < 0.9f;
}

// Whether another piece is at a line of the shape's body frame. A one-way shape is one where
// it holds a mover off along n, or never for a zero n.
M2_NODISCARD static bool IsCovered(const m2World* world, int32_t shape, m2QueryFilter filter,
                                   m2Vec2 n, m2Vec2 from, m2Vec2 to)
{
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shape]];
    m2Vec2 a = m2RotateVec2(xf.q, from);
    m2Vec2 b = m2RotateVec2(xf.q, to);
    const double reach = (double)LIP;
    m2Aabb box = {
        {xf.p.x + (double)m2MinF(a.x, b.x) - reach, xf.p.y + (double)m2MinF(a.y, b.y) - reach},
        {xf.p.x + (double)m2MaxF(a.x, b.x) + reach, xf.p.y + (double)m2MaxF(a.y, b.y) + reach}};
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t], box);
        int32_t other;
        while (m2TreeNextQuery(&cursor, &other))
        {
            if (other == shape || world->shapes.shapeAlive[other] == 0 ||
                !m2QueryBlocks(world, other, filter) || !IsPiece(world, other))
            {
                continue;
            }
            m2Transform at = world->bodies.transforms[world->shapes.shapeBody[other]];
            m2Vec2 off = {(float)(xf.p.x - at.p.x), (float)(xf.p.y - at.p.y)};
            m2Rot back = {at.q.c, -at.q.s};
            if (IsOpenTo(world, other, m2RotateVec2(back, m2RotateVec2(xf.q, n))))
            {
                continue;
            }
            m2DistanceProxy line = {.count = 2};
            line.points[0] = m2RotateVec2(back, (m2Vec2){off.x + a.x, off.y + a.y});
            line.points[1] = m2RotateVec2(back, (m2Vec2){off.x + b.x, off.y + b.y});
            m2DistanceProxy solid = m2GeometryProxy(&world->shapes.shapeGeometry[other]);
            if (m2ShapeDistance(&solid, &line).distance - solid.radius <= LIP)
            {
                return true;
            }
        }
    }
    return false;
}

// How far the mover is off a shape's face, whose normal is n, at one of the shape's corners.
static float OffFace(const m2DistanceProxy* solid, const m2DistanceProxy* mover, m2Vec2 corner,
                     m2Vec2 n)
{
    float low = FLT_MAX;
    for (int32_t i = 0; i < mover->count; ++i)
    {
        low = m2MinF(low, Dot(n, mover->points[i]));
    }
    return low - Dot(n, corner) - solid->radius - mover->radius;
}

bool m2FaceAtSeam(const m2World* world, int32_t shape, m2QueryFilter filter,
                  const m2DistanceProxy* solid, const m2DistanceProxy* mover, m2DistanceResult d,
                  m2SeamFace* face)
{
    m2Vec2 p = d.pointA;
    int32_t corner = -1;
    for (int32_t i = 0; i < solid->count; ++i)
    {
        corner = solid->points[i].x == p.x && solid->points[i].y == p.y ? i : corner;
    }
    bool isIn = d.normal.x == 0.0f && d.normal.y == 0.0f;
    if (isIn || corner < 0 || solid->count < 2 || solid->radius > LIP || !IsPiece(world, shape))
    {
        return false;
    }
    // The faces that meet in the corner, each with the way on from it; both sides of a
    // segment. A round foot of radius r spans a gap of g when it sinks g * g / 8 r into it.
    float gap = m2MinF(sqrtf(8.0f * SINK * mover->radius), 0.05f);
    m2Vec2 ends[2] = {solid->points[corner > 0 ? corner - 1 : solid->count - 1],
                      solid->points[corner + 1 < solid->count ? corner + 1 : 0]};
    float best = -FLT_MAX;
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Vec2 on = {p.x - ends[i].x, p.y - ends[i].y};
        float length = sqrtf(Dot(on, on));
        on = (m2Vec2){on.x / length, on.y / length};
        m2Vec2 n = i == 0 ? (m2Vec2){on.y, -on.x} : (m2Vec2){-on.y, on.x};
        float apart = OffFace(solid, mover, p, n);
        if (apart < -LIP || apart <= best || IsOpenTo(world, shape, n))
        {
            continue;
        }
        m2Vec2 next = {p.x + gap * on.x, p.y + gap * on.y};
        m2Vec2 off = {p.x + OFF_THE_FACE * n.x, p.y + OFF_THE_FACE * n.y};
        m2Vec2 offNext = {next.x + OFF_THE_FACE * n.x, next.y + OFF_THE_FACE * n.y};
        // A mover walks inside a one-way shape that stands on the face: that is no step.
        const m2Vec2 none = {0.0f, 0.0f};
        if (IsCovered(world, shape, filter, n, p, next) &&
            !IsCovered(world, shape, filter, none, off, offNext))
        {
            best = apart;
            *face = (m2SeamFace){n, apart};
        }
    }
    return best > -FLT_MAX;
}
