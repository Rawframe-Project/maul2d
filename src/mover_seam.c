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

// How far off the surface has to be free for it to go on.
#define OFF_THE_FACE 0.012f

// How deep a round foot may sink into a gap that is none to it.
#define SINK 0.001f

// The cosine of the sharpest bend, 45 degrees, at which one surface goes on in the next.
#define BEND 0.7f

static float Dot(m2Vec2 a, m2Vec2 b)
{
    return a.x * b.x + a.y * b.y;
}

// Whether a shape can be a piece of a surface. A dynamic body gives way.
M2_NODISCARD static bool IsPiece(const m2World* world, int32_t shape)
{
    return world->bodies.types[world->shapes.shapeBody[shape]] != (uint8_t)m2_dynamicBody;
}

// A face that begins at a corner, in the frame of the shape with the corner.
typedef struct Next
{
    m2Vec2 normal;
    m2Vec2 on;   // along the face, from the corner
    float gap;   // from the corner to the face
    float rise;  // how much the face turns toward the mover
    float apart; // from the mover to the face, drawn through the corner
} Next;

// A corner of a shape with one of the two faces that meet there, and what the other pieces
// that begin there are to the mover.
typedef struct Corner
{
    int32_t shape;
    const m2DistanceProxy* mover;
    m2Vec2 at;
    m2Vec2 middle; // the point of the mover's middle line that is nearest
    m2Vec2 normal; // of the corner's own face
    m2Vec2 on;     // along that face, past the corner
    float radius;  // of the shape
    float reach;   // the longest gap
    float held;    // the shortest gap to a face that holds the mover
    float passed;  // the shortest gap to a face that the mover has left behind
    bool isInRow;  // whether the mover is in a one-way piece that lets it by
    Next next;     // of the faces that hold the mover, the one that rises most
} Corner;

// What a face that begins at a corner is to the mover.
typedef enum Hold
{
    hold_not,    // the mover is over the corner itself, or too deep
    hold_passed, // the mover is past the far end
    hold_letsBy, // the piece is solid from the other side only
    hold_holds,
} Hold;

static m2Transform FrameOf(const m2World* world, int32_t shape)
{
    return world->bodies.transforms[world->shapes.shapeBody[shape]];
}

// What is in one body frame, in another.
static m2DistanceProxy InFrame(m2DistanceProxy proxy, m2Transform from, m2Transform to)
{
    m2Vec2 off = {(float)(from.p.x - to.p.x), (float)(from.p.y - to.p.y)};
    m2Rot back = {to.q.c, -to.q.s};
    for (int32_t i = 0; i < proxy.count; ++i)
    {
        m2Vec2 p = m2RotateVec2(from.q, proxy.points[i]);
        proxy.points[i] = m2RotateVec2(back, (m2Vec2){off.x + p.x, off.y + p.y});
    }
    return proxy;
}

// Whether a shape that is solid on one side only, a one-way shape or a chain's link, is open
// to what comes against n, a normal in the body frame of `frame`.
M2_NODISCARD static bool IsOpenTo(const m2World* world, int32_t shape, int32_t frame, m2Vec2 n)
{
    m2Vec2 push = m2RotateVec2(FrameOf(world, frame).q, n);
    m2Rot q = FrameOf(world, shape).q;
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shape];
    bool isBehind =
        g->type == m2_chainSegmentShape && Dot(m2RotateVec2(q, m2SolidSide(g)), push) < BEND;
    return isBehind || !m2OneWayFaces(world, shape, q, push);
}

// How far the mover is off a face that goes through the corner.
static float OffFace(const Corner* corner, m2Vec2 n)
{
    float low = FLT_MAX;
    for (int32_t i = 0; i < corner->mover->count; ++i)
    {
        low = m2MinF(low, Dot(n, corner->mover->points[i]));
    }
    return low - Dot(n, corner->at) - corner->radius - corner->mover->radius;
}

// Whether a piece lets the mover by: a link that it is behind, and a one-way shape by its
// own rule.
M2_NODISCARD static bool LetsBy(const m2World* world, int32_t piece, const Corner* corner)
{
    m2DistanceProxy there =
        InFrame(*corner->mover, FrameOf(world, corner->shape), FrameOf(world, piece));
    if (!m2IsOneWay(world, piece))
    {
        return m2ChainGhostSide(world, piece, &there);
    }
    m2DistanceProxy solid = m2GeometryProxy(&world->shapes.shapeGeometry[piece]);
    return !m2OneWayHolds(world, piece, &solid, &there, m2ShapeDistance(&solid, &there));
}

// The one rule for which faces count: those that hold this mover where it is.
M2_NODISCARD static Hold HoldOf(const m2World* world, int32_t piece, const Corner* corner,
                                const Next* face, float end)
{
    m2Vec2 off = {corner->middle.x - corner->at.x, corner->middle.y - corner->at.y};
    float past = Dot(off, face->on);
    if (past <= 0.0f)
    {
        return hold_not;
    }
    if (LetsBy(world, piece, corner))
    {
        return hold_letsBy;
    }
    if (past > end)
    {
        return hold_passed;
    }
    // A one-way shape lets a mover in, so there the depth is for the caller to judge.
    bool isDeep = face->apart < -LIP && !m2IsOneWay(world, corner->shape);
    return isDeep ? hold_not : hold_holds;
}

typedef enum Ask
{
    ask_gaps,  // how near the faces begin
    ask_next,  // which one of the nearest counts
    ask_solid, // whether a piece stands on the line
} Ask;

// Gaps that differ by less are the same.
#define ALIKE 0.001f

// Whether a face rises more. Faces that rise alike may differ in the last bits of the normal,
// so those decide, and not which one was found first.
M2_NODISCARD static bool IsHigher(const Next* face, const Next* than)
{
    if (face->rise != than->rise)
    {
        return face->rise > than->rise;
    }
    return face->normal.x != than->normal.x ? face->normal.x < than->normal.x
                                            : face->normal.y < than->normal.y;
}

// Takes what the faces of a piece are for a corner.
static void TakeFaces(const m2World* world, int32_t piece, const m2DistanceProxy* solid, Ask ask,
                      Corner* corner)
{
    for (int32_t i = 0; i < (solid->count > 1 ? solid->count : 0); ++i)
    {
        m2Vec2 a = solid->points[i];
        m2Vec2 b = solid->points[i + 1 < solid->count ? i + 1 : 0];
        m2Vec2 e = {b.x - a.x, b.y - a.y};
        float length = sqrtf(Dot(e, e));
        e = (m2Vec2){e.x / length, e.y / length};
        m2Vec2 m = {e.y, -e.x};
        float above = Dot(m, a) + solid->radius - Dot(m, corner->at);
        float side = Dot(e, corner->on) > 0.0f ? 1.0f : -1.0f;
        e = (m2Vec2){side * e.x, side * e.y};
        float start = m2MinF(Dot(e, a), Dot(e, b)) - Dot(e, corner->at);
        float end = start + length;
        Next face = {m, e, m2MaxF(start, 0.0f), Dot(e, corner->normal), OffFace(corner, m)};
        if (!(Dot(m, corner->normal) >= BEND) || m2AbsF(above) > LIP || end <= ALIKE ||
            face.gap > corner->reach || IsOpenTo(world, piece, corner->shape, m))
        {
            continue;
        }
        Hold hold = HoldOf(world, piece, corner, &face, end);
        if (ask == ask_next)
        {
            bool isNext = hold == hold_holds && face.gap <= corner->held + ALIKE &&
                          IsHigher(&face, &corner->next);
            corner->next = isNext ? face : corner->next;
            continue;
        }
        corner->held = hold == hold_holds ? m2MinF(corner->held, face.gap) : corner->held;
        corner->passed = hold == hold_passed ? m2MinF(corner->passed, face.gap) : corner->passed;
        corner->isInRow = corner->isInRow || (hold == hold_letsBy && m2IsOneWay(world, piece));
    }
}

// Whether a piece stands on a line. A mover walks inside a one-way shape and behind a link:
// those are no step.
M2_NODISCARD static bool IsInTheWay(const m2World* world, int32_t piece,
                                    const m2DistanceProxy* solid, const m2DistanceProxy* line,
                                    const Corner* corner)
{
    return !m2IsOneWay(world, piece) &&
           m2ShapeDistance(solid, line).distance - solid->radius <= LIP &&
           !LetsBy(world, piece, corner);
}

// Walks the other pieces near a line of the shape's body frame.
M2_NODISCARD static bool WalkPieces(const m2World* world, m2QueryFilter filter, m2Vec2 from,
                                    m2Vec2 to, Ask ask, Corner* corner)
{
    m2Transform xf = FrameOf(world, corner->shape);
    m2Vec2 a = m2RotateVec2(xf.q, from);
    m2Vec2 b = m2RotateVec2(xf.q, to);
    const double reach = (double)LIP;
    m2Aabb box = {
        {xf.p.x + (double)m2MinF(a.x, b.x) - reach, xf.p.y + (double)m2MinF(a.y, b.y) - reach},
        {xf.p.x + (double)m2MaxF(a.x, b.x) + reach, xf.p.y + (double)m2MaxF(a.y, b.y) + reach}};
    const m2DistanceProxy line = {.points = {from, to}, .count = 2};
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t], box);
        int32_t other;
        while (m2TreeNextQuery(&cursor, &other))
        {
            if (other == corner->shape || world->shapes.shapeAlive[other] == 0 ||
                !m2QueryBlocks(world, other, filter) || !IsPiece(world, other))
            {
                continue;
            }
            m2DistanceProxy solid = InFrame(m2GeometryProxy(&world->shapes.shapeGeometry[other]),
                                            FrameOf(world, other), xf);
            if (ask == ask_solid)
            {
                if (IsInTheWay(world, other, &solid, &line, corner))
                {
                    return true;
                }
            }
            else
            {
                TakeFaces(world, other, &solid, ask, corner);
            }
        }
    }
    return false;
}

// Finds what the faces that begin at a corner are to the mover, and the one that counts.
static void FindNext(const m2World* world, m2QueryFilter filter, Corner* corner)
{
    m2Vec2 far = {corner->at.x + corner->reach * corner->on.x,
                  corner->at.y + corner->reach * corner->on.y};
    (void)WalkPieces(world, filter, corner->at, far, ask_gaps, corner);
    if (corner->held < FLT_MAX)
    {
        (void)WalkPieces(world, filter, corner->at, far, ask_next, corner);
    }
}

// Whether something stands on the face that the surface goes on in.
M2_NODISCARD static bool IsStep(const m2World* world, m2QueryFilter filter, Corner* corner)
{
    const Next* next = &corner->next;
    m2Vec2 off = {corner->at.x + OFF_THE_FACE * next->normal.x,
                  corner->at.y + OFF_THE_FACE * next->normal.y};
    m2Vec2 far = {off.x + corner->reach * next->on.x, off.y + corner->reach * next->on.y};
    return WalkPieces(world, filter, off, far, ask_solid, corner);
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
    // A round foot of radius r spans a gap of g when it sinks g * g / 8 r into it.
    float gap = m2MinF(sqrtf(8.0f * SINK * mover->radius), 0.05f);
    // The faces that meet in the corner, each with the way on from it; both sides of a
    // segment.
    m2Vec2 ends[2] = {solid->points[corner > 0 ? corner - 1 : solid->count - 1],
                      solid->points[corner + 1 < solid->count ? corner + 1 : 0]};
    float best = -FLT_MAX;
    bool isOut = false;
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Vec2 on = {p.x - ends[i].x, p.y - ends[i].y};
        float length = sqrtf(Dot(on, on));
        on = (m2Vec2){on.x / length, on.y / length};
        m2Vec2 n = i == 0 ? (m2Vec2){on.y, -on.x} : (m2Vec2){-on.y, on.x};
        if (IsOpenTo(world, shape, shape, n))
        {
            continue;
        }
        Corner at = {.shape = shape,
                     .mover = mover,
                     .at = p,
                     .middle = d.pointB,
                     .normal = n,
                     .on = on,
                     .radius = solid->radius,
                     .reach = gap,
                     .held = FLT_MAX,
                     .passed = FLT_MAX,
                     .next = {.rise = -FLT_MAX}};
        FindNext(world, filter, &at);
        // What the mover left behind nearer by than what holds it now is between the two.
        bool isHeld = at.held < FLT_MAX && at.held <= at.passed + ALIKE;
        if (isHeld && at.next.apart > best && !IsStep(world, filter, &at))
        {
            best = at.next.apart;
            *face = (m2SeamFace){at.next.normal, best};
        }
        // A one-way shape has no sides, so one in a row lets by what the next one lets by.
        bool isRow = at.isInRow && m2IsOneWay(world, shape);
        isOut = isOut || (!isHeld && (at.passed < FLT_MAX || isRow));
    }
    if (best == -FLT_MAX && isOut)
    {
        *face = (m2SeamFace){d.normal, FLT_MAX};
        return true;
    }
    return best > -FLT_MAX;
}
