// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal shape layout and geometry kernels.

#ifndef MAUL2D_SRC_GEOMETRY_H
#define MAUL2D_SRC_GEOMETRY_H

#include "dynamic_tree.h"

#include "maul2d/shape.h"

#include <math.h> // sqrtf: IEEE-exact, allowed
#include <string.h>

// Tagged geometry union. Writers must memset the whole struct first so
// union tail bytes are deterministic in snapshots.
typedef struct m2ShapeGeometry
{
    int32_t type; // m2ShapeType
    union
    {
        m2Circle circle;
        m2Capsule capsule;
        m2Polygon polygon;
        m2Segment segment;
        m2ChainSegment chainSegment;
    };
} m2ShapeGeometry;

_Static_assert(sizeof(m2Polygon) == 136, "polygon layout is ABI");
_Static_assert(sizeof(m2ShapeGeometry) == 140, "geometry union must be padding-free");

M2_NODISCARD bool m2ValidateCircle(const m2Circle* circle);
M2_NODISCARD bool m2ValidateCapsule(const m2Capsule* capsule);
M2_NODISCARD bool m2ValidateSegment(const m2Segment* segment);
// m2ValidatePolygon is internal; the validator family is not public API.
M2_NODISCARD bool m2ValidatePolygon(const m2Polygon* polygon);

// The same checks with the status a call returns: coordinates or a radius
// past M2_LOCAL_LIMIT, or a polygon past M2_MAX_POLYGON_VERTICES, are
// m2_errorLimit, and a NaN, a null shape or one within the bounds that
// fails the rest (a radius below the slop, a short edge, a concave or
// clockwise polygon) is m2_errorInvalid. The rest is judged only within
// the bounds, where its arithmetic means something.
m2Result m2CheckCircle(const m2Circle* circle);
m2Result m2CheckCapsule(const m2Capsule* capsule);
m2Result m2CheckSegment(const m2Segment* segment);
m2Result m2CheckPolygon(const m2Polygon* polygon);

// The linear slop: the distance below which two points are one.
#define M2_LINEAR_SLOP 0.005f

// A polygon built from vertices, a count and a radius: normals computed
// from the edges, unused slots zeroed. Count 0 when they do not make a
// polygon.
m2Polygon m2BuildPolygon(const m2Vec2* points, int32_t count, float radius);

// A polygon as the library builds it from the caller's vertices, count
// and radius: normals computed from the edges, unused slots zeroed. Count
// 0 when they do not make a polygon. A caller's polygon carries normals
// too, which nothing checked, so every polygon a world keeps goes through
// this.
m2Polygon m2CanonicalPolygon(const m2Polygon* polygon);

// Rebuilds a polygon geometry from its vertices; other shapes stay as
// they are. False when the vertices do not make a polygon.
M2_NODISCARD bool m2CanonicalizeGeometry(m2ShapeGeometry* geometry);

// Whether a geometry is one the library would keep: each shape passes its
// creation check, a chain segment's ghosts are finite, and a polygon is
// exactly its canonical form. Restore asks this of every live shape.
M2_NODISCARD bool m2GeometryIsCanonical(const m2ShapeGeometry* geometry);

m2Aabb m2ComputeShapeAabb(const m2ShapeGeometry* geometry, m2Transform xf);

// The larger of two magnitudes.
static inline double m2Farther(double a, double b)
{
    double x = fabs(a);
    double y = fabs(b);
    return x > y ? x : y;
}

// What tells cheaply that a body cannot be fast: how thin a shape is, and
// how far any of it lies from its body's origin, at most. A shape has some
// extent, so its reach is above 0.
typedef struct m2SweepSize
{
    float thinnest;
    float reach;
} m2SweepSize;

float m2ShapeThinnest(const m2ShapeGeometry* g);
m2SweepSize m2MeasureSweepSize(const m2ShapeGeometry* geometry);

m2MassData m2ComputeShapeMass(const m2ShapeGeometry* geometry, float density);

// --- Contact manifolds -------------------------------------------
// Everything is expressed in body A's local frame:
// the f64 body positions are differenced exactly once to build the
// relative transform, then all contact math runs in f32 near the origin.

typedef struct m2ManifoldPoint
{
    m2Vec2 anchorA;      // contact point in body A's frame
    m2Vec2 anchorB;      // same point in body B's frame
    float separation;    // negative = penetration; positive = speculative
    float normalImpulse; // accumulated - the warm-start payload
    float tangentImpulse;
    uint16_t id;    // feature id, stable across steps for matching
    uint16_t flags; // bit 0: persisted (inherited impulses this step)
} m2ManifoldPoint;

typedef struct m2Manifold
{
    m2ManifoldPoint points[2];
    m2Vec2 normal; // in body A's frame, from A toward B
    int32_t pointCount;
    float rollingImpulse; // accumulated against the relative spin, warm-start payload
} m2Manifold;

_Static_assert(sizeof(m2ManifoldPoint) == 32, "manifold point must be padding-free");
_Static_assert(sizeof(m2Manifold) == 80, "manifold must be padding-free");

// What a kept contact (kept_contact.h) holds of its last full test beside
// its manifold, whose points and normal are that test's: both bodies'
// rotations then, and the separations then. All zeros when the contact is
// not kept.
typedef struct m2KeptContact
{
    m2Rot rotationA;
    m2Rot rotationB;
    float separations[2];
} m2KeptContact;

_Static_assert(sizeof(m2KeptContact) == 24, "kept contact must be padding-free");

// Relative pose of B in A's frame. Built by the world (owns the single
// f64 crossing); kernels never see world coordinates.
typedef struct m2RelativePose
{
    m2Vec2 p; // B origin in A frame
    m2Rot q;  // B rotation in A frame
} m2RelativePose;

// Speculative distance: manifolds exist slightly before touch.
// Constant shared with the fat margin family.
#define M2_SPECULATIVE_DISTANCE (4.0f * 0.005f)

// Feature ids, stable while the same features touch so warm starting can
// match points across steps. A polygon pair point holds the index of A's
// nearest vertex times 16 plus the index of B's nearest vertex, whichever
// face is the reference; a polygon-circle point is a face index, or a
// vertex index with the vertex flag.
#define M2_FEATURE_VERTEX 0x2000u

m2Manifold m2CollideCircles(const m2Circle* a, const m2Circle* b, m2RelativePose pose);
m2Manifold m2CollidePolygonAndCircle(const m2Polygon* a, const m2Circle* b, m2RelativePose pose);
m2Manifold m2CollidePolygons(const m2Polygon* a, const m2Polygon* b, m2RelativePose pose);

// Capsules and segments enter the polygon kernels as 2-vertex rounded
// polygons: one kernel table, fewer edge cases.
m2Polygon m2MakeSegmentProxy(m2Vec2 p1, m2Vec2 p2, float radius);

// Signed-ish distance from a point (in the shape's body frame) to the
// shape surface: positive outside, <= 0 inside. Conservative-advancement
// kernel for bullet CCD. *away is the unit way from the nearest surface to a
// point outside; it says nothing for one inside.
float m2PointShapeDistance(const m2ShapeGeometry* geometry, m2Vec2 point, m2Vec2* away);

#endif // MAUL2D_SRC_GEOMETRY_H
