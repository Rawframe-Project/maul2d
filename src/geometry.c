// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shape validation, convex hulls, world-space AABBs and mass properties.
// Validation uses relative and geometric thresholds: these guarantees are
// the non-zero-divisor preconditions the simulation relies on.

#include "geometry.h"

#include "core.h"
#include "fpenv.h"
#include "math_functions.h"

#include "maul2d/base.h"
#include "maul2d/core_math.h"

#include <math.h>

// Slop-scaled geometric floors.
#define M2_MIN_EDGE_LENGTH (2.0f * M2_LINEAR_SLOP)

static float EdgeLength(m2Vec2 a, m2Vec2 b)
{
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    // sqrtf is IEEE-exact (allowed op set).
    return sqrtf(dx * dx + dy * dy);
}

// The vertex average, the apex RoundedPolygonMass sums a polygon's core
// triangles from.
static m2Vec2 PolygonApex(const m2Vec2* vertices, int32_t count)
{
    m2Vec2 o = {0.0f, 0.0f};
    for (int32_t i = 0; i < count; ++i)
    {
        o.x += vertices[i].x / (float)count;
        o.y += vertices[i].y / (float)count;
    }
    return o;
}

// The core triangle from the apex o over the edge from p to q: its two
// legs, and its signed area, which RoundedPolygonMass sums.
static float CoreTriangle(m2Vec2 o, m2Vec2 p, m2Vec2 q, m2Vec2* aOut, m2Vec2* bOut)
{
    m2Vec2 a = {p.x - o.x, p.y - o.y};
    m2Vec2 b = {q.x - o.x, q.y - o.y};
    *aOut = a;
    *bOut = b;
    return 0.5f * (a.x * b.y - a.y * b.x);
}

// Whether the polygon is convex across the edge from vertex i to the next
// and thicker than the slop there: every other vertex lies strictly
// inside the edge's line, so the ring winds once (a ring turning left at
// every corner can still wind twice), and the deepest lies more than
// M2_LINEAR_SLOP inside, so the solver has an inside to resolve and the
// area and inertia do not vanish. The bound is absolute, as the slop is,
// so length never counts: with the edge floor, a box 0.01 m thick passes
// however long it is. In double, where the products of floats are exact.
M2_NODISCARD static bool ConvexAndThickAcross(const m2Polygon* polygon, int32_t i)
{
    int32_t j = (i + 1) % polygon->count;
    m2Vec2 a = polygon->vertices[i];
    m2Vec2 b = polygon->vertices[j];
    double ex = (double)b.x - (double)a.x;
    double ey = (double)b.y - (double)a.y;
    double deepest = 0.0;
    for (int32_t k = 0; k < polygon->count; ++k)
    {
        if (k == i || k == j)
        {
            continue;
        }
        m2Vec2 v = polygon->vertices[k];
        double inside = ex * ((double)v.y - (double)a.y) - ey * ((double)v.x - (double)a.x);
        if (!(inside > 0.0))
        {
            return false;
        }
        if (inside > deepest)
        {
            deepest = inside;
        }
    }
    return deepest > (double)M2_LINEAR_SLOP * sqrt(ex * ex + ey * ey);
}

bool m2ValidateCircle(const m2Circle* circle)
{
    return circle != NULL && m2LocalVec2(circle->center) && m2LocalLength(circle->radius) &&
           circle->radius >= M2_LINEAR_SLOP;
}

bool m2ValidateCapsule(const m2Capsule* capsule)
{
    if (capsule == NULL || !m2LocalVec2(capsule->point1) || !m2LocalVec2(capsule->point2) ||
        !m2LocalLength(capsule->radius) || capsule->radius < M2_LINEAR_SLOP)
    {
        return false;
    }
    // Relative floor: 1-ulp-apart points must not pass. The
    // axis normalization divides by this length.
    float length = EdgeLength(capsule->point1, capsule->point2);
    float scale = m2MaxF(m2AbsF(capsule->point1.x) + m2AbsF(capsule->point1.y),
                         m2AbsF(capsule->point2.x) + m2AbsF(capsule->point2.y));
    return length >= m2MaxF(M2_MIN_EDGE_LENGTH, 1.0e-5f * scale);
}

bool m2ValidateSegment(const m2Segment* segment)
{
    return segment != NULL && m2LocalVec2(segment->point1) && m2LocalVec2(segment->point2) &&
           EdgeLength(segment->point1, segment->point2) >= M2_MIN_EDGE_LENGTH;
}

bool m2ValidatePolygon(const m2Polygon* polygon)
{
    if (polygon == NULL || polygon->count < 3 || polygon->count > M2_MAX_POLYGON_VERTICES ||
        !m2LocalLength(polygon->radius))
    {
        return false;
    }

    for (int32_t i = 0; i < polygon->count; ++i)
    {
        if (!m2LocalVec2(polygon->vertices[i]))
        {
            return false;
        }
    }
    for (int32_t i = 0; i < polygon->count; ++i)
    {
        m2Vec2 a = polygon->vertices[i];
        m2Vec2 b = polygon->vertices[(i + 1) % polygon->count];
        if (EdgeLength(a, b) < M2_MIN_EDGE_LENGTH)
        {
            return false; // near-coincident vertices: cancellation in normals
        }
        // Counter-clockwise in float, where the normals are computed:
        // every corner turns left.
        m2Vec2 c = polygon->vertices[(i + 2) % polygon->count];
        float cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
        if (cross <= 0.0f || !ConvexAndThickAcross(polygon, i))
        {
            return false;
        }
    }
    // The core area as RoundedPolygonMass sums it, in the same float
    // steps. Every part it adds besides is positive and rounding is
    // monotone, so its total is at least this sum: positive here, positive
    // there.
    m2Vec2 o = PolygonApex(polygon->vertices, polygon->count);
    float area = 0.0f;
    for (int32_t i = 0; i < polygon->count; ++i)
    {
        m2Vec2 a;
        m2Vec2 b;
        area += CoreTriangle(o, polygon->vertices[i], polygon->vertices[(i + 1) % polygon->count],
                             &a, &b);
    }
    return area > 0.0f;
}

m2Result m2CheckCircle(const m2Circle* circle)
{
    if (circle == NULL)
    {
        return m2_errorInvalid;
    }
    m2Result bounds =
        m2BothChecks(m2CheckLocalVec2(circle->center), m2CheckLocalLength(circle->radius));
    return bounds != m2_success ? bounds : m2CheckValid(m2ValidateCircle(circle));
}

m2Result m2CheckCapsule(const m2Capsule* capsule)
{
    if (capsule == NULL)
    {
        return m2_errorInvalid;
    }
    m2Result bounds = m2BothChecks(
        m2BothChecks(m2CheckLocalVec2(capsule->point1), m2CheckLocalVec2(capsule->point2)),
        m2CheckLocalLength(capsule->radius));
    return bounds != m2_success ? bounds : m2CheckValid(m2ValidateCapsule(capsule));
}

m2Result m2CheckSegment(const m2Segment* segment)
{
    if (segment == NULL)
    {
        return m2_errorInvalid;
    }
    m2Result bounds =
        m2BothChecks(m2CheckLocalVec2(segment->point1), m2CheckLocalVec2(segment->point2));
    return bounds != m2_success ? bounds : m2CheckValid(m2ValidateSegment(segment));
}

m2Result m2CheckPolygon(const m2Polygon* polygon)
{
    if (polygon == NULL || polygon->count < 3)
    {
        return m2_errorInvalid;
    }
    if (polygon->count > M2_MAX_POLYGON_VERTICES)
    {
        return m2_errorLimit;
    }
    m2Result bounds = m2CheckLocalLength(polygon->radius);
    for (int32_t i = 0; i < polygon->count; ++i)
    {
        bounds = m2BothChecks(bounds, m2CheckLocalVec2(polygon->vertices[i]));
    }
    return bounds != m2_success ? bounds : m2CheckValid(m2ValidatePolygon(polygon));
}

// Twice the signed area of the triangle o, a, b: positive when b lies
// to the left of o->a. In f64, where no product of float differences
// underflows: in f32, two points a subnormal apart in x give turns below
// FLT_MIN that round alike, and the monotone chain would drop a point of
// the hull as collinear.
static double Turn(m2Vec2 o, m2Vec2 a, m2Vec2 b)
{
    return ((double)a.x - (double)o.x) * ((double)b.y - (double)o.y) -
           ((double)a.y - (double)o.y) * ((double)b.x - (double)o.x);
}

// The distance of p from the line through a and b.
static float LineDistance(m2Vec2 a, m2Vec2 b, m2Vec2 p)
{
    float length = EdgeLength(a, b);
    double turn = Turn(a, b, p);
    return length > 0.0f ? (float)((turn < 0.0 ? -turn : turn) / (double)length) : EdgeLength(a, p);
}

// Keeps the first of any points closer than four linear slops. Returns
// how many remain.
static int32_t WeldPoints(const m2Vec2* points, int32_t count, m2Vec2* out)
{
    const float tolSqr = 16.0f * M2_LINEAR_SLOP * M2_LINEAR_SLOP;
    int32_t n = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        bool unique = true;
        for (int32_t j = 0; j < n && unique; ++j)
        {
            float dx = points[i].x - out[j].x;
            float dy = points[i].y - out[j].y;
            unique = dx * dx + dy * dy >= tolSqr;
        }
        if (unique)
        {
            out[n++] = points[i];
        }
    }
    return n;
}

// Andrew's monotone chain: points sorted by x then y, a lower chain left
// to right and an upper chain right to left, each popping points that
// do not turn left. The result is counterclockwise from the leftmost
// point.
static int32_t MonotoneChain(m2Vec2* ps, int32_t n, m2Vec2* hull)
{
    for (int32_t i = 1; i < n; ++i)
    {
        m2Vec2 key = ps[i];
        int32_t j = i - 1;
        while (j >= 0 && (ps[j].x > key.x || (ps[j].x == key.x && ps[j].y > key.y)))
        {
            ps[j + 1] = ps[j];
            j -= 1;
        }
        ps[j + 1] = key;
    }
    int32_t k = 0;
    for (int32_t i = 0; i < n; ++i)
    {
        while (k >= 2 && Turn(hull[k - 2], hull[k - 1], ps[i]) <= 0.0)
        {
            k -= 1;
        }
        hull[k++] = ps[i];
    }
    for (int32_t i = n - 2, lower = k + 1; i >= 0; --i)
    {
        while (k >= lower && Turn(hull[k - 2], hull[k - 1], ps[i]) <= 0.0)
        {
            k -= 1;
        }
        hull[k++] = ps[i];
    }
    return k - 1; // the last point repeats the first
}

// Whether every chain point from after a to before b, cyclically, lies
// within two linear slops of the line through chain[a] and chain[b].
M2_NODISCARD static bool SpanIsFlat(const m2Vec2* chain, int32_t n, int32_t a, int32_t b)
{
    for (int32_t j = (a + 1) % n; j != b; j = (j + 1) % n)
    {
        if (LineDistance(chain[a], chain[b], chain[j]) > 2.0f * M2_LINEAR_SLOP)
        {
            return false;
        }
    }
    return true;
}

// Drops vertices within two linear slops of the line through their
// neighbors, one at a time, lowest index first, until none is left. The
// points dropped earlier between those neighbors must stay within two
// slops of the line too, so the hull never moves further than that from
// any point of the chain. The chain holds as many points as BuildHull's
// hull buffer: in float, a point near collinear may sit on both of the
// monotone chain's halves.
static int32_t MergeCollinear(m2Vec2* hull, int32_t n)
{
    m2Vec2 chain[2 * M2_MAX_HULL_POINTS];
    int32_t kept[2 * M2_MAX_HULL_POINTS];
    for (int32_t i = 0; i < n; ++i)
    {
        chain[i] = hull[i];
        kept[i] = i;
    }
    int32_t m = n;
    bool merged = true;
    while (merged && m > 2)
    {
        merged = false;
        for (int32_t i = 0; i < m && !merged; ++i)
        {
            if (SpanIsFlat(chain, n, kept[(i + m - 1) % m], kept[(i + 1) % m]))
            {
                for (int32_t j = i; j < m - 1; ++j)
                {
                    kept[j] = kept[j + 1];
                }
                m -= 1;
                merged = true;
            }
        }
    }
    for (int32_t i = 0; i < m; ++i)
    {
        hull[i] = chain[kept[i]];
    }
    return m;
}

// The bounds of caller points and a radius: a point or the radius past
// M2_LOCAL_LIMIT is m2_errorLimit, a NaN m2_errorInvalid.
static m2Result PointsBoundsCheck(const m2Vec2* points, int32_t count, float radius)
{
    m2Result result = m2CheckLocalLength(radius);
    for (int32_t i = 0; i < count; ++i)
    {
        result = m2BothChecks(result, m2CheckLocalVec2(points[i]));
    }
    return result;
}

// The hull of the whole cloud into hullOut: m2_errorLimit when it has
// more than M2_MAX_POLYGON_VERTICES vertices, m2_errorInvalid when none
// remains (welded together or collinear). The cloud holds at most
// M2_MAX_HULL_POINTS points.
static m2Result BuildHull(const m2Vec2* points, int32_t count, float radius, m2Polygon* hullOut)
{
    m2Vec2 ps[M2_MAX_HULL_POINTS];
    int32_t n = WeldPoints(points, count, ps);
    if (n < 3)
    {
        return m2_errorInvalid; // welded away: a scale problem, be loud
    }
    m2Vec2 hull[2 * M2_MAX_HULL_POINTS];
    n = MergeCollinear(hull, MonotoneChain(ps, n, hull));
    if (n < 3)
    {
        return m2_errorInvalid; // all collinear
    }
    if (n > M2_MAX_POLYGON_VERTICES)
    {
        return m2_errorLimit;
    }
    // The constructor adds the normals and its own validation.
    *hullOut = m2BuildPolygon(hull, n, radius);
    return hullOut->count != 0 ? m2_success : m2_errorInvalid;
}

static M2_NOINLINE m2Result ComputeHullWorker(const m2Vec2* points, int32_t count, float radius,
                                              m2Polygon* polygonOut)
{
    if (points == NULL || count < 3 || polygonOut == NULL)
    {
        return m2_errorInvalid;
    }
    m2Result bounds = m2CheckCount(count, M2_MAX_HULL_POINTS);
    if (bounds == m2_success)
    {
        bounds = PointsBoundsCheck(points, count, radius);
    }
    if (bounds != m2_success)
    {
        return bounds;
    }
    m2Polygon hull;
    m2Result built = BuildHull(points, count, radius, &hull);
    if (built == m2_success)
    {
        *polygonOut = hull;
    }
    return built;
}

m2Result m2ComputeHull(const m2Vec2* points, int32_t count, float radius, m2Polygon* polygonOut)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = ComputeHullWorker(points, count, radius, polygonOut);
    m2FloatEnvLeave(env);
    return result;
}

// The polygon, or one with count 0 when the points do not make one.
m2Polygon m2BuildPolygon(const m2Vec2* points, int32_t count, float radius)
{
    m2Polygon polygon;
    memset(&polygon, 0, sizeof(polygon)); // deterministic bytes in unions
    if (points == NULL || count < 3 || count > M2_MAX_POLYGON_VERTICES)
    {
        return polygon; // count == 0 marks invalid
    }
    for (int32_t i = 0; i < count; ++i)
    {
        polygon.vertices[i] = points[i];
    }
    polygon.count = count;
    polygon.radius = radius;
    for (int32_t i = 0; i < count; ++i)
    {
        m2Vec2 a = polygon.vertices[i];
        m2Vec2 b = polygon.vertices[(i + 1) % count];
        float dx = b.x - a.x;
        float dy = b.y - a.y;
        float length = sqrtf(dx * dx + dy * dy);
        if (length < M2_MIN_EDGE_LENGTH)
        {
            memset(&polygon, 0, sizeof(polygon));
            return polygon;
        }
        float inv = 1.0f / length;
        polygon.normals[i] = (m2Vec2){dy * inv, -dx * inv};
    }
    if (!m2ValidatePolygon(&polygon))
    {
        memset(&polygon, 0, sizeof(polygon));
    }
    return polygon;
}

m2Polygon m2CanonicalPolygon(const m2Polygon* polygon)
{
    return m2BuildPolygon(polygon->vertices, polygon->count, polygon->radius);
}

bool m2CanonicalizeGeometry(m2ShapeGeometry* geometry)
{
    if (geometry->type != (int32_t)m2_polygonShape)
    {
        return true;
    }
    m2Polygon canonical = m2CanonicalPolygon(&geometry->polygon);
    geometry->polygon = canonical;
    return canonical.count != 0;
}

bool m2GeometryIsCanonical(const m2ShapeGeometry* geometry)
{
    switch (geometry->type)
    {
    case m2_circleShape:
        return m2ValidateCircle(&geometry->circle);
    case m2_capsuleShape:
        return m2ValidateCapsule(&geometry->capsule);
    case m2_segmentShape:
        return m2ValidateSegment(&geometry->segment);
    case m2_chainSegmentShape:
        return m2ValidateSegment(&geometry->chainSegment.segment) &&
               m2LocalVec2(geometry->chainSegment.ghost1) &&
               m2LocalVec2(geometry->chainSegment.ghost2);
    case m2_polygonShape:
    {
        m2Polygon canonical = m2CanonicalPolygon(&geometry->polygon);
        // Bit for bit on purpose: -0 against 0 or another NaN must differ.
        // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
        bool same = memcmp(&canonical, &geometry->polygon, sizeof(canonical)) == 0;
        return canonical.count != 0 && same;
    }
    default:
        return false;
    }
}

static M2_NOINLINE m2Result MakePolygonWorker(const m2Vec2* points, int32_t count, float radius,
                                              m2Polygon* polygonOut)
{
    if (points == NULL || count < 3 || polygonOut == NULL)
    {
        return m2_errorInvalid;
    }
    int32_t taken = count < M2_MAX_POLYGON_VERTICES ? count : M2_MAX_POLYGON_VERTICES;
    m2Result bounds = m2BothChecks(m2CheckCount(count, M2_MAX_POLYGON_VERTICES),
                                   PointsBoundsCheck(points, taken, radius));
    if (bounds != m2_success)
    {
        return bounds;
    }
    m2Polygon polygon = m2BuildPolygon(points, count, radius);
    if (polygonOut == NULL || polygon.count == 0)
    {
        return m2_errorInvalid;
    }
    *polygonOut = polygon;
    return m2_success;
}

m2Result m2MakePolygon(const m2Vec2* points, int32_t count, float radius, m2Polygon* polygonOut)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = MakePolygonWorker(points, count, radius, polygonOut);
    m2FloatEnvLeave(env);
    return result;
}

static M2_NOINLINE m2Polygon MakeBoxWorker(float halfWidth, float halfHeight)
{
    m2Vec2 points[4] = {{-halfWidth, -halfHeight},
                        {halfWidth, -halfHeight},
                        {halfWidth, halfHeight},
                        {-halfWidth, halfHeight}};
    return m2BuildPolygon(points, 4, 0.0f);
}

m2Polygon m2MakeBox(float halfWidth, float halfHeight)
{
    uint64_t env = m2FloatEnvEnter();
    m2Polygon result = MakeBoxWorker(halfWidth, halfHeight);
    m2FloatEnvLeave(env);
    return result;
}

// --- World-space AABBs (rotation-aware; f64 crossing at body position) -------

static m2Pos2 WorldPoint(m2Transform xf, m2Vec2 local)
{
    // The single f64 crossing for this stage: rotate in f32, then add to
    // the f64 body position.
    float x = xf.q.c * local.x - xf.q.s * local.y;
    float y = xf.q.s * local.x + xf.q.c * local.y;
    return (m2Pos2){xf.p.x + (double)x, xf.p.y + (double)y};
}

static m2Aabb CircleAabb(const m2Circle* circle, m2Transform xf)
{
    m2Pos2 c = WorldPoint(xf, circle->center);
    double r = (double)circle->radius;
    m2Aabb aabb;
    aabb.lowerBound = (m2Pos2){c.x - r, c.y - r};
    aabb.upperBound = (m2Pos2){c.x + r, c.y + r};
    return aabb;
}

static m2Aabb CapsuleAabb(const m2Capsule* capsule, m2Transform xf)
{
    m2Pos2 p1 = WorldPoint(xf, capsule->point1);
    m2Pos2 p2 = WorldPoint(xf, capsule->point2);
    double r = (double)capsule->radius;
    m2Aabb aabb;
    aabb.lowerBound = (m2Pos2){(p1.x < p2.x ? p1.x : p2.x) - r, (p1.y < p2.y ? p1.y : p2.y) - r};
    aabb.upperBound = (m2Pos2){(p1.x > p2.x ? p1.x : p2.x) + r, (p1.y > p2.y ? p1.y : p2.y) + r};
    return aabb;
}

// A segment's box has no radius to grow by.
static m2Aabb SegmentAabb(const m2Segment* segment, m2Transform xf)
{
    m2Pos2 p1 = WorldPoint(xf, segment->point1);
    m2Pos2 p2 = WorldPoint(xf, segment->point2);
    m2Aabb aabb;
    aabb.lowerBound = (m2Pos2){p1.x < p2.x ? p1.x : p2.x, p1.y < p2.y ? p1.y : p2.y};
    aabb.upperBound = (m2Pos2){p1.x > p2.x ? p1.x : p2.x, p1.y > p2.y ? p1.y : p2.y};
    return aabb;
}

static m2Aabb PolygonAabb(const m2Polygon* polygon, m2Transform xf)
{
    m2Aabb aabb;
    m2Pos2 first = WorldPoint(xf, polygon->vertices[0]);
    aabb.lowerBound = first;
    aabb.upperBound = first;
    for (int32_t i = 1; i < polygon->count; ++i)
    {
        m2Pos2 p = WorldPoint(xf, polygon->vertices[i]);
        aabb.lowerBound.x = p.x < aabb.lowerBound.x ? p.x : aabb.lowerBound.x;
        aabb.lowerBound.y = p.y < aabb.lowerBound.y ? p.y : aabb.lowerBound.y;
        aabb.upperBound.x = p.x > aabb.upperBound.x ? p.x : aabb.upperBound.x;
        aabb.upperBound.y = p.y > aabb.upperBound.y ? p.y : aabb.upperBound.y;
    }
    double r = (double)polygon->radius;
    aabb.lowerBound.x -= r;
    aabb.lowerBound.y -= r;
    aabb.upperBound.x += r;
    aabb.upperBound.y += r;
    return aabb;
}

m2Aabb m2ComputeShapeAabb(const m2ShapeGeometry* geometry, m2Transform xf)
{
    switch (geometry->type)
    {
    case m2_circleShape:
        return CircleAabb(&geometry->circle, xf);
    case m2_capsuleShape:
        return CapsuleAabb(&geometry->capsule, xf);
    case m2_polygonShape:
        return PolygonAabb(&geometry->polygon, xf);
    default:
    {
        M2_ASSERT(geometry->type == m2_segmentShape || geometry->type == m2_chainSegmentShape);
        return SegmentAabb(geometry->type == m2_segmentShape ? &geometry->segment
                                                             : &geometry->chainSegment.segment,
                           xf);
    }
    }
}

// --- Mass properties ----------------------------------------------------------

// Area, first moment and second moment of a region about a reference
// point, accumulated part by part.
typedef struct Moments
{
    float area;
    m2Vec2 first; // area times the centroid
    float polar;  // second moment about the reference point
} Moments;

// Adds a part given by its area, its centroid and its own second moment
// about that centroid.
static void AddPart(Moments* m, float area, m2Vec2 centroid, float ownPolar)
{
    m->area += area;
    m->first.x += area * centroid.x;
    m->first.y += area * centroid.y;
    m->polar += ownPolar + area * (centroid.x * centroid.x + centroid.y * centroid.y);
}

// A convex polygon swollen by radius: by Steiner's decomposition, the
// core polygon, a rectangle radius wide on every edge, and a circular
// sector at every vertex spanning the turn between its two edge
// normals (the sectors together form one disc). Positions are taken
// relative to the vertex mean, which lies inside the polygon, so the
// sums carry no large offsets. Two vertices make a capsule.
static m2MassData RoundedPolygonMass(const m2Vec2* vertices, const m2Vec2* normals, int32_t count,
                                     float radius, float density)
{
    m2Vec2 o = PolygonApex(vertices, count);
    Moments m = {0.0f, {0.0f, 0.0f}, 0.0f};
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t j = i + 1 < count ? i + 1 : 0;
        // The core triangle o, a, b. Its second moment about o is
        // area / 6 * (a.a + a.b + b.b).
        m2Vec2 a;
        m2Vec2 b;
        float tri = CoreTriangle(o, vertices[i], vertices[j], &a, &b);
        float triPolar = tri *
                         (a.x * a.x + a.y * a.y + a.x * b.x + a.y * b.y + b.x * b.x + b.y * b.y) *
                         (1.0f / 6.0f);
        m.area += tri;
        m.first.x += tri * (a.x + b.x) * (1.0f / 3.0f);
        m.first.y += tri * (a.y + b.y) * (1.0f / 3.0f);
        m.polar += triPolar;
        if (radius <= 0.0f)
        {
            continue;
        }
        // The edge rectangle.
        m2Vec2 n = normals[i];
        float length = EdgeLength(a, b);
        float rect = length * radius;
        m2Vec2 rectCenter = {0.5f * (a.x + b.x) + 0.5f * radius * n.x,
                             0.5f * (a.y + b.y) + 0.5f * radius * n.y};
        AddPart(&m, rect, rectCenter, rect * (length * length + radius * radius) * (1.0f / 12.0f));
        // The sector at vertex b, turning from this edge's normal to the
        // next one. With half angle h: |n1 - n2| = 2 sin h, |n1 + n2| =
        // 2 cos h, and the sector's centroid lies 4 r sin h / (3 * 2h)
        // out along the bisector.
        m2Vec2 n2 = normals[j];
        m2Vec2 sum = {n.x + n2.x, n.y + n2.y};
        m2Vec2 diff = {n2.x - n.x, n2.y - n.y};
        float sinHalf = 0.5f * sqrtf(diff.x * diff.x + diff.y * diff.y);
        float cosHalf = 0.5f * sqrtf(sum.x * sum.x + sum.y * sum.y);
        float half = m2Atan2Work(sinHalf, cosHalf);
        // At a two-vertex end the normals are opposite and the bisector
        // points along the edge, away from the other vertex.
        m2Vec2 bisector = cosHalf > 1.0e-6f
                              ? (m2Vec2){0.5f * sum.x / cosHalf, 0.5f * sum.y / cosHalf}
                              : (m2Vec2){-n.y, n.x};
        float sector = half * radius * radius;
        float reach = half > 0.0f ? 4.0f * radius * sinHalf / (6.0f * half) : 0.0f;
        m2Vec2 sectorCenter = {b.x + reach * bisector.x, b.y + reach * bisector.y};
        // Its second moment about the apex is r^2 / 2 per unit area; move
        // it to the sector's own centroid.
        float ownPolar = sector * (0.5f * radius * radius - reach * reach);
        AddPart(&m, sector, sectorCenter, ownPolar);
    }
    m2MassData data;
    data.mass = density * m.area;
    M2_ASSERT(m.area > 0.0f); // m2ValidatePolygon sums the core the same way
    m2Vec2 c = {m.first.x / m.area, m.first.y / m.area};
    data.center = (m2Vec2){o.x + c.x, o.y + c.y};
    // About the centroid, so the caller's shift to the body center of
    // mass stays free of cancellation.
    data.centralInertia = density * (m.polar - m.area * (c.x * c.x + c.y * c.y));
    return data;
}

m2MassData m2ComputeShapeMass(const m2ShapeGeometry* geometry, float density)
{
    m2MassData data = {0};
    switch (geometry->type)
    {
    case m2_circleShape:
    {
        float r = geometry->circle.radius;
        data.mass = density * M2_PI * r * r;
        data.center = geometry->circle.center;
        // About the centroid; the caller shifts to the body center of mass.
        data.centralInertia = data.mass * 0.5f * r * r;
        return data;
    }
    case m2_capsuleShape:
    {
        m2Polygon core = m2MakeSegmentProxy(geometry->capsule.point1, geometry->capsule.point2,
                                            geometry->capsule.radius);
        return RoundedPolygonMass(core.vertices, core.normals, 2, core.radius, density);
    }
    case m2_polygonShape:
    {
        const m2Polygon* poly = &geometry->polygon;
        return RoundedPolygonMass(poly->vertices, poly->normals, poly->count, poly->radius,
                                  density);
    }
    default:
        return data; // segments and chains are massless
    }
}

m2Polygon m2MakeSegmentProxy(m2Vec2 p1, m2Vec2 p2, float radius)
{
    m2Polygon proxy;
    memset(&proxy, 0, sizeof(proxy));
    float dx = p2.x - p1.x;
    float dy = p2.y - p1.y;
    float length = sqrtf(dx * dx + dy * dy);
    M2_ASSERT(length >= M2_MIN_EDGE_LENGTH); // shape validation guarantees
    float inv = 1.0f / length;
    m2Vec2 axis = {dx * inv, dy * inv};
    proxy.vertices[0] = p1;
    proxy.vertices[1] = p2;
    proxy.normals[0] = (m2Vec2){axis.y, -axis.x};
    proxy.normals[1] = (m2Vec2){-axis.y, axis.x};
    proxy.count = 2;
    proxy.radius = radius;
    return proxy;
}

// Half a shape's thinnest width: a circle's or capsule's radius, a
// polygon's least depth from its middle to an edge plus its radius, 0 for
// a segment, which has no width.
float m2ShapeThinnest(const m2ShapeGeometry* g)
{
    if (g->type == m2_circleShape)
    {
        return g->circle.radius;
    }
    if (g->type == m2_capsuleShape)
    {
        return g->capsule.radius;
    }
    if (g->type != m2_polygonShape)
    {
        return 0.0f;
    }
    m2Vec2 mid = {0.0f, 0.0f};
    for (int32_t v = 0; v < g->polygon.count; ++v)
    {
        mid.x += g->polygon.vertices[v].x / (float)g->polygon.count;
        mid.y += g->polygon.vertices[v].y / (float)g->polygon.count;
    }
    float width = 1.0e30f;
    for (int32_t v = 0; v < g->polygon.count; ++v)
    {
        m2Vec2 n = g->polygon.normals[v];
        m2Vec2 d = {g->polygon.vertices[v].x - mid.x, g->polygon.vertices[v].y - mid.y};
        width = m2MinF(width, n.x * d.x + n.y * d.y);
    }
    return width + g->polygon.radius;
}

m2SweepSize m2MeasureSweepSize(const m2ShapeGeometry* geometry)
{
    m2Transform still = {{0.0, 0.0}, {1.0f, 0.0f}};
    m2Aabb box = m2ComputeShapeAabb(geometry, still);
    double x = fmax(fabs(box.lowerBound.x), fabs(box.upperBound.x));
    double y = fmax(fabs(box.lowerBound.y), fabs(box.upperBound.y));
    return (m2SweepSize){m2ShapeThinnest(geometry), (float)(x + y)};
}
