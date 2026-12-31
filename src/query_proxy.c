// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Distance proxies for shapes and query geometry, and the frame change
// every convex cast and overlap shares.

#include "math_functions.h"
#include "one_way.h"
#include "query.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

m2DistanceProxy m2GeometryProxy(const m2ShapeGeometry* g)
{
    m2DistanceProxy p;
    p.count = 1;
    p.radius = 0.0f;
    p.points[0] = (m2Vec2){0.0f, 0.0f};
    switch (g->type)
    {
    case m2_circleShape:
        p.points[0] = g->circle.center;
        p.radius = g->circle.radius;
        break;
    case m2_capsuleShape:
        p.points[0] = g->capsule.point1;
        p.points[1] = g->capsule.point2;
        p.count = 2;
        p.radius = g->capsule.radius;
        break;
    case m2_polygonShape:
        for (int32_t i = 0; i < g->polygon.count; ++i)
        {
            p.points[i] = g->polygon.vertices[i];
        }
        p.count = g->polygon.count;
        p.radius = g->polygon.radius;
        break;
    case m2_segmentShape:
        p.points[0] = g->segment.point1;
        p.points[1] = g->segment.point2;
        p.count = 2;
        break;
    default: // chain segment
        p.points[0] = g->chainSegment.segment.point1;
        p.points[1] = g->chainSegment.segment.point2;
        p.count = 2;
        break;
    }
    return p;
}

// Caller shapes become distance proxies here, once, with the checks
// every cast and overlap shares: a real pointer, a vertex count the
// proxy can hold, finite coordinates, a finite non-negative radius. A
// refused shape comes back with count 0, which the query entry points
// turn into a refusal.
static m2DistanceProxy CheckedProxy(const m2Vec2* points, int32_t count, float radius)
{
    m2DistanceProxy p;
    memset(&p, 0, sizeof(p));
    if (points == NULL || count < 1 || count > M2_MAX_POLYGON_VERTICES || !m2FiniteF(radius) ||
        radius < 0.0f)
    {
        return p;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (!m2FiniteVec2(points[i]))
        {
            return p;
        }
        p.points[i] = points[i];
    }
    p.count = count;
    p.radius = radius;
    return p;
}

m2DistanceProxy m2CircleProxy(const m2Circle* circle)
{
    m2DistanceProxy none;
    memset(&none, 0, sizeof(none));
    return circle != NULL ? CheckedProxy(&circle->center, 1, circle->radius) : none;
}

m2DistanceProxy m2CapsuleProxy(const m2Capsule* capsule)
{
    m2DistanceProxy none;
    memset(&none, 0, sizeof(none));
    if (capsule == NULL)
    {
        return none;
    }
    m2Vec2 points[2] = {capsule->point1, capsule->point2};
    return CheckedProxy(points, 2, capsule->radius);
}

m2DistanceProxy m2PolygonProxy(const m2Polygon* polygon)
{
    m2DistanceProxy none;
    memset(&none, 0, sizeof(none));
    return polygon != NULL ? CheckedProxy(polygon->vertices, polygon->count, polygon->radius)
                           : none;
}

// A query pose and sweep: finite, with a rotation near unit length, which
// m2MakeProxyQuery takes at unit length.
bool m2QueryMotionValid(m2Transform pose, m2Vec2 translation)
{
    return m2FinitePos2(pose.p) && m2UnitRot(pose.q) && m2FiniteVec2(translation);
}

m2ProxyQuery m2MakeProxyQuery(const m2DistanceProxy* castLocal, m2Transform pose,
                              m2Vec2 translation)
{
    m2ProxyQuery q;
    q.castLocal = *castLocal;
    q.pose = (m2Transform){pose.p, m2TakeRot(pose.q)};
    q.translation = translation;
    float ext = 0.0f;
    for (int32_t i = 0; i < castLocal->count; ++i)
    {
        float d2 = castLocal->points[i].x * castLocal->points[i].x +
                   castLocal->points[i].y * castLocal->points[i].y;
        float d = sqrtf(d2);
        ext = d > ext ? d : ext;
    }
    q.boundRadius = ext + castLocal->radius;
    return q;
}

// Both proxies in the target's body frame; also reports the pose
// origin there.
void m2ProxiesInBodyFrame(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                          m2DistanceProxy* target, m2DistanceProxy* cast, m2Vec2* translationLocal,
                          m2Vec2* poseOriginLocal)
{
    int32_t body = world->shapes.shapeBody[shapeIndex];
    m2Transform xf = world->bodies.transforms[body];
    *target = m2GeometryProxy(&world->shapes.shapeGeometry[shapeIndex]);

    m2Vec2 rel = {(float)(q->pose.p.x - xf.p.x), (float)(q->pose.p.y - xf.p.y)};
    m2Vec2 relLocal = {xf.q.c * rel.x + xf.q.s * rel.y, -xf.q.s * rel.x + xf.q.c * rel.y};
    *poseOriginLocal = relLocal;

    // Combined rotation: cast local -> world (pose.q), world -> body
    // local (inverse xf.q).
    float rc = xf.q.c * q->pose.q.c + xf.q.s * q->pose.q.s;
    float rs = xf.q.c * q->pose.q.s - xf.q.s * q->pose.q.c;
    cast->count = q->castLocal.count;
    cast->radius = q->castLocal.radius;
    for (int32_t i = 0; i < q->castLocal.count; ++i)
    {
        m2Vec2 pt = q->castLocal.points[i];
        cast->points[i] =
            (m2Vec2){rc * pt.x - rs * pt.y + relLocal.x, rs * pt.x + rc * pt.y + relLocal.y};
    }
    translationLocal->x = xf.q.c * q->translation.x + xf.q.s * q->translation.y;
    translationLocal->y = -xf.q.s * q->translation.x + xf.q.c * q->translation.y;
}

// Whether a shape is behind a chain's segment, which lets it pass: its middle decides, by
// the same sign law as a ray's start. The pose's origin may lie anywhere, as at the feet
// of a character that stands on the segment.
bool m2ChainGhostSide(const m2World* world, int32_t shapeIndex, const m2DistanceProxy* cast)
{
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shapeIndex];
    if (g->type != m2_chainSegmentShape)
    {
        return false;
    }
    m2Vec2 middle = {0.0f, 0.0f};
    for (int32_t i = 0; i < cast->count; ++i)
    {
        middle.x += cast->points[i].x / (float)cast->count;
        middle.y += cast->points[i].y / (float)cast->count;
    }
    const m2Segment* seg = &g->chainSegment.segment;
    m2Vec2 e = {seg->point2.x - seg->point1.x, seg->point2.y - seg->point1.y};
    float offset = (middle.x - seg->point1.x) * e.y - (middle.y - seg->point1.y) * e.x;
    return offset < 0.0f;
}

// How far from the origin of the target's body, along either axis, a cast may start and
// still go as it is: a float steps by half a millimeter there. From further off it goes by
// FarCast. A target that lies further off itself is met to within a centimeter either way.
#define FAR_AWAY 4096.0f

// m2ShapeCastProxy for places where floats are too coarse: the same advancement, but its
// fraction and the way are doubles, and each step sees both shapes from where the cast
// shape is by then. What it comes to touch has small coordinates that way, wherever it
// lies and however long it is. Writes the fraction, and the point as an offset in the
// target's frame from the cast shape's origin at that fraction.
static m2CastResult FarCast(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                            const m2DistanceProxy* target, double most, double* fraction)
{
    m2CastResult out = {.hit = false};
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]];
    // The body's rotation in doubles, over its squared length: the exact way back.
    double c = (double)xf.q.c;
    double s = (double)xf.q.s;
    double unit = c * c + s * s;
    c /= unit;
    s /= unit;
    double relX = q->pose.p.x - xf.p.x;
    double relY = q->pose.p.y - xf.p.y;
    double startX = c * relX + s * relY;
    double startY = c * relY - s * relX;
    double wayX = c * (double)q->translation.x + s * (double)q->translation.y;
    double wayY = c * (double)q->translation.y - s * (double)q->translation.x;
    double way = sqrt(wayX * wayX + wayY * wayY);
    m2DistanceProxy cast = q->castLocal;
    float rc = xf.q.c * q->pose.q.c + xf.q.s * q->pose.q.s;
    float rs = xf.q.c * q->pose.q.s - xf.q.s * q->pose.q.c;
    for (int32_t i = 0; i < cast.count; ++i)
    {
        m2Vec2 v = q->castLocal.points[i];
        cast.points[i] = (m2Vec2){rc * v.x - rs * v.y, rs * v.x + rc * v.y};
    }
    m2DistanceProxy seen = *target;
    m2Vec2 normal = {0.0f, 0.0f};                                   // over the last gap seen
    double touch = (double)(target->radius + cast.radius) + 0.0025; // as m2ShapeCastProxy
    *fraction = 0.0;
    for (int32_t iter = 0; iter < 48 && *fraction <= most; ++iter)
    {
        for (int32_t i = 0; i < seen.count; ++i)
        {
            seen.points[i].x = (float)((double)target->points[i].x - (startX + *fraction * wayX));
            seen.points[i].y = (float)((double)target->points[i].y - (startY + *fraction * wayY));
        }
        m2DistanceResult d = m2ShapeDistance(&seen, &cast);
        double distance = (double)d.distance;
        if (distance < touch + 0.00125)
        {
            out.hit = true;
            out.normal = iter > 0 && d.distance > 0.0f ? d.normal : normal;
            out.pointA = (m2Vec2){d.pointA.x + target->radius * out.normal.x,
                                  d.pointA.y + target->radius * out.normal.y};
            return out;
        }
        double approach = -(wayX * (double)d.normal.x + wayY * (double)d.normal.y);
        if (approach <= 0.0)
        {
            return out; // separating or sliding past: no hit
        }
        normal = d.normal;
        // Short of the touch by what the distance and the normal may be off, which end within
        // a millionth, so that no step from far away lands inside.
        double off = distance * 1.5e-6 * (1.0 + way / approach);
        double gap = distance - touch;
        *fraction += (off < 0.5 * gap ? gap - off : 0.5 * gap) / approach;
    }
    return out;
}

m2ShapeHit m2CastAtShape(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                         double most)
{
    m2ShapeHit out = {.hit = false};
    m2DistanceProxy target;
    m2DistanceProxy cast;
    m2Vec2 translationLocal;
    m2Vec2 startLocal;
    m2ProxiesInBodyFrame(world, shapeIndex, q, &target, &cast, &translationLocal, &startLocal);
    if (m2ChainGhostSide(world, shapeIndex, &cast))
    {
        return out;
    }
    bool isFar = m2AbsF(startLocal.x) > FAR_AWAY || m2AbsF(startLocal.y) > FAR_AWAY;
    m2CastResult hit;
    if (isFar)
    {
        hit = FarCast(world, shapeIndex, q, &target, most, &out.fraction);
    }
    else
    {
        // Rounded up, never down: a shape that ties the best must reach the tie rule.
        float left = (float)most;
        left = (double)left < most ? left * 1.0000002f : left;
        hit = m2ShapeCastProxy(&target, &cast, translationLocal, left);
        out.fraction = (double)hit.fraction;
    }
    out.hit = hit.hit && out.fraction <= most;
    out.overlaps = hit.normal.x == 0.0f && hit.normal.y == 0.0f;
    if (!out.hit || out.overlaps)
    {
        out.point = q->pose.p; // the ray convention: the origin on overlap
        return out;
    }
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]];
    m2Vec2 n = hit.normal;
    m2Vec2 at = hit.pointA;
    out.normal = (m2Vec2){xf.q.c * n.x - xf.q.s * n.y, xf.q.s * n.x + xf.q.c * n.y};
    m2Pos2 from = xf.p;
    if (isFar)
    {
        from.x = q->pose.p.x + out.fraction * (double)q->translation.x;
        from.y = q->pose.p.y + out.fraction * (double)q->translation.y;
    }
    out.point = (m2Pos2){from.x + (double)(xf.q.c * at.x - xf.q.s * at.y),
                         from.y + (double)(xf.q.s * at.x + xf.q.c * at.y)};
    return out;
}

bool m2OneWayStopsCast(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                       const m2ShapeHit* hit)
{
    if (!m2IsOneWay(world, shapeIndex))
    {
        return true;
    }
    if (!hit->overlaps)
    {
        m2Rot turn = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]].q;
        return m2OneWayFaces(world, shapeIndex, turn, hit->normal);
    }
    m2DistanceProxy target;
    m2DistanceProxy cast;
    m2Vec2 way;
    m2Vec2 startLocal;
    m2ProxiesInBodyFrame(world, shapeIndex, q, &target, &cast, &way, &startLocal);
    m2Vec2 holds = world->shapes.shapeOneWay[shapeIndex].direction;
    return way.x * holds.x + way.y * holds.y < 0.0f &&
           m2OneWayHolds(world, shapeIndex, &target, &cast, m2ShapeDistance(&target, &cast));
}
