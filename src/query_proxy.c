// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Distance proxies for shapes and query geometry, and the frame change
// every convex cast and overlap shares.

#include "math_functions.h"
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
// origin there (the chain one-sided reference point).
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

// Sweeps from the ghost side pass through, same sign law as rays.
bool m2ChainGhostSide(const m2World* world, int32_t shapeIndex, m2Vec2 startLocal)
{
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shapeIndex];
    if (g->type != m2_chainSegmentShape)
    {
        return false;
    }
    const m2Segment* seg = &g->chainSegment.segment;
    m2Vec2 e = {seg->point2.x - seg->point1.x, seg->point2.y - seg->point1.y};
    float offset = (startLocal.x - seg->point1.x) * e.y - (startLocal.y - seg->point1.y) * e.x;
    return offset < 0.0f;
}

// From where on a cast is brought near its target before it starts, along either axis of
// the target's body: a float steps by half a millimeter there. Nearer casts go as they are.
#define FAR_START 4096.0f

// The part of its way that a cast can go before its bounding circle comes within a
// decimeter of the target's, in doubles; above 1 when it never does.
static double LeadTo(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                     const m2DistanceProxy* target)
{
    m2Vec2 low = target->points[0];
    m2Vec2 high = target->points[0];
    for (int32_t i = 1; i < target->count; ++i)
    {
        low = (m2Vec2){m2MinF(low.x, target->points[i].x), m2MinF(low.y, target->points[i].y)};
        high = (m2Vec2){m2MaxF(high.x, target->points[i].x), m2MaxF(high.y, target->points[i].y)};
    }
    m2Vec2 half = {0.5f * (high.x - low.x), 0.5f * (high.y - low.y)};
    m2Transform xf = world->bodies.transforms[world->shapes.shapeBody[shapeIndex]];
    m2Vec2 m = {low.x + half.x, low.y + half.y};
    m2Vec2 middle = {xf.q.c * m.x - xf.q.s * m.y, xf.q.s * m.x + xf.q.c * m.y};
    double x = xf.p.x + (double)middle.x - q->pose.p.x;
    double y = xf.p.y + (double)middle.y - q->pose.p.y;
    double dx = (double)q->translation.x;
    double dy = (double)q->translation.y;
    double way = sqrt(dx * dx + dy * dy);
    double reach = (double)(q->boundRadius + target->radius) + 0.1 +
                   sqrt((double)half.x * (double)half.x + (double)half.y * (double)half.y);
    if (x * x + y * y <= reach * reach)
    {
        return 0.0;
    }
    if (!(way > 0.0))
    {
        return 2.0;
    }
    double along = (x * dx + y * dy) / way;
    double beside = (x * dy - y * dx) / way;
    if (along <= 0.0 || fabs(beside) >= reach)
    {
        return 2.0;
    }
    double lead = (along - sqrt(reach * reach - beside * beside)) / way;
    return lead > 0.0 ? lead : 0.0;
}

m2CastResult m2CastAtShape(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                           double most, double* fraction)
{
    m2CastResult none = {.hit = false};
    m2DistanceProxy target;
    m2DistanceProxy cast;
    m2Vec2 translationLocal;
    m2Vec2 startLocal;
    m2ProxiesInBodyFrame(world, shapeIndex, q, &target, &cast, &translationLocal, &startLocal);
    if (m2ChainGhostSide(world, shapeIndex, startLocal))
    {
        return none;
    }
    double lead = 0.0;
    if (m2AbsF(startLocal.x) > FAR_START || m2AbsF(startLocal.y) > FAR_START)
    {
        lead = LeadTo(world, shapeIndex, q, &target);
        if (lead > most)
        {
            return none;
        }
        m2ProxyQuery closer = *q;
        closer.pose.p.x += lead * (double)q->translation.x;
        closer.pose.p.y += lead * (double)q->translation.y;
        m2ProxiesInBodyFrame(world, shapeIndex, &closer, &target, &cast, &translationLocal,
                             &startLocal);
    }
    // Rounded up, never down: a shape that ties the best must reach the tie rule.
    float left = (float)(most - lead);
    left = (double)left < most - lead ? left * 1.0000002f : left;
    m2CastResult hit = m2ShapeCastProxy(&target, &cast, translationLocal, left);
    *fraction = lead + (double)hit.fraction;
    hit.hit = hit.hit && *fraction <= most;
    return hit;
}
