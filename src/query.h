// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Internal query kernels shared with other modules.

#ifndef MAUL2D_SRC_QUERY_H
#define MAUL2D_SRC_QUERY_H

#include "distance.h"
#include "ray_seam.h"
#include "world_internal.h"

// The layer filter every query applies to a candidate shape.
M2_NODISCARD static inline bool m2QueryShouldSee(const m2World* world, int32_t shapeIndex,
                                                 m2QueryFilter filter)
{
    return (filter.categoryBits & world->shapes.shapeMask[shapeIndex]) != 0 &&
           (world->shapes.shapeCategory[shapeIndex] & filter.maskBits) != 0;
}

// Whether a closest cast or the mover stops at a candidate: the layer
// filter, and a sensor only when the filter asks for it.
M2_NODISCARD static inline bool m2QueryBlocks(const m2World* world, int32_t shapeIndex,
                                              m2QueryFilter filter)
{
    return m2QueryShouldSee(world, shapeIndex, filter) &&
           (world->shapes.shapeSensor[shapeIndex] == 0 || filter.sensorsBlock);
}

// A closest cast's answer inside the library: the hit, and whether there
// is one. The public calls hand out the hit alone, through m2DeliverHit.
typedef struct m2QueryHit
{
    m2ShapeId shapeId;
    m2Pos2 point;
    m2Vec2 normal;
    float fraction;
    bool hit;
} m2QueryHit;

// Zeroes a closest cast's hit before the cast checks anything, so a miss,
// a refusal and a null world all leave zeros. A null hitOut has no place
// for the hit: one misuse, and no hit.
M2_NODISCARD static inline bool m2ClearHit(const m2World* world, m2CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m2Refuse(world, m2_errorInvalid);
        return false;
    }
    hitOut->shapeId = m2_nullShapeId;
    hitOut->point = (m2Pos2){0.0, 0.0};
    hitOut->normal = (m2Vec2){0.0f, 0.0f};
    hitOut->fraction = 0.0f;
    hitOut->materialId = 0;
    hitOut->isSensor = false;
    return true;
}

// Writes a closest cast's hit, when it has one, over the zeros m2ClearHit
// left, with the struck shape's surface type.
M2_NODISCARD static inline bool m2DeliverHit(const m2World* world, m2QueryHit result,
                                             m2CastHit* hitOut)
{
    if (result.hit)
    {
        hitOut->shapeId = result.shapeId;
        hitOut->point = result.point;
        hitOut->normal = result.normal;
        hitOut->fraction = result.fraction;
        int32_t shapeIndex = (int32_t)result.shapeId.index1 - 1;
        hitOut->materialId = world->shapes.shapeMaterialId[shapeIndex];
        hitOut->isSensor = world->shapes.shapeSensor[shapeIndex] != 0;
    }
    return result.hit;
}

// One shape as a ray goes by: its hit, and a note of it if the ray passes it by a hair. The
// hit does not hang on any other shape. Its normal is the world's.
m2LocalHit m2MeetShape(const m2World* world, int32_t shapeIndex, m2Pos2 origin, m2Vec2 d,
                       m2RaySeams* seams);

// Convex casts and overlaps (query_proxy.c): the cast geometry becomes a
// distance proxy in its own frame, and per candidate both proxies meet in
// the target's body frame.
typedef struct m2ProxyQuery
{
    m2DistanceProxy castLocal; // cast geometry in its own frame
    m2Transform pose;          // world pose of that frame (f64 p)
    m2Vec2 translation;        // world sweep, zero for overlaps
    float boundRadius;         // bounding circle of the cast geometry
} m2ProxyQuery;
m2DistanceProxy m2CircleProxy(const m2Circle* circle);
m2DistanceProxy m2CapsuleProxy(const m2Capsule* capsule);
m2DistanceProxy m2PolygonProxy(const m2Polygon* polygon);
M2_NODISCARD bool m2QueryMotionValid(m2Transform pose, m2Vec2 translation);
m2ProxyQuery m2MakeProxyQuery(const m2DistanceProxy* castLocal, m2Transform pose,
                              m2Vec2 translation);
void m2ProxiesInBodyFrame(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                          m2DistanceProxy* target, m2DistanceProxy* cast, m2Vec2* translationLocal,
                          m2Vec2* poseOriginLocal);
M2_NODISCARD bool m2ChainGhostSide(const m2World* world, int32_t shapeIndex,
                                   const m2DistanceProxy* cast);

// Where a cast shape meets one shape.
typedef struct m2ShapeHit
{
    bool hit;
    bool overlaps;   // from the start on: no normal, and the point is the cast's origin
    double fraction; // of the whole way
    m2Vec2 normal;   // in the world
    m2Pos2 point;
} m2ShapeHit;

// Casts a shape at one shape, within the first `most` of its way. Nothing on the ghost
// side of a chain. What lies far from its body's origin, or from where the cast starts,
// is met as exactly as what lies near.
m2ShapeHit m2CastAtShape(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                         double most);

// Whether a one-way shape stops a closest cast that hit it so: from the side it holds,
// or already on it, no deeper than its margin, and on the way in. Any other shape does.
M2_NODISCARD bool m2OneWayStopsCast(const m2World* world, int32_t shapeIndex, const m2ProxyQuery* q,
                                    const m2ShapeHit* hit);

#endif // MAUL2D_SRC_QUERY_H
