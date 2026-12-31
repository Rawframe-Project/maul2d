// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Particle contacts with bodies: every shape whose surface lies within
// one diameter of a particle, at most four per particle, with the
// contact's weight q = 1 - separation / h, the surface normal toward the
// particle, and the mass the particle and the body show each other along
// that normal. Sensors never touch particles, and a one-way chain link
// ignores particles on its ghost side.
//
// Each particle tests every non-sensor shape whose box in the trees overlaps
// its own, in any order, and keeps the touching shapes with
// the lowest slots; every touch past them counts as a drop. What it keeps
// depends only on which shapes touch, not on the order the trees yield
// them, so the contacts are canonical: by particle, then by shape. Large
// pools stage the particles in parallel ranges; the gather that follows
// runs serially in particle order, so the worker count never changes a
// bit.

#include "body.h"
#include "distance.h"
#include "dynamic_tree.h"
#include "island.h"
#include "one_way.h"
#include "parallel.h"
#include "particle.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

#define M2_CONTACTS_PER_PARTICLE 4

// Staging a pool this large pays for the fork and join.
#define M2_FLUID_THREAD_MIN 4096

static m2Vec2 Rotate(m2Rot q, m2Vec2 v)
{
    return (m2Vec2){q.c * v.x - q.s * v.y, q.s * v.x + q.c * v.y};
}

// A staged contact slot.
typedef struct Touch
{
    float weight;
    m2Vec2 normal;
    float mass;
} Touch;

// Whether a point surely lies further than h from a polygon: past one of its sides by
// more than h, with room for the rounding of the distance, which grows with the size.
// Many of the shapes near a particle are, and this costs far less than the distance.
M2_NODISCARD static bool SurelyFar(const m2ShapeGeometry* g, m2Vec2 local, float h)
{
    if (g->type != m2_polygonShape)
    {
        return false;
    }
    const m2Polygon* p = &g->polygon;
    float size = m2AbsF(local.x) + m2AbsF(local.y);
    float gap = 0.0f;
    for (int32_t i = 0; i < p->count; ++i)
    {
        m2Vec2 v = p->vertices[i];
        m2Vec2 n = p->normals[i];
        gap = m2MaxF(gap, (local.x - v.x) * n.x + (local.y - v.y) * n.y);
        size = m2MaxF(size, m2AbsF(v.x) + m2AbsF(v.y));
    }
    return gap > p->radius + 1.01f * h + 1.0e-5f * size;
}

// The contact between particle p and shape, if any.
M2_NODISCARD static bool TouchShape(const m2World* world, m2Pos2 p, int32_t shape, float h,
                                    float particleInvMass, Touch* out)
{
    int32_t body = world->shapes.shapeBody[shape];
    m2Transform xf = world->bodies.transforms[body];
    m2Vec2 offset = {(float)(p.x - xf.p.x), (float)(p.y - xf.p.y)};
    m2Vec2 local = {xf.q.c * offset.x + xf.q.s * offset.y, -xf.q.s * offset.x + xf.q.c * offset.y};
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shape];
    if (g->type == m2_chainSegmentShape)
    {
        m2Vec2 a = g->chainSegment.segment.point1;
        m2Vec2 b = g->chainSegment.segment.point2;
        if ((local.x - a.x) * (b.y - a.y) - (local.y - a.y) * (b.x - a.x) < 0.0f)
        {
            return false; // the ghost side
        }
    }
    bool isFar = SurelyFar(g, local, h);
#ifdef NDEBUG
    if (isFar)
    {
        return false;
    }
#endif
    m2DistanceProxy surface = m2GeometryProxy(g);
    m2DistanceProxy point;
    memset(&point, 0, sizeof(point));
    point.points[0] = local;
    point.count = 1;
    m2DistanceResult d = m2ShapeDistance(&surface, &point);
    float separation = d.distance - surface.radius;
    M2_ASSERT(!isFar || separation >= h);
    if (separation >= h || !m2OneWayHolds(world, shape, &surface, &point, d))
    {
        return false;
    }
    m2Vec2 n;
    if (d.normal.x != 0.0f || d.normal.y != 0.0f)
    {
        n = Rotate(xf.q, d.normal);
    }
    else if (m2IsOneWay(world, shape))
    {
        n = Rotate(xf.q, world->shapes.shapeOneWay[shape].direction);
    }
    else
    {
        // Inside the core: away from the body origin, or up.
        float length = sqrtf(offset.x * offset.x + offset.y * offset.y);
        n = length > 1.0e-6f ? (m2Vec2){offset.x / length, offset.y / length}
                             : (m2Vec2){0.0f, 1.0f};
    }
    m2Vec2 center = Rotate(xf.q, world->bodies.localCenters[body]);
    float turn = (offset.x - center.x) * n.y - (offset.y - center.y) * n.x;
    float k = particleInvMass + world->bodies.invMass[body] +
              world->bodies.invInertia[body] * turn * turn;
    *out = (Touch){1.0f - separation / h, n, k > 0.0f ? 1.0f / k : 0.0f};
    return true;
}

// A particle's kept touches, ascending by shape slot.
typedef struct Kept
{
    int32_t count;
    int32_t drops;
    int32_t shapes[M2_CONTACTS_PER_PARTICLE];
    Touch touches[M2_CONTACTS_PER_PARTICLE];
} Kept;

// Keeps a touch if its shape is among the lowest slots so far; the touch
// left out, this one or the highest kept, counts as a drop.
static void KeepTouch(Kept* kept, int32_t shape, Touch touch)
{
    int32_t n = kept->count;
    if (n == M2_CONTACTS_PER_PARTICLE)
    {
        kept->drops += 1;
        if (shape > kept->shapes[n - 1])
        {
            return;
        }
        n -= 1; // the highest makes room
    }
    int32_t i = n;
    for (; i > 0 && kept->shapes[i - 1] > shape; --i)
    {
        kept->shapes[i] = kept->shapes[i - 1];
        kept->touches[i] = kept->touches[i - 1];
    }
    kept->shapes[i] = shape;
    kept->touches[i] = touch;
    kept->count = n + 1;
}

static m2Aabb BoxAround(m2Pos2 at, double h)
{
    return (m2Aabb){{at.x - h, at.y - h}, {at.x + h, at.y + h}};
}

void m2FindNearShapes(const m2World* world, m2Aabb box, m2NearShapes* out)
{
    int32_t seen = 0;
    out->count = 0;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        const m2TreeNode* nodes = world->broadphase.treeNodes[t];
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], nodes, box);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            // Sensors count as well: a group spread over a level of them gives up too.
            seen += 1;
            if (seen > M2_NEAR_CAPACITY)
            {
                out->count = -1;
                return;
            }
            if (world->shapes.shapeSensor[shape] != 0)
            {
                continue;
            }
            out->shapes[out->count] = shape;
            out->boxes[out->count] = nodes[world->broadphase.proxyIds[shape]].aabb;
            out->count += 1;
        }
    }
}

// The shapes near the particles [begin, end), found by the box around all of theirs.
static void FindNear(const m2World* world, int32_t begin, int32_t end, double h, m2NearShapes* out)
{
    const m2Particles* p = &world->particles;
    m2Aabb all = {{0.0, 0.0}, {0.0, 0.0}};
    bool any = false;
    for (int32_t i = begin; i < end; ++i)
    {
        if (p->particleAlive[i] != 0)
        {
            m2Aabb box = BoxAround(p->particlePositions[i], h);
            all = any ? m2Aabb_Union(all, box) : box;
            any = true;
        }
    }
    out->count = 0;
    if (any)
    {
        m2FindNearShapes(world, all, out);
    }
}

// Every non-sensor shape in the box that touches the particle at.
static void TouchShapes(const m2World* world, m2Pos2 at, float h, float particleInvMass, Kept* kept)
{
    m2Aabb box = BoxAround(at, (double)h);
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t], box);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            Touch touch;
            if (world->shapes.shapeSensor[shape] == 0 &&
                TouchShape(world, at, shape, h, particleInvMass, &touch))
            {
                KeepTouch(kept, shape, touch);
            }
        }
    }
}

// The same from the shapes near its group.
static void TouchNear(const m2World* world, const m2NearShapes* near, m2Pos2 at, float h,
                      float particleInvMass, Kept* kept)
{
    m2Aabb box = BoxAround(at, (double)h);
    for (int32_t n = 0; n < near->count; ++n)
    {
        Touch touch;
        if (m2Aabb_Overlaps(near->boxes[n], box) &&
            TouchShape(world, at, near->shapes[n], h, particleInvMass, &touch))
        {
            KeepTouch(kept, near->shapes[n], touch);
        }
    }
}

static void StageRange(int32_t begin, int32_t end, void* context)
{
    m2World* world = (m2World*)context;
    m2Particles* p = &world->particles;
    float h = 2.0f * p->particleRadius;
    float stride = 0.75f * h;
    float particleInvMass = 1.0f / (p->particleDensity * stride * stride);
    m2NearShapes near;
    near.count = 0;
    for (int32_t i = begin; i < end; ++i)
    {
        if ((i - begin) % M2_NEAR_GROUP == 0)
        {
            int32_t last = end - i < M2_NEAR_GROUP ? end : i + M2_NEAR_GROUP;
            FindNear(world, i, last, (double)h, &near);
        }
        int32_t* bodies = p->particleBodyStageBody + (size_t)i * M2_CONTACTS_PER_PARTICLE;
        bodies[0] = -1;
        p->particleBodyStageDrops[i] = 0;
        if (p->particleAlive[i] == 0 || near.count == 0)
        {
            continue;
        }
        Kept kept;
        kept.count = 0;
        kept.drops = 0;
        if (near.count > 0)
        {
            TouchNear(world, &near, p->particlePositions[i], h, particleInvMass, &kept);
        }
        else
        {
            TouchShapes(world, p->particlePositions[i], h, particleInvMass, &kept);
        }
        p->particleBodyStageDrops[i] = kept.drops;
        for (int32_t k = 0; k < kept.count; ++k)
        {
            int32_t slot = i * M2_CONTACTS_PER_PARTICLE + k;
            bodies[k] = world->shapes.shapeBody[kept.shapes[k]];
            p->particleBodyStageWeight[slot] = kept.touches[k].weight;
            p->particleBodyStageNormal[slot] = kept.touches[k].normal;
            p->particleBodyStageMass[slot] = kept.touches[k].mass;
        }
        if (kept.count < M2_CONTACTS_PER_PARTICLE)
        {
            bodies[kept.count] = -1; // the end of its list
        }
    }
}

// Appends the staged contacts in particle order; a touched body wakes.
static void Gather(m2World* world)
{
    m2Particles* p = &world->particles;
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        m2CountDrops(&p->particleBodyContactsDropped, p->particleBodyStageDrops[i]);
        for (int32_t k = 0; k < M2_CONTACTS_PER_PARTICLE; ++k)
        {
            int32_t slot = i * M2_CONTACTS_PER_PARTICLE + k;
            int32_t body = p->particleBodyStageBody[slot];
            if (body < 0)
            {
                break;
            }
            if (p->particleBodyCount >= p->particleBodyCapacity)
            {
                m2CountDrops(&p->particleBodyContactsDropped, 1);
                continue;
            }
            int32_t out = p->particleBodyCount;
            p->particleBodyCount = out + 1;
            p->particleBodyParticle[out] = i;
            p->particleBodyBody[out] = body;
            p->particleBodyWeight[out] = p->particleBodyStageWeight[slot];
            p->particleBodyNormal[out] = p->particleBodyStageNormal[slot];
            p->particleBodyMass[out] = p->particleBodyStageMass[slot];
            m2WakeIfDynamic(world, body);
        }
    }
}

void m2UpdateParticleContacts(m2World* world)
{
    world->particles.particleBodyCount = 0;
    world->particles.particleBodyContactsDropped = 0;
    if (world->particles.particleCount >= M2_FLUID_THREAD_MIN)
    {
        m2RunParallel(world, StageRange, world, world->particles.maxParticleIndex, 64);
    }
    else
    {
        StageRange(0, world->particles.maxParticleIndex, world);
    }
    Gather(world);
}
