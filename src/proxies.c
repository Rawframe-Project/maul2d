// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A shape's proxy in the broadphase trees: its fat box, refitted when the
// shape leaves it, and the moved list the next pair update reads. The
// writers, the step and the sleep pass all refit through here.

#include "proxies.h"

#include "dynamic_tree.h"
#include "geometry.h"
#include "world_internal.h"

// Fat margin in meters: how far a shape may move before its proxy refits.
#define M2_AABB_MARGIN 0.1

m2Aabb m2Fatten(m2Aabb aabb)
{
    aabb.lowerBound.x -= M2_AABB_MARGIN;
    aabb.lowerBound.y -= M2_AABB_MARGIN;
    aabb.upperBound.x += M2_AABB_MARGIN;
    aabb.upperBound.y += M2_AABB_MARGIN;
    return aabb;
}

m2Aabb m2ShapeTightAabb(const m2World* world, int32_t shapeIndex)
{
    int32_t body = world->shapes.shapeBody[shapeIndex];
    return m2ComputeShapeAabb(&world->shapes.shapeGeometry[shapeIndex],
                              world->bodies.transforms[body]);
}

int32_t m2ShapeTreeIndex(const m2World* world, int32_t shapeIndex)
{
    return world->bodies.types[world->shapes.shapeBody[shapeIndex]];
}

// Whether a treed shape's fat box holds its tight box.
M2_NODISCARD static bool Holds(const m2World* world, int32_t shapeIndex, m2Aabb tight)
{
    int32_t proxy = world->broadphase.proxyIds[shapeIndex];
    int32_t tree = m2ShapeTreeIndex(world, shapeIndex);
    return m2Aabb_Contains(world->broadphase.treeNodes[tree][proxy].aabb, tight);
}

bool m2RefitProxy(m2World* world, int32_t shapeIndex)
{
    m2Aabb tight = m2ShapeTightAabb(world, shapeIndex);
    if (Holds(world, shapeIndex, tight))
    {
        return false;
    }
    int32_t proxy = world->broadphase.proxyIds[shapeIndex];
    int32_t tree = m2ShapeTreeIndex(world, shapeIndex);
    m2TreeMove(&world->broadphase.trees[tree], world->broadphase.treeNodes[tree], proxy,
               m2Fatten(tight));
    return true;
}

void m2RefitBodyProxies(m2World* world, int32_t bodyIndex)
{
    for (int32_t s = world->bodies.bodyShapeHead[bodyIndex]; s != -1;
         s = world->shapes.shapeNext[s])
    {
        if (world->broadphase.proxyIds[s] != M2_NULL_NODE && m2RefitProxy(world, s))
        {
            m2PushMoved(world, s);
        }
    }
}

// The bodies whose boxes follow them: enabled, not static, and awake if
// dynamic.
M2_NODISCARD static bool BoxesFollow(const m2World* world, int32_t i)
{
    return world->bodies.alive[i] != 0 && world->bodies.disabled[i] == 0 &&
           world->bodies.types[i] != (uint8_t)m2_staticBody &&
           (world->bodies.types[i] != (uint8_t)m2_dynamicBody || world->bodies.asleep[i] == 0);
}

M2_NODISCARD static bool LeftItsBoxes(const m2World* world, int32_t bodyIndex)
{
    for (int32_t s = world->bodies.bodyShapeHead[bodyIndex]; s != -1;
         s = world->shapes.shapeNext[s])
    {
        if (world->broadphase.proxyIds[s] != M2_NULL_NODE &&
            !Holds(world, s, m2ShapeTightAabb(world, s)))
        {
            return true;
        }
    }
    return false;
}

void m2MarkLeavers(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        world->solver.leftBoxes[i] = BoxesFollow(world, i) && LeftItsBoxes(world, i) ? 1 : 0;
    }
}

void m2RefitLeavers(m2World* world)
{
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        if (world->solver.leftBoxes[i] != 0)
        {
            m2RefitBodyProxies(world, i);
        }
    }
}

void m2PushMoved(m2World* world, int32_t shapeIndex)
{
    if (world->broadphase.inMoved[shapeIndex] != 0)
    {
        return;
    }
    world->broadphase.inMoved[shapeIndex] = 1;
    world->broadphase.moved[world->broadphase.movedCount] = shapeIndex;
    world->broadphase.movedCount += 1;
}
