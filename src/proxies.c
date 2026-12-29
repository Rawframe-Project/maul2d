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

m2Aabb m2ShapeTightAabb(const m2World* world, int32_t shapeIndex)
{
    int32_t body = world->shapes.shapeBody[shapeIndex];
    return m2ComputeShapeAabb(&world->shapes.shapeGeometry[shapeIndex],
                              world->bodies.transforms[body]);
}

// Half of what two shapes may be apart and still touch, and room for two
// roundings. The contact tests turn a shape's points about its body's origin
// in f32, so their error grows with the distance from there. The box's own
// bounds are rounded in f64, by more the further out in the world they lie:
// some four times the space between two doubles there. A bound is rounded at
// most three times on its way into a tree, each time by half that space.
//
// The limit keeps bodies apart that are too far for a contact test in f32, and
// loses no contact. Along an axis a shape reaches at most 2.5 times
// M2_LOCAL_LIMIT from its body, two of them 5e5 m. Where doubles lie 2^19 m
// apart, 524288, or more, only bodies at the same place can touch, and their
// boxes meet. Up to 2^18 m the three roundings take 393216 m at most.
#define M2_REACH       (0.5 * (double)M2_SPECULATIVE_DISTANCE)
#define M2_REACH_ERROR 4e-6
#define M2_PLACE_ERROR 1e-15
#define M2_PLACE_LIMIT 1e6

m2Aabb m2ReachBox(m2Aabb tight, m2Pos2 origin)
{
    double far1 = m2Farther(tight.lowerBound.x - origin.x, tight.upperBound.x - origin.x);
    double far2 = m2Farther(tight.lowerBound.y - origin.y, tight.upperBound.y - origin.y);
    double place = m2Farther(tight.lowerBound.x, tight.upperBound.x) +
                   m2Farther(tight.lowerBound.y, tight.upperBound.y);
    double rounding = M2_PLACE_ERROR * place; // infinite when the sum is
    rounding = rounding < M2_PLACE_LIMIT ? rounding : M2_PLACE_LIMIT;
    double reach = M2_REACH + M2_REACH_ERROR * (far1 + far2) + rounding;
    return (m2Aabb){{tight.lowerBound.x - reach, tight.lowerBound.y - reach},
                    {tight.upperBound.x + reach, tight.upperBound.y + reach}};
}

static m2Aabb ReachBox(const m2World* world, int32_t shapeIndex, m2Aabb tight)
{
    return m2ReachBox(tight, world->bodies.transforms[world->shapes.shapeBody[shapeIndex]].p);
}

void m2SetReachBox(m2World* world, int32_t shapeIndex, m2Aabb tight)
{
    world->broadphase.reachBoxes[shapeIndex] = ReachBox(world, shapeIndex, tight);
}

// A new fat box for a shape whose reach box is set. It goes around that and
// not around the shape: far out in the world, or on a huge shape, the reach
// alone is more than the margin.
static m2Aabb FatBox(const m2World* world, int32_t shapeIndex)
{
    double margin = world->broadphase.boxMargin;
    m2Aabb box = world->broadphase.reachBoxes[shapeIndex];
    box.lowerBound.x -= margin;
    box.lowerBound.y -= margin;
    box.upperBound.x += margin;
    box.upperBound.y += margin;
    return box;
}

void m2InsertProxy(m2World* world, int32_t shapeIndex)
{
    int32_t tree = m2ShapeTreeIndex(world, shapeIndex);
    m2Aabb tight = m2ShapeTightAabb(world, shapeIndex);
    m2SetReachBox(world, shapeIndex, tight);
    world->broadphase.proxyIds[shapeIndex] =
        m2TreeInsert(&world->broadphase.trees[tree], world->broadphase.treeNodes[tree],
                     FatBox(world, shapeIndex), shapeIndex);
}

int32_t m2ShapeTreeIndex(const m2World* world, int32_t shapeIndex)
{
    return world->bodies.types[world->shapes.shapeBody[shapeIndex]];
}

// Whether a treed shape's fat box holds its reach box. Were it only the
// tight one, two shapes at the edges of their fat boxes could be near enough
// for a contact while those boxes do not meet, and no pair would say so.
M2_NODISCARD static bool Holds(const m2World* world, int32_t shapeIndex)
{
    int32_t proxy = world->broadphase.proxyIds[shapeIndex];
    int32_t tree = m2ShapeTreeIndex(world, shapeIndex);
    return m2Aabb_Contains(world->broadphase.treeNodes[tree][proxy].aabb,
                           world->broadphase.reachBoxes[shapeIndex]);
}

bool m2RefitProxy(m2World* world, int32_t shapeIndex)
{
    m2Aabb tight = m2ShapeTightAabb(world, shapeIndex);
    m2SetReachBox(world, shapeIndex, tight);
    if (Holds(world, shapeIndex))
    {
        return false;
    }
    int32_t proxy = world->broadphase.proxyIds[shapeIndex];
    int32_t tree = m2ShapeTreeIndex(world, shapeIndex);
    m2TreeMove(&world->broadphase.trees[tree], world->broadphase.treeNodes[tree], proxy,
               FatBox(world, shapeIndex));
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

// Whether one of a body's shapes left its fat box; sets the reach box of
// each.
M2_NODISCARD static bool LeftItsBoxes(m2World* world, int32_t bodyIndex)
{
    bool left = false;
    for (int32_t s = world->bodies.bodyShapeHead[bodyIndex]; s != -1;
         s = world->shapes.shapeNext[s])
    {
        if (world->broadphase.proxyIds[s] != M2_NULL_NODE)
        {
            m2Aabb tight = m2ShapeTightAabb(world, s);
            m2SetReachBox(world, s, tight);
            left = !Holds(world, s) || left;
        }
    }
    return left;
}

void m2MarkLeavers(m2World* world, int32_t begin, int32_t end)
{
    for (int32_t i = begin; i < end; ++i)
    {
        world->solver.leftBoxes[i] = BoxesFollow(world, i) && LeftItsBoxes(world, i) ? 1 : 0;
    }
}

void m2ReachBoxesAtRest(m2World* world)
{
    for (int32_t s = 0; s < world->shapes.maxShapeIndex; ++s)
    {
        if (world->shapes.shapeAlive[s] != 0 && world->broadphase.proxyIds[s] != M2_NULL_NODE &&
            !BoxesFollow(world, world->shapes.shapeBody[s]))
        {
            m2SetReachBox(world, s, m2ShapeTightAabb(world, s));
        }
    }
}

bool m2BoxesFit(const m2World* world)
{
    for (int32_t s = 0; s < world->shapes.maxShapeIndex; ++s)
    {
        if (world->shapes.shapeAlive[s] == 0 || world->broadphase.proxyIds[s] == M2_NULL_NODE)
        {
            continue;
        }
        m2Aabb tight = m2ShapeTightAabb(world, s);
        m2Aabb reach = ReachBox(world, s, tight);
        m2Aabb kept = world->broadphase.reachBoxes[s];
        if (!Holds(world, s) || !m2Aabb_Contains(kept, reach) || !m2Aabb_Contains(reach, kept))
        {
            return false;
        }
    }
    return true;
}

void m2RefitLeavers(m2World* world)
{
    const uint8_t* left = world->solver.leftBoxes;
    int32_t slots = world->bodies.maxBodyIndex;
    for (int32_t begin = 0; begin < slots; begin += 8)
    {
        int32_t end = slots - begin < 8 ? slots : begin + 8;
        uint64_t any = 1;
        if (end - begin == 8)
        {
            memcpy(&any, left + begin, sizeof(any)); // most bodies are in their boxes
        }
        for (int32_t i = begin; i < end && any != 0; ++i)
        {
            if (left[i] != 0)
            {
                m2RefitBodyProxies(world, i);
            }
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
