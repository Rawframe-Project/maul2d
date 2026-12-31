// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The per-element rules of an incoming snapshot (state_checks.h). The
// range rules call the validators the defs, the setters and replay use
// (core.h), so a value one path accepts every path accepts.

#include "state_checks.h"

#include "core.h"
#include "dynamic_tree.h"
#include "geometry.h"

#include "maul2d/base.h"
#include "maul2d/joint.h"

#include <stddef.h>
#include <string.h>

static int32_t ReadInt32(const uint8_t* bytes)
{
    int32_t value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

M2_NODISCARD static bool InRange(int64_t value, int64_t lo, int64_t hi)
{
    return value >= lo && value <= hi;
}

M2_NODISCARD static bool CheckIndices(const uint8_t* data, size_t count, int64_t lo, int64_t range)
{
    for (size_t i = 0; i < count; ++i)
    {
        if (!InRange(ReadInt32(data + 4 * i), lo, range - 1))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckBytes(const uint8_t* data, size_t count, uint8_t max)
{
    for (size_t i = 0; i < count; ++i)
    {
        if (data[i] > max)
        {
            return false;
        }
    }
    return true;
}

// Whether bytes are zero, so that a negative zero is none.
M2_NODISCARD static bool AllZero(const void* start, size_t size)
{
    const uint8_t* bytes = (const uint8_t*)start;
    uint8_t set = 0;
    for (size_t i = 0; i < size; ++i)
    {
        set |= bytes[i];
    }
    return set == 0;
}

// Whether a geometry holds zeros past its shape in the union, as every writer
// leaves it. What lies past a polygon's count, m2SnapshotCheck compares.
M2_NODISCARD static bool UnusedIsZero(const m2ShapeGeometry* g)
{
    size_t used = sizeof(*g);
    switch (g->type)
    {
    case m2_circleShape:
        used = offsetof(m2ShapeGeometry, circle) + sizeof(g->circle);
        break;
    case m2_capsuleShape:
        used = offsetof(m2ShapeGeometry, capsule) + sizeof(g->capsule);
        break;
    case m2_segmentShape:
        used = offsetof(m2ShapeGeometry, segment) + sizeof(g->segment);
        break;
    case m2_chainSegmentShape:
        used = offsetof(m2ShapeGeometry, chainSegment) + sizeof(g->chainSegment);
        break;
    default:
        break;
    }
    return AllZero((const uint8_t*)g + used, sizeof(*g) - used);
}

M2_NODISCARD static bool CheckGeometry(const uint8_t* data, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        m2ShapeGeometry g;
        memcpy(&g, data + i * sizeof(g), sizeof(g));
        if (!InRange(g.type, m2_circleShape, m2_chainSegmentShape) ||
            (g.type == m2_polygonShape && !InRange(g.polygon.count, 3, M2_MAX_POLYGON_VERTICES)) ||
            !UnusedIsZero(&g))
        {
            return false;
        }
    }
    return true;
}

// Whether a manifold holds zeros where it says nothing: past its last point,
// and everywhere when it has none.
M2_NODISCARD static bool RestIsZero(const m2Manifold* m)
{
    if (m->pointCount == 0)
    {
        return AllZero(m, sizeof(*m));
    }
    return m->pointCount == 2 || AllZero(&m->points[1], sizeof(m->points[1]));
}

// A point count that fits, finite geometry, no flag but the persisted bit,
// and the accumulated impulses within M2_IMPULSE_LIMIT, where the solver
// holds them.
M2_NODISCARD static bool CheckManifolds(const uint8_t* data, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        m2Manifold m;
        memcpy(&m, data + i * sizeof(m), sizeof(m));
        if (!InRange(m.pointCount, 0, 2) || !m2FiniteVec2(m.normal) ||
            !m2ValidImpulse(m.rollingImpulse))
        {
            return false;
        }
        if (!RestIsZero(&m))
        {
            return false;
        }
        for (int32_t k = 0; k < m.pointCount; ++k)
        {
            const m2ManifoldPoint* p = &m.points[k];
            if (!m2FiniteVec2(p->anchorA) || !m2FiniteVec2(p->anchorB) ||
                !m2FiniteF(p->separation) || !m2ValidImpulse(p->normalImpulse) ||
                !m2ValidImpulse(p->tangentImpulse) || p->flags > 1)
            {
                return false;
            }
        }
    }
    return true;
}

// Zeros where no contact is kept, else rotations and separations a full
// test can give.
M2_NODISCARD static bool CheckKeptContacts(const uint8_t* data, size_t count)
{
    static const m2KeptContact none = {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}};
    for (size_t i = 0; i < count; ++i)
    {
        m2KeptContact k;
        memcpy(&k, data + i * sizeof(k), sizeof(k));
        // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bit-exact compare
        if (memcmp(&k, &none, sizeof(k)) == 0)
        {
            continue;
        }
        if (!m2HeldRot(k.rotationA) || !m2HeldRot(k.rotationB) || !m2FiniteF(k.separations[0]) ||
            !m2FiniteF(k.separations[1]))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckPairKeys(const uint8_t* data, size_t count, int64_t shapes)
{
    for (size_t i = 0; i < count; ++i)
    {
        uint64_t key;
        memcpy(&key, data + i * sizeof(key), sizeof(key));
        if ((int64_t)(key >> 32) >= shapes || (int64_t)(key & 0xFFFFFFFFu) >= shapes)
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckTrees(const uint8_t* data, size_t bytes, int64_t nodes)
{
    for (size_t at = 0; at + sizeof(m2DynamicTree) <= bytes; at += sizeof(m2DynamicTree))
    {
        m2DynamicTree tree;
        memcpy(&tree, data + at, sizeof(tree));
        if (!InRange(tree.root, -1, nodes - 1) || !InRange(tree.freeList, -1, nodes - 1) ||
            !InRange(tree.nodeCount, 0, nodes) || !InRange(tree.nodesUsed, 0, nodes))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckTreeNodes(const uint8_t* data, size_t count, int64_t nodes,
                                        int64_t shapes)
{
    for (size_t i = 0; i < count; ++i)
    {
        m2TreeNode node;
        memcpy(&node, data + i * sizeof(node), sizeof(node));
        if (!InRange(node.child1, -1, nodes - 1) || !InRange(node.child2, -1, nodes - 1) ||
            !InRange(node.parent, -1, nodes - 1) || !InRange(node.userData, -1, shapes - 1) ||
            node.pad != 0)
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckFinite(const uint8_t* data, size_t bytes, size_t width)
{
    for (size_t at = 0; at + width <= bytes; at += width)
    {
        bool finite;
        if (width == sizeof(float))
        {
            float f;
            memcpy(&f, data + at, sizeof(f));
            finite = m2FiniteF(f);
        }
        else
        {
            double d;
            memcpy(&d, data + at, sizeof(d));
            finite = m2FiniteD(d);
        }
        if (!finite)
        {
            return false;
        }
    }
    return true;
}

// Every float of the block passes valid.
M2_NODISCARD static bool CheckFloats(const uint8_t* data, size_t bytes, bool (*valid)(float))
{
    for (size_t at = 0; at + sizeof(float) <= bytes; at += sizeof(float))
    {
        float f;
        memcpy(&f, data + at, sizeof(f));
        if (!valid(f))
        {
            return false;
        }
    }
    return true;
}

// One axis of an acceleration, through the vector's own validator.
M2_NODISCARD static bool AccelerationAxisValid(float x)
{
    return m2ValidAcceleration((m2Vec2){x, 0.0f});
}

// The last step's 1 / substep: 0 before the first step, else
// substepCount / dt for a step m2World_Step accepts. Dividing by a power
// of two is exact, so the largest a step stores rounds to exactly the
// bound.
M2_NODISCARD static bool InverseStepValid(float x)
{
    return x == 0.0f || m2WithinF(x, 1.0f / M2_STEP_LIMIT, (float)M2_MAX_SUBSTEPS / M2_MIN_STEP);
}

M2_NODISCARD static bool CheckRange(const uint8_t* data, size_t bytes, m2Check check)
{
    switch (check)
    {
    case m2_check_speed:
        return CheckFloats(data, bytes, m2ValidSpeed);
    case m2_check_acceleration:
        return CheckFloats(data, bytes, AccelerationAxisValid);
    case m2_check_gravityScale:
        return CheckFloats(data, bytes, m2ValidGravityScale);
    case m2_check_rate:
        return CheckFloats(data, bytes, m2ValidRate);
    case m2_check_coefficient:
        return CheckFloats(data, bytes, m2ValidCoefficient);
    case m2_check_restitution:
        return CheckFloats(data, bytes, m2ValidRestitution);
    case m2_check_density:
        return CheckFloats(data, bytes, m2ValidDensity);
    case m2_check_force:
        return CheckFloats(data, bytes, m2ValidForce);
    case m2_check_maxForce:
        return CheckFloats(data, bytes, m2ValidMaxForce);
    case m2_check_sleepThreshold:
        return CheckFloats(data, bytes, m2ValidSleepThreshold);
    case m2_check_impulse:
        return CheckFloats(data, bytes, m2ValidImpulse);
    case m2_check_breakLimit:
        return CheckFloats(data, bytes, m2ValidBreakLimit);
    case m2_check_inverseStep:
        return CheckFloats(data, bytes, InverseStepValid);
    default:
        return false;
    }
}

M2_NODISCARD static bool CheckLocal(const uint8_t* data, size_t bytes)
{
    for (size_t at = 0; at + sizeof(float) <= bytes; at += sizeof(float))
    {
        float f;
        memcpy(&f, data + at, sizeof(f));
        if (!(f >= -M2_LOCAL_LIMIT && f <= M2_LOCAL_LIMIT))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckTransforms(const uint8_t* data, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        m2Transform xf;
        memcpy(&xf, data + i * sizeof(xf), sizeof(xf));
        if (!m2FinitePos2(xf.p) || !m2HeldRot(xf.q))
        {
            return false;
        }
    }
    return true;
}

M2_NODISCARD static bool CheckOneWays(const uint8_t* data, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        float way[3]; // the direction and the margin
        memcpy(way, data + i * sizeof(way), sizeof(way));
        bool solid = way[0] == 0.0f && way[1] == 0.0f;
        if (!(solid || m2HeldRot((m2Rot){way[0], way[1]})) ||
            m2CheckLocalLength(way[2]) != m2_success)
        {
            return false;
        }
    }
    return true;
}

bool m2StateCheckElements(const uint8_t* data, size_t count, size_t elementSize, m2Check check,
                          m2StateBounds bounds)
{
    int64_t range = bounds.range;
    switch (check)
    {
    case m2_check_none:
        return true;
    case m2_check_index:
        return CheckIndices(data, count, 0, range);
    case m2_check_indexOrNone:
        return CheckIndices(data, count, -1, range);
    case m2_check_count:
        return InRange(ReadInt32(data), 0, range);
    case m2_check_cursor:
        return InRange(ReadInt32(data), 0, range > 0 ? range - 1 : 0);
    case m2_check_bool:
        return CheckBytes(data, count, 1);
    case m2_check_bodyType:
        return CheckBytes(data, count, (uint8_t)m2_dynamicBody);
    case m2_check_jointType:
        return CheckBytes(data, count, (uint8_t)m2_ratchetJoint);
    case m2_check_geometry:
        return CheckGeometry(data, count);
    case m2_check_manifold:
        return CheckManifolds(data, count);
    case m2_check_keptContact:
        return CheckKeptContacts(data, count);
    case m2_check_pairKey:
        return CheckPairKeys(data, count, range);
    case m2_check_tree:
        return CheckTrees(data, elementSize, range);
    case m2_check_treeNode:
        return CheckTreeNodes(data, count, range, bounds.shapes);
    case m2_check_finite32:
        return CheckFinite(data, count * elementSize, sizeof(float));
    case m2_check_finite64:
        return CheckFinite(data, count * elementSize, sizeof(double));
    case m2_check_local:
        return CheckLocal(data, count * elementSize);
    case m2_check_transform:
        return CheckTransforms(data, count);
    case m2_check_oneWay:
        return CheckOneWays(data, count);
    default:
        return CheckRange(data, count * elementSize, check);
    }
}
