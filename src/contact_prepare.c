// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box2D)
//
// Preparing contacts for the solver. What a contact needs lies in rows of
// four floats: its masses, its normal, its points, its bodies' velocities.
// Eight contacts' rows are read into lanes at once, and the arithmetic then
// runs on all eight, with the operations of one contact alone in their
// order, none of them fused.
//
// Follows Box2D v3's contact_solver.c.
// Theirs: what is worked out of a contact before the substeps, and the
// stiffer row against a body that is not dynamic.
// Ours: reading it in rows of eight contacts, and the materials.
// Their license is in LICENSES/MIT-box2d.txt.

#include "contact_prepare.h"

#include "kept_contact.h"
#include "simd.h"

#include "maul2d/base.h"

// The most that a locked body may move along its free axis, for each part that the contact
// moves along its normal.
#define MOST_ASIDE 3.0f

typedef struct Vec
{
    m2f8 x;
    m2f8 y;
} Vec;

// One row of four floats a lane, each from where it lies or from a copy.
typedef struct Rows
{
    const float* at[M2_LANES];
    float copy[M2_LANES][4];
} Rows;

// What a block's lanes are made from.
typedef struct Sources
{
    const m2Manifold* manifolds[M2_LANES];
    Rows masses;            // invMassA, invIA, invMassB, invIB
    Rows rotations;         // those the manifold is posed by, A's and B's
    Rows normals;           // the manifold's, then its rolling impulse
    Rows centers;           // the local centers of mass, A's and B's
    Rows velocityA;         // x, y, spin
    Rows velocityB;         // the same
    Rows materials;         // friction before its root, restitution, belt, rolling
    float softer[M2_LANES]; // 1 between dynamic bodies, 0 against an anchored one
} Sources;

// A shape's rounding: the radius a rolling resistance acts through, and that
// does not turn with the body.
static float ShapeRadius(const m2ShapeGeometry* g)
{
    if (g->type == m2_polygonShape) // most of them, so they come first
    {
        return g->polygon.radius;
    }
    return g->type == m2_circleShape    ? g->circle.radius
           : g->type == m2_capsuleShape ? g->capsule.radius
                                        : 0.0f;
}

// Surface mixing: friction by geometric mean, restitution by maximum,
// belt speeds add, rolling resistance by maximum, through the larger
// radius.
static void MixMaterials(const m2World* world, uint64_t key, float row[4])
{
    const m2Shapes* s = &world->shapes;
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    row[0] = s->shapeFriction[a] * s->shapeFriction[b];
    row[1] = m2MaxF(s->shapeRestitution[a], s->shapeRestitution[b]);
    row[2] = s->shapeTangentSpeed[a] + s->shapeTangentSpeed[b];
    row[3] = m2MaxF(s->shapeRollingResistance[a], s->shapeRollingResistance[b]);
    if (row[3] > 0.0f)
    {
        row[3] *= m2MaxF(ShapeRadius(&s->shapeGeometry[a]), ShapeRadius(&s->shapeGeometry[b]));
    }
}

static void PutPair(Rows* rows, int32_t lane, m2Vec2 a, m2Vec2 b)
{
    float* row = rows->copy[lane];
    row[0] = a.x;
    row[1] = a.y;
    row[2] = b.x;
    row[3] = b.y;
    rows->at[lane] = row;
}

static void PutVelocity(const m2World* world, Rows* rows, int32_t lane, int32_t body)
{
    m2Vec2 v = world->bodies.linearVelocities[body];
    PutPair(rows, lane, v, (m2Vec2){world->bodies.angularVelocities[body], 0.0f});
}

static void ReadLane(const m2World* world, const m2ContactConstraint* c, Sources* from,
                     m2ContactBlock* block, int32_t lane)
{
    int32_t a = c->bodyA;
    int32_t b = c->bodyB;
    int32_t pair = c->pairIndex;
    bool movesA = world->bodies.types[a] == (uint8_t)m2_dynamicBody;
    bool movesB = world->bodies.types[b] == (uint8_t)m2_dynamicBody;
    block->bodyA[lane] = a;
    block->bodyB[lane] = b;
    block->pairIndex[lane] = pair;
    block->writeA[lane] = movesA ? 1 : 0;
    block->writeB[lane] = movesB ? 1 : 0;
    m2PutLocks(world, block, lane);
    from->softer[lane] = movesA && movesB ? 1.0f : 0.0f;
    const m2Manifold* manifold = &world->contacts.manifolds[pair];
    from->manifolds[lane] = manifold;
    PutPair(&from->normals, lane, manifold->normal, (m2Vec2){manifold->rollingImpulse, 0.0f});
    from->masses.at[lane] = &c->invMassA;
    m2Rot qA = m2ContactRotationA(world, pair, a);
    m2Rot qB = m2ContactRotationB(world, pair, b);
    PutPair(&from->rotations, lane, (m2Vec2){qA.c, qA.s}, (m2Vec2){qB.c, qB.s});
    PutPair(&from->centers, lane, world->bodies.localCenters[a], world->bodies.localCenters[b]);
    PutVelocity(world, &from->velocityA, lane, a);
    PutVelocity(world, &from->velocityB, lane, b);
    uint64_t key = world->contacts.pairKeys[pair];
    MixMaterials(world, key, from->materials.copy[lane]);
    from->materials.at[lane] = from->materials.copy[lane];
    block->radiusA[lane] = ShapeRadius(&world->shapes.shapeGeometry[(int32_t)(key >> 32)]);
    block->radiusB[lane] = ShapeRadius(&world->shapes.shapeGeometry[(int32_t)(key & 0xFFFFFFFFu)]);
}

static m2f8 Dot(Vec a, Vec b)
{
    return m2F8Add(m2F8Mul(a.x, b.x), m2F8Mul(a.y, b.y));
}

static Vec Sub(Vec a, Vec b)
{
    return (Vec){m2F8Sub(a.x, b.x), m2F8Sub(a.y, b.y)};
}

// v turned by the rotation (c, s).
static Vec Turn(m2f8 c, m2f8 s, Vec v)
{
    return (Vec){m2F8Sub(m2F8Mul(c, v.x), m2F8Mul(s, v.y)),
                 m2F8Add(m2F8Mul(s, v.x), m2F8Mul(c, v.y))};
}

// 1 / x where x is above zero, and zero elsewhere.
static m2f8 InverseOrZero(m2f8 x)
{
    m2f8 zero = m2F8Zero();
    return m2F8Select(m2F8GT(x, zero), m2F8Div(m2F8Set1(1.0f), x), zero);
}

// The velocity of a body at the end of an arm; v holds x, y and the spin.
static Vec PointVelocity(const m2f8 v[4], Vec arm)
{
    return (Vec){m2F8Sub(v[0], m2F8Mul(v[2], arm.y)), m2F8Add(v[1], m2F8Mul(v[2], arm.x))};
}

// The rows of a block that its points share.
typedef struct Shared
{
    m2f8 masses[4];
    m2f8 rotations[4];
    m2f8 centers[4];
    m2f8 velocityA[4];
    m2f8 velocityB[4];
    Vec normal;
    Vec freeA; // one for each axis that the body is free along, zero for a locked one
    Vec freeB;
    m2f8 isLocked;
} Shared;

// How much an impulse along dir moves a body along it, and how much along its one free
// axis, where the other is locked.
static m2f8 FreeTerm(m2f8 mass, Vec free, Vec dir, m2f8* aside)
{
    m2f8 one = m2F8Set1(1.0f);
    m2f8 x = m2F8Mul(m2F8Mul(free.x, m2F8Sub(one, free.y)), m2F8Max(dir.x, m2F8Neg(dir.x)));
    m2f8 y = m2F8Mul(m2F8Mul(free.y, m2F8Sub(one, free.x)), m2F8Max(dir.y, m2F8Neg(dir.y)));
    *aside = m2F8Mul(mass, m2F8Add(x, y));
    return m2F8Mul(mass, m2F8Add(m2F8Mul(free.x, m2F8Mul(dir.x, dir.x)),
                                 m2F8Mul(free.y, m2F8Mul(dir.y, dir.y))));
}

// How much an impulse along dir moves both centers along it. A body that is locked
// against one axis gives way along the other alone. Where that is all but at a right
// angle to dir, the impulse that takes the whole speed would send it along the axis many
// times as fast, and the push out of an overlap would be a shot: there it is less.
static m2f8 CenterTerm(const Shared* shared, Vec dir)
{
    m2f8 whole = m2F8Add(shared->masses[0], shared->masses[2]);
    m2f8 asideA;
    m2f8 asideB;
    m2f8 free = m2F8Add(FreeTerm(shared->masses[0], shared->freeA, dir, &asideA),
                        FreeTerm(shared->masses[2], shared->freeB, dir, &asideB));
    free = m2F8Max(free, m2F8Mul(m2F8Set1(1.0f / MOST_ASIDE), m2F8Max(asideA, asideB)));
    return m2F8Select(shared->isLocked, free, whole);
}

// Inverse effective mass of a row along dir through the arms; zero mass
// marks a row that cannot move.
static m2f8 RowMass(const Shared* shared, Vec armA, Vec armB, Vec dir)
{
    const m2f8* masses = shared->masses;
    m2f8 turnA = m2F8Sub(m2F8Mul(armA.x, dir.y), m2F8Mul(armA.y, dir.x));
    m2f8 turnB = m2F8Sub(m2F8Mul(armB.x, dir.y), m2F8Mul(armB.y, dir.x));
    m2f8 k = CenterTerm(shared, dir);
    k = m2F8Add(k, m2F8Mul(m2F8Mul(masses[1], turnA), turnA));
    k = m2F8Add(k, m2F8Mul(m2F8Mul(masses[3], turnB), turnB));
    return InverseOrZero(k);
}

// Notes which lanes have a locked body, and what of their masses is free.
static void PrepareLocks(Shared* shared, const m2ContactBlock* block)
{
    m2f8 ax = m2F8Load(block->freeAX);
    m2f8 ay = m2F8Load(block->freeAY);
    m2f8 bx = m2F8Load(block->freeBX);
    m2f8 by = m2F8Load(block->freeBY);
    shared->freeA = (Vec){ax, ay};
    shared->freeB = (Vec){bx, by};
    shared->isLocked = m2F8LT(m2F8Min(m2F8Min(ax, ay), m2F8Min(bx, by)), m2F8Set1(1.0f));
}

static void PreparePoint(const Sources* from, const Shared* shared, int32_t k, m2LanePoint* point)
{
    const float* anchorRows[M2_LANES];
    const float* impulseRows[M2_LANES];
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        const m2ManifoldPoint* mp = &from->manifolds[lane]->points[k];
        anchorRows[lane] = &mp->anchorA.x;
        impulseRows[lane] = &mp->anchorB.y; // then the separation and both impulses
    }
    m2f8 anchors[4];
    m2f8 impulses[4];
    m2F8LoadRows4(anchorRows, anchors);
    m2F8LoadRows4(impulseRows, impulses);
    const m2f8* q = shared->rotations;
    const m2f8* center = shared->centers;
    Vec armA = Turn(q[0], q[1], Sub((Vec){anchors[0], anchors[1]}, (Vec){center[0], center[1]}));
    Vec armB = Turn(q[2], q[3], Sub((Vec){anchors[2], anchors[3]}, (Vec){center[2], center[3]}));
    m2F8Store(point->armAX, armA.x);
    m2F8Store(point->armAY, armA.y);
    m2F8Store(point->armBX, armB.x);
    m2F8Store(point->armBY, armB.y);
    // The solver measures separation as gap + n.(dB + armB' - dA - armA')
    // with the arms turned by the rotation since the step began, so the
    // prepare-time arm offset is taken out of the gap here once.
    Vec n = shared->normal;
    m2F8Store(point->gap, m2F8Sub(impulses[1], Dot(Sub(armB, armA), n)));
    m2F8Store(point->normalImpulse, impulses[2]);
    m2F8Store(point->tangentImpulse, impulses[3]);
    m2F8Store(point->normalMass, RowMass(shared, armA, armB, n));
    m2F8Store(point->tangentMass, RowMass(shared, armA, armB, (Vec){m2F8Neg(n.y), n.x}));
    Vec speed = Sub(PointVelocity(shared->velocityB, armB), PointVelocity(shared->velocityA, armA));
    m2F8Store(point->approach, Dot(speed, n));
}

// Contacts with a static or kinematic body use the stiffer softness: a soft
// ground row stores energy under a tall stack.
static void PrepareSoftness(const Sources* from, const m2Softness soft[2], m2ContactBlock* block)
{
    m2f8 between = m2F8GT(m2F8Load(from->softer), m2F8Zero());
    m2F8Store(block->pushRate, m2F8Select(between, m2F8Set1(soft[0].massScale * soft[0].biasRate),
                                          m2F8Set1(soft[1].massScale * soft[1].biasRate)));
    m2F8Store(block->massScale,
              m2F8Select(between, m2F8Set1(soft[0].massScale), m2F8Set1(soft[1].massScale)));
    m2F8Store(block->impulseScale,
              m2F8Select(between, m2F8Set1(soft[0].impulseScale), m2F8Set1(soft[1].impulseScale)));
}

// How much of an impulse at one point of a block arrives at the other, as a part of what
// the other's own does. Two points that are nearly one would take any share of a load, so
// together they feel each other by a little less than all.
static void PreparePulls(const Shared* shared, m2ContactBlock* block)
{
    Vec n = shared->normal;
    m2f8 k = CenterTerm(shared, n);
    m2f8 turns[4];
    for (int32_t i = 0; i < 2; ++i)
    {
        const m2LanePoint* point = &block->points[i];
        turns[i] =
            m2F8Sub(m2F8Mul(m2F8Load(point->armAX), n.y), m2F8Mul(m2F8Load(point->armAY), n.x));
        turns[2 + i] =
            m2F8Sub(m2F8Mul(m2F8Load(point->armBX), n.y), m2F8Mul(m2F8Load(point->armBY), n.x));
    }
    k = m2F8Add(k, m2F8Mul(shared->masses[1], m2F8Mul(turns[0], turns[1])));
    k = m2F8Add(k, m2F8Mul(shared->masses[3], m2F8Mul(turns[2], turns[3])));
    m2f8 most = m2F8Set1(0.995f);
    m2f8 pull0 = m2F8Mul(k, m2F8Load(block->points[0].normalMass));
    m2f8 pull1 = m2F8Mul(k, m2F8Load(block->points[1].normalMass));
    m2f8 product = m2F8Mul(pull0, pull1);
    m2f8 less = m2F8Select(m2F8GT(product, most), m2F8Sqrt(m2F8Div(most, product)), m2F8Set1(1.0f));
    m2F8Store(block->points[0].normalPull, m2F8Mul(pull0, less));
    m2F8Store(block->points[1].normalPull, m2F8Mul(pull1, less));
}

void m2PrepareContactLanes(const m2World* world, const m2ContactConstraint* constraints,
                           const m2Softness soft[2], int32_t count, int32_t pointCount,
                           m2ContactBlock* block)
{
    Sources from;
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        // The lanes past the last constraint read the first again.
        ReadLane(world, constraints + (lane < count ? lane : 0), &from, block, lane);
    }
    Shared shared;
    m2F8LoadRows4(from.masses.at, shared.masses);
    m2F8LoadRows4(from.rotations.at, shared.rotations);
    m2F8LoadRows4(from.centers.at, shared.centers);
    m2F8LoadRows4(from.velocityA.at, shared.velocityA);
    m2F8LoadRows4(from.velocityB.at, shared.velocityB);
    PrepareLocks(&shared, block);
    m2F8Store(block->invMassA, shared.masses[0]);
    m2F8Store(block->invIA, shared.masses[1]);
    m2F8Store(block->invMassB, shared.masses[2]);
    m2F8Store(block->invIB, shared.masses[3]);

    m2f8 materials[4];
    m2F8LoadRows4(from.materials.at, materials);
    m2F8Store(block->friction, m2F8Sqrt(materials[0]));
    m2F8Store(block->restitution, materials[1]);
    m2F8Store(block->beltSpeed, materials[2]);
    m2F8Store(block->rollingResistance, materials[3]);
    PrepareSoftness(&from, soft, block);

    m2f8 normals[4];
    m2F8LoadRows4(from.normals.at, normals);
    shared.normal = Turn(shared.rotations[0], shared.rotations[1], (Vec){normals[0], normals[1]});
    m2F8Store(block->normalX, shared.normal.x);
    m2F8Store(block->normalY, shared.normal.y);
    m2F8Store(block->rollingMass, InverseOrZero(m2F8Add(shared.masses[1], shared.masses[3])));
    m2F8Store(block->rollingImpulse,
              m2F8Select(m2F8GT(materials[3], m2F8Zero()), normals[2], m2F8Zero()));
    for (int32_t k = 0; k < pointCount; ++k)
    {
        PreparePoint(&from, &shared, k, &block->points[k]);
    }
    if (pointCount == 2)
    {
        PreparePulls(&shared, block);
    }
}

void m2RefreshContactLanes(const m2World* world, const int32_t* order, m2ContactBlock* block)
{
    Vec n = {m2F8Load(block->normalX), m2F8Load(block->normalY)};
    const m2Manifold* manifolds[M2_LANES];
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        // The lanes past the last constraint read the first again.
        int32_t pair = order[lane < block->lanes ? lane : 0];
        block->pairIndex[lane] = pair;
        manifolds[lane] = &world->contacts.manifolds[pair];
    }
    for (int32_t k = 0; k < block->pointCount; ++k)
    {
        m2LanePoint* point = &block->points[k];
        const float* rows[M2_LANES];
        for (int32_t lane = 0; lane < M2_LANES; ++lane)
        {
            rows[lane] = &manifolds[lane]->points[k].anchorB.y;
        }
        m2f8 impulses[4];
        m2F8LoadRows4(rows, impulses);
        Vec apart = {m2F8Sub(m2F8Load(point->armBX), m2F8Load(point->armAX)),
                     m2F8Sub(m2F8Load(point->armBY), m2F8Load(point->armAY))};
        m2F8Store(point->gap, m2F8Sub(impulses[1], Dot(apart, n)));
        m2F8Store(point->normalImpulse, impulses[2]);
        m2F8Store(point->tangentImpulse, impulses[3]);
    }
    for (int32_t lane = 0; block->rolls && lane < block->lanes; ++lane)
    {
        bool rolls = block->rollingResistance[lane] > 0.0f;
        block->rollingImpulse[lane] = rolls ? manifolds[lane]->rollingImpulse : 0.0f;
    }
}
