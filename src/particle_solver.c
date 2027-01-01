// SPDX-License-Identifier: MIT AND Zlib
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2013 Google, Inc. (LiquidFun)
//
// The particle pass, once per step before the rigid solve. The model is
// double density relaxation (Clavet, Beaudoin and Poulin, 2005) moved
// from positions to velocities.
//
// Every pair closer than one diameter h carries the weight
// q = 1 - r / h. A particle's density is the sum of q^2 over its pairs
// and over the bodies it touches (a wall counts as a neighbor), its near
// density the sum of q^3. The rest density is that of the square
// packing the particle fill lays out at the rest stride of three
// quarters of a diameter: four neighbors at q = 1/4. Above rest density a particle has pressure; a
// pair's two pressures push it apart along its normal, weighted by q. Tensile particles also pull
// below rest density (cohesion) and carry a near pressure weighted by q^2, which stops a droplet
// from collapsing onto itself; plain water feels nothing below rest density, so sparse water never
// moves.
//
// Then, in order: powder grains packed tighter than the rest stride
// push apart; spring nets and elastic triads pull toward their spawn
// shape (shape matching, Mueller et al. 2005); viscous particles lose
// relative speed to their neighbors (XSPH); every approaching pair and
// contact loses approach speed, linearly and quadratically in it, at
// most all of it; the speed of any particle is held to one diameter
// per step, which keeps neighbors discoverable; a particle that would
// cross into a body this step is stopped just outside it; positions
// advance.
//
// Speeds are measured against the critical speed h / dt: pressure is a
// speed, cohesion a negative one, and nothing moves faster than the
// critical speed. Bodies take the equal and opposite impulse of every
// contact push, which is what floats a crate.
//
// Altered from LiquidFun's b2ParticleSystem.cpp.
// Theirs: the elastic triads, the spring nets and the push between powder
// grains.
// Ours: the density, pressure and viscosity, the contacts with bodies, and
// all else here.
// Their license is in LICENSES/Zlib-liquidfun.txt.

#include "body.h"
#include "dynamic_tree.h"
#include "one_way.h"
#include "particle.h"
#include "query.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

// Four neighbors at q = 1/4: the density of the rest packing.
#define M2_FLUID_REST_DENSITY 0.25f
// The weight of a pair at the rest stride.
#define M2_FLUID_REST_WEIGHT 0.25f
// No particle's pressure exceeds this share of the critical speed.
#define M2_FLUID_MAX_PRESSURE 0.25f
// How far outside a surface a crossing particle stops.
#define M2_FLUID_SURFACE_GAP 0.005f

// A particle's crossing candidates: 32 per broadphase tree, so the lowest
// slots kept include every shape whenever no tree holds more than 32 of
// them in the sweep.
#define M2_CROSSING_CANDIDATES (32 * M2_TREE_COUNT)

// The step's scales.
typedef struct Fluid
{
    float dt;
    float invDt;
    float h;        // interaction radius: one diameter
    float critical; // h / dt
    float invMass;  // of one particle
} Fluid;

static Fluid MakeFluid(const m2World* world, float dt)
{
    Fluid f;
    f.dt = dt;
    f.invDt = 1.0f / dt;
    f.h = 2.0f * world->particles.particleRadius;
    f.critical = f.h * f.invDt;
    float stride = 0.75f * f.h;
    f.invMass = 1.0f / (world->particles.particleDensity * stride * stride);
    return f;
}

static m2Vec2 Rotate(m2Rot q, m2Vec2 v)
{
    return (m2Vec2){q.c * v.x - q.s * v.y, q.s * v.x + q.c * v.y};
}

// From a body's center of mass to a particle.
static m2Vec2 ArmTo(const m2World* world, int32_t body, m2Pos2 p)
{
    m2Transform xf = world->bodies.transforms[body];
    m2Vec2 center = Rotate(xf.q, world->bodies.localCenters[body]);
    return (m2Vec2){(float)(p.x - xf.p.x) - center.x, (float)(p.y - xf.p.y) - center.y};
}

// Adds dv to a particle's velocity, held within M2_SPEED_LIMIT: the passes
// read the velocities they write, and strong springs would otherwise
// feed each other past the float range within one pass.
static void Push(m2Particles* p, int32_t i, float dx, float dy)
{
    m2Vec2* v = &p->particleVelocities[i];
    v->x = m2SaturateF(v->x + dx, M2_SPEED_LIMIT);
    v->y = m2SaturateF(v->y + dy, M2_SPEED_LIMIT);
}

// Pushes two particles apart along n by dv, half each.
static void Separate(m2Particles* p, int32_t a, int32_t b, m2Vec2 n, float dv)
{
    float half = 0.5f * dv;
    Push(p, a, -(half * n.x), -(half * n.y));
    Push(p, b, half * n.x, half * n.y);
}

// An impulse j on a contact's particle and its opposite on the body, at
// the particle.
static void PushContact(m2World* world, int32_t k, m2Vec2 j, float particleInvMass)
{
    m2Particles* p = &world->particles;
    int32_t i = p->particleBodyParticle[k];
    int32_t body = p->particleBodyBody[k];
    Push(p, i, particleInvMass * j.x, particleInvMass * j.y);
    m2Vec2 arm = ArmTo(world, body, p->particlePositions[i]);
    world->bodies.linearVelocities[body].x -= world->bodies.invMass[body] * j.x;
    world->bodies.linearVelocities[body].y -= world->bodies.invMass[body] * j.y;
    world->bodies.angularVelocities[body] -=
        world->bodies.invInertia[body] * (arm.x * j.y - arm.y * j.x);
    m2SaturateBodyVelocity(world, body);
}

// The velocity of a contact's body at its particle, relative to the
// particle.
static m2Vec2 ContactSlip(const m2World* world, int32_t k)
{
    const m2Particles* p = &world->particles;
    int32_t i = p->particleBodyParticle[k];
    int32_t body = p->particleBodyBody[k];
    m2Vec2 arm = ArmTo(world, body, p->particlePositions[i]);
    float w = world->bodies.angularVelocities[body];
    m2Vec2 v = world->bodies.linearVelocities[body];
    return (m2Vec2){v.x - w * arm.y - p->particleVelocities[i].x,
                    v.y + w * arm.x - p->particleVelocities[i].y};
}

// --- Densities and pressures -------------------------------------------------

// Density in particleWeights, near density in particleAccumulation2.x.
static void Densities(m2Particles* p)
{
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        p->particleWeights[i] = 0.0f;
        p->particleAccumulation2[i] = (m2Vec2){0.0f, 0.0f};
    }
    for (int32_t k = 0; k < p->particlePairCount; ++k)
    {
        float q = p->particlePairWeight[k];
        float q2 = q * q;
        p->particleWeights[p->particlePairA[k]] += q2;
        p->particleWeights[p->particlePairB[k]] += q2;
        p->particleAccumulation2[p->particlePairA[k]].x += q2 * q;
        p->particleAccumulation2[p->particlePairB[k]].x += q2 * q;
    }
    for (int32_t k = 0; k < p->particleBodyCount; ++k)
    {
        float q = p->particleBodyWeight[k];
        p->particleWeights[p->particleBodyParticle[k]] += q * q;
        p->particleAccumulation2[p->particleBodyParticle[k]].x += q * q * q;
    }
}

// Pressure in particleAccumulation, near pressure in
// particleAccumulation2.y. Powder has neither.
static void Pressures(m2Particles* p, const Fluid* f)
{
    float cap = M2_FLUID_MAX_PRESSURE * f->critical;
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        uint32_t flags = p->particleFlags[i];
        float excess = p->particleWeights[i] - M2_FLUID_REST_DENSITY;
        float pressure = excess > 0.0f ? p->particlePressureStrength * excess * f->critical : 0.0f;
        float nearPressure = 0.0f;
        if ((flags & m2_tensileParticle) != 0)
        {
            pressure = excess > 0.0f ? pressure : p->particleCohesion * excess * f->critical;
            nearPressure = p->particleNearPressure * p->particleAccumulation2[i].x * f->critical;
        }
        if ((flags & m2_powderParticle) != 0)
        {
            pressure = 0.0f;
        }
        p->particleAccumulation[i] = m2MinF(pressure, cap);
        p->particleAccumulation2[i].y = nearPressure;
    }
}

static void PressurePush(m2World* world, const Fluid* f)
{
    m2Particles* p = &world->particles;
    for (int32_t k = 0; k < p->particlePairCount; ++k)
    {
        int32_t a = p->particlePairA[k];
        int32_t b = p->particlePairB[k];
        float q = p->particlePairWeight[k];
        float dv = (p->particleAccumulation[a] + p->particleAccumulation[b]) * q +
                   (p->particleAccumulation2[a].y + p->particleAccumulation2[b].y) * q * q;
        Separate(p, a, b, p->particlePairNormal[k], dv);
    }
    // A contact pushes its particle out along the body's normal with the
    // particle's own pressure; the body takes the opposite impulse.
    for (int32_t k = 0; k < p->particleBodyCount; ++k)
    {
        int32_t i = p->particleBodyParticle[k];
        float q = p->particleBodyWeight[k];
        float dv = p->particleAccumulation[i] * q + p->particleAccumulation2[i].y * q * q;
        float j = p->particleBodyMass[k] * dv;
        m2Vec2 n = p->particleBodyNormal[k];
        PushContact(world, k, (m2Vec2){j * n.x, j * n.y}, f->invMass);
    }
}

// Grains packed tighter than the rest stride push apart; nothing pulls
// them together.
static void PowderPush(m2Particles* p, const Fluid* f)
{
    if ((p->particleFlagsUnion & m2_powderParticle) == 0)
    {
        return;
    }
    float strength = p->particlePowderStrength * f->critical;
    for (int32_t k = 0; k < p->particlePairCount; ++k)
    {
        float q = p->particlePairWeight[k];
        if ((p->particlePairFlags[k] & m2_powderParticle) != 0 && q > M2_FLUID_REST_WEIGHT)
        {
            Separate(p, p->particlePairA[k], p->particlePairB[k], p->particlePairNormal[k],
                     strength * (q - M2_FLUID_REST_WEIGHT));
        }
    }
}

// --- Spring nets and elastic triads ------------------------------------------

// A particle's position one step ahead at its current velocity.
static m2Pos2 Ahead(const m2Particles* p, int32_t i, float dt)
{
    return (m2Pos2){p->particlePositions[i].x + (double)(dt * p->particleVelocities[i].x),
                    p->particlePositions[i].y + (double)(dt * p->particleVelocities[i].y)};
}

// Each triad matches its spawn shape to where its corners are heading:
// the best-fit rotation of the spawn offsets onto the current ones about
// their mean, and a velocity toward each rotated spawn corner. A corner's
// offset from the mean is held to M2_REACH_LIMIT per axis, as a joint's is.
static void ElasticTriads(m2Particles* p, const Fluid* f)
{
    float strength = f->invDt * p->particleElasticStrength;
    for (int32_t k = 0; k < p->particleTriadCount; ++k)
    {
        int32_t id[3] = {p->particleTriadA[k], p->particleTriadB[k], p->particleTriadC[k]};
        m2Vec2 spawn[3] = {p->particleTriadPA[k], p->particleTriadPB[k], p->particleTriadPC[k]};
        m2Pos2 at[3] = {Ahead(p, id[0], f->dt), Ahead(p, id[1], f->dt), Ahead(p, id[2], f->dt)};
        double mx = (at[0].x + at[1].x + at[2].x) / 3.0;
        double my = (at[0].y + at[1].y + at[2].y) / 3.0;
        m2Vec2 now[3];
        float sine = 0.0f;
        float cosine = 0.0f;
        for (int32_t c = 0; c < 3; ++c)
        {
            now[c] = (m2Vec2){m2WorldOffset(at[c].x - mx), m2WorldOffset(at[c].y - my)};
            sine += spawn[c].x * now[c].y - spawn[c].y * now[c].x;
            cosine += spawn[c].x * now[c].x + spawn[c].y * now[c].y;
        }
        float length2 = sine * sine + cosine * cosine;
        if (length2 <= 1.0e-12f)
        {
            continue; // a triad folded flat this step: skip it
        }
        float inv = 1.0f / sqrtf(length2);
        m2Rot best = {cosine * inv, sine * inv};
        for (int32_t c = 0; c < 3; ++c)
        {
            m2Vec2 goal = Rotate(best, spawn[c]);
            Push(p, id[c], strength * (goal.x - now[c].x), strength * (goal.y - now[c].y));
        }
    }
}

// Each spring pulls its two ends toward its spawn length, measured where
// they are heading. Like a joint, it takes ends farther apart than
// M2_REACH_LIMIT along an axis as that far apart. With the rest lengths
// and spawn corners a restore accepts, every product stays finite.
static void SpringNets(m2Particles* p, const Fluid* f)
{
    float strength = f->invDt * p->particleSpringStrength;
    for (int32_t k = 0; k < p->particleSpringCount; ++k)
    {
        int32_t a = p->particleSpringA[k];
        int32_t b = p->particleSpringB[k];
        m2Pos2 pa = Ahead(p, a, f->dt);
        m2Pos2 pb = Ahead(p, b, f->dt);
        m2Vec2 d = {m2WorldOffset(pb.x - pa.x), m2WorldOffset(pb.y - pa.y)};
        float length = sqrtf(d.x * d.x + d.y * d.y);
        if (length > 1.0e-6f)
        {
            float pull = strength * (length - p->particleSpringRest[k]) / length;
            Push(p, a, pull * d.x, pull * d.y);
            Push(p, b, -(pull * d.x), -(pull * d.y));
        }
    }
}

// --- Viscosity ----------------------------------------------------------------

// Viscous particles lose a share c q of their relative velocity to each
// neighbor and to the bodies they touch, at most half of it.
static void ShearViscosity(m2World* world, const Fluid* f)
{
    m2Particles* p = &world->particles;
    float c = p->particleViscousStrength;
    if (!(c > 0.0f))
    {
        return;
    }
    for (int32_t k = 0; k < p->particlePairCount; ++k)
    {
        if ((p->particlePairFlags[k] & m2_viscousParticle) == 0)
        {
            continue;
        }
        int32_t a = p->particlePairA[k];
        int32_t b = p->particlePairB[k];
        float share = m2MinF(c * p->particlePairWeight[k], 0.5f);
        m2Vec2 dv = {share * (p->particleVelocities[b].x - p->particleVelocities[a].x),
                     share * (p->particleVelocities[b].y - p->particleVelocities[a].y)};
        Push(p, a, dv.x, dv.y);
        Push(p, b, -dv.x, -dv.y);
    }
    for (int32_t k = 0; k < p->particleBodyCount; ++k)
    {
        if ((p->particleFlags[p->particleBodyParticle[k]] & m2_viscousParticle) != 0)
        {
            float share = m2MinF(c * p->particleBodyWeight[k], 0.5f) * p->particleBodyMass[k];
            m2Vec2 slip = ContactSlip(world, k);
            PushContact(world, k, (m2Vec2){share * slip.x, share * slip.y}, f->invMass);
        }
    }
}

// The share of an approach speed u that a pair or contact of weight q
// loses: q (damping + u / critical), linear then quadratic in u.
static float ApproachShare(const m2Particles* p, const Fluid* f, float q, float u, float cap)
{
    return m2MinF(q * (p->particleDampingStrength + u / f->critical), cap);
}

// Approach damping: never a pull, and never more than the whole approach.
static void ApproachViscosity(m2World* world, const Fluid* f)
{
    m2Particles* p = &world->particles;
    for (int32_t k = 0; k < p->particlePairCount; ++k)
    {
        int32_t a = p->particlePairA[k];
        int32_t b = p->particlePairB[k];
        m2Vec2 n = p->particlePairNormal[k];
        float u = (p->particleVelocities[a].x - p->particleVelocities[b].x) * n.x +
                  (p->particleVelocities[a].y - p->particleVelocities[b].y) * n.y;
        if (u > 0.0f)
        {
            // Each end takes half of the removed approach.
            float share = ApproachShare(p, f, p->particlePairWeight[k], u, 0.5f);
            Separate(p, a, b, n, 2.0f * share * u);
        }
    }
    for (int32_t k = 0; k < p->particleBodyCount; ++k)
    {
        m2Vec2 n = p->particleBodyNormal[k];
        m2Vec2 slip = ContactSlip(world, k);
        float u = slip.x * n.x + slip.y * n.y; // the body closing on the particle
        if (u > 0.0f)
        {
            float share = ApproachShare(p, f, p->particleBodyWeight[k], u, 1.0f);
            float j = share * u * p->particleBodyMass[k];
            PushContact(world, k, (m2Vec2){j * n.x, j * n.y}, f->invMass);
        }
    }
}

// --- Speed, bodies and the advance --------------------------------------------

// The critical speed, a diameter per step, and never past M2_SPEED_LIMIT.
static void LimitSpeed(m2Particles* p, const Fluid* f)
{
    float cap = m2MinF(f->critical, M2_SPEED_LIMIT);
    float cap2 = cap * cap;
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        m2Vec2 v = p->particleVelocities[i];
        float v2 = v.x * v.x + v.y * v.y;
        if (p->particleAlive[i] != 0 && v2 > cap2)
        {
            float scale = sqrtf(cap2 / v2);
            p->particleVelocities[i] = (m2Vec2){v.x * scale, v.y * scale};
        }
    }
}

// The box a particle's move for this step sweeps.
static m2Aabb MoveBox(m2Pos2 from, m2Vec2 move)
{
    return (m2Aabb){{from.x + (move.x < 0.0f ? (double)move.x : 0.0),
                     from.y + (move.y < 0.0f ? (double)move.y : 0.0)},
                    {from.x + (move.x > 0.0f ? (double)move.x : 0.0),
                     from.y + (move.y > 0.0f ? (double)move.y : 0.0)}};
}

// The lowest M2_CROSSING_CANDIDATES non-sensor slots in the box, from the shapes near
// the particle's group, or from the trees when those are too many. Returns the count.
static int32_t LowestShapes(const m2World* world, const m2NearShapes* near, m2Aabb box,
                            int32_t* shapes)
{
    int32_t count = 0;
    for (int32_t n = 0; n < near->count; ++n)
    {
        if (m2Aabb_Overlaps(near->boxes[n], box))
        {
            m2TreeKeepLowest(shapes, &count, M2_CROSSING_CANDIDATES, near->shapes[n]);
        }
    }
    for (int32_t t = 0; near->count < 0 && t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t], box);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            if (world->shapes.shapeSensor[shape] == 0)
            {
                m2TreeKeepLowest(shapes, &count, M2_CROSSING_CANDIDATES, shape);
            }
        }
    }
    return count;
}

// Whether a surface is crossed before the best so far. One that the particle begins inside of,
// without a normal, is not crossed.
M2_NODISCARD static bool IsFirst(int32_t shape, float fraction, m2Vec2 normal, int32_t best,
                                 float bestFraction)
{
    return (normal.x != 0.0f || normal.y != 0.0f) &&
           (fraction < bestFraction || (fraction == bestFraction && shape < best));
}

// The first body surface a particle's move for this step would cross:
// the fraction of the move and the surface normal; -1 if none. A
// particle already inside a body is left to the pressure.
static int32_t FirstCrossing(const m2World* world, const m2NearShapes* near, m2Pos2 from,
                             m2Vec2 move, float* fraction, m2Vec2* normal)
{
    int32_t shapes[M2_CROSSING_CANDIDATES];
    int32_t count = LowestShapes(world, near, MoveBox(from, move), shapes);
    int32_t best = -1;
    *fraction = 1.0f;
    m2RaySeams seams;
    m2ClearSeams(&seams);
    for (int32_t h = 0; h < count; ++h)
    {
        int32_t shape = shapes[h];
        m2LocalHit hit = m2MeetShape(world, shape, from, move, &seams);
        m2Rot q = world->bodies.transforms[world->shapes.shapeBody[shape]].q;
        if (hit.hit && m2OneWayFaces(world, shape, q, hit.normal) &&
            IsFirst(shape, hit.fraction, hit.normal, best, *fraction))
        {
            *fraction = hit.fraction;
            *normal = hit.normal;
            best = shape;
        }
    }
    m2NearPass seam;
    for (int32_t place = 0; m2NextSeam(&seams, &place, &seam);)
    {
        if (IsFirst(seam.shape, seam.from, seam.normal, best, *fraction))
        {
            *fraction = seam.from;
            *normal = seam.normal;
            best = seam.shape;
        }
    }
    return best;
}

static m2Vec2 MoveOf(const m2Particles* p, int32_t i, float dt)
{
    return (m2Vec2){p->particleVelocities[i].x * dt, p->particleVelocities[i].y * dt};
}

// The shapes near the moves of the particles [begin, end).
static void FindNearMoves(const m2World* world, int32_t begin, int32_t end, float dt,
                          m2NearShapes* out)
{
    const m2Particles* p = &world->particles;
    m2Aabb all = {{0.0, 0.0}, {0.0, 0.0}};
    bool any = false;
    for (int32_t i = begin; i < end; ++i)
    {
        if (p->particleAlive[i] != 0)
        {
            m2Aabb box = MoveBox(p->particlePositions[i], MoveOf(p, i, dt));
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

// A particle that would cross into a body stops just outside it. The
// body feels the particle through the contacts, not here.
static void KeepOutOfBodies(m2World* world, const Fluid* f)
{
    m2Particles* p = &world->particles;
    m2NearShapes near;
    near.count = 0;
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        if (i % M2_NEAR_GROUP == 0)
        {
            int32_t rest = p->maxParticleIndex - i;
            FindNearMoves(world, i, i + (rest < M2_NEAR_GROUP ? rest : M2_NEAR_GROUP), f->dt,
                          &near);
        }
        if (p->particleAlive[i] == 0 || near.count == 0)
        {
            continue;
        }
        m2Pos2 from = p->particlePositions[i];
        m2Vec2 move = MoveOf(p, i, f->dt);
        float fraction;
        m2Vec2 n = {0.0f, 0.0f};
        if (FirstCrossing(world, &near, from, move, &fraction, &n) >= 0)
        {
            double x = from.x + (double)(fraction * move.x) + (double)(M2_FLUID_SURFACE_GAP * n.x);
            double y = from.y + (double)(fraction * move.y) + (double)(M2_FLUID_SURFACE_GAP * n.y);
            // The surface gap can add a little speed; it stays in range.
            p->particleVelocities[i] =
                (m2Vec2){m2SaturateF((float)(x - from.x) * f->invDt, M2_SPEED_LIMIT),
                         m2SaturateF((float)(y - from.y) * f->invDt, M2_SPEED_LIMIT)};
        }
    }
}

static void Advance(m2Particles* p, float dt)
{
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        if (p->particleAlive[i] != 0)
        {
            p->particlePositions[i].x += (double)(p->particleVelocities[i].x * dt);
            p->particlePositions[i].y += (double)(p->particleVelocities[i].y * dt);
        }
    }
}

static void Gravity(m2World* world, float dt)
{
    m2Particles* p = &world->particles;
    float gx = dt * p->particleGravityScale * world->gravity.x;
    float gy = dt * p->particleGravityScale * world->gravity.y;
    for (int32_t i = 0; i < p->maxParticleIndex; ++i)
    {
        if (p->particleAlive[i] != 0)
        {
            Push(p, i, gx, gy);
        }
    }
}

void m2SolveParticles(m2World* world, float dt)
{
    m2UpdateParticlePairs(world);
    m2UpdateParticleContacts(world);
    if (dt <= 0.0f)
    {
        return;
    }
    Fluid f = MakeFluid(world, dt);
    m2Particles* p = &world->particles;
    Gravity(world, dt);
    Densities(p);
    Pressures(p, &f);
    PressurePush(world, &f);
    PowderPush(p, &f);
    ElasticTriads(p, &f);
    SpringNets(p, &f);
    ShearViscosity(world, &f);
    ApproachViscosity(world, &f);
    LimitSpeed(p, &f);
    KeepOutOfBodies(world, &f);
    Advance(p, dt);
}
