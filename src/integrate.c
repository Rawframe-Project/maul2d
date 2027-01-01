// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2023 Erin Catto (Box2D)
//
// The integrator: moves the bodies through one substep. Eight plain
// bodies in a row on the moving list go through SIMD lanes, and every
// other body through the scalar functions. Each lane does the scalar
// function's operations in its order, so a body gets the same bits either
// way, wherever a range is split. A change to one is a change to both;
// test_solver compares them.
//
// Follows Box2D v3's solver.c.
// Theirs: how damping and forces change a velocity, and the two caps on
// it.
// Ours: the lanes, the locked axes, the forces worked out once a step, and
// the turning of a body about its center.
// Their license is in LICENSES/MIT-box2d.txt.

#include "integrate.h"

#include "body_rows.h"
#include "rotation.h"
#include "simd.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

#define LANES 8

// A body's locked axes hold still: their velocity is zeroed where the
// solve begins and again where the position consumes it. A locked
// rotation's inverse inertia is zero, so no contact, joint or torque spins
// it, but m2Body_SetAngularVelocity can, and the zero holds it then too.
static void HoldLockedAxes(m2World* world, int32_t i)
{
    m2BodyState* state = &world->solver.bodyStates[i];
    uint8_t locks = world->bodies.motionLocks[i];
    if (locks & M2_LOCK_LINEAR_X)
    {
        state->v.x = 0.0f;
    }
    if (locks & M2_LOCK_LINEAR_Y)
    {
        state->v.y = 0.0f;
    }
    if (world->bodies.fixedRotations[i] != 0)
    {
        state->w = 0.0f;
    }
}

// Forces, gravity and damping for one substep. Damping is implicit,
// v' = v / (1 + h d), so it can never reverse a velocity however large
// h d grows; the forces add on top: v' = h (F / m + s g) + v / (1 + h d),
// held within M2_SPEED_LIMIT. Neither part changes within a step, so the
// first substep works them out for the rest. The bodies are the moving
// ones, in places [begin, end) of the list.
static m2BodyKick BodyKick(const m2World* world, int32_t i, float h)
{
    m2BodyKick k;
    k.linearDamping = 1.0f / (1.0f + h * world->bodies.linearDampings[i]);
    k.angularDamping = 1.0f / (1.0f + h * world->bodies.angularDampings[i]);
    k.linear.x = h * world->bodies.invMass[i] * world->bodies.forces[i].x +
                 h * world->bodies.gravityScales[i] * world->gravity.x;
    k.linear.y = h * world->bodies.invMass[i] * world->bodies.forces[i].y +
                 h * world->bodies.gravityScales[i] * world->gravity.y;
    k.angular = h * world->bodies.invInertia[i] * world->bodies.torques[i];
    k.center = world->bodies.localCenters[i];
    bool free = world->bodies.motionLocks[i] == 0 && world->bodies.fixedRotations[i] == 0;
    k.plain = free ? 1.0f : 0.0f;
    return k;
}

static void IntegrateVelocity(m2World* world, int32_t place, int32_t i)
{
    m2BodyKick k = world->solver.bodyKicks[place];
    m2BodyState* state = &world->solver.bodyStates[i];
    state->v.x = m2SaturateF(k.linear.x + k.linearDamping * state->v.x, M2_SPEED_LIMIT);
    state->v.y = m2SaturateF(k.linear.y + k.linearDamping * state->v.y, M2_SPEED_LIMIT);
    state->w = m2SaturateF(k.angular + k.angularDamping * state->w, M2_SPEED_LIMIT);
    HoldLockedAxes(world, i);
}

// Safety caps on a dynamic body's velocity: M2_MAX_LINEAR_SPEED, and a
// quarter turn per substep. They bound what the position update sees,
// after every solver stage has had its say, so an over-constrained
// setup that pumps velocity each substep is stopped at the source
// before it can reach infinity. Ordinary scenes never reach either cap.
static void CapVelocity(m2BodyState* state, float invH)
{
    float vx = state->v.x;
    float vy = state->v.y;
    float v2 = vx * vx + vy * vy;
    if (v2 > M2_MAX_LINEAR_SPEED * M2_MAX_LINEAR_SPEED)
    {
        float ratio = M2_MAX_LINEAR_SPEED / sqrtf(v2);
        state->v.x = vx * ratio;
        state->v.y = vy * ratio;
    }
    float maxW = 0.25f * M2_PI * invH;
    float w = state->w;
    if (w * w > maxW * maxW)
    {
        state->w = w * (maxW / m2AbsF(w));
    }
}

// Moves the center of mass by the velocity and turns the body about it;
// the origin follows the turn. The f64 position advances and the f32
// deltas track the motion since the step began.
static void AdvancePose(m2World* world, int32_t i, float h)
{
    m2BodyState* state = &world->solver.bodyStates[i];
    m2Vec2 lc = world->bodies.localCenters[i];
    m2Vec2 v = state->v;
    m2Vec2 centerBefore = m2RotateVec2(world->bodies.transforms[i].q, lc);
    world->bodies.transforms[i].p.x += (double)v.x * (double)h;
    world->bodies.transforms[i].p.y += (double)v.y * (double)h;
    state->dp.x += v.x * h;
    state->dp.y += v.y * h;
    m2Rot turn = m2RotOfAngle(state->w * h);
    world->bodies.transforms[i].q = m2RotCompose(world->bodies.transforms[i].q, turn);
    state->dq = m2RotCompose(state->dq, turn);
    m2Vec2 centerAfter = m2RotateVec2(world->bodies.transforms[i].q, lc);
    world->bodies.transforms[i].p.x += (double)(centerBefore.x - centerAfter.x);
    world->bodies.transforms[i].p.y += (double)(centerBefore.y - centerAfter.y);
}

// x held within M2_SPEED_LIMIT.
static m2f8 SaturateSpeed(m2f8 x)
{
    return m2F8Min(m2F8Max(x, m2F8Set1(-M2_SPEED_LIMIT)), m2F8Set1(M2_SPEED_LIMIT));
}

// Loads one row of the kicks at eight places in a row.
static void LoadKicks(const m2BodyKick* kicks, int32_t row, m2f8 out[4])
{
    const float* rows[LANES];
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        rows[lane] = (const float*)(kicks + lane) + row;
    }
    m2F8LoadRows4(rows, out);
}

// Whether every lane of a mask is set.
M2_NODISCARD static bool AllLanes(m2f8 mask)
{
    float lanes[LANES];
    uint32_t bits[LANES];
    m2F8Store(lanes, mask);
    memcpy(bits, lanes, sizeof(bits));
    uint32_t all = UINT32_MAX;
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        all &= bits[lane];
    }
    return all == UINT32_MAX;
}

static void StoreVelocities(m2World* world, const int32_t* bodies, m2f8 vx, m2f8 vy, m2f8 w)
{
    static const uint8_t everyLane[LANES] = {1, 1, 1, 1, 1, 1, 1, 1};
    m2StoreBodyVelocities(world->solver.bodyStates, bodies, everyLane, vx, vy, w);
}

// IntegrateVelocity for the eight bodies from a place. Returns false,
// changing nothing, when one of them is not plain.
M2_NODISCARD static bool IntegrateVelocityLanes(m2World* world, int32_t place)
{
    const int32_t* bodies = world->solver.movingBodies + place;
    m2f8 kick[4];
    m2f8 rest[4];
    LoadKicks(world->solver.bodyKicks + place, 4, rest);
    if (!AllLanes(m2F8GT(rest[3], m2F8Zero())))
    {
        return false;
    }
    LoadKicks(world->solver.bodyKicks + place, 0, kick);
    m2f8 v[4];
    m2LoadBodyRows(world->solver.bodyStates, bodies, M2_ROW_VELOCITY, v);
    StoreVelocities(world, bodies, SaturateSpeed(m2F8Add(kick[0], m2F8Mul(kick[3], v[0]))),
                    SaturateSpeed(m2F8Add(kick[1], m2F8Mul(kick[3], v[1]))),
                    SaturateSpeed(m2F8Add(kick[2], m2F8Mul(rest[0], v[2]))));
    return true;
}

void m2IntegrateVelocities(m2World* world, int32_t begin, int32_t end, float h, bool first)
{
    const int32_t* moving = world->solver.movingBodies;
    if (first)
    {
        for (int32_t place = begin; place < end; ++place)
        {
            bool dynamic = world->bodies.types[moving[place]] == (uint8_t)m2_dynamicBody;
            world->solver.bodyKicks[place] =
                dynamic ? BodyKick(world, moving[place], h) : (m2BodyKick){0};
        }
    }
    int32_t place = begin;
    while (place < end)
    {
        if (end - place >= LANES && IntegrateVelocityLanes(world, place))
        {
            place += LANES;
            continue;
        }
        int32_t stop = end - place >= LANES ? place + LANES : end;
        for (; place < stop; ++place)
        {
            if (world->bodies.types[moving[place]] == (uint8_t)m2_dynamicBody)
            {
                IntegrateVelocity(world, place, moving[place]);
            }
        }
    }
}

// Rotations, every lane.
typedef struct Turn
{
    m2f8 c;
    m2f8 s;
} Turn;

// m2RotNormalized for a length near one.
static Turn Normalized(m2f8 c, m2f8 s)
{
    m2f8 length = m2F8Sqrt(m2F8Add(m2F8Mul(c, c), m2F8Mul(s, s)));
    m2f8 inv = m2F8Div(m2F8Set1(1.0f), length);
    return (Turn){m2F8Mul(c, inv), m2F8Mul(s, inv)};
}

// a + r2 b, the step of the Taylor series.
static m2f8 Term(float a, m2f8 r2, m2f8 b)
{
    return m2F8Add(m2F8Set1(a), m2F8Mul(r2, b));
}

// m2RotOfAngle for an angle whose nearest multiple of pi/2 is zero: the
// reduction then subtracts zeros, which only turns -0 into +0.
static Turn TurnOfAngle(m2f8 angle)
{
    m2f8 r = m2F8Add(angle, m2F8Zero());
    m2f8 r2 = m2F8Mul(r, r);
    m2f8 s = Term(-0.0001984127f, r2, m2F8Set1(2.7557319e-06f));
    s = m2F8Mul(r, Term(1.0f, r2, Term(-0.16666667f, r2, Term(0.008333334f, r2, s))));
    m2f8 c = Term(-0.0013888889f, r2, m2F8Set1(2.4801588e-05f));
    c = Term(1.0f, r2, Term(-0.5f, r2, Term(0.041666668f, r2, c)));
    return Normalized(c, s);
}

// m2RotCompose.
static Turn Compose(Turn q, Turn r)
{
    return Normalized(m2F8Sub(m2F8Mul(q.c, r.c), m2F8Mul(q.s, r.s)),
                      m2F8Add(m2F8Mul(q.s, r.c), m2F8Mul(q.c, r.s)));
}

// How a pose changes in one substep, a value a lane.
typedef struct PoseMove
{
    double dx[LANES]; // the center's move
    double dy[LANES];
    float ox[LANES]; // the origin's, as the body turns about its center
    float oy[LANES];
    float c[LANES]; // the rotation after it
    float s[LANES];
} PoseMove;

static void MovePoses(m2World* world, const int32_t* bodies, const PoseMove* move)
{
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        int32_t i = bodies[lane];
        m2Transform* xf = &world->bodies.transforms[i];
        if (world->bodies.bullets[i] != 0)
        {
            world->solver.ccdPrevPositions[i] = xf->p;
        }
        xf->p.x = xf->p.x + move->dx[lane] + (double)move->ox[lane];
        xf->p.y = xf->p.y + move->dy[lane] + (double)move->oy[lane];
        xf->q = (m2Rot){move->c[lane], move->s[lane]};
    }
}

// CapVelocity's caps, HoldLockedAxes and AdvancePose for the eight bodies
// from a place. Returns false, changing nothing, when one of them is not
// plain, is over a cap or turns too far for the one-quadrant series.
M2_NODISCARD static bool IntegratePositionLanes(m2World* world, int32_t place, float h, float invH)
{
    const int32_t* bodies = world->solver.movingBodies + place;
    m2BodyState* states = world->solver.bodyStates;
    m2f8 kick[4];
    m2f8 v[4];
    m2f8 motion[4];
    LoadKicks(world->solver.bodyKicks + place, 4, kick);
    m2LoadBodyRows(states, bodies, M2_ROW_VELOCITY, v);
    float maxW = 0.25f * M2_PI * invH;
    m2f8 step = m2F8Set1(h);
    m2f8 angle = m2F8Mul(v[2], step);
    m2f8 quarter = m2F8Add(m2F8Mul(angle, m2F8Set1(0.63661975f)), m2F8Set1(0.5f));
    m2f8 v2 = m2F8Add(m2F8Mul(v[0], v[0]), m2F8Mul(v[1], v[1]));
    m2f8 over = m2F8GT(v2, m2F8Set1(M2_MAX_LINEAR_SPEED * M2_MAX_LINEAR_SPEED));
    m2f8 spins = m2F8GT(m2F8Mul(v[2], v[2]), m2F8Set1(maxW * maxW));
    m2f8 one = m2F8Set1(1.0f);
    m2f8 good = m2F8And(m2F8GT(kick[3], m2F8Zero()), m2F8LT(quarter, one));
    good = m2F8And(good, m2F8GT(quarter, m2F8Zero()));
    // A lane over a cap reads as zero here, which is not above it.
    m2f8 within = m2F8Select(over, m2F8Zero(), m2F8Select(spins, m2F8Zero(), one));
    if (!AllLanes(m2F8And(good, m2F8GT(within, m2F8Zero()))))
    {
        return false;
    }
    m2LoadBodyRows(states, bodies, M2_ROW_MOTION, motion);
    float qc[LANES];
    float qs[LANES];
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        qc[lane] = world->bodies.transforms[bodies[lane]].q.c;
        qs[lane] = world->bodies.transforms[bodies[lane]].q.s;
    }
    Turn before = {m2F8Load(qc), m2F8Load(qs)};
    Turn turn = TurnOfAngle(angle);
    Turn after = Compose(before, turn);
    Turn since = Compose((Turn){motion[2], motion[3]}, turn);
    float* rows[LANES];
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        rows[lane] = &states[bodies[lane]].dp.x;
    }
    m2f8 moved[4] = {m2F8Add(motion[0], m2F8Mul(v[0], step)),
                     m2F8Add(motion[1], m2F8Mul(v[1], step)), since.c, since.s};
    m2F8StoreRows4(rows, moved);
    // The center before the turn minus the center after it, both about the
    // origin.
    m2f8 cx = kick[1];
    m2f8 cy = kick[2];
    PoseMove move;
    m2F8Store(move.ox, m2F8Sub(m2F8Sub(m2F8Mul(before.c, cx), m2F8Mul(before.s, cy)),
                               m2F8Sub(m2F8Mul(after.c, cx), m2F8Mul(after.s, cy))));
    m2F8Store(move.oy, m2F8Sub(m2F8Add(m2F8Mul(before.s, cx), m2F8Mul(before.c, cy)),
                               m2F8Add(m2F8Mul(after.s, cx), m2F8Mul(after.c, cy))));
    m2F8Store(move.c, after.c);
    m2F8Store(move.s, after.s);
    for (int32_t lane = 0; lane < LANES; ++lane)
    {
        move.dx[lane] = (double)states[bodies[lane]].v.x * (double)h;
        move.dy[lane] = (double)states[bodies[lane]].v.y * (double)h;
    }
    MovePoses(world, bodies, &move);
    return true;
}

// Moves one body; a bullet's substep origin is captured first, for
// continuous collision.
static void IntegratePosition(m2World* world, int32_t i, float h, float invH)
{
    if (world->bodies.bullets[i] != 0)
    {
        world->solver.ccdPrevPositions[i] = world->bodies.transforms[i].p;
    }
    if (world->bodies.types[i] == (uint8_t)m2_dynamicBody)
    {
        CapVelocity(&world->solver.bodyStates[i], invH);
    }
    HoldLockedAxes(world, i);
    AdvancePose(world, i, h);
}

void m2IntegratePositions(m2World* world, int32_t begin, int32_t end, float h, float invH)
{
    int32_t place = begin;
    while (place < end)
    {
        if (end - place >= LANES && IntegratePositionLanes(world, place, h, invH))
        {
            place += LANES;
            continue;
        }
        int32_t stop = end - place >= LANES ? place + LANES : end;
        for (; place < stop; ++place)
        {
            IntegratePosition(world, world->solver.movingBodies[place], h, invH);
        }
    }
}

m2Vec2 m2FreeVelocity(const m2World* world, int32_t body)
{
    m2BodyKick k = BodyKick(world, body, 1.0f / world->lastInvH);
    m2Vec2 v = world->solver.startVelocities[body];
    for (int32_t i = 0; i < world->solver.substeps; ++i)
    {
        v.x = m2SaturateF(k.linear.x + k.linearDamping * v.x, M2_SPEED_LIMIT);
        v.y = m2SaturateF(k.linear.y + k.linearDamping * v.y, M2_SPEED_LIMIT);
    }
    uint8_t locks = world->bodies.motionLocks[body];
    v.x = (locks & M2_LOCK_LINEAR_X) != 0 ? 0.0f : v.x;
    v.y = (locks & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : v.y;
    float speed = sqrtf(v.x * v.x + v.y * v.y);
    float ratio = speed > M2_MAX_LINEAR_SPEED ? M2_MAX_LINEAR_SPEED / speed : 1.0f;
    return (m2Vec2){ratio * v.x, ratio * v.y};
}
