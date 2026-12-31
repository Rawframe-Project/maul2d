// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2023 Erin Catto (Box2D)
//
// The joint kernel. Every lane does the scalar solver's operations in the
// scalar solver's order (WarmStartRevolute and SolveRevolute, with
// m2SolvePointPair, and WarmStartDistance and SolveDistance), so a joint
// comes out with the same bits in a block and alone. A change to one is a
// change to both; test_coloring compares them. The point pair's mass is in f64 for the reason
// joint_row.c gives.
//
// Follows Box2D v3's revolute_joint.c and distance_joint.c, as
// joint_revolute.c and joint_distance.c do.
// Theirs: the point rows, the spring, the motor and the limits of a revolute
// joint, the row along a distance joint and its limits, and how a limit acts.
// Ours: the lanes, the f64 mass, and the bounds.
// Their license is in LICENSES/MIT-box2d.txt.

#include "joint_kernel.h"

#include "body_rows.h"
#include "joint_row.h"
#include "simd.h"
#include "simd_f64.h"
#include "world_internal.h"

// The velocities of both bodies and their inverse masses, every lane.
typedef struct Bodies
{
    m2f8 vAx;
    m2f8 vAy;
    m2f8 wA;
    m2f8 vBx;
    m2f8 vBy;
    m2f8 wB;
    m2f8 mA;
    m2f8 iA;
    m2f8 mB;
    m2f8 iB;
} Bodies;

// The arms as the bodies have turned them, and how far each body moved.
typedef struct Pose
{
    m2f8 ax;
    m2f8 ay;
    m2f8 bx;
    m2f8 by;
    m2f8 moveX; // B's translation minus A's
    m2f8 moveY;
    m2f8 cA; // each body's turn since the step began
    m2f8 sA;
    m2f8 cB;
    m2f8 sB;
} Pose;

// The inverse of the pair's 2x2 mass, zero in the lanes with none.
typedef struct Mass
{
    m2d8 xx;
    m2d8 xy;
    m2d8 yy;
    m2f8 solves; // the lanes whose pair is not singular
} Mass;

static Bodies LoadBodies(const m2World* world, const m2JointBlock* block)
{
    m2f8 a[4];
    m2f8 b[4];
    m2LoadBodyRows(world->solver.bodyStates, block->bodyA, M2_ROW_VELOCITY, a);
    m2LoadBodyRows(world->solver.bodyStates, block->bodyB, M2_ROW_VELOCITY, b);
    Bodies r = {a[0],
                a[1],
                a[2],
                b[0],
                b[1],
                b[2],
                m2F8Load(block->invMassA),
                m2F8Load(block->invIA),
                m2F8Load(block->invMassB),
                m2F8Load(block->invIB)};
    return r;
}

static void StoreBodies(m2World* world, const m2JointBlock* block, const Bodies* b)
{
    m2BodyState* states = world->solver.bodyStates;
    m2StoreBodyVelocities(states, block->bodyA, block->writeA, b->vAx, b->vAy, b->wA);
    m2StoreBodyVelocities(states, block->bodyB, block->writeB, b->vBx, b->vBy, b->wB);
}

static Pose LoadPose(const m2World* world, const m2JointBlock* block)
{
    m2f8 a[4];
    m2f8 b[4];
    m2LoadBodyRows(world->solver.bodyStates, block->bodyA, M2_ROW_MOTION, a);
    m2LoadBodyRows(world->solver.bodyStates, block->bodyB, M2_ROW_MOTION, b);
    m2f8 ax = m2F8Load(block->armAX);
    m2f8 ay = m2F8Load(block->armAY);
    m2f8 bx = m2F8Load(block->armBX);
    m2f8 by = m2F8Load(block->armBY);
    Pose p;
    p.ax = m2F8Sub(m2F8Mul(a[2], ax), m2F8Mul(a[3], ay));
    p.ay = m2F8Add(m2F8Mul(a[3], ax), m2F8Mul(a[2], ay));
    p.bx = m2F8Sub(m2F8Mul(b[2], bx), m2F8Mul(b[3], by));
    p.by = m2F8Add(m2F8Mul(b[3], bx), m2F8Mul(b[2], by));
    p.moveX = m2F8Sub(b[0], a[0]);
    p.moveY = m2F8Sub(b[1], a[1]);
    p.cA = a[2];
    p.sA = a[3];
    p.cB = b[2];
    p.sB = b[3];
    return p;
}

// m2PoseGap, on one axis each.
static m2f8 GapX(const m2JointBlock* block, const Pose* p)
{
    m2f8 turnB = m2F8Sub(p->bx, m2F8Load(block->armBX));
    m2f8 turnA = m2F8Sub(p->ax, m2F8Load(block->armAX));
    return m2F8Sub(m2F8Add(m2F8Add(m2F8Load(block->gapX), p->moveX), turnB), turnA);
}

static m2f8 GapY(const m2JointBlock* block, const Pose* p)
{
    m2f8 turnB = m2F8Sub(p->by, m2F8Load(block->armBY));
    m2f8 turnA = m2F8Sub(p->ay, m2F8Load(block->armAY));
    return m2F8Sub(m2F8Add(m2F8Add(m2F8Load(block->gapY), p->moveY), turnB), turnA);
}

// x held within limit of zero.
static m2f8 Saturate(m2f8 x, m2f8 limit)
{
    return m2F8Min(m2F8Max(x, m2F8Neg(limit)), limit);
}

static void SaturateBodies(Bodies* b)
{
    m2f8 limit = m2F8Set1(M2_SPEED_LIMIT);
    b->vAx = Saturate(b->vAx, limit);
    b->vAy = Saturate(b->vAy, limit);
    b->wA = Saturate(b->wA, limit);
    b->vBx = Saturate(b->vBx, limit);
    b->vBy = Saturate(b->vBy, limit);
    b->wB = Saturate(b->wB, limit);
}

// m2PushPointPair: the impulse (x, y) on B and its opposite on A.
static void Push(Bodies* b, const Pose* p, m2f8 x, m2f8 y)
{
    m2f8 torqueA = m2F8Sub(m2F8Mul(p->ax, y), m2F8Mul(p->ay, x));
    m2f8 torqueB = m2F8Sub(m2F8Mul(p->bx, y), m2F8Mul(p->by, x));
    b->vAx = m2F8Sub(b->vAx, m2F8Mul(b->mA, x));
    b->vAy = m2F8Sub(b->vAy, m2F8Mul(b->mA, y));
    b->wA = m2F8Sub(b->wA, m2F8Mul(b->iA, torqueA));
    b->vBx = m2F8Add(b->vBx, m2F8Mul(b->mB, x));
    b->vBy = m2F8Add(b->vBy, m2F8Mul(b->mB, y));
    b->wB = m2F8Add(b->wB, m2F8Mul(b->iB, torqueB));
    SaturateBodies(b);
}

// The bodies after the push in the lanes that solve, before it elsewhere.
static void KeepUnsolved(Bodies* b, const Bodies* before, m2f8 solves)
{
    b->vAx = m2F8Select(solves, b->vAx, before->vAx);
    b->vAy = m2F8Select(solves, b->vAy, before->vAy);
    b->wA = m2F8Select(solves, b->wA, before->wA);
    b->vBx = m2F8Select(solves, b->vBx, before->vBx);
    b->vBy = m2F8Select(solves, b->vBy, before->vBy);
    b->wB = m2F8Select(solves, b->wB, before->wB);
}

// m2JointRow of every lane: what the row is along each body's axes and spin.
typedef struct Row
{
    m2f8 linAX;
    m2f8 linAY;
    m2f8 angA;
    m2f8 linBX;
    m2f8 linBY;
    m2f8 angB;
} Row;

// m2TurnRow, or that row times -1.
static Row MakeTurnRow(float sign)
{
    m2f8 lin = m2F8Set1(sign * 0.0f);
    return (Row){lin, lin, m2F8Set1(sign * -1.0f), lin, lin, m2F8Set1(sign * 1.0f)};
}

// m2ScaleRow by -1.
static Row BackRow(const Row* row)
{
    return (Row){m2F8Neg(row->linAX), m2F8Neg(row->linAY), m2F8Neg(row->angA),
                 m2F8Neg(row->linBX), m2F8Neg(row->linBY), m2F8Neg(row->angB)};
}

// m2PushRow. Zeros are added too, since they turn a velocity of -0 into +0.
static void PushRow(Bodies* b, const Row* row, m2f8 impulse)
{
    m2f8 onA = m2F8Mul(b->mA, impulse);
    m2f8 onB = m2F8Mul(b->mB, impulse);
    b->vAx = m2F8Add(b->vAx, m2F8Mul(onA, row->linAX));
    b->vAy = m2F8Add(b->vAy, m2F8Mul(onA, row->linAY));
    b->wA = m2F8Add(b->wA, m2F8Mul(m2F8Mul(b->iA, impulse), row->angA));
    b->vBx = m2F8Add(b->vBx, m2F8Mul(onB, row->linBX));
    b->vBy = m2F8Add(b->vBy, m2F8Mul(onB, row->linBY));
    b->wB = m2F8Add(b->wB, m2F8Mul(m2F8Mul(b->iB, impulse), row->angB));
    SaturateBodies(b);
}

// How a row is driven (m2RowDrive), and between what its impulse stays.
typedef struct Drive
{
    m2f8 bias;
    m2f8 scale;
    m2f8 leak;
    m2f8 lo;
    m2f8 hi;
} Drive;

// 1 / k, or zero for a row that cannot move.
static m2f8 MassOf(m2f8 k)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 moves = m2F8GT(k, zero);
    return m2F8Select(moves, m2F8Div(one, m2F8Select(moves, k, one)), zero);
}

// m2RowMass of either turn row.
static m2f8 TurnMass(const Bodies* b)
{
    return MassOf(m2F8Add(b->iA, b->iB));
}

// m2SolveRow in the lanes that are active.
static void SolveRow(Bodies* b, const Row* row, m2f8 mass, m2f8 active, const Drive* drive,
                     float* accumulated)
{
    m2f8 solves = m2F8And(active, m2F8GT(mass, m2F8Zero()));
    m2f8 old = m2F8Load(accumulated);
    m2f8 speed = m2F8Add(m2F8Mul(row->linAX, b->vAx), m2F8Mul(row->linAY, b->vAy));
    speed = m2F8Add(speed, m2F8Mul(row->angA, b->wA));
    speed = m2F8Add(speed, m2F8Mul(row->linBX, b->vBx));
    speed = m2F8Add(speed, m2F8Mul(row->linBY, b->vBy));
    speed = m2F8Add(speed, m2F8Mul(row->angB, b->wB));
    m2f8 error = m2F8Add(m2F8Mul(drive->scale, speed), drive->bias);
    m2f8 next = m2F8Sub(m2F8Sub(old, m2F8Mul(mass, error)), m2F8Mul(drive->leak, old));
    m2f8 bound = m2F8Min(m2F8Mul(mass, m2F8Set1(M2_ROW_SPEED_BOUND)), m2F8Set1(M2_IMPULSE_LIMIT));
    m2f8 lo = m2F8Max(drive->lo, m2F8Neg(bound));
    m2f8 hi = m2F8Min(drive->hi, bound);
    next = m2F8Max(lo, m2F8Min(next, hi));
    m2F8Store(accumulated, m2F8Select(solves, next, old));
    Bodies before = *b;
    PushRow(b, row, m2F8Sub(next, old));
    KeepUnsolved(b, &before, solves);
}

static m2f8 Abs(m2f8 x)
{
    return m2F8Add(m2F8Max(m2F8Neg(x), x), m2F8Zero()); // the sum makes a zero positive
}

// m2Atan2Work of math_functions.c.
static m2f8 Atan2(m2f8 y, m2f8 x)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 root3 = m2F8Set1(1.7320508f);
    m2f8 none = m2F8And(m2F8EQ(x, zero), m2F8EQ(y, zero));
    m2f8 ax = Abs(x);
    m2f8 ay = Abs(y);
    m2f8 a = m2F8Div(m2F8Min(ay, ax), m2F8Select(none, one, m2F8Max(ay, ax)));
    m2f8 large = m2F8GT(a, m2F8Set1(0.2679492f));
    m2f8 moved = m2F8Div(m2F8Sub(m2F8Mul(root3, a), one), m2F8Add(a, root3));
    a = m2F8Select(large, moved, a);
    m2f8 base = m2F8Select(large, m2F8Set1(0.5235988f), zero);
    m2f8 t2 = m2F8Mul(a, a);
    m2f8 r = m2F8Add(m2F8Set1(0.11111111f), m2F8Mul(t2, m2F8Set1(-0.09090909f)));
    r = m2F8Add(m2F8Set1(-0.14285715f), m2F8Mul(t2, r));
    r = m2F8Add(m2F8Set1(0.2f), m2F8Mul(t2, r));
    r = m2F8Add(m2F8Set1(-0.33333334f), m2F8Mul(t2, r));
    r = m2F8Add(base, m2F8Mul(a, m2F8Add(one, m2F8Mul(t2, r))));
    r = m2F8Select(m2F8GT(ay, ax), m2F8Sub(m2F8Set1(1.5707964f), r), r);
    r = m2F8Select(m2F8LT(x, zero), m2F8Sub(m2F8Set1(3.1415927f), r), r);
    r = m2F8Select(m2F8LT(y, zero), m2F8Neg(r), r);
    return m2F8Select(none, zero, r);
}

// m2WrapAngle of rotation.h for an angle within one whole turn, as the sum of two angles
// within half a turn is: at most one turn is to be taken out. One to be put in is left
// to the fold after it, which does the same sum.
static m2f8 WrapAngle(m2f8 angle)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 pi = m2F8Set1(M2_PI);
    m2f8 twoPi = m2F8Set1(2.0f * M2_PI);
    m2f8 turns = m2F8Div(m2F8Add(angle, pi), twoPi);
    m2f8 whole = m2F8Select(m2F8LT(turns, one), zero, one);
    m2f8 u = m2F8Sub(angle, m2F8Mul(twoPi, whole));
    u = m2F8Select(m2F8GT(u, pi), m2F8Sub(u, twoPi), u);
    u = m2F8Select(m2F8LT(u, m2F8Neg(pi)), m2F8Add(u, twoPi), u);
    return m2F8Max(m2F8Neg(pi), m2F8Min(u, pi));
}

// m2SoftLimitDrive where the limit is soft, in place of the drive it has.
static void SoftenLimit(const m2JointTurns* turns, m2f8 c, Drive* d)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 soft = m2F8GT(m2F8Load(turns->limitIsSoft), zero);
    m2f8 open = m2F8GT(c, zero);
    c = m2F8Max(c, m2F8Set1(-M2_LIMIT_GAP_MAX));
    m2f8 bias = m2F8Select(open, zero, m2F8Mul(m2F8Load(turns->limitPull), c));
    m2f8 scale = m2F8Select(open, zero, m2F8Load(turns->limitMassScale));
    m2f8 leak = m2F8Select(open, one, m2F8Load(turns->limitImpulseScale));
    d->bias = m2F8Select(soft, bias, d->bias);
    d->scale = m2F8Select(soft, scale, d->scale);
    d->leak = m2F8Select(soft, leak, d->leak);
}

// m2LimitDrive for the room C left to a limit.
static Drive LimitDrive(const m2JointBlock* block, m2f8 c, bool biased, float invH)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    c = m2F8Min(c, m2F8Set1(M2_LIMIT_GAP_MAX));
    m2f8 open = m2F8GT(c, zero);
    m2f8 heldBias = zero;
    m2f8 heldScale = one;
    m2f8 heldLeak = zero;
    if (biased)
    {
        heldScale = m2F8Load(block->massScale);
        heldLeak = m2F8Load(block->impulseScale);
        heldBias = m2F8Mul(m2F8Mul(heldScale, m2F8Load(block->biasRate)), c);
    }
    Drive d;
    d.bias = m2F8Select(open, m2F8Mul(c, m2F8Set1(invH)), heldBias);
    d.scale = m2F8Select(open, one, heldScale);
    d.leak = m2F8Select(open, zero, heldLeak);
    d.lo = zero;
    d.hi = m2F8Set1(M2_ROW_FREE);
    return d;
}

// The spring, the motor and the limits, in the order of SolveRevolute.
static void SolveTurns(const m2JointBlock* block, m2JointTurns* turns, const Pose* p, Bodies* b,
                       bool biased, float invH)
{
    m2f8 zero = m2F8Zero();
    Row row = MakeTurnRow(1.0f);
    m2f8 mass = TurnMass(b);
    m2f8 angle = zero;
    if (block->springs || block->limits)
    {
        m2f8 s = m2F8Sub(m2F8Mul(p->cA, p->sB), m2F8Mul(p->sA, p->cB));
        m2f8 c = m2F8Add(m2F8Mul(p->cA, p->cB), m2F8Mul(p->sA, p->sB));
        angle = WrapAngle(m2F8Add(m2F8Load(turns->angle), Atan2(s, c)));
    }
    if (block->springs)
    {
        Drive spring = {m2F8Mul(m2F8Load(turns->springPull), angle),
                        m2F8Load(turns->springMassScale), m2F8Load(turns->springImpulseScale),
                        m2F8Set1(-M2_ROW_FREE), m2F8Set1(M2_ROW_FREE)};
        m2f8 sprung = m2F8GT(m2F8Load(turns->hasSpring), zero);
        SolveRow(b, &row, mass, sprung, &spring, turns->springImpulse);
    }
    m2f8 most = m2F8Load(turns->maxMotorImpulse);
    Drive motor = {m2F8Neg(m2F8Load(turns->motorSpeed)), m2F8Set1(1.0f), zero, m2F8Neg(most), most};
    SolveRow(b, &row, mass, m2F8GT(m2F8Load(turns->hasMotor), zero), &motor, turns->motorImpulse);
    if (!block->limits)
    {
        return;
    }
    m2f8 limited = m2F8GT(m2F8Load(turns->hasLimit), zero);
    m2f8 below = m2F8Sub(angle, m2F8Load(turns->lower));
    Drive lower = LimitDrive(block, below, biased, invH);
    SoftenLimit(turns, below, &lower);
    SolveRow(b, &row, mass, limited, &lower, turns->lowerImpulse);
    Row back = MakeTurnRow(-1.0f);
    m2f8 above = m2F8Sub(m2F8Load(turns->upper), angle);
    Drive upper = LimitDrive(block, above, biased, invH);
    SoftenLimit(turns, above, &upper);
    SolveRow(b, &back, mass, limited, &upper, turns->upperImpulse);
}

// The first pushes of WarmStartRevolute: the spring's and the motor's impulse, then
// both limits'.
static void WarmStartTurns(const m2JointTurns* turns, Bodies* b)
{
    Row row = MakeTurnRow(1.0f);
    PushRow(b, &row, m2F8Add(m2F8Load(turns->springImpulse), m2F8Load(turns->motorImpulse)));
    PushRow(b, &row, m2F8Sub(m2F8Load(turns->lowerImpulse), m2F8Load(turns->upperImpulse)));
}

// RopeRow of joint_distance.c: the row along the anchors' line and its length. Anchors
// that meet leave the direction open; +y stands in.
static Row RopeRow(const m2JointBlock* block, const Pose* p, m2f8* length)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 x = GapX(block, p);
    m2f8 y = GapY(block, p);
    *length = m2F8Sqrt(m2F8Add(m2F8Mul(x, x), m2F8Mul(y, y)));
    m2f8 open = m2F8GT(*length, m2F8Set1(1.19209290e-7f));
    m2f8 by = m2F8Select(open, *length, one);
    m2f8 ux = m2F8Select(open, m2F8Div(x, by), zero);
    m2f8 uy = m2F8Select(open, m2F8Div(y, by), one);
    Row row;
    row.linAX = m2F8Neg(ux);
    row.linAY = m2F8Neg(uy);
    row.angA = m2F8Neg(m2F8Sub(m2F8Mul(p->ax, uy), m2F8Mul(p->ay, ux)));
    row.linBX = ux;
    row.linBY = uy;
    row.angB = m2F8Sub(m2F8Mul(p->bx, uy), m2F8Mul(p->by, ux));
    return row;
}

// m2RowMass.
static m2f8 RowMass(const Row* row, const Bodies* b)
{
    m2f8 lA = m2F8Add(m2F8Mul(row->linAX, row->linAX), m2F8Mul(row->linAY, row->linAY));
    m2f8 lB = m2F8Add(m2F8Mul(row->linBX, row->linBX), m2F8Mul(row->linBY, row->linBY));
    m2f8 k = m2F8Mul(b->mA, lA);
    k = m2F8Add(k, m2F8Mul(m2F8Mul(b->iA, row->angA), row->angA));
    k = m2F8Add(k, m2F8Mul(b->mB, lB));
    k = m2F8Add(k, m2F8Mul(m2F8Mul(b->iB, row->angB), row->angB));
    return MassOf(k);
}

// WarmStartDistance.
static void WarmStartRopes(const m2JointBlock* block, const m2JointRopes* ropes, const Pose* p,
                           Bodies* b)
{
    m2f8 length;
    Row row = RopeRow(block, p, &length);
    PushRow(b, &row, m2F8Load(block->impulseX));
    if (block->limits)
    {
        Bodies before = *b;
        PushRow(b, &row, m2F8Sub(m2F8Load(ropes->lowerImpulse), m2F8Load(ropes->upperImpulse)));
        KeepUnsolved(b, &before, m2F8GT(m2F8Load(ropes->hasRange), m2F8Zero()));
    }
}

// SolveDistance: a rod is held as the block's softness says and rigid while it relaxes, a
// spring pulls in every pass, and the range comes after either.
static void SolveRopes(m2JointBlock* block, m2JointRopes* ropes, const Pose* p, Bodies* b,
                       bool biased, float invH)
{
    m2f8 zero = m2F8Zero();
    m2f8 length;
    Row row = RopeRow(block, p, &length);
    m2f8 mass = RowMass(&row, b);
    m2f8 off = m2F8Sub(length, m2F8Load(ropes->length));
    m2f8 massScale = m2F8Load(block->massScale);
    m2f8 pull = m2F8Mul(massScale, m2F8Load(block->biasRate));
    m2f8 isSpring = m2F8GT(m2F8Load(ropes->isSpring), zero);
    m2f8 bias = biased ? m2F8Mul(pull, off) : zero;
    m2f8 scale = biased ? massScale : m2F8Set1(1.0f);
    m2f8 leak = biased ? m2F8Load(block->impulseScale) : zero;
    Drive rest;
    rest.bias = m2F8Select(isSpring, m2F8Mul(m2F8Load(ropes->springPull), off), bias);
    rest.scale = m2F8Select(isSpring, m2F8Load(ropes->springMassScale), scale);
    rest.leak = m2F8Select(isSpring, m2F8Load(ropes->springImpulseScale), leak);
    rest.lo = m2F8Set1(-M2_ROW_FREE);
    rest.hi = m2F8Set1(M2_ROW_FREE);
    SolveRow(b, &row, mass, m2F8GT(m2F8Load(ropes->hasRest), zero), &rest, block->impulseX);
    if (!block->limits)
    {
        return;
    }
    m2f8 ranged = m2F8GT(m2F8Load(ropes->hasRange), zero);
    Drive lower = LimitDrive(block, m2F8Sub(length, m2F8Load(ropes->lower)), biased, invH);
    SolveRow(b, &row, mass, ranged, &lower, ropes->lowerImpulse);
    Row back = BackRow(&row);
    Drive upper = LimitDrive(block, m2F8Sub(m2F8Load(ropes->upper), length), biased, invH);
    SolveRow(b, &back, mass, ranged, &upper, ropes->upperImpulse);
}

void m2WarmStartJointBlock(m2World* world, const m2JointBlock* block, const m2JointBlockRows* rows)
{
    Bodies b = LoadBodies(world, block);
    Pose p = LoadPose(world, block);
    if (block->kind == m2_ropeBlock)
    {
        WarmStartRopes(block, &rows->ropes, &p, &b);
        StoreBodies(world, block, &b);
        return;
    }
    if (block->kind == m2_turnBlock)
    {
        WarmStartTurns(&rows->turns, &b);
    }
    else
    {
        // The scalar path first pushes the angle row's impulse. A plain joint
        // has none, and adding that zero turns a velocity of -0 into +0.
        m2f8 zero = m2F8Zero();
        b.vAx = m2F8Add(b.vAx, zero);
        b.vAy = m2F8Add(b.vAy, zero);
        b.vBx = m2F8Add(b.vBx, zero);
        b.vBy = m2F8Add(b.vBy, zero);
        b.wB = m2F8Add(b.wB, zero);
        SaturateBodies(&b);
    }
    Push(&b, &p, m2F8Load(block->impulseX), m2F8Load(block->impulseY));
    StoreBodies(world, block, &b);
}

// PointMass of joint_row.c. A singular lane divides by one instead of its
// determinant and takes a zero mass.
static Mass PointMass(const Pose* p, const Bodies* b)
{
    m2d8 ax = m2D8FromF8(p->ax);
    m2d8 ay = m2D8FromF8(p->ay);
    m2d8 bx = m2D8FromF8(p->bx);
    m2d8 by = m2D8FromF8(p->by);
    m2d8 iA = m2D8FromF8(b->iA);
    m2d8 iB = m2D8FromF8(b->iB);
    m2d8 m = m2D8Add(m2D8FromF8(b->mA), m2D8FromF8(b->mB));
    m2d8 iAx = m2D8Mul(iA, ax);
    m2d8 iBx = m2D8Mul(iB, bx);
    m2d8 k11 = m2D8Add(m2D8Add(m, m2D8Mul(m2D8Mul(iA, ay), ay)), m2D8Mul(m2D8Mul(iB, by), by));
    m2d8 k12 = m2D8Sub(m2D8Neg(m2D8Mul(iAx, ay)), m2D8Mul(iBx, by));
    m2d8 k22 = m2D8Add(m2D8Add(m, m2D8Mul(iAx, ax)), m2D8Mul(iBx, bx));
    m2d8 cross = m2D8Sub(m2D8Mul(ax, by), m2D8Mul(ay, bx));
    m2d8 armsA = m2D8Mul(iA, m2D8Add(m2D8Mul(ax, ax), m2D8Mul(ay, ay)));
    m2d8 armsB = m2D8Mul(iB, m2D8Add(m2D8Mul(bx, bx), m2D8Mul(by, by)));
    m2d8 det = m2D8Add(m2D8Add(m2D8Mul(m, m), m2D8Mul(m, m2D8Add(armsA, armsB))),
                       m2D8Mul(m2D8Mul(m2D8Mul(iA, iB), cross), cross));
    m2d8 most = m2D8Set1((double)M2_PAIR_COUPLING_MAX);
    m2d8 zero = m2D8Set1(0.0);
    m2d8 one = m2D8Set1(1.0);
    m2d8 valid = m2D8And(m2D8And(m2D8LE(k11, most), m2D8LE(k22, most)), m2D8GT(det, zero));
    m2d8 inv = m2D8Div(one, m2D8Select(valid, det, one));
    Mass mass;
    mass.xx = m2D8And(valid, m2D8Mul(k22, inv));
    mass.xy = m2D8And(valid, m2D8Mul(m2D8Neg(k12), inv));
    mass.yy = m2D8And(valid, m2D8Mul(k11, inv));
    // Both are positive unless they underflow to zero, which solves nothing.
    mass.solves = m2F8MaskFromD8(m2D8GT(m2D8Add(mass.xx, mass.yy), zero));
    return mass;
}

// BoundPair of joint_row.c with no budget.
static void Bound(m2f8* x, m2f8* y, const Mass* mass)
{
    m2f8 largest = m2F8FromD8(m2D8Select(m2D8GT(mass->xx, mass->yy), mass->xx, mass->yy));
    m2f8 most = m2F8Set1(M2_IMPULSE_LIMIT);
    m2f8 bound = m2F8Mul(m2F8Set1(M2_ROW_SPEED_BOUND), largest);
    m2f8 limit = m2F8Min(m2F8Min(m2F8Set1(M2_ROW_FREE), bound), most);
    m2f8 length2 = m2F8Add(m2F8Mul(*x, *x), m2F8Mul(*y, *y));
    m2f8 over = m2F8GT(length2, m2F8Mul(limit, limit));
    m2f8 length = m2F8Select(over, m2F8Sqrt(length2), m2F8Set1(1.0f));
    m2f8 scale = m2F8Div(limit, length);
    *x = m2F8Select(over, Saturate(m2F8Mul(scale, *x), most), *x);
    *y = m2F8Select(over, Saturate(m2F8Mul(scale, *y), most), *y);
}

// The row's velocity error: scale times the speed plus the bias.
static m2d8 RowError(m2f8 scale, m2f8 speed, m2f8 bias)
{
    return m2D8FromF8(m2F8Add(m2F8Mul(scale, speed), bias));
}

// old - (mx x + my y), rounded once, then the leak's share taken out.
static m2f8 NextImpulse(m2f8 old, m2d8 mx, m2d8 my, m2d8 x, m2d8 y, m2f8 leak)
{
    m2d8 change = m2D8Add(m2D8Mul(mx, x), m2D8Mul(my, y));
    return m2F8Sub(m2F8FromD8(m2D8Sub(m2D8FromF8(old), change)), m2F8Mul(leak, old));
}

void m2SolveJointBlock(m2World* world, m2JointBlock* block, m2JointBlockRows* rows, bool biased,
                       float invH)
{
    Bodies b = LoadBodies(world, block);
    Pose p = LoadPose(world, block);
    if (block->kind == m2_ropeBlock)
    {
        SolveRopes(block, &rows->ropes, &p, &b, biased, invH);
        StoreBodies(world, block, &b);
        return;
    }
    if (block->kind == m2_turnBlock)
    {
        SolveTurns(block, &rows->turns, &p, &b, biased, invH);
    }
    m2f8 scale = m2F8Set1(1.0f);
    m2f8 leak = m2F8Zero();
    m2f8 biasX = m2F8Zero();
    m2f8 biasY = m2F8Zero();
    if (biased)
    {
        scale = m2F8Load(block->massScale);
        leak = m2F8Load(block->impulseScale);
        m2f8 pull = m2F8Mul(scale, m2F8Load(block->biasRate));
        biasX = m2F8Mul(pull, GapX(block, &p));
        biasY = m2F8Mul(pull, GapY(block, &p));
    }
    Mass mass = PointMass(&p, &b);
    m2f8 speedX = m2F8Add(m2F8Sub(m2F8Sub(b.vBx, m2F8Mul(b.wB, p.by)), b.vAx), m2F8Mul(b.wA, p.ay));
    m2f8 speedY = m2F8Sub(m2F8Sub(m2F8Add(b.vBy, m2F8Mul(b.wB, p.bx)), b.vAy), m2F8Mul(b.wA, p.ax));
    m2d8 x = RowError(scale, speedX, biasX);
    m2d8 y = RowError(scale, speedY, biasY);
    m2f8 oldX = m2F8Load(block->impulseX);
    m2f8 oldY = m2F8Load(block->impulseY);
    m2f8 nextX = NextImpulse(oldX, mass.xx, mass.xy, x, y, leak);
    m2f8 nextY = NextImpulse(oldY, mass.xy, mass.yy, x, y, leak);
    Bound(&nextX, &nextY, &mass);
    nextX = m2F8Select(mass.solves, nextX, oldX);
    nextY = m2F8Select(mass.solves, nextY, oldY);
    m2F8Store(block->impulseX, nextX);
    m2F8Store(block->impulseY, nextY);
    Bodies before = b;
    Push(&b, &p, m2F8Sub(nextX, oldX), m2F8Sub(nextY, oldY));
    KeepUnsolved(&b, &before, mass.solves);
    StoreBodies(world, block, &b);
}
