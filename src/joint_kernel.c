// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2022 Erin Catto (Box2D)
//
// The joint kernel. Every lane does the scalar solver's operations in the
// scalar solver's order (WarmStartRevolute and SolveRevolute, then
// m2SolvePointPair), so a joint comes out with the same bits in a block
// and alone. A change to one is a change to both; test_joints compares
// them. The point pair's mass is in f64 for the reason joint_row.c gives.
//
// Follows Box2D v3's revolute_joint.c, as joint_revolute.c does.
// Theirs: the point rows of a revolute joint.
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
    return p;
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

void m2WarmStartJointBlock(m2World* world, const m2JointBlock* block)
{
    Bodies b = LoadBodies(world, block);
    Pose p = LoadPose(world, block);
    // The scalar path first pushes the angle row's impulse. A plain joint
    // has none, and adding that zero turns a velocity of -0 into +0.
    m2f8 zero = m2F8Zero();
    b.vAx = m2F8Add(b.vAx, zero);
    b.vAy = m2F8Add(b.vAy, zero);
    b.vBx = m2F8Add(b.vBx, zero);
    b.vBy = m2F8Add(b.vBy, zero);
    b.wB = m2F8Add(b.wB, zero);
    SaturateBodies(&b);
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

// The gap now (m2PoseGap) times the softness's push, on one axis.
static m2f8 PushBias(const m2JointBlock* block, m2f8 gap, m2f8 move, m2f8 turnB, m2f8 turnA)
{
    m2f8 now = m2F8Sub(m2F8Add(m2F8Add(gap, move), turnB), turnA);
    return m2F8Mul(m2F8Mul(m2F8Load(block->massScale), m2F8Load(block->biasRate)), now);
}

void m2SolveJointBlock(m2World* world, m2JointBlock* block, bool biased)
{
    Bodies b = LoadBodies(world, block);
    Pose p = LoadPose(world, block);
    m2f8 scale = m2F8Set1(1.0f);
    m2f8 leak = m2F8Zero();
    m2f8 biasX = m2F8Zero();
    m2f8 biasY = m2F8Zero();
    if (biased)
    {
        scale = m2F8Load(block->massScale);
        leak = m2F8Load(block->impulseScale);
        biasX =
            PushBias(block, m2F8Load(block->gapX), p.moveX, m2F8Sub(p.bx, m2F8Load(block->armBX)),
                     m2F8Sub(p.ax, m2F8Load(block->armAX)));
        biasY =
            PushBias(block, m2F8Load(block->gapY), p.moveY, m2F8Sub(p.by, m2F8Load(block->armBY)),
                     m2F8Sub(p.ay, m2F8Load(block->armAY)));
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
