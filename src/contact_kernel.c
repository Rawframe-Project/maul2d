// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2026 Erin Catto (Box2D)
//
// The contact kernel. Each stage gathers the velocities of a block's
// bodies into lane vectors, works through the contact rows of every lane
// at once, and scatters the velocities back.
//
// A contact point has two rows. The normal row keeps the bodies from
// closing: a separated point only lets them close the gap in this
// substep (speculative), an overlapping point is pushed apart through a
// soft constraint while solving and held rigid while relaxing. The
// friction row resists sliding, bounded by the friction cone on the
// point's normal impulse. A pair with rolling resistance has one more
// row, on the spin alone, bounded by the pair's total normal impulse.
// Impulses accumulate across substeps and warm start the next step.
//
// The two points of a contact are solved together. One after the other, the
// last one would keep a little more than its share, and what stands on a lift
// or falls flat on a floor would lean to that side.
//
// Follows Box2D v3's contact_solver.c.
// Theirs: a contact's rows, how a separated and an overlapping point are
// driven, the restitution pass.
// Ours: the lanes, that the two points of a contact are solved together, the
// bounds, and the rules that give the same bits on every backend.
// Their license is in LICENSES/MIT-box2d.txt.

#include "contact_kernel.h"

#include "body_rows.h"
#include "simd.h"
#include "world_internal.h"

// The arms of one contact point, every lane.
typedef struct Arms
{
    m2f8 ax;
    m2f8 ay;
    m2f8 bx;
    m2f8 by;
} Arms;

// The velocities of both bodies and the pair's masses, every lane.
typedef struct Pair
{
    m2f8 vAx;
    m2f8 vAy;
    m2f8 wA;
    m2f8 vBx;
    m2f8 vBy;
    m2f8 wB;
    m2f8 mAx; // the inverse masses by axis, since a lock holds one alone
    m2f8 mAy;
    m2f8 iA;
    m2f8 mBx;
    m2f8 mBy;
    m2f8 iB;
    m2f8 nx;
    m2f8 ny;
} Pair;

// How far each body moved and turned since the step began, every lane.
typedef struct Drift
{
    m2f8 dx; // B's translation minus A's
    m2f8 dy;
    m2f8 qAc;
    m2f8 qAs;
    m2f8 qBc;
    m2f8 qBs;
} Drift;

static Arms LoadArms(const m2LanePoint* p)
{
    Arms r = {m2F8Load(p->armAX), m2F8Load(p->armAY), m2F8Load(p->armBX), m2F8Load(p->armBY)};
    return r;
}

static Pair GatherPair(const m2World* world, const m2ContactBlock* b)
{
    m2f8 a[4];
    m2f8 c[4];
    m2LoadBodyRows(world->solver.bodyStates, b->bodyA, M2_ROW_VELOCITY, a);
    m2LoadBodyRows(world->solver.bodyStates, b->bodyB, M2_ROW_VELOCITY, c);
    Pair p;
    p.vAx = a[0];
    p.vAy = a[1];
    p.wA = a[2];
    p.vBx = c[0];
    p.vBy = c[1];
    p.wB = c[2];
    p.mAx = m2F8Load(b->invMassA);
    p.mAy = p.mAx;
    p.iA = m2F8Load(b->invIA);
    p.mBx = m2F8Load(b->invMassB);
    p.mBy = p.mBx;
    p.iB = m2F8Load(b->invIB);
    p.nx = m2F8Load(b->normalX);
    p.ny = m2F8Load(b->normalY);
    if (b->locks)
    {
        p.mAx = m2F8Mul(p.mAx, m2F8Load(b->freeAX));
        p.mAy = m2F8Mul(p.mAy, m2F8Load(b->freeAY));
        p.mBx = m2F8Mul(p.mBx, m2F8Load(b->freeBX));
        p.mBy = m2F8Mul(p.mBy, m2F8Load(b->freeBY));
    }
    return p;
}

static void ScatterPair(m2World* world, const m2ContactBlock* b, const Pair* p)
{
    m2BodyState* states = world->solver.bodyStates;
    m2StoreBodyVelocities(states, b->bodyA, b->writeA, p->vAx, p->vAy, p->wA);
    m2StoreBodyVelocities(states, b->bodyB, b->writeB, p->vBx, p->vBy, p->wB);
}

static Drift GatherDrift(const m2World* world, const m2ContactBlock* b)
{
    m2f8 a[4];
    m2f8 c[4];
    m2LoadBodyRows(world->solver.bodyStates, b->bodyA, M2_ROW_MOTION, a);
    m2LoadBodyRows(world->solver.bodyStates, b->bodyB, M2_ROW_MOTION, c);
    Drift d = {m2F8Sub(c[0], a[0]), m2F8Sub(c[1], a[1]), a[2], a[3], c[2], c[3]};
    return d;
}

// Speed of B's contact point relative to A's along (dx, dy).
static m2f8 RelativeSpeed(const Pair* p, const Arms* r, m2f8 dx, m2f8 dy)
{
    m2f8 x = m2F8Sub(m2F8NegMulAdd(p->wB, r->by, p->vBx), m2F8NegMulAdd(p->wA, r->ay, p->vAx));
    m2f8 y = m2F8Sub(m2F8MulAdd(p->wB, r->bx, p->vBy), m2F8MulAdd(p->wA, r->ax, p->vAy));
    return m2F8MulAdd(y, dy, m2F8Mul(x, dx));
}

// x held within M2_SPEED_LIMIT.
static m2f8 SaturateSpeed(m2f8 x)
{
    return m2F8Min(m2F8Max(x, m2F8Set1(-M2_SPEED_LIMIT)), m2F8Set1(M2_SPEED_LIMIT));
}

// The separation now. The rows keep their prepare-time arms; only the
// gap follows the bodies, through the arms turned by each body's
// rotation since the step began. A shape's radius does not turn: a ball
// that rolls touches with ever other points, and the one that touched as
// the step began rises off the ground. So the part of each arm that is a
// radius, which lies along the normal, is put back where it was.
static m2f8 Separation(const m2ContactBlock* b, const m2LanePoint* point, const Arms* r,
                       const Drift* d, const Pair* p)
{
    m2f8 ax = m2F8NegMulAdd(d->qAs, r->ay, m2F8Mul(d->qAc, r->ax));
    m2f8 ay = m2F8MulAdd(d->qAs, r->ax, m2F8Mul(d->qAc, r->ay));
    m2f8 bx = m2F8NegMulAdd(d->qBs, r->by, m2F8Mul(d->qBc, r->bx));
    m2f8 by = m2F8MulAdd(d->qBs, r->bx, m2F8Mul(d->qBc, r->by));
    m2f8 sx = m2F8Add(d->dx, m2F8Sub(bx, ax));
    m2f8 sy = m2F8Add(d->dy, m2F8Sub(by, ay));
    m2f8 s = m2F8MulAdd(sy, p->ny, m2F8MulAdd(sx, p->nx, m2F8Load(point->gap)));
    if (!b->round)
    {
        return s;
    }
    m2f8 one = m2F8Set1(1.0f);
    s = m2F8NegMulAdd(m2F8Load(b->radiusA), m2F8Sub(one, d->qAc), s);
    return m2F8NegMulAdd(m2F8Load(b->radiusB), m2F8Sub(one, d->qBc), s);
}

// The impulses of a contact's points, summed: what they do to both bodies.
typedef struct Push
{
    m2f8 x;
    m2f8 y;
    m2f8 torqueA;
    m2f8 torqueB;
} Push;

// What the impulse (x, y) at a point does.
static Push PushAt(const Arms* r, m2f8 x, m2f8 y)
{
    return (Push){x, y, m2F8NegMulAdd(r->ay, x, m2F8Mul(r->ax, y)),
                  m2F8NegMulAdd(r->by, x, m2F8Mul(r->bx, y))};
}

static Push AddPush(Push a, Push b)
{
    return (Push){m2F8Add(a.x, b.x), m2F8Add(a.y, b.y), m2F8Add(a.torqueA, b.torqueA),
                  m2F8Add(a.torqueB, b.torqueB)};
}

// Applies an impulse to B and its opposite to A; every velocity is held within
// M2_SPEED_LIMIT.
static void ApplyPush(Pair* p, Push push)
{
    p->vAx = SaturateSpeed(m2F8NegMulAdd(p->mAx, push.x, p->vAx));
    p->vAy = SaturateSpeed(m2F8NegMulAdd(p->mAy, push.y, p->vAy));
    p->wA = SaturateSpeed(m2F8NegMulAdd(p->iA, push.torqueA, p->wA));
    p->vBx = SaturateSpeed(m2F8MulAdd(p->mBx, push.x, p->vBx));
    p->vBy = SaturateSpeed(m2F8MulAdd(p->mBy, push.y, p->vBy));
    p->wB = SaturateSpeed(m2F8MulAdd(p->iB, push.torqueB, p->wB));
}

// A normal row as the other one leaves it: its accumulated impulse should be
// rest - pull times the other's.
typedef struct NormalRow
{
    m2f8 rest;
    m2f8 pull;
} NormalRow;

// The two impulses that satisfy both rows, neither below zero. Where one would be,
// the other is found without it; there is only one such pair, and the rows may
// change places without a bit of it changing.
static void SolveTogether(const NormalRow row[2], m2f8 impulse[2])
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 scale = m2F8Div(one, m2F8Sub(one, m2F8Mul(row[0].pull, row[1].pull)));
    m2f8 both0 = m2F8Mul(m2F8Sub(row[0].rest, m2F8Mul(row[0].pull, row[1].rest)), scale);
    m2f8 both1 = m2F8Mul(m2F8Sub(row[1].rest, m2F8Mul(row[1].pull, row[0].rest)), scale);
    m2f8 off0 = m2F8LT(both0, zero);
    m2f8 off1 = m2F8LT(both1, zero);
    impulse[0] = m2F8Select(off1, m2F8Max(row[0].rest, zero), m2F8Select(off0, zero, both0));
    impulse[1] = m2F8Select(off0, m2F8Max(row[1].rest, zero), m2F8Select(off1, zero, both1));
}

// The normal row of one point. Alone, its impulse would grow by
//   -normalMass (scale vn + target) - decay accumulated
// with: separated, target = separation / h and a rigid row; overlapping while
// solving, target = the soft push rate times the separation, never faster than
// M2_CONTACT_PUSH_MAX_SPEED, on a soft row; overlapping while relaxing, no target
// on a rigid row.
static NormalRow RowOfPoint(const Pair* p, const m2ContactBlock* b, const m2LanePoint* point,
                            const Arms* r, const Drift* d, bool soft, float invH)
{
    m2f8 zero = m2F8Zero();
    m2f8 one = m2F8Set1(1.0f);
    m2f8 s = Separation(b, point, r, d, p);
    m2f8 open = m2F8GT(s, zero);
    m2f8 push =
        soft ? m2F8Max(m2F8Mul(m2F8Load(b->pushRate), s), m2F8Set1(-M2_CONTACT_PUSH_MAX_SPEED))
             : zero;
    m2f8 target = m2F8Select(open, m2F8Mul(s, m2F8Set1(invH)), push);
    m2f8 scale = soft ? m2F8Select(open, one, m2F8Load(b->massScale)) : one;
    m2f8 decay = soft ? m2F8Select(open, zero, m2F8Load(b->impulseScale)) : zero;
    m2f8 vn = RelativeSpeed(p, r, p->nx, p->ny);
    m2f8 old = m2F8Load(point->normalImpulse);
    m2f8 more = m2F8NegMulAdd(m2F8Load(point->normalMass), m2F8MulAdd(scale, vn, target),
                              m2F8Neg(m2F8Mul(decay, old)));
    return (NormalRow){m2F8Add(old, more), m2F8Mul(scale, m2F8Load(point->normalPull))};
}

static void NormalRows(Pair* p, m2ContactBlock* b, const Drift* d, bool soft, float invH)
{
    m2f8 zero = m2F8Zero();
    m2f8 limit = m2F8Set1(M2_IMPULSE_LIMIT);
    m2LanePoint* points = b->points;
    Arms r[2] = {LoadArms(&points[0]), LoadArms(&points[b->pointCount - 1])};
    NormalRow row[2];
    m2f8 total[2];
    row[0] = RowOfPoint(p, b, &points[0], &r[0], d, soft, invH);
    total[0] = m2F8Max(row[0].rest, zero);
    if (b->pointCount == 2)
    {
        row[1] = RowOfPoint(p, b, &points[1], &r[1], d, soft, invH);
        // Each row was measured with what the other one carries now.
        row[0].rest = m2F8MulAdd(row[0].pull, m2F8Load(points[1].normalImpulse), row[0].rest);
        row[1].rest = m2F8MulAdd(row[1].pull, m2F8Load(points[0].normalImpulse), row[1].rest);
        SolveTogether(row, total);
    }
    Push push[2];
    for (int32_t i = 0; i < b->pointCount; ++i)
    {
        m2f8 held = m2F8Min(total[i], limit);
        m2f8 impulse = m2F8Sub(held, m2F8Load(points[i].normalImpulse));
        m2F8Store(points[i].normalImpulse, held);
        push[i] = PushAt(&r[i], m2F8Mul(impulse, p->nx), m2F8Mul(impulse, p->ny));
    }
    ApplyPush(p, b->pointCount == 2 ? AddPush(push[0], push[1]) : push[0]);
}

// The friction rows. The tangent is the normal turned a quarter left; a
// positive belt speed carries a body resting on an upward-facing surface
// toward +x. Two points share the speed they stop, since either could stop all of it.
static void FrictionRows(Pair* p, m2ContactBlock* b)
{
    m2f8 tx = m2F8Neg(p->ny);
    m2f8 ty = p->nx;
    m2f8 friction = m2F8Load(b->friction);
    m2f8 belt = m2F8Load(b->beltSpeed);
    m2f8 limit = m2F8Set1(M2_IMPULSE_LIMIT);
    m2f8 share = m2F8Set1(b->pointCount == 2 ? 0.5f : 1.0f);
    Push push[2];
    for (int32_t i = 0; i < b->pointCount; ++i)
    {
        m2LanePoint* point = &b->points[i];
        Arms r = LoadArms(point);
        m2f8 vt = m2F8Mul(share, m2F8Add(RelativeSpeed(p, &r, tx, ty), belt));
        m2f8 old = m2F8Load(point->tangentImpulse);
        m2f8 bound = m2F8Min(m2F8Mul(friction, m2F8Load(point->normalImpulse)), limit);
        m2f8 total = m2F8NegMulAdd(m2F8Load(point->tangentMass), vt, old);
        total = m2F8Min(m2F8Max(total, m2F8Neg(bound)), bound);
        m2F8Store(point->tangentImpulse, total);
        m2f8 impulse = m2F8Sub(total, old);
        push[i] = PushAt(&r, m2F8Mul(impulse, tx), m2F8Mul(impulse, ty));
    }
    ApplyPush(p, b->pointCount == 2 ? AddPush(push[0], push[1]) : push[0]);
}

// Turns each body by an angular impulse in the lanes where active is
// set; the other lanes keep their bits.
static void ApplySpin(Pair* p, m2f8 active, m2f8 impulse)
{
    p->wA = m2F8Select(active, SaturateSpeed(m2F8NegMulAdd(p->iA, impulse, p->wA)), p->wA);
    p->wB = m2F8Select(active, SaturateSpeed(m2F8MulAdd(p->iB, impulse, p->wB)), p->wB);
}

// The rolling row: an angular impulse against the bodies' relative spin,
// within the pair's rolling resistance times its total normal impulse. A
// lane without resistance is left as it is.
static void RollingRow(Pair* p, m2ContactBlock* b)
{
    m2f8 resistance = m2F8Load(b->rollingResistance);
    m2f8 active = m2F8GT(resistance, m2F8Zero());
    m2f8 normal = m2F8Load(b->points[0].normalImpulse);
    if (b->pointCount == 2)
    {
        normal = m2F8Add(normal, m2F8Load(b->points[1].normalImpulse));
    }
    m2f8 bound = m2F8Min(m2F8Mul(resistance, normal), m2F8Set1(M2_IMPULSE_LIMIT));
    m2f8 old = m2F8Load(b->rollingImpulse);
    m2f8 total = m2F8NegMulAdd(m2F8Load(b->rollingMass), m2F8Sub(p->wB, p->wA), old);
    total = m2F8Select(active, m2F8Min(m2F8Max(total, m2F8Neg(bound)), bound), old);
    m2F8Store(b->rollingImpulse, total);
    ApplySpin(p, active, m2F8Sub(total, old));
}

// Re-applies last step's impulses.
static void WarmStart(Pair* p, const m2ContactBlock* b)
{
    if (b->rolls)
    {
        m2f8 roll = m2F8Load(b->rollingImpulse);
        ApplySpin(p, m2F8GT(m2F8Load(b->rollingResistance), m2F8Zero()), roll);
    }
    Push push[2];
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        const m2LanePoint* point = &b->points[k];
        Arms r = LoadArms(point);
        m2f8 n = m2F8Load(point->normalImpulse);
        m2f8 t = m2F8Load(point->tangentImpulse);
        push[k] = PushAt(&r, m2F8NegMulAdd(t, p->ny, m2F8Mul(n, p->nx)),
                         m2F8MulAdd(t, p->nx, m2F8Mul(n, p->ny)));
    }
    ApplyPush(p, b->pointCount == 2 ? AddPush(push[0], push[1]) : push[0]);
}

// Bounce: a point that closed faster than M2_RESTITUTION_THRESHOLD and
// carried load is driven to separate at restitution times its approach.
static void Restitution(Pair* p, m2ContactBlock* b)
{
    m2f8 zero = m2F8Zero();
    m2f8 slow = m2F8Set1(-M2_RESTITUTION_THRESHOLD);
    m2f8 restitution = m2F8Load(b->restitution);
    m2f8 bouncy = m2F8GT(restitution, zero);
    m2f8 limit = m2F8Set1(M2_IMPULSE_LIMIT);
    Arms r[2];
    NormalRow row[2];
    m2f8 old[2] = {zero, zero};
    m2f8 bounces[2];
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        const m2LanePoint* point = &b->points[k];
        r[k] = LoadArms(point);
        m2f8 approach = m2F8Load(point->approach);
        old[k] = m2F8Load(point->normalImpulse);
        bounces[k] = m2F8And(bouncy, m2F8And(m2F8GT(old[k], zero), m2F8GT(slow, approach)));
        m2f8 vn = RelativeSpeed(p, &r[k], p->nx, p->ny);
        m2f8 speed = m2F8MulAdd(restitution, approach, vn);
        m2f8 rest = m2F8NegMulAdd(m2F8Load(point->normalMass), speed, old[k]);
        // A point that does not bounce keeps its impulse.
        row[k].rest = m2F8Select(bounces[k], rest, old[k]);
        row[k].pull = m2F8Select(bounces[k], m2F8Load(point->normalPull), zero);
    }
    m2f8 total[2] = {m2F8Max(row[0].rest, zero), zero};
    if (b->pointCount == 2)
    {
        row[0].rest = m2F8MulAdd(row[0].pull, old[1], row[0].rest);
        row[1].rest = m2F8MulAdd(row[1].pull, old[0], row[1].rest);
        SolveTogether(row, total);
    }
    Push push[2];
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        m2f8 held = m2F8Select(bounces[k], m2F8Min(total[k], limit), old[k]);
        m2F8Store(b->points[k].normalImpulse, held);
        m2f8 impulse = m2F8Sub(held, old[k]);
        push[k] = PushAt(&r[k], m2F8Mul(impulse, p->nx), m2F8Mul(impulse, p->ny));
    }
    ApplyPush(p, b->pointCount == 2 ? AddPush(push[0], push[1]) : push[0]);
}

static void Store(m2World* world, const m2ContactBlock* b)
{
    for (int32_t lane = 0; lane < b->lanes; ++lane)
    {
        m2Manifold* manifold = &world->contacts.manifolds[b->pairIndex[lane]];
        for (int32_t k = 0; k < b->pointCount; ++k)
        {
            manifold->points[k].normalImpulse = b->points[k].normalImpulse[lane];
            manifold->points[k].tangentImpulse = b->points[k].tangentImpulse[lane];
        }
        manifold->rollingImpulse = b->rollingImpulse[lane];
    }
}

void m2RunContactBlock(m2World* world, m2ContactBlock* block, m2ContactStage stage, float invH)
{
    if (stage == m2_stageStore)
    {
        Store(world, block);
        return;
    }
    if (stage == m2_stageRestitution && !block->bounces)
    {
        return;
    }
    Pair p = GatherPair(world, block);
    if (stage == m2_stageWarmStart)
    {
        WarmStart(&p, block);
    }
    else if (stage == m2_stageRestitution)
    {
        Restitution(&p, block);
    }
    else
    {
        Drift d = GatherDrift(world, block);
        NormalRows(&p, block, &d, stage == m2_stageSolve, invH);
        FrictionRows(&p, block);
        if (block->rolls)
        {
            RollingRow(&p, block);
        }
    }
    ScatterPair(world, block, &p);
}

// The dummy body of an empty lane has no locks, and no row for them.
static uint8_t LocksOf(const m2World* world, int32_t body)
{
    return body < world->bodies.bodyCapacity ? world->bodies.motionLocks[body] : 0;
}

void m2PutLocks(const m2World* world, m2ContactBlock* block, int32_t lane)
{
    uint8_t a = LocksOf(world, block->bodyA[lane]);
    uint8_t b = LocksOf(world, block->bodyB[lane]);
    block->freeAX[lane] = (a & M2_LOCK_LINEAR_X) != 0 ? 0.0f : 1.0f;
    block->freeAY[lane] = (a & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : 1.0f;
    block->freeBX[lane] = (b & M2_LOCK_LINEAR_X) != 0 ? 0.0f : 1.0f;
    block->freeBY[lane] = (b & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : 1.0f;
}

void m2PackContactLane(const m2World* world, m2ContactBlock* block, int32_t lane,
                       const m2ContactConstraint* c)
{
    block->bodyA[lane] = c->bodyA;
    block->bodyB[lane] = c->bodyB;
    block->writeA[lane] = world->bodies.types[c->bodyA] == (uint8_t)m2_dynamicBody ? 1 : 0;
    block->writeB[lane] = world->bodies.types[c->bodyB] == (uint8_t)m2_dynamicBody ? 1 : 0;
    block->pairIndex[lane] = c->pairIndex;
    block->invMassA[lane] = c->invMassA;
    block->invIA[lane] = c->invIA;
    block->invMassB[lane] = c->invMassB;
    block->invIB[lane] = c->invIB;
    m2PutLocks(world, block, lane);
    block->normalX[lane] = c->normal.x;
    block->normalY[lane] = c->normal.y;
    block->friction[lane] = c->friction;
    block->restitution[lane] = c->restitution;
    block->beltSpeed[lane] = c->beltSpeed;
    block->rollingResistance[lane] = c->rollingResistance;
    block->rollingMass[lane] = c->rollingMass;
    block->rollingImpulse[lane] = c->rollingImpulse;
    block->radiusA[lane] = c->radiusA;
    block->radiusB[lane] = c->radiusB;
    block->pushRate[lane] = c->pushRate;
    block->massScale[lane] = c->massScale;
    block->impulseScale[lane] = c->impulseScale;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m2ContactPoint* cp = &c->points[k];
        m2LanePoint* point = &block->points[k];
        point->armAX[lane] = cp->armA.x;
        point->armAY[lane] = cp->armA.y;
        point->armBX[lane] = cp->armB.x;
        point->armBY[lane] = cp->armB.y;
        point->gap[lane] = cp->gap;
        point->approach[lane] = cp->approach;
        point->normalMass[lane] = cp->normalMass;
        point->normalPull[lane] = cp->normalPull;
        point->tangentMass[lane] = cp->tangentMass;
        point->normalImpulse[lane] = cp->normalImpulse;
        point->tangentImpulse[lane] = cp->tangentImpulse;
    }
}

void m2PadContactLane(const m2World* world, m2ContactBlock* block, int32_t lane, int32_t dummyBody)
{
    m2ContactConstraint inert = {0};
    inert.pairIndex = -1;
    inert.bodyA = dummyBody;
    inert.bodyB = dummyBody;
    inert.normal = (m2Vec2){0.0f, 1.0f};
    inert.pointCount = 2;
    inert.points[0].gap = 1.0f; // separated: the row never acts
    inert.points[1].gap = 1.0f;
    m2PackContactLane(world, block, lane, &inert);
}

void m2MarkContactBlock(m2ContactBlock* block)
{
    float restitution = 0.0f;
    float resistance = 0.0f;
    float radius = 0.0f;
    float free = 1.0f;
    for (int32_t lane = 0; lane < M2_LANES; ++lane)
    {
        restitution = m2MaxF(restitution, block->restitution[lane]);
        resistance = m2MaxF(resistance, block->rollingResistance[lane]);
        radius = m2MaxF(radius, m2MaxF(block->radiusA[lane], block->radiusB[lane]));
        free = m2MinF(free, m2MinF(block->freeAX[lane], block->freeAY[lane]));
        free = m2MinF(free, m2MinF(block->freeBX[lane], block->freeBY[lane]));
    }
    block->bounces = restitution > 0.0f;
    block->rolls = resistance > 0.0f;
    block->round = radius > 0.0f;
    block->locks = free < 1.0f;
}

void m2UnpackContactLane(const m2ContactBlock* block, int32_t lane, m2ContactConstraint* c)
{
    c->rollingImpulse = block->rollingImpulse[lane];
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        c->points[k].normalImpulse = block->points[k].normalImpulse[lane];
        c->points[k].tangentImpulse = block->points[k].tangentImpulse[lane];
    }
}

void m2ReadContactLane(const m2ContactBlock* block, int32_t lane, m2ContactConstraint* c)
{
    c->normal = (m2Vec2){block->normalX[lane], block->normalY[lane]};
    c->friction = block->friction[lane];
    c->restitution = block->restitution[lane];
    c->beltSpeed = block->beltSpeed[lane];
    c->rollingResistance = block->rollingResistance[lane];
    c->rollingMass = block->rollingMass[lane];
    c->rollingImpulse = block->rollingImpulse[lane];
    c->radiusA = block->radiusA[lane];
    c->radiusB = block->radiusB[lane];
    c->pushRate = block->pushRate[lane];
    c->massScale = block->massScale[lane];
    c->impulseScale = block->impulseScale[lane];
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m2LanePoint* point = &block->points[k];
        m2ContactPoint* cp = &c->points[k];
        cp->armA = (m2Vec2){point->armAX[lane], point->armAY[lane]};
        cp->armB = (m2Vec2){point->armBX[lane], point->armBY[lane]};
        cp->gap = point->gap[lane];
        cp->approach = point->approach[lane];
        cp->normalMass = point->normalMass[lane];
        cp->normalPull = point->normalPull[lane];
        cp->tangentMass = point->tangentMass[lane];
        cp->normalImpulse = point->normalImpulse[lane];
        cp->tangentImpulse = point->tangentImpulse[lane];
    }
}
