// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "crossing.h"

#include "contact.h"
#include "distance.h"
#include "geometry.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "pair_search.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"

#include <math.h>
#include <string.h>

// How much deeper than it began the step a bullet may be taken into what it
// lies on. From some half a millimeter on, a body a thousand times as heavy
// presses it into a floor for good; none would let rounding stop a bullet
// that slides.
#define M2_CARRIED_DEPTH 0.0001f

M2_NODISCARD static bool IsBullet(const m2World* world, int32_t body)
{
    return world->bodies.bullets[body] != 0 && world->bodies.types[body] == (uint8_t)m2_dynamicBody;
}

static double Lower(double a, double b)
{
    return a < b ? a : b;
}

static double Higher(double a, double b)
{
    return a > b ? a : b;
}

static m2Aabb Around(m2Aabb a, m2Aabb b)
{
    return (m2Aabb){
        {Lower(a.lowerBound.x, b.lowerBound.x), Lower(a.lowerBound.y, b.lowerBound.y)},
        {Higher(a.upperBound.x, b.upperBound.x), Higher(a.upperBound.y, b.upperBound.y)}};
}

static m2Aabb Grown(m2Aabb box, double by)
{
    return (m2Aabb){{box.lowerBound.x - by, box.lowerBound.y - by},
                    {box.upperBound.x + by, box.upperBound.y + by}};
}

M2_NODISCARD static bool Overlap(m2Aabb a, m2Aabb b)
{
    return a.lowerBound.x <= b.upperBound.x && a.upperBound.x >= b.lowerBound.x &&
           a.lowerBound.y <= b.upperBound.y && a.upperBound.y >= b.lowerBound.y;
}

// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most. Measures the shapes the first time.
static m2SweepSize BodySize(m2World* world, int32_t body)
{
    m2SweepSize all = {1.0e30f, 0.0f};
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        m2SweepSize* size = &world->shapes.sweepSizes[s];
        if (size->reach == 0.0f)
        {
            *size = m2MeasureSweepSize(&world->shapes.shapeGeometry[s]);
        }
        all.thinnest = m2MinF(all.thinnest, size->thinnest);
        all.reach = m2MaxF(all.reach, size->reach);
    }
    m2Vec2 lc = world->bodies.localCenters[body];
    all.reach += m2AbsF(lc.x) + m2AbsF(lc.y);
    return all;
}

// A box around all that a body with a reach passes on its way.
static m2Aabb WayBox(const m2BodySweep* way, float reach)
{
    m2Pos2 end = {way->center0.x + way->moveX, way->center0.y + way->moveY};
    m2Aabb box = {{Lower(way->center0.x, end.x), Lower(way->center0.y, end.y)},
                  {Higher(way->center0.x, end.x), Higher(way->center0.y, end.y)}};
    return Grown(box, (double)(reach + M2_SPECULATIVE_DISTANCE));
}

// Whether a body's way can come near a box, by bounds alone. Its center lies
// within its reach from its origin, now and as the step began.
M2_NODISCARD static bool ComesNear(const m2World* world, int32_t body, float reach, m2Aabb box)
{
    m2Pos2 p = world->bodies.transforms[body].p;
    m2Vec2 move = world->solver.bodyStates[body].dp;
    double r = (double)(3.0f * reach + m2AbsF(move.x) + m2AbsF(move.y) + M2_SPECULATIVE_DISTANCE);
    return p.x + r >= box.lowerBound.x && p.x - r <= box.upperBound.x &&
           p.y + r >= box.lowerBound.y && p.y - r <= box.upperBound.y;
}

// The order of the list: by the left edge, then by the shape.
M2_NODISCARD static bool ComesBefore(m2Crosser a, m2Crosser b)
{
    return a.left < b.left || (a.left == b.left && a.shape < b.shape);
}

static void SiftDown(m2Crosser* heap, int32_t size, int32_t i)
{
    m2Crosser moved = heap[i];
    for (int32_t child = 2 * i + 1; child < size; child = 2 * i + 1)
    {
        if (child + 1 < size && ComesBefore(heap[child], heap[child + 1]))
        {
            child += 1;
        }
        if (!ComesBefore(moved, heap[child]))
        {
            break;
        }
        heap[i] = heap[child];
        i = child;
    }
    heap[i] = moved;
}

// Sorts the list in place: the library's sort may allocate, a step may not.
static void SortCrossers(m2Crosser* list, int32_t count)
{
    for (int32_t i = count / 2 - 1; i >= 0; --i)
    {
        SiftDown(list, count, i);
    }
    for (int32_t last = count - 1; last > 0; --last)
    {
        m2Crosser most = list[0];
        list[0] = list[last];
        list[last] = most;
        SiftDown(list, last, 0);
    }
}

// A box around the ways of all bullets, or of those that met something, grown
// by a length; empty without one.
static m2Aabb BulletArea(m2World* world, int32_t movingCount, bool onlyMet, double by)
{
    double inf = (double)INFINITY;
    m2Aabb area = {{inf, inf}, {-inf, -inf}};
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (IsBullet(world, i) && (!onlyMet || world->solver.impacts[i].shape >= 0))
        {
            m2BodySweep way = m2StepSweep(world, i);
            area = Around(area, WayBox(&way, BodySize(world, i).reach));
        }
    }
    return Grown(area, by);
}

// Lists the moving shapes whose ways come near a box.
static m2Crossers ListCrossers(m2World* world, int32_t movingCount, m2Aabb area)
{
    m2Crossers crossers = {0, 0.0};
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (world->bodies.bullets[i] != 0 || m2BodyStands(world, i))
        {
            continue;
        }
        float reach = BodySize(world, i).reach;
        if (!ComesNear(world, i, reach, area))
        {
            continue;
        }
        m2BodySweep way = m2StepSweep(world, i);
        m2Transform start = m2SweepPose(&way, 0.0f);
        double bulge = (double)(m2AbsF(way.turn) * reach + M2_SPECULATIVE_DISTANCE);
        for (int32_t s = world->bodies.bodyShapeHead[i]; s != -1; s = world->shapes.shapeNext[s])
        {
            if (world->shapes.shapeSensor[s] != 0)
            {
                continue;
            }
            const m2ShapeGeometry* g = &world->shapes.shapeGeometry[s];
            m2Aabb box = Grown(Around(m2ComputeShapeAabb(g, start),
                                      m2ComputeShapeAabb(g, world->bodies.transforms[i])),
                               bulge);
            if (Overlap(box, area))
            {
                world->broadphase.reachBoxes[s] = box;
                world->solver.crossers[crossers.count] = (m2Crosser){box.lowerBound.x, s, 0};
                crossers.count += 1;
                crossers.widest = Higher(crossers.widest, box.upperBound.x - box.lowerBound.x);
            }
        }
    }
    SortCrossers(world->solver.crossers, crossers.count);
    return crossers;
}

m2Crossers m2FindCrossers(m2World* world, int32_t movingCount)
{
    return ListCrossers(world, movingCount, BulletArea(world, movingCount, false, 0.0));
}

// A bullet and what it meets.
typedef struct Meeting
{
    int32_t bullet; // bodies
    int32_t target;
    m2BodySweep bulletWay;
    m2BodySweep targetWay;
} Meeting;

// How far the two shapes of a contact near each other over the step along
// its normal, past the gap they began with: the most over its points.
static float ContactInto(const m2World* world, const Meeting* m, int32_t bulletShape, int32_t shape,
                         int32_t pair)
{
    const m2Manifold* manifold = &world->contacts.manifolds[pair];
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    bool first = bulletShape < shape;
    const m2BodySweep* a = first ? &m->bulletWay : &m->targetWay;
    const m2BodySweep* b = first ? &m->targetWay : &m->bulletWay;
    m2Vec2 n = m2RotateVec2(m2IsKept(kept) ? kept->rotationA : a->q0, manifold->normal);
    m2Rot endA = m2SweepPose(a, 1.0f).q;
    m2Rot endB = m2SweepPose(b, 1.0f).q;
    float into = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m2ManifoldPoint* p = &manifold->points[k];
        m2Vec2 armA = {p->anchorA.x - a->localCenter.x, p->anchorA.y - a->localCenter.y};
        m2Vec2 armB = {p->anchorB.x - b->localCenter.x, p->anchorB.y - b->localCenter.y};
        m2Vec2 a0 = m2RotateVec2(a->q0, armA);
        m2Vec2 a1 = m2RotateVec2(endA, armA);
        m2Vec2 b0 = m2RotateVec2(b->q0, armB);
        m2Vec2 b1 = m2RotateVec2(endB, armB);
        float dx = (float)(a->moveX - b->moveX) + (a1.x - a0.x) - (b1.x - b0.x);
        float dy = (float)(a->moveY - b->moveY) + (a1.y - a0.y) - (b1.y - b0.y);
        float along = dx * n.x + dy * n.y - m2MaxF(p->separation, 0.0f);
        into = k == 0 ? along : m2MaxF(into, along);
    }
    return into;
}

// The place up to which two shapes that near each other by `closing` along
// their gap in a whole way are surely apart: a line between them, square to
// the gap, keeps them so until then. Past every way when they do not near.
static float NextPlace(float t, float gap, float closing)
{
    return closing > 0.0f ? t + (gap - 0.5f * M2_TOI_TARGET) / closing : 2.0f;
}

// Whether a chain segment that goes from one pose to another can stop a
// center that goes from one place to another: it is one-sided, so only when
// the center comes from its solid side to more than the target behind it.
// Any other shape can.
M2_NODISCARD static bool PassesChain(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from,
                                     m2Transform after, m2Pos2 to)
{
    return g->type != m2_chainSegmentShape ||
           (m2ChainSide(g, before, from) >= 0.0f && m2ChainSide(g, after, to) < -M2_TOI_TARGET);
}

// The part of the step at which one of the bullet's shapes meets a shape, if
// no later than latest, else 1. One that began the step with a contact with
// it slides along it, unless it ends deeper in it than the target.
static float MeetsAt(const m2World* world, const Meeting* m, int32_t bulletShape, int32_t shape,
                     float latest)
{
    const m2ShapeGeometry* ga = &world->shapes.shapeGeometry[shape];
    const m2ShapeGeometry* gb = &world->shapes.shapeGeometry[bulletShape];
    float dx = (float)(m->bulletWay.moveX - m->targetWay.moveX);
    float dy = (float)(m->bulletWay.moveY - m->targetWay.moveY);
    float turns = m2AbsF(m->targetWay.turn) * m2CoreReach(ga, m->targetWay.localCenter) +
                  m2AbsF(m->bulletWay.turn) * m2CoreReach(gb, m->bulletWay.localCenter);
    float speed = sqrtf(dx * dx + dy * dy) + turns;
    float thinner = m2MinF(world->shapes.sweepSizes[bulletShape].thinnest,
                           world->shapes.sweepSizes[shape].thinnest);
    if (speed < 0.5f * thinner || speed == 0.0f)
    {
        return 1.0f; // the contacts catch it
    }
    const m2BodySweep* way = &m->bulletWay;
    m2Pos2 end = {way->center0.x + way->moveX, way->center0.y + way->moveY};
    if (!PassesChain(ga, m2SweepPose(&m->targetWay, 0.0f), way->center0,
                     world->bodies.transforms[m->target], end))
    {
        return 1.0f;
    }
    int32_t pair = m2TouchingPair(world, bulletShape, shape);
    if (pair >= 0)
    {
        return ContactInto(world, m, bulletShape, shape, pair) > M2_TOI_TARGET ? 0.0f : 1.0f;
    }
    m2DistanceProxy a = m2GeometryProxy(ga);
    m2DistanceProxy b = m2GeometryProxy(gb);
    float t = 0.0f;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS; ++iter)
    {
        m2Apart apart =
            m2ApartAtPoses(&a, m2SweepPose(&m->targetWay, t), &b, m2SweepPose(&m->bulletWay, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return t;
        }
        t = NextPlace(t, apart.gap, turns - dx * apart.normal.x - dy * apart.normal.y);
        if (t > latest || t >= 1.0f)
        {
            return 1.0f;
        }
    }
    return 1.0f;
}

// Whether a body that a bullet comes near, or stands against, could stop it
// with a shape: the two could pair, and no joint keeps the bodies apart.
M2_NODISCARD static bool MayStop(const m2World* world, int32_t bullet, int32_t bulletShape,
                                 int32_t shape)
{
    int32_t other = world->shapes.shapeBody[shape];
    if (other == bullet || world->bodies.bullets[other] != 0 ||
        world->shapes.shapeSensor[shape] != 0 || world->shapes.shapeSensor[bulletShape] != 0)
    {
        return false;
    }
    m2PairSide mine = m2ShapePairSide(world, bulletShape);
    m2PairSide theirs = m2ShapePairSide(world, shape);
    return m2SidesMayPair(&mine, &theirs) && !m2JointsForbidPair(world, bullet, other);
}

// The first place in the list whose box begins no further left than x.
static int32_t FirstFrom(const m2World* world, int32_t count, double x)
{
    int32_t first = 0;
    int32_t last = count;
    while (first < last)
    {
        int32_t mid = first + (last - first) / 2;
        if (world->solver.crossers[mid].left < x)
        {
            first = mid + 1;
        }
        else
        {
            last = mid;
        }
    }
    return first;
}

static m2BulletImpact NoImpact(void)
{
    m2BulletImpact none;
    memset(&none, 0, sizeof(none));
    none.t = 1.0f;
    none.shape = -1;
    return none;
}

static m2BulletImpact FirstMeeting(const m2World* world, int32_t bullet, m2Aabb box,
                                   m2Crossers crossers)
{
    m2BulletImpact hit = NoImpact();
    Meeting m;
    m.bullet = bullet;
    m.bulletWay = m2StepSweep(world, bullet);
    for (int32_t k = FirstFrom(world, crossers.count, box.lowerBound.x - crossers.widest);
         k < crossers.count && world->solver.crossers[k].left <= box.upperBound.x; ++k)
    {
        int32_t shape = world->solver.crossers[k].shape;
        if (!Overlap(box, world->broadphase.reachBoxes[shape]))
        {
            continue;
        }
        m.target = world->shapes.shapeBody[shape];
        m.targetWay = m2StepSweep(world, m.target);
        for (int32_t bs = world->bodies.bodyShapeHead[bullet]; bs != -1;
             bs = world->shapes.shapeNext[bs])
        {
            if (!MayStop(world, bullet, bs, shape))
            {
                continue;
            }
            float t = MeetsAt(world, &m, bs, shape, hit.t);
            // Of two at the same time the lower slot, whatever the order.
            if (t < hit.t || (t == hit.t && t < 1.0f && shape < hit.shape))
            {
                hit.t = t;
                hit.shape = shape;
            }
        }
    }
    return hit;
}

void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers)
{
    for (int32_t place = begin; place < end; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (!IsBullet(world, i))
        {
            // How far along its way it gets: all of it so far.
            world->solver.impacts[i] = NoImpact();
            continue;
        }
        m2BodySweep way = m2StepSweep(world, i);
        world->solver.impacts[i] =
            FirstMeeting(world, i, WayBox(&way, BodySize(world, i).reach), crossers);
    }
}

// How a bullet goes on with the body that it met at `from`.
typedef struct Carry
{
    Meeting m;
    float from;
    m2Pos2 center; // the bullet's at the impact
    m2Rot q;
    m2Vec2 arm;   // from the body's center to it
    bool turns;   // whether the bullet turns with the body
    bool settled; // whether each target has its place on its way
    bool along;   // whether it goes along `into`'s surface, at most `room` in
    m2Vec2 into;
    float room;
} Carry;

static Carry StartCarry(const m2World* world, int32_t bullet, m2BulletImpact hit, bool settled)
{
    Carry c;
    c.m.bullet = bullet;
    c.m.target = world->shapes.shapeBody[hit.shape];
    c.m.bulletWay = m2StepSweep(world, bullet);
    c.m.targetWay = m2StepSweep(world, c.m.target);
    const m2BodySweep* b = &c.m.bulletWay;
    const m2BodySweep* t = &c.m.targetWay;
    double f = (double)hit.t;
    c.from = hit.t;
    c.center = (m2Pos2){b->center0.x + f * b->moveX, b->center0.y + f * b->moveY};
    c.q = m2RotCompose(b->q0, m2RotOfAngle(hit.t * b->turn));
    c.arm = (m2Vec2){(float)(c.center.x - (t->center0.x + f * t->moveX)),
                     (float)(c.center.y - (t->center0.y + f * t->moveY))};
    c.turns = world->bodies.fixedRotations[bullet] == 0;
    c.settled = settled;
    c.along = false;
    c.into = (m2Vec2){0.0f, 0.0f};
    c.room = 0.0f;
    return c;
}

// How far the bullet's center has come from the impact when the body is at a
// place on its way.
static m2Vec2 CarriedMove(const m2World* world, const Carry* c, float place)
{
    float part = place - c->from;
    m2Vec2 turned = m2RotateVec2(m2RotOfAngle(part * c->m.targetWay.turn), c->arm);
    m2Vec2 move = {(float)((double)part * c->m.targetWay.moveX) + (turned.x - c->arm.x),
                   (float)((double)part * c->m.targetWay.moveY) + (turned.y - c->arm.y)};
    uint8_t locks = world->bodies.motionLocks[c->m.bullet];
    move.x = (locks & M2_LOCK_LINEAR_X) != 0 ? 0.0f : move.x;
    move.y = (locks & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : move.y;
    float in = move.x * c->into.x + move.y * c->into.y;
    if (c->along && in > c->room)
    {
        // Out along the free axes alone, as far as takes it back to the room.
        m2Vec2 out = {(locks & M2_LOCK_LINEAR_X) != 0 ? 0.0f : c->into.x,
                      (locks & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : c->into.y};
        float square = out.x * out.x + out.y * out.y;
        if (square > 1.0e-6f)
        {
            move.x -= (in - c->room) / square * out.x;
            move.y -= (in - c->room) / square * out.y;
        }
    }
    return move;
}

static m2Transform CarriedPose(const m2World* world, const Carry* c, float place)
{
    m2Transform xf;
    xf.q =
        c->turns ? m2RotCompose(c->q, m2RotOfAngle((place - c->from) * c->m.targetWay.turn)) : c->q;
    m2Vec2 move = CarriedMove(world, c, place);
    m2Vec2 lc = m2RotateVec2(xf.q, c->m.bulletWay.localCenter);
    xf.p.x = c->center.x + (double)move.x - (double)lc.x;
    xf.p.y = c->center.y + (double)move.y - (double)lc.y;
    return xf;
}

// How far the body's whole way would take the bullet against a normal, its
// turn left out: along a shape that the bullet lies on, the worse of before
// and after it reaches that shape.
static float CarriedToward(const m2World* world, const Carry* c, m2Vec2 normal)
{
    uint8_t locks = world->bodies.motionLocks[c->m.bullet];
    float x = (locks & M2_LOCK_LINEAR_X) != 0 ? 0.0f : (float)c->m.targetWay.moveX;
    float y = (locks & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : (float)c->m.targetWay.moveY;
    float toward = -(x * normal.x + y * normal.y);
    if (!c->along)
    {
        return toward;
    }
    float in = x * c->into.x + y * c->into.y;
    m2Vec2 out = {(locks & M2_LOCK_LINEAR_X) != 0 ? 0.0f : c->into.x,
                  (locks & M2_LOCK_LINEAR_Y) != 0 ? 0.0f : c->into.y};
    float square = out.x * out.x + out.y * out.y;
    float after =
        square > 1.0e-6f ? toward + in / square * (out.x * normal.x + out.y * normal.y) : toward;
    return m2MaxF(toward, after);
}

// Where a body ends the step, as far as this bullet can know: a bullet at its
// impact, and a target at its place once each has one.
static m2Transform EndPose(const m2World* world, const Carry* c, int32_t body)
{
    float t = world->bodies.bullets[body] != 0 || c->settled ? world->solver.impacts[body].t : 1.0f;
    if (m2BodyStands(world, body) || t == 1.0f)
    {
        return world->bodies.transforms[body];
    }
    m2BodySweep way = m2StepSweep(world, body);
    return m2SweepPose(&way, t);
}

// A shape that the bullet had a contact with in the step.
typedef struct Support
{
    int32_t shape; // -1 without one
    m2Vec2 into;   // the direction into it
    float room;    // how far in the bullet may still go from the impact on
    float in;      // how far a move goes in
} Support;

// How far a point of a body that lies at one pose has come toward -normal
// from another pose, that is, out of the body's old surface.
static float Came(m2Transform from, m2Transform to, m2Vec2 anchor, m2Vec2 normal)
{
    m2Vec2 a = m2RotateVec2(from.q, anchor);
    m2Vec2 b = m2RotateVec2(to.q, anchor);
    return ((float)(to.p.x - from.p.x) + b.x - a.x) * normal.x +
           ((float)(to.p.y - from.p.y) + b.y - a.y) * normal.y;
}

// The support that a contact of the bullet's is against a move, from where the
// impact was. One that moves is where it ends the step: it gives the bullet
// room as it goes, and takes it as it comes, down to less than none.
static Support SupportAt(const m2World* world, const Carry* c, int32_t bulletShape, int32_t shape,
                         int32_t pair, m2Vec2 move)
{
    const m2Manifold* manifold = &world->contacts.manifolds[pair];
    const m2KeptContact* kept = &world->contacts.keptContacts[pair];
    bool first = bulletShape < shape;
    int32_t body = world->shapes.shapeBody[shape];
    m2Transform end = EndPose(world, c, body);
    m2Transform start = end;
    m2Transform met = end; // at the impact
    if (!m2BodyStands(world, body))
    {
        m2BodySweep way = m2StepSweep(world, body);
        start = m2SweepPose(&way, 0.0f);
        met = m2SweepPose(&way, c->from);
    }
    m2Vec2 n = m2RotateVec2(m2IsKept(kept) ? kept->rotationA
                            : first        ? c->m.bulletWay.q0
                                           : start.q,
                            manifold->normal);
    Support s;
    s.shape = shape;
    s.into = first ? n : (m2Vec2){-n.x, -n.y};
    float room = 0.0f;
    float rest = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m2ManifoldPoint* p = &manifold->points[k];
        m2Vec2 anchor = first ? p->anchorB : p->anchorA;
        float gives = m2MaxF(p->separation, 0.0f) + Came(start, end, anchor, s.into);
        float after = Came(met, end, anchor, s.into);
        room = k == 0 ? gives : m2MinF(room, gives);
        rest = k == 0 ? after : m2MinF(rest, after);
    }
    m2Pos2 center = c->m.bulletWay.center0;
    float came =
        (float)(c->center.x - center.x) * s.into.x + (float)(c->center.y - center.y) * s.into.y;
    s.room = m2MaxF(M2_CARRIED_DEPTH + room - came, m2MinF(rest, 0.0f));
    s.in = move.x * s.into.x + move.y * s.into.y;
    return s;
}

// Of two supports the one that a move goes too far into by more, the lower
// slot of two alike. One without a shape is none.
static Support Worse(Support a, Support b)
{
    float pastA = a.in - a.room;
    float pastB = b.in - b.room;
    if (pastB <= 0.0f)
    {
        return a;
    }
    return a.shape < 0 || pastB > pastA || (pastB == pastA && b.shape < a.shape) ? b : a;
}

// Of the shapes that the bullet had a contact with in the step, but for its
// target's, the one that a move goes too far into by the most, if any. A
// bullet it touches is one too. *touches says whether there is any contact.
static Support DeepestSupport(const m2World* world, const Carry* c, m2Vec2 move, float reach,
                              bool* touches)
{
    Support deepest = {-1, {0.0f, 0.0f}, 0.0f, 0.0f};
    *touches = false;
    m2Pos2 start = c->m.bulletWay.center0;
    double r = (double)(reach + 2.0f * M2_SPECULATIVE_DISTANCE);
    m2Aabb box = {{start.x - r, start.y - r}, {start.x + r, start.y + r}};
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t], box);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            int32_t other = world->shapes.shapeBody[shape];
            bool holds = other != c->m.bullet && other != c->m.target &&
                         world->shapes.shapeSensor[shape] == 0;
            int32_t bs = holds ? world->bodies.bodyShapeHead[c->m.bullet] : -1;
            for (; bs != -1; bs = world->shapes.shapeNext[bs])
            {
                int32_t pair = m2TouchingPair(world, bs, shape);
                if (pair >= 0 && world->shapes.shapeSensor[bs] == 0)
                {
                    *touches = true;
                    deepest = Worse(deepest, SupportAt(world, c, bs, shape, pair, move));
                }
            }
        }
    }
    return deepest;
}

// How far toward goal the bullet gets with the body before one of its shapes
// meets a shape whose body is at a pose. `turns` bounds what turning adds to
// the speed of its surface over the carrier's whole way.
static float ObstacleAt(const m2World* world, const Carry* c, int32_t bulletShape, int32_t shape,
                        m2Transform xf, float turns, float goal)
{
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[bulletShape]);
    float t = c->from;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS && t < goal; ++iter)
    {
        m2Apart apart = m2ApartAtPoses(&a, xf, &b, CarriedPose(world, c, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return t;
        }
        t = NextPlace(t, apart.gap, turns + CarriedToward(world, c, apart.normal));
    }
    return goal;
}

// The bullet's way with the body, as the shapes near it are asked for it.
typedef struct CarryWay
{
    float goal;
    float turns; // see ObstacleAt
    m2Aabb box;  // around all of it
    m2Pos2 last; // where its center would end
} CarryWay;

static CarryWay WayToGoal(const m2World* world, const Carry* c, float goal, float reach)
{
    const m2BodySweep* way = &c->m.targetWay;
    float turn = m2AbsF(way->turn);
    CarryWay w;
    w.goal = goal;
    w.turns =
        turn * sqrtf(c->arm.x * c->arm.x + c->arm.y * c->arm.y) + (c->turns ? turn * reach : 0.0f);
    m2Vec2 end = CarriedMove(world, c, goal);
    w.last = (m2Pos2){c->center.x + (double)end.x, c->center.y + (double)end.y};
    // A push out of a support that comes can go past the body's own way.
    float whole = sqrtf((float)(way->moveX * way->moveX + way->moveY * way->moveY)) + w.turns;
    float longest = m2MaxF((goal - c->from) * whole, sqrtf(end.x * end.x + end.y * end.y));
    double r = (double)(reach + longest + M2_SPECULATIVE_DISTANCE);
    w.box = (m2Aabb){{c->center.x - r, c->center.y - r}, {c->center.x + r, c->center.y + r}};
    return w;
}

// How far toward its goal the bullet gets before a shape at a pose. One that
// it has a contact with is a support and not asked here.
static float StopBefore(const m2World* world, const Carry* c, const CarryWay* w, int32_t shape,
                        m2Transform xf)
{
    float stop = w->goal;
    if (!PassesChain(&world->shapes.shapeGeometry[shape], xf, c->center, xf, w->last))
    {
        return stop;
    }
    for (int32_t bs = world->bodies.bodyShapeHead[c->m.bullet]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (MayStop(world, c->m.bullet, bs, shape) && m2TouchingPair(world, bs, shape) < 0)
        {
            stop = m2MinF(stop, ObstacleAt(world, c, bs, shape, xf, w->turns, w->goal));
        }
    }
    return stop;
}

// How far toward its goal the bullet gets before what stands.
static float WallStop(const m2World* world, const Carry* c, const CarryWay* w)
{
    float stop = w->goal;
    for (int32_t t = 0; t < M2_TREE_COUNT; ++t)
    {
        m2TreeCursor cursor;
        m2TreeBeginQuery(&cursor, &world->broadphase.trees[t], world->broadphase.treeNodes[t],
                         w->box);
        int32_t shape;
        while (m2TreeNextQuery(&cursor, &shape))
        {
            int32_t other = world->shapes.shapeBody[shape];
            if (m2BodyStands(world, other))
            {
                stop =
                    m2MinF(stop, StopBefore(world, c, w, shape, world->bodies.transforms[other]));
            }
        }
    }
    return stop;
}

// How far toward its goal the bullet gets before the other bodies that move,
// each where it ends the step. One that the impact lies in does not count:
// its contact comes in the next step.
static float MoverStop(const m2World* world, const Carry* c, const CarryWay* w, m2Crossers movers)
{
    float stop = w->goal;
    for (int32_t k = FirstFrom(world, movers.count, w->box.lowerBound.x - movers.widest);
         k < movers.count && world->solver.crossers[k].left <= w->box.upperBound.x; ++k)
    {
        int32_t shape = world->solver.crossers[k].shape;
        int32_t other = world->shapes.shapeBody[shape];
        if (other == c->m.target || !Overlap(w->box, world->broadphase.reachBoxes[shape]))
        {
            continue;
        }
        float t = StopBefore(world, c, w, shape, EndPose(world, c, other));
        stop = t > c->from ? m2MinF(stop, t) : stop;
    }
    return stop;
}

// The share of the rest of its way that a dynamic body goes on with the
// bullet it met.
static float ShareOfWay(const m2World* world, const Meeting* m)
{
    int8_t mine = world->bodies.dominances[m->bullet];
    int8_t theirs = world->bodies.dominances[m->target];
    uint8_t locks = world->bodies.motionLocks[m->bullet];
    if (theirs > mine)
    {
        return 1.0f;
    }
    if (theirs < mine || ((locks & M2_LOCK_LINEAR_X) != 0 && m->targetWay.moveX != 0.0) ||
        ((locks & M2_LOCK_LINEAR_Y) != 0 && m->targetWay.moveY != 0.0))
    {
        return 0.0f;
    }
    float bullet = world->bodies.invMass[m->bullet];
    float both = bullet + world->bodies.invMass[m->target];
    return both > 0.0f ? bullet / both : 1.0f;
}

// Whether a joint holds a body: any but one that only filters.
M2_NODISCARD static bool Jointed(const m2World* world, int32_t body)
{
    for (int32_t e = world->joints.bodyJointHead[body]; e != -1; e = world->joints.jointEdgeNext[e])
    {
        if (world->joints.jointType[e >> 1] != (uint8_t)m2_filterJoint)
        {
            return true;
        }
    }
    return false;
}

// Whether the body goes on whatever the bullet does: a kinematic one, and one
// on a joint, which going back would tear.
M2_NODISCARD static bool GoesOn(const m2World* world, int32_t body)
{
    return world->bodies.types[body] != (uint8_t)m2_dynamicBody || Jointed(world, body);
}

// The share of the rest of its way that the bullet goes with a body that goes
// on: all or nothing.
static float ShareOfCarried(const m2World* world, const Meeting* m)
{
    if (world->bodies.types[m->target] != (uint8_t)m2_dynamicBody)
    {
        return 1.0f;
    }
    int8_t mine = world->bodies.dominances[m->bullet];
    int8_t theirs = world->bodies.dominances[m->target];
    if (theirs != mine)
    {
        return theirs > mine ? 1.0f : 0.0f;
    }
    return world->bodies.invMass[m->target] <= world->bodies.invMass[m->bullet] ? 1.0f : 0.0f;
}

// How far along its way the body gets with the bullet: toward goal, and no
// further than what holds the bullet lets it.
static float CarryTo(const m2World* world, Carry* c, float goal, float reach, m2Crossers movers)
{
    bool goesOn = GoesOn(world, c->m.target);
    bool touches;
    Support s = DeepestSupport(world, c, CarriedMove(world, c, goal), reach, &touches);
    c->turns = c->turns && !touches;
    if (s.shape >= 0 && !goesOn)
    {
        goal = s.room > 0.0f ? c->from + (goal - c->from) * (s.room / s.in) : c->from;
    }
    if (s.shape >= 0 && (goesOn || s.room < 0.0f))
    {
        c->along = true;
        c->into = s.into;
        c->room = s.room;
        // In a corner it goes nowhere. The rest that is left is rounding.
        Support next = DeepestSupport(world, c, CarriedMove(world, c, goal), reach, &touches);
        if (next.in - next.room > M2_CARRIED_DEPTH)
        {
            return c->from;
        }
    }
    CarryWay w = WayToGoal(world, c, goal, reach);
    return m2MinF(WallStop(world, c, &w), MoverStop(world, c, &w, movers));
}

// Where a bullet and the body it met get, the bullet to *xf.
static float Place(m2World* world, int32_t bullet, bool settled, m2Crossers movers, m2Transform* xf)
{
    const m2BulletImpact* impacts = world->solver.impacts;
    Carry c = StartCarry(world, bullet, impacts[bullet], settled);
    float gets = c.from;
    if (!Jointed(world, bullet)) // else going along would tear it
    {
        bool goesOn = GoesOn(world, c.m.target);
        float share = goesOn ? ShareOfCarried(world, &c.m) : ShareOfWay(world, &c.m);
        float goal = settled && !goesOn ? m2MaxF(impacts[c.m.target].t, c.from)
                                        : c.from + (1.0f - c.from) * share;
        gets = CarryTo(world, &c, goal, BodySize(world, bullet).reach, movers);
    }
    *xf = CarriedPose(world, &c, gets);
    return gets;
}

// How far any bullet that met something can be taken from there at most;
// negative when none did.
static double LongestCarry(m2World* world, int32_t movingCount)
{
    double longest = -1.0;
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (!IsBullet(world, i) || world->solver.impacts[i].shape < 0)
        {
            continue;
        }
        int32_t target = world->shapes.shapeBody[world->solver.impacts[i].shape];
        m2BodySweep way = m2StepSweep(world, target);
        float arm = BodySize(world, target).reach + 2.0f * BodySize(world, i).reach;
        double most = Higher(way.moveX, -way.moveX) + Higher(way.moveY, -way.moveY) +
                      (double)(m2AbsF(way.turn) * arm);
        longest = Higher(longest, most);
    }
    return longest;
}

void m2SettleImpacts(m2World* world, int32_t movingCount)
{
    m2BulletImpact* impacts = world->solver.impacts;
    double longest = LongestCarry(world, movingCount);
    if (longest < 0.0)
    {
        return;
    }
    m2Crossers movers =
        ListCrossers(world, movingCount, BulletArea(world, movingCount, true, longest));
    // First what each bullet leaves its target, then the bullets, which are
    // only written once all are placed: one can hold another.
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        for (int32_t place = 0; place < movingCount; ++place)
        {
            int32_t i = world->solver.movingBodies[place];
            if (!IsBullet(world, i) || impacts[i].shape < 0)
            {
                continue;
            }
            int32_t target = world->shapes.shapeBody[impacts[i].shape];
            if (pass == 1)
            {
                (void)Place(world, i, true, movers, &impacts[i].end);
            }
            else if (!GoesOn(world, target))
            {
                m2Transform unused;
                impacts[target].t =
                    m2MinF(impacts[target].t, Place(world, i, false, movers, &unused));
            }
        }
    }
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (IsBullet(world, i))
        {
            if (impacts[i].shape >= 0)
            {
                world->bodies.transforms[i] = impacts[i].end;
            }
        }
        else if (impacts[i].t < 1.0f)
        {
            m2BodySweep way = m2StepSweep(world, i);
            world->bodies.transforms[i] = m2SweepPose(&way, impacts[i].t);
        }
    }
}
