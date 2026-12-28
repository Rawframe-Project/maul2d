// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "crossing.h"

#include "contact.h"
#include "distance.h"
#include "geometry.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"

#include <math.h>
#include <string.h>

// Whether a body is a bullet that meets the bodies that move here. One on a
// joint is not: going with them, or waiting, would tear it off, so that its
// substeps sweep it against them instead (ccd.c).
M2_NODISCARD static bool MeetsMovers(const m2World* world, int32_t body)
{
    return world->bodies.bullets[body] != 0 &&
           world->bodies.types[body] == (uint8_t)m2_dynamicBody && !m2JointsHold(world, body);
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
        if (MeetsMovers(world, i) && (!onlyMet || world->solver.impacts[i].shape >= 0))
        {
            m2BodySweep way = m2StepSweep(world, i);
            area = Around(area, WayBox(&way, m2BodySize(world, i).reach));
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
        float reach = m2BodySize(world, i).reach;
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
            if (m2Aabb_Overlaps(box, area))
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

// How far the two shapes of a contact near each other over the step along
// its normal, past the gap they began with: the most over its points.
static float ContactInto(const m2World* world, const m2Meeting* m, int32_t bulletShape,
                         int32_t shape, int32_t pair)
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

// The least separation of a contact's points.
static float DeepestPoint(const m2Manifold* manifold)
{
    float least = manifold->points[0].separation;
    return manifold->pointCount == 2 ? m2MinF(least, manifold->points[1].separation) : least;
}

// The part of the step at which one of the bullet's shapes meets a shape, if
// no later than latest, else 1. One that began the step with a contact with
// it slides along it, unless it ends deeper in it than the target. Two that
// lie deep in each other go their ways, as the contact pushes them apart:
// held where they are, they would never come out.
static float MeetsAt(const m2World* world, const m2Meeting* m, int32_t bulletShape, int32_t shape,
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
    if (!m2PassesChain(ga, m2SweepPose(&m->targetWay, 0.0f), way->center0,
                       world->bodies.transforms[m->target], end))
    {
        return 1.0f;
    }
    int32_t pair = m2TouchingPair(world, bulletShape, shape);
    if (pair >= 0)
    {
        // Deeper than its half width a shape is past its middle, and the
        // contact may push it out on the other side. A chain segment has no
        // width: there it is the bullet's middle.
        float width = thinner > 0.0f ? thinner : world->shapes.sweepSizes[bulletShape].thinnest;
        return DeepestPoint(&world->contacts.manifolds[pair]) > -width &&
                       ContactInto(world, m, bulletShape, shape, pair) > M2_TOI_TARGET
                   ? 0.0f
                   : 1.0f;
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
        t = m2NextPlace(t, apart.gap, turns - dx * apart.normal.x - dy * apart.normal.y);
        if (t > latest || t >= 1.0f)
        {
            return 1.0f;
        }
    }
    return 1.0f;
}

static m2BulletImpact NoImpact(void)
{
    m2BulletImpact none;
    memset(&none, 0, sizeof(none));
    none.t = 1.0f;
    none.shape = -1;
    return none;
}

// Which of two shapes that a bullet meets at the same time it goes on with:
// that of a body that can wait before one of a body that goes on, which then
// is a contact that holds both, and else the lower slot. Whatever the order
// they are looked at.
M2_NODISCARD static bool GoesFirst(const m2World* world, int32_t shape, int32_t other)
{
    bool goesOn = m2GoesOn(world, world->shapes.shapeBody[shape]);
    bool otherGoesOn = m2GoesOn(world, world->shapes.shapeBody[other]);
    return goesOn == otherGoesOn ? shape < other : otherGoesOn;
}

static m2BulletImpact FirstMeeting(const m2World* world, int32_t bullet, m2Aabb box,
                                   m2Crossers crossers)
{
    m2BulletImpact hit = NoImpact();
    m2Meeting m;
    m.bullet = bullet;
    m.bulletWay = m2StepSweep(world, bullet);
    for (int32_t k = m2FirstCrosser(world, crossers.count, box.lowerBound.x - crossers.widest);
         k < crossers.count && world->solver.crossers[k].left <= box.upperBound.x; ++k)
    {
        int32_t shape = world->solver.crossers[k].shape;
        if (!m2Aabb_Overlaps(box, world->broadphase.reachBoxes[shape]))
        {
            continue;
        }
        m.target = world->shapes.shapeBody[shape];
        m.targetWay = m2StepSweep(world, m.target);
        for (int32_t bs = world->bodies.bodyShapeHead[bullet]; bs != -1;
             bs = world->shapes.shapeNext[bs])
        {
            if (!m2MayStop(world, bullet, bs, shape))
            {
                continue;
            }
            float t = MeetsAt(world, &m, bs, shape, hit.t);
            if (t < hit.t || (t == hit.t && t < 1.0f && GoesFirst(world, shape, hit.shape)))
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
        if (!MeetsMovers(world, i))
        {
            // How far along its way it gets: all of it so far.
            world->solver.impacts[i] = NoImpact();
            continue;
        }
        m2BodySweep way = m2StepSweep(world, i);
        world->solver.impacts[i] =
            FirstMeeting(world, i, WayBox(&way, m2BodySize(world, i).reach), crossers);
    }
}

// How far any bullet that met something can be taken from there at most;
// negative when none did.
static double LongestCarry(m2World* world, int32_t movingCount)
{
    double longest = -1.0;
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (!MeetsMovers(world, i) || world->solver.impacts[i].shape < 0)
        {
            continue;
        }
        int32_t target = world->shapes.shapeBody[world->solver.impacts[i].shape];
        m2BodySweep way = m2StepSweep(world, target);
        float arm = m2BodySize(world, target).reach + 2.0f * m2BodySize(world, i).reach;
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
            if (!MeetsMovers(world, i) || impacts[i].shape < 0)
            {
                continue;
            }
            int32_t target = world->shapes.shapeBody[impacts[i].shape];
            if (pass == 1)
            {
                (void)m2PlaceBullet(world, i, true, movers, &impacts[i].end);
            }
            else if (!m2GoesOn(world, target))
            {
                m2Transform unused;
                impacts[target].t =
                    m2MinF(impacts[target].t, m2PlaceBullet(world, i, false, movers, &unused));
            }
        }
    }
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (MeetsMovers(world, i))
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
