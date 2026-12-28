// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "carry.h"

#include "contact.h"
#include "geometry.h"
#include "joint_edges.h"
#include "kept_contact.h"
#include "math_functions.h"
#include "pair_search.h"
#include "rotation.h"
#include "solver_base.h"

#include <math.h>
#include <string.h>

// How much deeper than it began the step a bullet may be taken into what it
// lies on. From some half a millimeter on, a body a thousand times as heavy
// presses it into a floor for good; none would let rounding stop a bullet
// that slides.
#define M2_CARRIED_DEPTH 0.0001f

// The thinnest width of a body's shapes, and how far any of them lies from
// its center at most. Measures the shapes the first time.
m2SweepSize m2BodySize(m2World* world, int32_t body)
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

// The place up to which two shapes that near each other by `closing` along
// their gap in a whole way are surely apart: a line between them, square to
// the gap, keeps them so until then. Past every way when they do not near.
float m2NextPlace(float t, float gap, float closing)
{
    return closing > 0.0f ? t + (gap - 0.5f * M2_TOI_TARGET) / closing : 2.0f;
}

// Whether a chain segment that goes from one pose to another can stop a
// center that goes from one place to another: it is one-sided, so only when
// the center comes from its solid side to more than the target behind it.
// Any other shape can.
bool m2PassesChain(const m2ShapeGeometry* g, m2Transform before, m2Pos2 from, m2Transform after,
                   m2Pos2 to)
{
    return g->type != m2_chainSegmentShape ||
           (m2ChainSide(g, before, from) >= 0.0f && m2ChainSide(g, after, to) < -M2_TOI_TARGET);
}

// Whether a body that a bullet comes near, or stands against, could stop it
// with a shape: the two could pair, and no joint keeps the bodies apart.
bool m2MayStop(const m2World* world, int32_t bullet, int32_t bulletShape, int32_t shape)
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
int32_t m2FirstCrosser(const m2World* world, int32_t count, double x)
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

// A shape that lets the bullet no further in: one it had a contact with in the
// step, or one it met.
typedef struct Support
{
    int32_t shape; // -1 without one
    m2Vec2 into;   // the direction into it
    float room;    // how far in the bullet may still go from the impact on
    float in;      // how far a move goes in
} Support;

// The way a bullet goes on from its impact: along with the body it met, or on
// its own. Every such way is asked about by GoOn and by nothing else.
typedef struct Carry
{
    m2Meeting m;
    float from;
    m2Pos2 center; // the bullet's at the impact
    m2Rot q;
    m2Vec2 arm;   // from the body's center to it
    bool turns;   // whether the bullet turns with the body
    bool settled; // whether each target has its place on its way
    Support met;  // the shape it met, for one that goes its own way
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
    c.met = (Support){-1, {0.0f, 0.0f}, 0.0f, 0.0f};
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
// room as it goes, and takes it as it comes, down to less than none if it is
// the heavier one.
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
    bool pushes = world->bodies.invMass[body] < world->bodies.invMass[c->m.bullet];
    s.room = m2MaxF(M2_CARRIED_DEPTH + room - came, pushes ? m2MinF(rest, 0.0f) : 0.0f);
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
    if (c->met.shape >= 0)
    {
        Support met = c->met;
        met.in = move.x * met.into.x + move.y * met.into.y;
        deepest = Worse(deepest, met);
    }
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

// What the bullet may find in its way: a body at a pose, or on its own way as
// far as its place.
typedef struct Obstacle
{
    m2Transform xf; // where it ends the step
    bool moves;
    m2BodySweep way;
    float place;
} Obstacle;

static m2Transform ObstaclePose(const Obstacle* o, float t)
{
    return o->moves ? m2SweepPose(&o->way, m2MinF(t, o->place)) : o->xf;
}

// How far toward goal the bullet gets with the body before one of its shapes
// meets a shape of an obstacle. `turns` bounds what turning adds to the speed
// of its surface over the carrier's whole way.
static float ObstacleAt(const m2World* world, const Carry* c, int32_t bulletShape, int32_t shape,
                        const Obstacle* o, float turns, float goal)
{
    const m2ShapeGeometry* g = &world->shapes.shapeGeometry[shape];
    m2DistanceProxy a = m2GeometryProxy(g);
    m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[bulletShape]);
    float x = o->moves ? (float)o->way.moveX : 0.0f;
    float y = o->moves ? (float)o->way.moveY : 0.0f;
    turns += o->moves ? m2AbsF(o->way.turn) * m2CoreReach(g, o->way.localCenter) : 0.0f;
    float t = c->from;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS && t < goal; ++iter)
    {
        m2Apart apart = m2ApartAtPoses(&a, ObstaclePose(o, t), &b, CarriedPose(world, c, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return t;
        }
        // It may stop on its way, so what it adds is never less than nothing.
        float comes = m2MaxF(x * apart.normal.x + y * apart.normal.y, 0.0f);
        t = m2NextPlace(t, apart.gap, turns + comes + CarriedToward(world, c, apart.normal));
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

// How far toward its goal the bullet gets before a shape of an obstacle. One
// that it has a contact with is a support and not asked here.
static float StopBefore(const m2World* world, const Carry* c, const CarryWay* w, int32_t shape,
                        const Obstacle* o)
{
    float stop = w->goal;
    if (!m2PassesChain(&world->shapes.shapeGeometry[shape], ObstaclePose(o, c->from), c->center,
                       o->xf, w->last))
    {
        return stop;
    }
    for (int32_t bs = world->bodies.bodyShapeHead[c->m.bullet]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (m2MayStop(world, c->m.bullet, bs, shape) && m2TouchingPair(world, bs, shape) < 0)
        {
            stop = m2MinF(stop, ObstacleAt(world, c, bs, shape, o, w->turns, w->goal));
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
                Obstacle o;
                memset(&o, 0, sizeof(o));
                o.xf = world->bodies.transforms[other];
                stop = m2MinF(stop, StopBefore(world, c, w, shape, &o));
            }
        }
    }
    return stop;
}

// How far toward its goal the bullet gets before the other bodies that move,
// each on its way over the same part of the step, and where it ends the step.
// One that the impact lies in does not count: its contact comes in the next
// step.
static float MoverStop(const m2World* world, const Carry* c, const CarryWay* w, m2Crossers movers)
{
    float stop = w->goal;
    for (int32_t k = m2FirstCrosser(world, movers.count, w->box.lowerBound.x - movers.widest);
         k < movers.count && world->solver.crossers[k].left <= w->box.upperBound.x; ++k)
    {
        int32_t shape = world->solver.crossers[k].shape;
        int32_t other = world->shapes.shapeBody[shape];
        if (other == c->m.target || !m2Aabb_Overlaps(w->box, world->broadphase.reachBoxes[shape]))
        {
            continue;
        }
        Obstacle o;
        o.moves = true;
        o.xf = EndPose(world, c, other);
        o.way = m2StepSweep(world, other);
        o.place = c->settled ? world->solver.impacts[other].t : 1.0f;
        float meets = StopBefore(world, c, w, shape, &o);
        o.moves = false;
        float ends = StopBefore(world, c, w, shape, &o);
        stop = meets > c->from ? m2MinF(stop, meets) : stop;
        stop = ends > c->from ? m2MinF(stop, ends) : stop;
    }
    return stop;
}

// The share of the rest of its way that a dynamic body goes on with the
// bullet it met.
static float ShareOfWay(const m2World* world, const m2Meeting* m)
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
bool m2GoesOn(const m2World* world, int32_t body)
{
    return world->bodies.types[body] != (uint8_t)m2_dynamicBody || Jointed(world, body);
}

// The share of the rest of its way that the bullet goes with a body that goes
// on: all or nothing.
static float ShareOfCarried(const m2World* world, const m2Meeting* m)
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

// How far along its way the bullet gets: toward goal, and no further than
// what holds it lets it, all of it: its locks (CarriedMove), the shapes it
// touches or met, and what lies in the way. One that slides goes on along a
// shape that holds it, any other stops there.
static float GoOn(const m2World* world, Carry* c, float goal, bool slides, float reach,
                  m2Crossers movers)
{
    bool touches;
    Support s = DeepestSupport(world, c, CarriedMove(world, c, goal), reach, &touches);
    c->turns = c->turns && !touches;
    if (s.shape >= 0 && !slides)
    {
        goal = s.room > 0.0f ? c->from + (goal - c->from) * (s.room / s.in) : c->from;
    }
    if (s.shape >= 0 && (slides || s.room < 0.0f))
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

// How far the bullet at a pose is from the shape it met, where that shape's
// body is at another, and the way from it to the bullet.
static m2Apart ApartFrom(const m2World* world, int32_t bullet, m2Transform xf, int32_t shape,
                         m2Transform other)
{
    m2DistanceProxy a = m2GeometryProxy(&world->shapes.shapeGeometry[shape]);
    m2Apart least = {1.0e30f, {0.0f, 0.0f}};
    for (int32_t bs = world->bodies.bodyShapeHead[bullet]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (m2MayStop(world, bullet, bs, shape))
        {
            m2DistanceProxy b = m2GeometryProxy(&world->shapes.shapeGeometry[bs]);
            m2Apart apart = m2ApartAtPoses(&a, other, &b, xf);
            least = apart.gap < least.gap ? apart : least;
        }
    }
    return least;
}

// The way of a bullet on its own from its impact on, as the step took it.
static Carry OwnWay(const Carry* c)
{
    Carry own = *c;
    own.m.targetWay = c->m.bulletWay;
    own.arm = (m2Vec2){0.0f, 0.0f};
    return own;
}

// The shape a bullet met, as one that holds it: no further into it than its
// body goes on out of the way.
static Support MetShape(const m2World* world, const Carry* c, int32_t shape, bool goesOn)
{
    m2Vec2 n = ApartFrom(world, c->m.bullet, CarriedPose(world, c, c->from), shape,
                         m2SweepPose(&c->m.targetWay, c->from))
                   .normal;
    Support met = {shape, {-n.x, -n.y}, 0.0f, 0.0f};
    if (goesOn)
    {
        float gives =
            (float)c->m.targetWay.moveX * met.into.x + (float)c->m.targetWay.moveY * met.into.y;
        met.room = m2MaxF((1.0f - c->from) * gives, 0.0f);
    }
    return met;
}

// How far along its way, from a place on, a body gets before the shape that
// met the bullet meets it again where the bullet ends the step.
static float ComesTo(const m2World* world, int32_t bullet, m2Transform xf, int32_t shape,
                     const m2BodySweep* way, float from)
{
    float turns =
        m2AbsF(way->turn) * m2CoreReach(&world->shapes.shapeGeometry[shape], way->localCenter);
    float t = from;
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS && t < 1.0f; ++iter)
    {
        m2Apart apart = ApartFrom(world, bullet, xf, shape, m2SweepPose(way, t));
        if (apart.gap < M2_TOI_TARGET)
        {
            return t;
        }
        t = m2NextPlace(t, apart.gap,
                        turns + (float)way->moveX * apart.normal.x +
                            (float)way->moveY * apart.normal.y);
    }
    return m2MinF(t, 1.0f);
}

// Where a bullet and the body it met get, the bullet to *xf.
float m2PlaceBullet(m2World* world, int32_t bullet, bool settled, m2Crossers movers,
                    m2Transform* xf)
{
    const m2BulletImpact* impacts = world->solver.impacts;
    int32_t shape = impacts[bullet].shape;
    float reach = m2BodySize(world, bullet).reach;
    Carry c = StartCarry(world, bullet, impacts[bullet], settled);
    Carry own = OwnWay(&c);
    bool goesOn = m2GoesOn(world, c.m.target);
    if (Jointed(world, bullet))
    {
        // Going with the body would tear it off its joint, and so would
        // waiting: it goes its own way but for what goes into the body, and
        // a body that waits comes up to it.
        own.met = MetShape(world, &c, shape, goesOn);
        *xf = CarriedPose(world, &own, GoOn(world, &own, 1.0f, true, reach, movers));
        return goesOn ? 1.0f : ComesTo(world, bullet, *xf, shape, &c.m.targetWay, c.from);
    }
    float share = goesOn ? ShareOfCarried(world, &c.m) : ShareOfWay(world, &c.m);
    float goal = settled && !goesOn ? m2MaxF(impacts[c.m.target].t, c.from)
                                    : c.from + (1.0f - c.from) * share;
    float gets = GoOn(world, &c, goal, goesOn, reach, movers);
    *xf = CarriedPose(world, &c, gets);
    if (goesOn)
    {
        // Held, it can slip out of the way of a body that goes on. Its own
        // way is better then, if that ends in the body.
        m2Transform end = m2SweepPose(&c.m.targetWay, 1.0f);
        m2Transform stays = CarriedPose(world, &own, GoOn(world, &own, 1.0f, true, reach, movers));
        if (ApartFrom(world, bullet, *xf, shape, end).gap >= M2_TOI_TARGET &&
            ApartFrom(world, bullet, stays, shape, end).gap < M2_TOI_TARGET)
        {
            *xf = stays;
        }
    }
    return gets;
}
