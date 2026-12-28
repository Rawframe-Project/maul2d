// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "crossing.h"

#include "distance.h"
#include "geometry.h"
#include "joint_edges.h"
#include "math_functions.h"
#include "pair_search.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"

#include <math.h>
#include <string.h>

// Lists the moving bullets that no joint holds, whatever touches them.
static int32_t ListBullets(m2World* world, int32_t movingCount)
{
    int32_t count = 0;
    for (int32_t place = 0; place < movingCount; ++place)
    {
        int32_t i = world->solver.movingBodies[place];
        if (world->bodies.bullets[i] != 0 && world->bodies.types[i] == (uint8_t)m2_dynamicBody &&
            !m2JointsHold(world, i))
        {
            world->solver.meetings[count] = (m2BulletMeeting){i, -1, 1.0f};
            count += 1;
        }
    }
    return count;
}

// Marks in solver.flies the bodies without a contact.
static void MarkFreeBodies(m2World* world)
{
    uint8_t* flies = world->solver.flies;
    memset(flies, 1, (size_t)world->bodies.maxBodyIndex);
    for (int32_t pair = 0; pair < world->contacts.pairCount; ++pair)
    {
        uint64_t key = world->contacts.pairKeys[pair];
        int32_t a = (int32_t)(key >> 32);
        int32_t b = (int32_t)(key & 0xFFFFFFFFu);
        if (world->contacts.manifolds[pair].pointCount > 0 && world->shapes.shapeSensor[a] == 0 &&
            world->shapes.shapeSensor[b] == 0)
        {
            flies[world->shapes.shapeBody[a]] = 0;
            flies[world->shapes.shapeBody[b]] = 0;
        }
    }
    for (int32_t i = 0; i < world->particles.particleBodyCount; ++i)
    {
        flies[world->particles.particleBodyBody[i]] = 0;
    }
}

int32_t m2ListFreeBullets(m2World* world, int32_t movingCount)
{
    int32_t bulletCount = ListBullets(world, movingCount);
    if (bulletCount == 0)
    {
        return 0;
    }
    MarkFreeBodies(world);
    int32_t count = 0;
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletMeeting meeting = world->solver.meetings[k];
        if (world->solver.flies[meeting.bullet] != 0)
        {
            world->solver.heldBack[meeting.bullet] = (m2Vec2){0.0f, 0.0f};
            world->solver.meetings[count] = meeting;
            count += 1;
        }
    }
    return count;
}

// The least part of a bullet's mass that a dynamic body has when the bullet
// goes along with it. Below one, so that rounding never decides between equals.
#define LEAST_MASS 0.75f

// Whether a free bullet goes along with a body that it meets.
M2_NODISCARD static bool TakesAlong(const m2World* world, int32_t body, int32_t bullet)
{
    if (world->bodies.types[body] != (uint8_t)m2_dynamicBody)
    {
        return true;
    }
    int8_t mine = world->bodies.dominances[bullet];
    int8_t theirs = world->bodies.dominances[body];
    return theirs > mine || (theirs == mine && LEAST_MASS * world->bodies.invMass[body] <=
                                                   world->bodies.invMass[bullet]);
}

// The way that a bullet would go if nothing stopped it. The place where a sweep
// left it does not tell when it was where.
static m2BodySweep BulletWay(const m2World* world, int32_t bullet)
{
    m2BodySweep way = m2StepSweep(world, bullet);
    way.moveX += (double)world->solver.heldBack[bullet].x;
    way.moveY += (double)world->solver.heldBack[bullet].y;
    return way;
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

// A box around a body's whole way that needs no turn: cheaper than those of its
// shapes, and wider.
static m2Aabb RoughBox(const m2World* world, int32_t body, float reach)
{
    m2Pos2 p = world->bodies.transforms[body].p;
    m2Vec2 move = world->solver.bodyStates[body].dp;
    double r = (double)(3.0f * reach + m2AbsF(move.x) + m2AbsF(move.y) + M2_SPECULATIVE_DISTANCE);
    return (m2Aabb){{p.x - r, p.y - r}, {p.x + r, p.y + r}};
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

// Where the bullets' ways lead: a box around all of them, and which cells of a
// grid over it one of them enters. Far bullets then do not make what lies
// between them near.
#define CELLS 32
typedef struct Area
{
    m2Aabb box;
    double perX; // cells to the meter
    double perY;
    uint32_t rows[CELLS]; // per column, a bit a row
} Area;

// The cell of a place along one axis. It never falls as the place grows, so two
// ranges that overlap share a cell.
static int32_t CellAt(double place, double low, double perMeter)
{
    double cell = (place - low) * perMeter;
    if (!(cell > 0.0))
    {
        return 0;
    }
    return cell < (double)(CELLS - 1) ? (int32_t)cell : CELLS - 1;
}

typedef struct CellRange
{
    int32_t first;
    int32_t last;
    uint32_t rows;
} CellRange;

static CellRange CellsOf(const Area* area, m2Aabb box)
{
    CellRange cells;
    cells.first = CellAt(box.lowerBound.x, area->box.lowerBound.x, area->perX);
    cells.last = CellAt(box.upperBound.x, area->box.lowerBound.x, area->perX);
    int32_t low = CellAt(box.lowerBound.y, area->box.lowerBound.y, area->perY);
    int32_t high = CellAt(box.upperBound.y, area->box.lowerBound.y, area->perY);
    cells.rows = (UINT32_MAX << low) & (UINT32_MAX >> (CELLS - 1 - high));
    return cells;
}

// Whether a box may overlap one of the bullets' boxes.
M2_NODISCARD static bool InArea(const Area* area, m2Aabb box)
{
    if (!m2Aabb_Overlaps(box, area->box))
    {
        return false;
    }
    CellRange cells = CellsOf(area, box);
    uint32_t entered = 0;
    for (int32_t column = cells.first; column <= cells.last; ++column)
    {
        entered |= area->rows[column] & cells.rows;
    }
    return entered != 0;
}

// The area of the bullets, or of those that met something, each of their boxes
// grown by a length.
static Area BulletArea(m2World* world, int32_t bulletCount, bool onlyMet, double by)
{
    double inf = (double)INFINITY;
    Area area;
    memset(&area, 0, sizeof(area));
    area.box = (m2Aabb){{inf, inf}, {-inf, -inf}};
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        for (int32_t k = 0; k < bulletCount; ++k)
        {
            if (onlyMet && world->solver.meetings[k].shape < 0)
            {
                continue;
            }
            int32_t i = world->solver.meetings[k].bullet;
            m2BodySweep way = BulletWay(world, i);
            m2Aabb box = Grown(WayBox(&way, m2BodySize(world, i).reach), by);
            if (pass == 0)
            {
                area.box = Around(area.box, box);
                continue;
            }
            CellRange cells = CellsOf(&area, box);
            for (int32_t column = cells.first; column <= cells.last; ++column)
            {
                area.rows[column] |= cells.rows;
            }
        }
        area.perX = (double)CELLS / (area.box.upperBound.x - area.box.lowerBound.x);
        area.perY = (double)CELLS / (area.box.upperBound.y - area.box.lowerBound.y);
    }
    return area;
}

// Lists the moving shapes whose ways come near a box.
static m2Crossers ListCrossers(m2World* world, int32_t movingCount, const Area* area)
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
        if (!InArea(area, RoughBox(world, i, reach)))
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
            if (InArea(area, box))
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

m2Crossers m2FindCrossers(m2World* world, int32_t movingCount, int32_t bulletCount)
{
    Area area = BulletArea(world, bulletCount, false, 0.0);
    return ListCrossers(world, movingCount, &area);
}

// A bullet and what it meets.
typedef struct Meeting
{
    int32_t bullet; // bodies
    int32_t target;
    m2BodySweep bulletWay;
    m2BodySweep targetWay;
} Meeting;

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

// Whether a body that a bullet comes near could stop it with a shape: the two
// could pair, and no joint keeps the bodies apart.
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

// Up to here a part of the step, a float, tells the places on a way apart by
// less than a millimeter.
#define LONGEST_WAY 1.0e4f
// A body that turns fast can take more looks than a sweep of the substeps.
#define MEETING_LOOKS 64

// The part of the step at which one of the bullet's shapes meets a shape, if
// no later than latest, else 1.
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
    if (!(speed >= 0.5f * thinner && speed > 0.0f && speed <= LONGEST_WAY))
    {
        return 1.0f; // the contacts catch it, or no part of the step is fine enough
    }
    const m2BodySweep* way = &m->bulletWay;
    m2Pos2 end = {way->center0.x + way->moveX, way->center0.y + way->moveY};
    if (!PassesChain(ga, m2SweepPose(&m->targetWay, 0.0f), way->center0,
                     world->bodies.transforms[m->target], end))
    {
        return 1.0f;
    }
    m2DistanceProxy a = m2GeometryProxy(ga);
    m2DistanceProxy b = m2GeometryProxy(gb);
    float t = 0.0f;
    for (int32_t iter = 0; iter < MEETING_LOOKS; ++iter)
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

// The first place in the list whose box begins no further left than x.
static int32_t FirstCrosser(const m2World* world, int32_t count, double x)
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

static m2BulletMeeting FirstMeeting(const m2World* world, int32_t bullet, m2Aabb box,
                                    m2Crossers crossers)
{
    m2BulletMeeting none = {bullet, -1, 1.0f};
    m2BulletMeeting hit = none;
    Meeting m;
    m.bullet = bullet;
    m.bulletWay = BulletWay(world, bullet);
    for (int32_t k = FirstCrosser(world, crossers.count, box.lowerBound.x - crossers.widest);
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
    // What it comes to first decides: behind a body that it does not meet
    // here, it meets nothing.
    bool met = hit.shape >= 0 && TakesAlong(world, world->shapes.shapeBody[hit.shape], bullet);
    return met ? hit : none;
}

void m2MeetCrossers(m2World* world, int32_t begin, int32_t end, m2Crossers crossers)
{
    for (int32_t k = begin; k < end; ++k)
    {
        int32_t i = world->solver.meetings[k].bullet;
        m2BodySweep way = BulletWay(world, i);
        world->solver.meetings[k] =
            FirstMeeting(world, i, WayBox(&way, m2BodySize(world, i).reach), crossers);
    }
}

// How a bullet goes on with the body that it met at `from`: as if fixed to it.
typedef struct Carry
{
    Meeting m;
    float from;
    m2Pos2 center; // the bullet's at the impact
    m2Rot q;
    m2Vec2 arm; // from the body's center to it
    bool turns; // whether the bullet turns with the body
} Carry;

// Whether a shape stays where it is when its body turns: the surface of a ball
// that rolls does not take the bullet round.
M2_NODISCARD static bool IsWheel(const m2ShapeGeometry* g, m2Vec2 center)
{
    return g->type == m2_circleShape && g->circle.center.x == center.x &&
           g->circle.center.y == center.y;
}

static Carry StartCarry(const m2World* world, m2BulletMeeting hit)
{
    int32_t bullet = hit.bullet;
    Carry c;
    c.m.bullet = bullet;
    c.m.target = world->shapes.shapeBody[hit.shape];
    c.m.bulletWay = BulletWay(world, bullet);
    c.m.targetWay = m2StepSweep(world, c.m.target);
    if (IsWheel(&world->shapes.shapeGeometry[hit.shape], c.m.targetWay.localCenter))
    {
        c.m.targetWay.turn = 0.0f;
    }
    const m2BodySweep* b = &c.m.bulletWay;
    const m2BodySweep* t = &c.m.targetWay;
    double f = (double)hit.t;
    c.from = hit.t;
    c.center = (m2Pos2){b->center0.x + f * b->moveX, b->center0.y + f * b->moveY};
    c.q = m2RotCompose(b->q0, m2RotOfAngle(hit.t * b->turn));
    c.arm = (m2Vec2){(float)(c.center.x - (t->center0.x + f * t->moveX)),
                     (float)(c.center.y - (t->center0.y + f * t->moveY))};
    c.turns = world->bodies.fixedRotations[bullet] == 0;
    return c;
}

// How far the bullet's center has come from the impact when the body is at a
// place on its way.
static m2Vec2 CarriedMove(const Carry* c, float place)
{
    float part = place - c->from;
    m2Vec2 turned = m2RotateVec2(m2RotOfAngle(part * c->m.targetWay.turn), c->arm);
    return (m2Vec2){(float)((double)part * c->m.targetWay.moveX) + (turned.x - c->arm.x),
                    (float)((double)part * c->m.targetWay.moveY) + (turned.y - c->arm.y)};
}

static m2Transform CarriedPose(const Carry* c, float place)
{
    m2Transform xf;
    xf.q =
        c->turns ? m2RotCompose(c->q, m2RotOfAngle((place - c->from) * c->m.targetWay.turn)) : c->q;
    m2Vec2 move = CarriedMove(c, place);
    m2Vec2 lc = m2RotateVec2(xf.q, c->m.bulletWay.localCenter);
    xf.p.x = c->center.x + (double)move.x - (double)lc.x;
    xf.p.y = c->center.y + (double)move.y - (double)lc.y;
    return xf;
}

// How far the body's whole way would take the bullet against a normal, its
// turn left out.
static float CarriedToward(const Carry* c, m2Vec2 normal)
{
    return -((float)c->m.targetWay.moveX * normal.x + (float)c->m.targetWay.moveY * normal.y);
}

// What the bullet may find in its way: a body at a pose, or on its own way.
typedef struct Obstacle
{
    m2Transform xf; // where it ends the step
    bool moves;
    m2BodySweep way;
} Obstacle;

static m2Transform ObstaclePose(const Obstacle* o, float t)
{
    return o->moves ? m2SweepPose(&o->way, t) : o->xf;
}

// How close the bullet comes to something on its way before that is in the way.
// Less than the target it stops at by itself: what moves and turns along with
// the body keeps its distance only about.
#define BLOCKS_AT (0.2f * M2_TOI_TARGET)

// Whether one of the bullet's shapes meets a shape of an obstacle on its way
// with the body to goal. `turns` bounds what turning adds to the speed of its
// surface over the carrier's whole way.
M2_NODISCARD static bool Meets(const m2World* world, const Carry* c, int32_t bulletShape,
                               int32_t shape, const Obstacle* o, float turns, float goal)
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
        m2Apart apart = m2ApartAtPoses(&a, ObstaclePose(o, t), &b, CarriedPose(c, t));
        if (apart.gap < BLOCKS_AT)
        {
            return true;
        }
        // How fast the two come closer: what goes along with the body does not.
        float comes = x * apart.normal.x + y * apart.normal.y;
        float closing = turns + m2MaxF(comes + CarriedToward(c, apart.normal), 0.0f);
        t = closing > 0.0f ? t + (apart.gap - 0.5f * BLOCKS_AT) / closing : goal;
    }
    return t < goal; // not surely free when the looks run out
}

// The bullet's way with the body, as the shapes near it are asked for it.
typedef struct CarryWay
{
    float goal;
    float turns; // see Meets
    m2Aabb box;  // around all of it
    m2Pos2 last; // where its center would end
} CarryWay;

static CarryWay WayToGoal(const Carry* c, float goal, float reach)
{
    const m2BodySweep* way = &c->m.targetWay;
    float turn = m2AbsF(way->turn);
    CarryWay w;
    w.goal = goal;
    w.turns =
        turn * sqrtf(c->arm.x * c->arm.x + c->arm.y * c->arm.y) + (c->turns ? turn * reach : 0.0f);
    m2Vec2 end = CarriedMove(c, goal);
    w.last = (m2Pos2){c->center.x + (double)end.x, c->center.y + (double)end.y};
    float whole = sqrtf((float)(way->moveX * way->moveX + way->moveY * way->moveY)) + w.turns;
    float longest = (goal - c->from) * whole;
    double r = (double)(reach + longest + M2_SPECULATIVE_DISTANCE);
    w.box = (m2Aabb){{c->center.x - r, c->center.y - r}, {c->center.x + r, c->center.y + r}};
    return w;
}

// Whether a shape of an obstacle is in the bullet's way.
M2_NODISCARD static bool Blocks(const m2World* world, const Carry* c, const CarryWay* w,
                                int32_t shape, const Obstacle* o)
{
    if (!PassesChain(&world->shapes.shapeGeometry[shape], ObstaclePose(o, c->from), c->center,
                     o->xf, w->last))
    {
        return false;
    }
    for (int32_t bs = world->bodies.bodyShapeHead[c->m.bullet]; bs != -1;
         bs = world->shapes.shapeNext[bs])
    {
        if (MayStop(world, c->m.bullet, bs, shape) &&
            Meets(world, c, bs, shape, o, w->turns, w->goal))
        {
            return true;
        }
    }
    return false;
}

// Whether something that stands is in the bullet's way.
M2_NODISCARD static bool WallBlocks(const m2World* world, const Carry* c, const CarryWay* w)
{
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
                if (Blocks(world, c, w, shape, &o))
                {
                    return true;
                }
            }
        }
    }
    return false;
}

// Whether one of the other bodies that move is in the bullet's way, each on its
// own way over the same part of the step.
M2_NODISCARD static bool MoverBlocks(const m2World* world, const Carry* c, const CarryWay* w,
                                     m2Crossers movers)
{
    for (int32_t k = FirstCrosser(world, movers.count, w->box.lowerBound.x - movers.widest);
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
        o.way = m2StepSweep(world, other);
        o.xf = world->bodies.transforms[other];
        if (Blocks(world, c, w, shape, &o))
        {
            return true;
        }
    }
    return false;
}

// Whether the way with the body leaves alone the axes that the bullet is locked
// against.
M2_NODISCARD static bool LocksLetGo(const m2World* world, const Carry* c)
{
    uint8_t locks = world->bodies.motionLocks[c->m.bullet];
    const m2BodySweep* way = &c->m.targetWay;
    return ((locks & M2_LOCK_LINEAR_X) == 0 || (way->moveX == 0.0 && way->turn == 0.0f)) &&
           ((locks & M2_LOCK_LINEAR_Y) == 0 || (way->moveY == 0.0 && way->turn == 0.0f));
}

// Whether the bullet gets to the end of the step with the body, with nothing in
// its way.
M2_NODISCARD static bool GoesClear(m2World* world, const Carry* c, m2Crossers movers)
{
    CarryWay w = WayToGoal(c, 1.0f, m2BodySize(world, c->m.bullet).reach);
    return !WallBlocks(world, c, &w) && !MoverBlocks(world, c, &w, movers);
}

// Whether no wall lies before the impact, which only a bullet that a sweep of
// the substeps cut off can have.
M2_NODISCARD static bool ComesClear(m2World* world, const Carry* c)
{
    m2Vec2 held = world->solver.heldBack[c->m.bullet];
    if (held.x == 0.0f && held.y == 0.0f)
    {
        return true;
    }
    Carry own = *c;
    own.m.targetWay = c->m.bulletWay;
    own.from = 0.0f;
    own.center = c->m.bulletWay.center0;
    own.q = c->m.bulletWay.q0;
    own.arm = (m2Vec2){0.0f, 0.0f};
    CarryWay w = WayToGoal(&own, c->from, m2BodySize(world, c->m.bullet).reach);
    return !WallBlocks(world, &own, &w);
}

// How far any bullet that met something can be taken from there at most;
// negative when none did.
static double LongestCarry(m2World* world, int32_t bulletCount)
{
    double longest = -1.0;
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletMeeting meeting = world->solver.meetings[k];
        if (meeting.shape < 0)
        {
            continue;
        }
        int32_t target = world->shapes.shapeBody[meeting.shape];
        m2BodySweep way = m2StepSweep(world, target);
        float arm =
            m2BodySize(world, target).reach + 2.0f * m2BodySize(world, meeting.bullet).reach;
        double most = Higher(way.moveX, -way.moveX) + Higher(way.moveY, -way.moveY) +
                      (double)(m2AbsF(way.turn) * arm);
        longest = Higher(longest, most);
    }
    return longest;
}

void m2SettleMeetings(m2World* world, int32_t movingCount, int32_t bulletCount)
{
    double longest = LongestCarry(world, bulletCount);
    if (longest < 0.0)
    {
        return;
    }
    Area area = BulletArea(world, bulletCount, true, longest);
    m2Crossers movers = ListCrossers(world, movingCount, &area);
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletMeeting meeting = world->solver.meetings[k];
        if (meeting.shape < 0)
        {
            continue;
        }
        Carry c = StartCarry(world, meeting);
        // With something in the way they do not meet, and the bullet stays
        // where the substeps left it.
        if (LocksLetGo(world, &c) && ComesClear(world, &c) && GoesClear(world, &c, movers))
        {
            world->bodies.transforms[meeting.bullet] = CarriedPose(&c, 1.0f);
        }
    }
}
