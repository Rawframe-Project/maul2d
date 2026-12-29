// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "crossing.h"

#include "distance.h"
#include "dynamic_tree.h"
#include "geometry.h"
#include "graph_color.h"
#include "joint_edges.h"
#include "math_functions.h"
#include "pair_search.h"
#include "proxies.h"
#include "rotation.h"
#include "solver_base.h"
#include "sweep.h"

#include <math.h>
#include <string.h>

// The first slot from i on whose mark is set, or count.
static int32_t NextMarked(const uint8_t* marks, int32_t i, int32_t count)
{
    const uint8_t* at = i < count ? memchr(marks + i, 1, (size_t)(count - i)) : NULL;
    return at != NULL ? (int32_t)(at - marks) : count;
}

// Whether anything but bullets moves. They do not meet each other.
M2_NODISCARD static bool OthersMove(const m2World* world, int32_t movingCount)
{
    int32_t place = 0;
    while (place < movingCount && world->bodies.bullets[world->solver.movingBodies[place]] != 0)
    {
        place += 1;
    }
    return place < movingCount;
}

// Lists the moving bullets, whatever touches or holds them.
static int32_t ListBullets(m2World* world)
{
    int32_t count = 0;
    int32_t slots = world->bodies.maxBodyIndex;
    for (int32_t i = NextMarked(world->bodies.bullets, 0, slots); i < slots;
         i = NextMarked(world->bodies.bullets, i + 1, slots))
    {
        if (world->bodies.alive[i] != 0 && world->bodies.disabled[i] == 0 &&
            world->bodies.types[i] == (uint8_t)m2_dynamicBody && world->bodies.asleep[i] == 0)
        {
            world->solver.meetings[count] = (m2BulletHit){i, -1, 1.0f};
            count += 1;
        }
    }
    return count;
}

// Marks the bodies that touch a particle as the coloring marks those with a
// contact.
static void MarkParticleBodies(m2World* world)
{
    for (int32_t i = 0; i < world->particles.particleBodyCount; ++i)
    {
        world->solver.colorMasks[world->particles.particleBodyBody[i]] |= M2_TOUCHED_MARK;
    }
}

int32_t m2ListFreeBullets(m2World* world, int32_t movingCount)
{
    int32_t bulletCount = OthersMove(world, movingCount) ? ListBullets(world) : 0;
    if (bulletCount == 0)
    {
        return 0;
    }
    MarkParticleBodies(world);
    // The coloring has seen every contact that the step solves, and every joint; a
    // filter joint, or one that rests since an end is disabled, holds nothing.
    int32_t count = 0;
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletHit meeting = world->solver.meetings[k];
        if (!m2IsColored(world, meeting.bullet))
        {
            m2MeasureShapes(world, meeting.bullet); // here, since threads only read it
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

// Whether a body is a bullet that flies: awake, without a contact or a joint that
// the step solves. Only such ones are put elsewhere here, so the place of any other
// does not depend on who is put first.
M2_NODISCARD static bool Flies(const m2World* world, int32_t body)
{
    return world->bodies.bullets[body] != 0 && world->bodies.asleep[body] == 0 &&
           !m2IsColored(world, body);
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

// A box around all that a bullet passes on its way.
static m2Aabb BulletBox(const m2World* world, int32_t bullet)
{
    m2Transform xf = world->bodies.transforms[bullet];
    m2Vec2 lc = m2RotateVec2(xf.q, world->bodies.localCenters[bullet]);
    m2Vec2 move = world->solver.bodyStates[bullet].dp;
    m2Vec2 held = world->solver.heldBack[bullet];
    m2Pos2 to = {xf.p.x + (double)lc.x, xf.p.y + (double)lc.y};
    m2Pos2 from = {to.x - (double)move.x, to.y - (double)move.y};
    to = (m2Pos2){to.x + (double)held.x, to.y + (double)held.y};
    m2Aabb box = {{Lower(from.x, to.x), Lower(from.y, to.y)},
                  {Higher(from.x, to.x), Higher(from.y, to.y)}};
    return Grown(box, (double)(m2BodySize(world, bullet).reach + M2_SPECULATIVE_DISTANCE));
}

// The order of the list: by the left edge, then by the shape.
M2_NODISCARD static bool ComesBefore(m2Crosser a, m2Crosser b)
{
    return a.box.lowerBound.x < b.box.lowerBound.x ||
           (a.box.lowerBound.x == b.box.lowerBound.x && a.shape < b.shape);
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
static Area BulletArea(const m2World* world, int32_t bulletCount, bool onlyMet, double by)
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
            m2Aabb box = Grown(BulletBox(world, i), by);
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

// The trees hold every shape in a box that it was in as the step began, and the
// marks say whose boxes no longer hold them. All others are found by a tree,
// with this much room for what a turn carries out of the box in between.
#define TURN_ROOM M2_BOX_MARGIN
// A body that turned by less than this cosine is not asked for its size: only
// one of over 100 meters could need the room, with its end faster than sound.
#define TURNED_COSINE 0.998f

// A body's mark when its turn took it out of its boxes: where they are then does
// not tell where it went.
#define TURNED_OUT 2

void m2MarkTurned(m2World* world, int32_t begin, int32_t end)
{
    float least = 1.0f;
    for (int32_t i = begin; i < end; ++i)
    {
        least = m2MinF(least, world->solver.bodyStates[i].dq.c);
    }
    if (least >= TURNED_COSINE)
    {
        return;
    }
    for (int32_t i = begin; i < end; ++i)
    {
        float c = world->solver.bodyStates[i].dq.c;
        // Between the two ends of a turn no point goes further out than its
        // distance times one minus the cosine of half the turn, which is at most
        // half of one minus that of the turn.
        if (c < TURNED_COSINE && 0.5f * (1.0f - c) * m2BodySize(world, i).reach > (float)TURN_ROOM)
        {
            world->solver.leftBoxes[i] = TURNED_OUT;
        }
    }
}

// Whether a shape that a tree holds is surely off all bullets' ways, by its boxes
// at both ends of the step alone.
M2_NODISCARD static bool SurelyOff(const Area* area, const m2Aabb* a, const m2Aabb* b)
{
    const m2Aabb* ways = &area->box;
    double right = ways->upperBound.x + TURN_ROOM;
    double left = ways->lowerBound.x - TURN_ROOM;
    double top = ways->upperBound.y + TURN_ROOM;
    double bottom = ways->lowerBound.y - TURN_ROOM;
    return (a->lowerBound.x > right && b->lowerBound.x > right) ||
           (a->upperBound.x < left && b->upperBound.x < left) ||
           (a->lowerBound.y > top && b->lowerBound.y > top) ||
           (a->upperBound.y < bottom && b->upperBound.y < bottom) ||
           !InArea(area, Grown(Around(*a, *b), TURN_ROOM));
}

// The same for all shapes of a body that left its boxes.
M2_NODISCARD static bool SurelyFar(const m2World* world, const Area* area, int32_t body)
{
    const m2TreeNode* nodes = world->broadphase.treeNodes[world->bodies.types[body]];
    bool isFar = world->solver.leftBoxes[body] != TURNED_OUT;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1 && isFar;
         s = world->shapes.shapeNext[s])
    {
        int32_t proxy = world->broadphase.proxyIds[s];
        isFar = proxy == M2_NULL_NODE ||
                SurelyOff(area, &nodes[proxy].aabb, &world->broadphase.reachBoxes[s]);
    }
    return isFar;
}

// Whether a body is looked for: any but a bullet, and with `held` also a bullet
// that does not fly.
M2_NODISCARD static bool IsSought(const m2World* world, int32_t body, bool held)
{
    return world->bodies.bullets[body] == 0 || (held && !Flies(world, body));
}

// Lists the shapes that left their boxes in the step and come near the bullets'
// ways.
static m2Crossers ListLeavers(m2World* world, const Area* area, bool held)
{
    m2Crossers crossers = {0, 0.0};
    const uint8_t* left = world->solver.leftBoxes;
    int32_t slots = world->bodies.maxBodyIndex;
    for (int32_t i = 0; i < slots; ++i)
    {
        if (left[i] == 0 || SurelyFar(world, area, i) || !IsSought(world, i, held) ||
            m2BodyStands(world, i))
        {
            continue;
        }
        m2BodySweep way = m2StepSweep(world, i);
        m2Transform start = m2SweepPose(&way, 0.0f);
        double bulge =
            (double)(m2AbsF(way.turn) * m2BodySize(world, i).reach + M2_SPECULATIVE_DISTANCE);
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
                world->solver.crossers[crossers.count] = (m2Crosser){box, s, 0};
                crossers.count += 1;
                crossers.widest = Higher(crossers.widest, box.upperBound.x - box.lowerBound.x);
            }
        }
    }
    SortCrossers(world->solver.crossers, crossers.count);
    return crossers;
}

m2Crossers m2FindCrossers(m2World* world, int32_t bulletCount)
{
    int32_t slots = world->bodies.maxBodyIndex;
    if (memchr(world->solver.leftBoxes, 1, (size_t)slots) == NULL &&
        memchr(world->solver.leftBoxes, TURNED_OUT, (size_t)slots) == NULL)
    {
        return (m2Crossers){0, 0.0};
    }
    Area area = BulletArea(world, bulletCount, false, 0.0);
    return ListLeavers(world, &area, false);
}

// Goes through the shapes that may come near a box in the step: first those in
// the list, then those that a tree holds near it.
typedef struct NearShapes
{
    const m2World* world;
    m2Aabb box;
    m2Crossers crossers;
    bool held;     // see IsSought
    int32_t place; // in the list
    int32_t tree;  // the one that is asked, -1 before the first
    m2TreeCursor cursor;
} NearShapes;

// The first place in the list whose box begins no further left than x.
static int32_t FirstCrosser(const m2World* world, int32_t count, double x)
{
    int32_t first = 0;
    int32_t last = count;
    while (first < last)
    {
        int32_t mid = first + (last - first) / 2;
        if (world->solver.crossers[mid].box.lowerBound.x < x)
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

static NearShapes BeginNear(const m2World* world, m2Aabb box, m2Crossers crossers, bool held)
{
    NearShapes n;
    n.world = world;
    n.box = box;
    n.crossers = crossers;
    n.held = held;
    n.place = FirstCrosser(world, crossers.count, box.lowerBound.x - crossers.widest);
    n.tree = -1;
    return n;
}

// The next shape of a body that moves and is looked for, or -1 after the last.
static int32_t NextNear(NearShapes* n)
{
    const m2World* world = n->world;
    const m2Crosser* list = world->solver.crossers;
    while (n->place < n->crossers.count && list[n->place].box.lowerBound.x <= n->box.upperBound.x)
    {
        const m2Crosser* crosser = &list[n->place];
        n->place += 1;
        if (m2Aabb_Overlaps(n->box, crosser->box))
        {
            return crosser->shape;
        }
    }
    while (n->tree < M2_TREE_COUNT)
    {
        int32_t shape;
        while (n->tree >= 0 && m2TreeNextQuery(&n->cursor, &shape))
        {
            int32_t body = world->shapes.shapeBody[shape];
            if (world->solver.leftBoxes[body] == 0 && IsSought(world, body, n->held) &&
                !m2BodyStands(world, body))
            {
                return shape;
            }
        }
        n->tree = n->tree < 0 ? (int32_t)m2_staticBody + 1 : n->tree + 1;
        if (n->tree < M2_TREE_COUNT)
        {
            m2TreeBeginQuery(&n->cursor, &world->broadphase.trees[n->tree],
                             world->broadphase.treeNodes[n->tree], Grown(n->box, TURN_ROOM));
        }
    }
    return -1;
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
// could pair, and no joint keeps the bodies apart. Whether bullets may is for the
// caller to say.
M2_NODISCARD static bool MayStop(const m2World* world, int32_t bullet, int32_t bulletShape,
                                 int32_t shape)
{
    int32_t other = world->shapes.shapeBody[shape];
    if (other == bullet || world->shapes.shapeSensor[shape] != 0 ||
        world->shapes.shapeSensor[bulletShape] != 0)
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
// A body that turns fast can take more looks than a sweep of the substeps. Past
// the last one the two shapes do not meet: unless the bullet meets something
// else, it stays where the substeps left it.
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
    m2DistanceProxy a = m2GeometryProxy(ga);
    m2DistanceProxy b = m2GeometryProxy(gb);
    float turns = m2AbsF(m->targetWay.turn) * m2CoreReach(&a, m->targetWay.localCenter) +
                  m2AbsF(m->bulletWay.turn) * m2CoreReach(&b, m->bulletWay.localCenter);
    float speed = sqrtf(dx * dx + dy * dy) + turns;
    float thinner =
        m2MinF(m2ShapeSize(world, bulletShape).thinnest, m2ShapeSize(world, shape).thinnest);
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

// Whether a bullet and a body near each other so little in the step that MeetsAt
// leaves all their shapes to the contacts. By bounds alone, as for a fast body: a
// turn below a quarter is at most pi / 2 times its sine.
M2_NODISCARD static bool SurelySlow(const m2World* world, int32_t bullet, m2SweepSize mine,
                                    int32_t body)
{
    const m2BodyState* a = &world->solver.bodyStates[bullet];
    const m2BodyState* b = &world->solver.bodyStates[body];
    m2Vec2 held = world->solver.heldBack[bullet];
    m2SweepSize theirs = m2BodySize(world, body);
    float dx = a->dp.x + held.x - b->dp.x;
    float dy = a->dp.y + held.y - b->dp.y;
    float turned = 1.58f * (m2AbsF(a->dq.s) * mine.reach + m2AbsF(b->dq.s) * theirs.reach);
    float room = 0.499f * m2MinF(mine.thinnest, theirs.thinnest) - turned;
    return a->dq.c > 0.0f && b->dq.c > 0.0f && room > 0.0f && dx * dx + dy * dy < room * room;
}

static m2BulletHit FirstMeeting(const m2World* world, int32_t bullet, m2Crossers crossers)
{
    m2BulletHit none = {bullet, -1, 1.0f};
    m2BulletHit hit = none;
    m2SweepSize size = m2BodySize(world, bullet);
    Meeting m = {.bullet = -1}; // until its way is asked for
    NearShapes n = BeginNear(world, BulletBox(world, bullet), crossers, false);
    for (int32_t shape = NextNear(&n); shape >= 0; shape = NextNear(&n))
    {
        m.target = world->shapes.shapeBody[shape];
        if (SurelySlow(world, bullet, size, m.target))
        {
            continue;
        }
        if (m.bullet < 0)
        {
            m.bullet = bullet;
            m.bulletWay = BulletWay(world, bullet);
        }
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
        world->solver.meetings[k] = FirstMeeting(world, world->solver.meetings[k].bullet, crossers);
    }
}

// How a bullet goes on with the body that it met at `from`: as if fixed to it.
typedef struct Carry
{
    Meeting m;
    float from;
    bool held;     // whether bullets that do not fly are in its way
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

static Carry StartCarry(const m2World* world, m2BulletHit hit)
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
    c.held = true;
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
    turns += o->moves ? m2AbsF(o->way.turn) * m2CoreReach(&a, o->way.localCenter) : 0.0f;
    float t = c->from;
    // Past the last look the shape counts as in the way.
    for (int32_t iter = 0; iter < M2_TOI_ITERATIONS && t < goal; ++iter)
    {
        m2Apart apart = m2ApartAtPoses(&a, ObstaclePose(o, t), &b, CarriedPose(c, t));
        if (apart.gap < BLOCKS_AT)
        {
            // A bullet that this one already overlaps does not hold it back.
            bool both = world->bodies.bullets[world->shapes.shapeBody[shape]] != 0;
            return !both || t > c->from;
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

// Whether two bodies have a contact with a point.
M2_NODISCARD static bool Touching(const m2World* world, int32_t bodyA, int32_t bodyB)
{
    for (int32_t a = world->bodies.bodyShapeHead[bodyA]; a != -1; a = world->shapes.shapeNext[a])
    {
        for (int32_t b = world->bodies.bodyShapeHead[bodyB]; b != -1;
             b = world->shapes.shapeNext[b])
        {
            if (m2TouchingPair(world, a, b) >= 0)
            {
                return true;
            }
        }
    }
    return false;
}

// Whether a shape of an obstacle is in the bullet's way. A bullet that the same body
// already takes along is not: one shot must not make room for the next to pass.
M2_NODISCARD static bool Blocks(const m2World* world, const Carry* c, const CarryWay* w,
                                int32_t shape, const Obstacle* o)
{
    int32_t other = world->shapes.shapeBody[shape];
    if (world->bodies.bullets[other] != 0 && Touching(world, other, c->m.target))
    {
        return false;
    }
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
            if (m2BodyStands(world, other) && IsSought(world, other, c->held))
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
    NearShapes n = BeginNear(world, w->box, movers, true);
    for (int32_t shape = NextNear(&n); shape >= 0; shape = NextNear(&n))
    {
        int32_t other = world->shapes.shapeBody[shape];
        if (other == c->m.target)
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
M2_NODISCARD static bool GoesClear(const m2World* world, const Carry* c, m2Crossers movers)
{
    CarryWay w = WayToGoal(c, 1.0f, m2BodySize(world, c->m.bullet).reach);
    return !WallBlocks(world, c, &w) && !MoverBlocks(world, c, &w, movers);
}

// Whether no wall lies before the impact, which only a bullet that a sweep of
// the substeps cut off can have.
M2_NODISCARD static bool ComesClear(const m2World* world, const Carry* c)
{
    m2Vec2 held = world->solver.heldBack[c->m.bullet];
    if (held.x == 0.0f && held.y == 0.0f)
    {
        return true;
    }
    Carry own = *c;
    own.m.targetWay = c->m.bulletWay;
    own.from = 0.0f;
    own.held = false; // in flight they never stop each other
    own.center = c->m.bulletWay.center0;
    own.q = c->m.bulletWay.q0;
    own.arm = (m2Vec2){0.0f, 0.0f};
    CarryWay w = WayToGoal(&own, c->from, m2BodySize(world, c->m.bullet).reach);
    return !WallBlocks(world, &own, &w);
}

// How far any bullet that met something can be taken from there at most;
// negative when none did.
static double LongestCarry(const m2World* world, int32_t bulletCount)
{
    double longest = -1.0;
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletHit meeting = world->solver.meetings[k];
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

void m2SettleMeetings(m2World* world, int32_t bulletCount)
{
    double longest = LongestCarry(world, bulletCount);
    if (longest < 0.0)
    {
        return;
    }
    Area area = BulletArea(world, bulletCount, true, longest);
    m2Crossers movers = ListLeavers(world, &area, true);
    for (int32_t k = 0; k < bulletCount; ++k)
    {
        m2BulletHit meeting = world->solver.meetings[k];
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
            m2MarkLeavers(world, meeting.bullet, meeting.bullet + 1);
        }
    }
}
