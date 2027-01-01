// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Query gate: the closest ray cast picks the right shape with an
// analytically exact fraction, works on every geometry, and stays
// exact far from the origin; AABB overlap returns exactly the
// expected shapes in canonical order with a truthful total; queries
// never move the world hash; and a query storm's results hash
// identically across CI cells.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2ShapeId AddStaticBox(m2World* world, double x, double y, float hw, float hh)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){x, y};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(hw, hh);
    return NewPolygonShape(world, body, &sd, &box);
}

static m2ShapeId AddStaticCircle(m2World* world, double x, double y, float radius)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){x, y};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle c = {{0.0f, 0.0f}, radius};
    return NewCircleShape(world, body, &sd, &c);
}

static bool SameShape(m2ShapeId a, m2ShapeId b)
{
    return a.index1 == b.index1 && a.generation == b.generation;
}

// The query pack: convex sweeps and overlaps through one
// GJK kernel. Analytic fractions, the ray conventions (closest wins,
// ties to lower index, fraction 0 with zero normal on initial
// overlap), and the one-sided chain law extended to sweeps.
static void TestShapeCastsAndOverlaps(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef gs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f); // top face at y = 0
    m2ShapeId floor = NewPolygonShape(world, ground, &gs, &slab);

    m2Transform pose = {{0.0, 5.0}, {1.0f, 0.0f}};
    m2QueryFilter all = m2DefaultQueryFilter();

    // Circle drop: contact when the center reaches y = radius, so the
    // fraction is about (5 - 0.5) / 10 (the slop skin shifts it a hair).
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    CastResult drop = CircleClosest(world, &ball, pose, (m2Vec2){0.0f, -10.0f}, all);
    CHECK(drop.hit, "the falling circle finds the floor");
    CHECK(drop.fraction > 0.43f && drop.fraction < 0.46f, "at the analytic fraction");
    CHECK(drop.normal.y > 0.99f, "with the surface normal facing the sweep");
    CHECK(drop.shapeId.index1 == floor.index1, "and names the floor");

    // Capsule and polygon sweeps land on the same face.
    m2Capsule pill = {{-0.4f, 0.0f}, {0.4f, 0.0f}, 0.3f};
    CastResult pillDrop = CapsuleClosest(world, &pill, pose, (m2Vec2){0.0f, -10.0f}, all);
    CHECK(pillDrop.hit && pillDrop.fraction > 0.44f && pillDrop.fraction < 0.48f,
          "the capsule lands where its radius says");
    m2Polygon crate = m2MakeBox(0.4f, 0.4f);
    CastResult crateDrop = PolygonClosest(world, &crate, pose, (m2Vec2){0.0f, -10.0f}, all);
    CHECK(crateDrop.hit && crateDrop.fraction > 0.44f && crateDrop.fraction < 0.47f,
          "the box lands on its face");

    // Initial overlap: pose the circle inside the floor.
    m2Transform buried = {{0.0, -0.5}, {1.0f, 0.0f}};
    CastResult inside = CircleClosest(world, &ball, buried, (m2Vec2){0.0f, -1.0f}, all);
    CHECK(inside.hit && inside.fraction == 0.0f && inside.normal.x == 0.0f &&
              inside.normal.y == 0.0f,
          "initial overlap follows the ray convention");

    // A miss stays a miss.
    CastResult away = CircleClosest(world, &ball, pose, (m2Vec2){0.0f, 8.0f}, all);
    CHECK(!away.hit, "sweeping away hits nothing");

    // One-sided chain: solid side up. From below, the sweep ghosts
    // through; from above, it lands.
    m2BodyDef cd = m2DefaultBodyDef();
    cd.position = (m2Pos2){30.0, 0.0};
    m2BodyId shelfBody = NewBody(world, &cd);
    m2Vec2 pts[5] = {{4.0f, 2.0f}, {2.0f, 2.0f}, {0.0f, 2.0f}, {-2.0f, 2.0f}, {-4.0f, 2.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    NewChain(world, shelfBody, &chain);
    m2Transform below = {{30.0, -2.0}, {1.0f, 0.0f}};
    CastResult rising = CircleClosest(world, &ball, below, (m2Vec2){0.0f, 8.0f}, all);
    CHECK(!rising.hit, "sweeps from the ghost side pass through the shelf");
    m2Transform above = {{30.0, 6.0}, {1.0f, 0.0f}};
    CastResult diving = CircleClosest(world, &ball, above, (m2Vec2){0.0f, -8.0f}, all);
    CHECK(diving.hit, "and land from the solid side");

    // Overlaps: a probe circle around the origin touches the floor,
    // truthfully counts, and reports ascending.
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.45};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    m2ShapeId boxShape = NewPolygonShape(world, box, &sd, &unit);
    m2Transform probe = {{0.0, 0.2}, {1.0f, 0.0f}};
    m2Circle area = {{0.0f, 0.0f}, 1.0f};
    CHECK(m2World_OverlapCircle(world, &area, probe, all, NULL, 0) == 2,
          "the probe touches floor and box, truthfully counted");
    m2ShapeId found[4];
    int32_t n = m2World_OverlapCircle(world, &area, probe, all, found, 4);
    CHECK(n == 2 && found[0].index1 < found[1].index1, "ascending slot order");
    CHECK(found[0].index1 == floor.index1 && found[1].index1 == boxShape.index1,
          "and the right two");

    // A far probe touches nothing; a capsule probe agrees with the
    // circle; the polygon probe sees only the box when small.
    m2Transform distant = {{50.0, 50.0}, {1.0f, 0.0f}};
    CHECK(m2World_OverlapCircle(world, &area, distant, all, NULL, 0) == 0, "far probe is empty");
    m2Transform tight = {{0.0, 0.45}, {1.0f, 0.0f}};
    m2Polygon smallProbe = m2MakeBox(0.1f, 0.1f);
    CHECK(m2World_OverlapPolygon(world, &smallProbe, tight, all, NULL, 0) == 1,
          "a tight polygon probe sees only the box");

    m2DestroyWorld(world);
}

// All-hits variants (parity bucket 2): every shape along the path,
// ascending fractions, truthful totals, closest kept under pressure.
static void TestAllHits(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);
    m2QueryFilter all = m2DefaultQueryFilter();

    // Three walls in a row.
    m2ShapeId walls[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){2.0 + (double)i * 3.0, 0.0};
        m2BodyId post = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(0.3f, 2.0f);
        walls[i] = NewPolygonShape(world, post, &sd, &slab);
    }
    m2CastHit hits[8];
    int32_t n = m2World_CastRayAll(world, (m2Pos2){-2.0, 0.0}, (m2Vec2){12.0f, 0.0f}, all, hits, 8);
    CHECK(n == 3, "the ray reports all three walls");
    CHECK(hits[0].fraction < hits[1].fraction && hits[1].fraction < hits[2].fraction,
          "in ascending fraction order");
    CHECK(hits[0].shapeId.index1 == walls[0].index1 && hits[2].shapeId.index1 == walls[2].index1,
          "closest first, farthest last");

    // Under capacity pressure the total stays truthful and the two
    // CLOSEST are the ones kept.
    m2CastHit two[2];
    int32_t pressed =
        m2World_CastRayAll(world, (m2Pos2){-2.0, 0.0}, (m2Vec2){12.0f, 0.0f}, all, two, 2);
    CHECK(pressed == 3, "truthful total under pressure");
    CHECK(two[0].shapeId.index1 == walls[0].index1 && two[1].shapeId.index1 == walls[1].index1,
          "and the closest two are kept");
    CHECK(m2World_CastRayAll(world, (m2Pos2){-2.0, 0.0}, (m2Vec2){12.0f, 0.0f}, all, NULL, 0) == 3,
          "counting works without an array");

    // A swept circle collects the same walls.
    m2Circle ball = {{0.0f, 0.0f}, 0.4f};
    m2Transform pose = {{-2.0, 0.0}, {1.0f, 0.0f}};
    n = m2World_CastCircleAll(world, &ball, pose, (m2Vec2){12.0f, 0.0f}, all, hits, 8);
    CHECK(n == 3, "the swept circle reports all three too");
    CHECK(hits[0].fraction < hits[1].fraction, "sorted the same way");

    // One-sided chain: rising sweeps never count it, diving ones do.
    m2BodyDef cd = m2DefaultBodyDef();
    cd.position = (m2Pos2){20.0, 0.0};
    m2BodyId shelfBody = NewBody(world, &cd);
    m2Vec2 pts[5] = {{2.5f, 2.0f}, {1.2f, 2.0f}, {0.0f, 2.0f}, {-1.2f, 2.0f}, {-2.5f, 2.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    NewChain(world, shelfBody, &chain);
    m2Transform below = {{20.0, -1.0}, {1.0f, 0.0f}};
    CHECK(m2World_CastCircleAll(world, &ball, below, (m2Vec2){0.0f, 6.0f}, all, NULL, 0) == 0,
          "rising sweeps ghost through the shelf");
    m2Transform above = {{20.0, 5.0}, {1.0f, 0.0f}};
    // The dive lands on the shared vertex of the two live links,
    // so both count: all-hits means ALL.
    CHECK(m2World_CastCircleAll(world, &ball, above, (m2Vec2){0.0f, -6.0f}, all, NULL, 0) == 2,
          "diving sweeps count both touched links");

    m2DestroyWorld(world);
}

// The mover kit: planes in a corner, the solver respecting both,
// velocity clipped against what was hit, and the chain law held.
// A shape whose origin lies far from it: the capsule of a character with its origin at the
// feet or over its head, and a circle and a box likewise. A chain's segment asks where the
// shape is, not where its origin is.
static void TestChainAsksWhereTheShapeIs(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2QueryFilter all = m2DefaultQueryFilter();
    m2BodyDef gd = m2DefaultBodyDef();
    m2Vec2 points[] = {{30.0f, 0.0f}, {10.0f, 0.0f}, {-10.0f, 0.0f}, {-30.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = points;
    cd.count = 4;
    NewChain(world, NewBody(world, &gd), &cd);
    static const float origins[] = {-3.0f, -0.71f, -0.7f, 0.0f, 0.7f, 0.71f, 3.0f};
    for (int32_t i = 0; i < 7 * 2; ++i)
    {
        float o = origins[i / 2]; // the origin over the shape's middle
        bool above = i % 2 == 0;
        double middle = above ? 0.695 : -0.695; // 5 mm in the floor, from above or below
        m2Transform pose = {{1.0, middle + (double)o}, {1.0f, 0.0f}};
        m2Capsule tall = {{0.0f, -0.4f - o}, {0.0f, 0.4f - o}, 0.3f};
        m2Circle ball = {{0.0f, -o}, 0.7f};
        m2Polygon box = m2MakeBox(0.3f, 0.7f);
        for (int32_t k = 0; k < box.count; ++k)
        {
            box.vertices[k].y -= o;
        }
        m2MoverPlane plane = {0};
        int32_t planes = m2World_CollideMover(world, &tall, pose, all, &plane, 1);
        CHECK(planes == (above ? 1 : 0), "the floor holds a character from above alone");
        CHECK(!above || plane.normal.y > 0.99f, "and pushes it up");
        int32_t want = above ? 1 : 0;
        CHECK(m2World_OverlapCircle(world, &ball, pose, all, NULL, 0) == want, "the ball");
        CHECK(m2World_OverlapCapsule(world, &tall, pose, all, NULL, 0) == want, "the capsule");
        CHECK(m2World_OverlapPolygon(world, &box, pose, all, NULL, 0) == want, "and the box");

        // Cast through the floor from a meter further out.
        m2Transform from = {{1.0, middle + (double)o + (above ? 1.0 : -1.0)}, {1.0f, 0.0f}};
        m2Vec2 way = {0.0f, above ? -4.0f : 4.0f};
        m2CastHit hit;
        CHECK(m2World_CastCircleClosest(world, &ball, from, way, all, &hit) == above,
              "a ball stops from above alone");
        CHECK(m2World_CastCapsuleClosest(world, &tall, from, way, all, &hit) == above,
              "as does a capsule");
        CHECK(m2World_CastPolygonClosest(world, &box, from, way, all, &hit) == above, "and a box");
    }
    m2DestroyWorld(world);
}

// Characters with their origin at their feet drop onto a chain floor from many heights and
// walk on it for two seconds. Rounding leaves the feet now over the line, now under it.
static void TestFeetStayOnAChain(void)
{
    int32_t fell = 0;
    for (int32_t i = 0; i < 40; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef gd = m2DefaultBodyDef();
        float slope = i % 2 == 0 ? 0.0f : 0.3f;
        m2Vec2 points[] = {{30.0f, 30.0f * slope},
                           {10.0f, 10.0f * slope},
                           {-10.0f, -10.0f * slope},
                           {-30.0f, -30.0f * slope}};
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = points;
        cd.count = 4;
        NewChain(world, NewBody(world, &gd), &cd);
        m2Capsule body = {{0.0f, 0.3f}, {0.0f, 1.1f}, 0.3f};
        m2Transform at = {{0.3, 0.2 + 0.05 * i}, {1.0f, 0.0f}};
        m2Vec2 v = {1.0f, 0.0f};
        for (int32_t step = 0; step < 120; ++step)
        {
            v = (m2Vec2){1.0f, v.y - 9.81f / 60.0f};
            for (int32_t round = 0; round < 4; ++round)
            {
                m2Vec2 wish = {round == 0 ? v.x / 60.0f : 0.0f, round == 0 ? v.y / 60.0f : 0.0f};
                m2MoverPlane planes[8];
                int32_t n =
                    m2World_CollideMover(world, &body, at, m2DefaultQueryFilter(), planes, 8);
                m2MoverMove move = m2SolveMover(wish, planes, n);
                at.p.x += (double)move.translation.x;
                at.p.y += (double)move.translation.y;
                v = m2ClipMoverVelocity(v, planes, n, move.pressed);
            }
        }
        fell += at.p.y < (double)slope * at.p.x - 0.1 ? 1 : 0;
        m2DestroyWorld(world);
    }
    printf("characters that fell through the chain: %d of 40\n", fell);
    CHECK(fell == 0, "the feet stay on the floor");
}

static void TestMoverKit(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);
    m2QueryFilter all = m2DefaultQueryFilter();

    // A floor and a wall meeting at the origin corner.
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &gd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(8.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    m2BodyDef wd = m2DefaultBodyDef();
    wd.position = (m2Pos2){4.5, 2.0};
    m2BodyId wall = NewBody(world, &wd);
    m2Polygon post = m2MakeBox(0.5f, 2.5f);
    NewPolygonShape(world, wall, &fs, &post);

    // A capsule mover standing on the floor near the wall.
    m2Capsule mover = {{0.0f, -0.4f}, {0.0f, 0.4f}, 0.3f};
    m2Transform pose = {{3.69, 0.71}, {1.0f, 0.0f}};
    m2MoverPlane found[8];
    int32_t n = m2World_CollideMover(world, &mover, pose, all, found, 8);
    CHECK(n == 2, "the corner offers two planes");
    CHECK(found[0].shapeId.index1 < found[1].shapeId.index1, "ascending shape order");
    // One normal points up (the floor), one points -x (the wall).
    bool sawFloor = false;
    bool sawWall = false;
    for (int32_t i = 0; i < n; ++i)
    {
        sawFloor = sawFloor || found[i].normal.y > 0.9f;
        sawWall = sawWall || found[i].normal.x < -0.9f;
    }
    CHECK(sawFloor && sawWall, "with the right orientations");

    // Drive into the corner: the solver returns the translation closest
    // to the wish that clears both planes.
    m2Vec2 wish = {0.5f, -0.3f}; // into the wall AND the floor
    m2MoverMove solved = m2SolveMover(wish, found, n);
    float floorLeak = 0.0f;
    float wallLeak = 0.0f;
    for (int32_t i = 0; i < n; ++i)
    {
        float after = found[i].separation + solved.translation.x * found[i].normal.x +
                      solved.translation.y * found[i].normal.y;
        if (found[i].normal.y > 0.9f)
        {
            floorLeak = after;
        }
        else
        {
            wallLeak = after;
        }
    }
    CHECK(floorLeak > -1.0e-4f && wallLeak > -1.0e-4f,
          "the solved translation stays out of both planes");
    CHECK(solved.pressed != 0, "the move rests on what stopped it");

    // A clear wish passes untouched.
    m2MoverMove away = m2SolveMover((m2Vec2){-0.5f, 0.3f}, found, n);
    CHECK(away.translation.x == -0.5f && away.translation.y == 0.3f && away.pressed == 0,
          "a move away from every plane is not touched");

    // Velocity clipping: the into-corner velocity loses its normal
    // components, keeps what slides.
    m2Vec2 clipped = m2ClipMoverVelocity((m2Vec2){2.0f, -1.0f}, found, n, solved.pressed);
    CHECK(clipped.x < 0.1f && clipped.x >= -1.0e-4f, "the wall eats the x approach");
    CHECK(clipped.y >= -1.0e-4f, "the floor eats the downward part");

    // Free air: no planes at all.
    m2Transform sky = {{-5.0, 5.0}, {1.0f, 0.0f}};
    CHECK(m2World_CollideMover(world, &mover, sky, all, NULL, 0) == 0, "clear air is clear");

    // One-way shelf: standing under it collects nothing, standing on
    // it collects the shelf.
    m2BodyDef cd = m2DefaultBodyDef();
    cd.position = (m2Pos2){-4.0, 2.0};
    m2BodyId shelfBody = NewBody(world, &cd);
    m2Vec2 pts[5] = {{2.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}, {-1.0f, 0.0f}, {-2.0f, 0.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    NewChain(world, shelfBody, &chain);
    m2Transform under = {{-4.5, 1.3}, {1.0f, 0.0f}};
    CHECK(m2World_CollideMover(world, &mover, under, all, NULL, 0) == 0,
          "under the shelf the mover is a ghost");
    m2Transform standing = {{-4.5, 2.71}, {1.0f, 0.0f}}; // mid-link, one plane
    CHECK(m2World_CollideMover(world, &mover, standing, all, NULL, 0) == 1,
          "standing on it collects the shelf plane");

    m2DestroyWorld(world);
}

static void TestRayClosest(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);

    // Three walls along +x; the ray must pick the nearest.
    AddStaticBox(world, 8.0, 0.0, 0.5, 2.0);
    m2ShapeId nearWall = AddStaticBox(world, 4.0, 0.0, 0.5, 2.0);
    AddStaticBox(world, 12.0, 0.0, 0.5, 2.0);

    CastResult hit =
        RayClosest(world, (m2Pos2){0.0, 0.0}, (m2Vec2){20.0f, 0.0f}, m2DefaultQueryFilter());
    CHECK(hit.hit, "ray hits");
    CHECK(SameShape(hit.shapeId, nearWall), "closest wall wins");
    // Wall face at x = 3.5, ray length 20: fraction = 0.175 exactly.
    CHECK(hit.fraction == 0.175f, "box fraction is analytically exact");
    CHECK(hit.normal.x == -1.0f && hit.normal.y == 0.0f, "face normal points back");
    double px = hit.point.x - 3.5;
    CHECK(px > -1.0e-6 && px < 1.0e-6 && hit.point.y == 0.0, "hit point lands on the face");

    // A miss stays a miss.
    CastResult miss =
        RayClosest(world, (m2Pos2){0.0, 10.0}, (m2Vec2){20.0f, 0.0f}, m2DefaultQueryFilter());
    CHECK(!miss.hit, "ray over the walls misses");

    // Circle fraction: center (4,-6) r=1, vertical ray from (4,-3)
    // (below the wall) down 10: hits at y=-5, fraction 0.2.
    AddStaticCircle(world, 4.0, -6.0, 1.0f);
    CastResult round =
        RayClosest(world, (m2Pos2){4.0, -3.0}, (m2Vec2){0.0f, -10.0f}, m2DefaultQueryFilter());
    CHECK(round.hit, "circle hit");
    CHECK(round.fraction == 0.2f, "circle fraction is analytically exact");
    CHECK(round.normal.y == 1.0f, "circle normal points up");

    m2DestroyWorld(world);
}

static void TestRayGeometries(void)
{
    // Capsule and segment kernels answer too.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){0.0, 0.0};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Capsule capsule = {{-1.0f, 0.0f}, {1.0f, 0.0f}, 0.5f};
    NewCapsuleShape(world, body, &sd, &capsule);

    CastResult hit =
        RayClosest(world, (m2Pos2){0.0, 5.0}, (m2Vec2){0.0f, -10.0f}, m2DefaultQueryFilter());
    CHECK(hit.hit, "capsule hit");
    CHECK(hit.fraction == 0.45f, "capsule top at y=0.5: fraction exact");

    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){10.0, 0.0};
    m2BodyId ground = NewBody(world, &gd);
    m2Segment segment = {{-2.0f, 0.0f}, {2.0f, 0.0f}};
    NewSegmentShape(world, ground, &sd, &segment);

    CastResult seg =
        RayClosest(world, (m2Pos2){10.0, 3.0}, (m2Vec2){0.0f, -6.0f}, m2DefaultQueryFilter());
    CHECK(seg.hit, "segment hit");
    CHECK(seg.fraction == 0.5f, "segment fraction exact");

    m2DestroyWorld(world);
}

static void TestRayFarFromOrigin(void)
{
    // The f64 discipline: the same cast, 3e5 meters out, same numbers.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    double bx = 3.0e5;
    AddStaticBox(world, bx + 4.0, 0.0, 0.5, 2.0);
    CastResult hit =
        RayClosest(world, (m2Pos2){bx, 0.0}, (m2Vec2){20.0f, 0.0f}, m2DefaultQueryFilter());
    CHECK(hit.hit, "far cast hits");
    CHECK(hit.fraction == 0.175f, "far fraction identical to the origin scene");
    double farPx = hit.point.x - (bx + 3.5);
    CHECK(farPx > -1.0e-5 && farPx < 1.0e-5, "far hit point exact in f64");

    m2DestroyWorld(world);
}

static void TestFarAndLongRaysAtRoundShapes(void)
{
    // A ray from far away, or a very long one, at a circle and a capsule
    // hits the face it crosses: the normal points back along the ray and
    // the fraction is where that face lies, never 0 at the ray's origin.
    const double backs[] = {1.0e9, 1.0e10, 1.0e15, 1.0e18, 10.0};
    const float lengths[] = {2.0e9f, 2.0e10f, 2.0e15f, 2.0e18f, 1.0e20f};
    for (int32_t kind = 0; kind < 2; ++kind)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, 1.0f};
        m2Capsule capsule = {{0.0f, -1.0f}, {0.0f, 1.0f}, 0.2f};
        double face = kind == 0 ? 0.99498743710662 : 0.2; // where y = 0.1 crosses the shape
        if (kind == 0)
        {
            NewCircleShape(world, body, &sd, &circle);
        }
        else
        {
            NewCapsuleShape(world, body, &sd, &capsule);
        }
        for (int32_t k = 0; k < 5; ++k)
        {
            CastResult hit = RayClosest(world, (m2Pos2){-backs[k], 0.1}, (m2Vec2){lengths[k], 0.0f},
                                        m2DefaultQueryFilter());
            double expected = (backs[k] - face) / (double)lengths[k];
            double error = (double)hit.fraction - expected;
            CHECK(hit.hit && hit.normal.x < -0.9f && hit.fraction > 0.0f &&
                      error < 1.0e-6 * expected && error > -1.0e-6 * expected,
                  kind == 0 ? "a far or long ray hits the circle's near face"
                            : "a far or long ray hits the capsule's near face");
        }
        m2DestroyWorld(world);
    }
}

static void TestRayFromTheSurfaceHitsAtZero(void)
{
    // An origin one float step outside a unit circle, aimed in: the root
    // rounds a few ulps below 0 unless it is held there.
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 1.0f};
    NewCircleShape(world, body, &sd, &circle);
    m2Pos2 origin = {(double)-0x1.b9c784p-1f, (double)0x1.02cb9cp-1f};
    m2Vec2 translation = {0x1.664cdap+0f, 0x1.a4ae84p-2f};
    CastResult hit = RayClosest(world, origin, translation, m2DefaultQueryFilter());
    CHECK(hit.hit && hit.fraction == 0.0f, "a ray from the surface hits at a fraction of 0");
    m2DestroyWorld(world);
}

static void TestOverlap(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);

    m2ShapeId a = AddStaticBox(world, 0.0, 0.0, 0.5, 0.5);
    m2ShapeId b = AddStaticBox(world, 2.0, 0.0, 0.5, 0.5);
    m2ShapeId c = AddStaticCircle(world, 4.0, 0.0, 0.5f);
    AddStaticBox(world, 40.0, 0.0, 0.5, 0.5); // far away

    m2ShapeId results[8];
    int32_t total = m2World_OverlapAabb(world, (m2WorldAabb){{-1.0, -1.0}, {4.2, 1.0}},
                                        m2DefaultQueryFilter(), results, 8);
    CHECK(total == 3, "overlap finds exactly the three");
    CHECK(SameShape(results[0], a) && SameShape(results[1], b) && SameShape(results[2], c),
          "overlap order is canonical (creation order)");

    // Truthful total under a tight capacity; the kept ones are the
    // lowest indices.
    m2ShapeId two[2];
    int32_t clamped = m2World_OverlapAabb(world, (m2WorldAabb){{-1.0, -1.0}, {4.2, 1.0}},
                                          m2DefaultQueryFilter(), two, 2);
    CHECK(clamped == 3, "total reported even beyond capacity");
    CHECK(SameShape(two[0], a) && SameShape(two[1], b), "capacity keeps the canonical head");

    // Empty region.
    int32_t none = m2World_OverlapAabb(world, (m2WorldAabb){{100.0, 100.0}, {101.0, 101.0}},
                                       m2DefaultQueryFilter(), results, 8);
    CHECK(none == 0, "empty region reports zero");

    m2DestroyWorld(world);
}

static void TestQueriesAreReadOnly(void)
{
    // A query storm between steps must not move the simulation hash.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    for (int32_t i = 0; i < 8; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-3.0 + 0.9 * (double)i, 1.0 + 0.5 * (double)(i % 3)};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, 0.3f};
        NewCircleShape(world, body, &sd, &circle);
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    uint64_t before = m2World_Hash(world);
    m2ShapeId results[32];
    for (int32_t i = 0; i < 50; ++i)
    {
        RayClosest(world, (m2Pos2){-5.0 + 0.2 * (double)i, 3.0}, (m2Vec2){0.3f, -6.0f},
                   m2DefaultQueryFilter());
        m2World_OverlapAabb(world, (m2WorldAabb){{-4.0, -1.0}, {0.1 * (double)i, 2.0}},
                            m2DefaultQueryFilter(), results, 32);
    }
    CHECK(m2World_Hash(world) == before, "queries never touch simulation state");

    uint64_t hashesA[20];
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        hashesA[i] = m2World_Hash(world);
    }
    m2DestroyWorld(world);

    // Same scene, no query storm: identical trajectory.
    world = NewWorld(&def);
    floor = NewBody(world, &fd);
    NewPolygonShape(world, floor, &fs, &slab);
    for (int32_t i = 0; i < 8; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-3.0 + 0.9 * (double)i, 1.0 + 0.5 * (double)(i % 3)};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, 0.3f};
        NewCircleShape(world, body, &sd, &circle);
    }
    for (int32_t i = 0; i < 50; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    uint64_t tail = m2World_Hash(world);
    CHECK(tail == hashesA[19], "trajectory with and without queries is identical");
    m2DestroyWorld(world);
}

static void TestQueryFilters(void)
{
    // A filtered ray sees only what its mask allows; the overlap list
    // shrinks the same way; the default filter behaves as before.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){4.0, 0.0};
    m2BodyId wallBody = NewBody(world, &bd);
    m2ShapeDef wallShape = m2DefaultShapeDef();
    wallShape.categoryBits = 0x2; // "wall"
    m2Polygon wall = m2MakeBox(0.5, 2.0f);
    m2ShapeId wallId = NewPolygonShape(world, wallBody, &wallShape, &wall);

    bd.position = (m2Pos2){2.0, 0.0};
    m2BodyId ghostBody = NewBody(world, &bd);
    m2ShapeDef ghostShape = m2DefaultShapeDef();
    ghostShape.categoryBits = 0x4; // "ghost"
    m2Circle ghost = {{0.0f, 0.0f}, 0.4f};
    NewCircleShape(world, ghostBody, &ghostShape, &ghost);

    // Walls-only ray passes through the ghost and hits the wall.
    m2QueryFilter wallsOnly = {1u, 0x2u, false};
    CastResult hit = RayClosest(world, (m2Pos2){0.0, 0.0}, (m2Vec2){10.0f, 0.0f}, wallsOnly);
    CHECK(hit.hit && hit.shapeId.index1 == wallId.index1, "filtered ray skips the ghost");

    // The default filter hits the ghost first.
    CastResult any =
        RayClosest(world, (m2Pos2){0.0, 0.0}, (m2Vec2){10.0f, 0.0f}, m2DefaultQueryFilter());
    CHECK(any.hit && any.shapeId.index1 != wallId.index1, "default filter sees everything");

    m2ShapeId results[4];
    int32_t total =
        m2World_OverlapAabb(world, (m2WorldAabb){{0.0, -1.0}, {5.0, 1.0}}, wallsOnly, results, 4);
    CHECK(total == 1 && results[0].index1 == wallId.index1, "filtered overlap lists walls only");

    m2DestroyWorld(world);
}

static void TestContactData(void)
{
    // A box resting on a slab reports one touching contact with an
    // upward normal and load-bearing impulses.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(5.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.45};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, box, &sd, &unit);

    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    m2ContactData data[4];
    int32_t total = m2World_GetContactData(world, data, 4);
    CHECK(total == 1, "one touching contact");
    CHECK(data[0].pointCount == 2, "box on slab carries two points");
    float ny = data[0].normal.y;
    CHECK(ny == 1.0f || ny == -1.0f, "contact normal is vertical");
    CHECK(data[0].normalImpulses[0] > 0.0f && data[0].normalImpulses[1] > 0.0f,
          "the contact carries the box's weight");

    // Capacity clamp stays truthful.
    CHECK(m2World_GetContactData(world, data, 0) == 1, "total reported beyond capacity");
    CHECK(m2World_GetContactData(world, NULL, 0) == 1,
          "a null array with a capacity of 0 measures");

    m2DestroyWorld(world);
}

// Surface types: a shape's material id reads back from its def and its
// setter, every cast's hit carries the struck shape's, a miss carries 0,
// the contact data carries both shapes', and a chain gives every link
// one or each link its own.
static void TestMaterialIds(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef grass = m2DefaultShapeDef();
    CHECK(grass.materialId == 0, "a shape has no surface type by default");
    grass.materialId = 11;
    grass.userData = 99;
    m2Polygon slab = m2MakeBox(5.0f, 0.5f);
    m2ShapeId floor = NewPolygonShape(world, ground, &grass, &slab);
    CHECK(m2Shape_GetMaterialId(world, floor) == 11 && m2Shape_GetUserData(world, floor) == 99,
          "the def's surface type reads back, apart from its user data");

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.45};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef metal = m2DefaultShapeDef();
    metal.materialId = 0xFFFFFFFF00000001ull;
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    m2ShapeId crate = NewPolygonShape(world, box, &metal, &unit);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2ContactData data;
    CHECK(m2World_GetContactData(world, &data, 1) == 1, "the crate rests on the floor");
    bool floorIsA = SameShape(data.shapeIdA, floor);
    CHECK((floorIsA ? data.materialIdA : data.materialIdB) == 11 &&
              (floorIsA ? data.materialIdB : data.materialIdA) == 0xFFFFFFFF00000001ull,
          "the contact data carries both shapes' surface types");

    m2QueryFilter all = m2DefaultQueryFilter();
    m2CastHit hit;
    CHECK(m2World_CastRayClosest(world, (m2Pos2){3.0, 2.0}, (m2Vec2){0.0f, -4.0f}, all, &hit) &&
              SameShape(hit.shapeId, floor) && hit.materialId == 11,
          "a ray's hit carries the floor's surface type");
    m2Shape_SetMaterialId(world, floor, 12);
    CHECK(m2Shape_GetMaterialId(world, floor) == 12, "the set surface type reads back");
    CHECK(m2World_CastRayClosest(world, (m2Pos2){3.0, 2.0}, (m2Vec2){0.0f, -4.0f}, all, &hit) &&
              hit.materialId == 12,
          "and the next cast carries it");
    CHECK(m2Shape_CastRay(world, crate, (m2Pos2){0.0, 3.0}, (m2Vec2){0.0f, -4.0f}, &hit) &&
              hit.materialId == 0xFFFFFFFF00000001ull,
          "so does a ray at one shape");
    m2Circle probe = {{0.0f, 0.0f}, 0.1f};
    m2Transform from = {{-3.0, 2.0}, {1.0f, 0.0f}};
    CHECK(m2World_CastCircleClosest(world, &probe, from, (m2Vec2){0.0f, -4.0f}, all, &hit) &&
              hit.materialId == 12,
          "so does a sweep");
    m2CastHit hits[4];
    int32_t count =
        m2World_CastRayAll(world, (m2Pos2){0.0, 3.0}, (m2Vec2){0.0f, -4.0f}, all, hits, 4);
    CHECK(count == 2 && hits[0].materialId == 0xFFFFFFFF00000001ull && hits[1].materialId == 12,
          "every hit of a list carries its own shape's");
    hit.materialId = 5;
    CHECK(!m2World_CastRayClosest(world, (m2Pos2){0.0, 9.0}, (m2Vec2){0.0f, 1.0f}, all, &hit) &&
              hit.materialId == 0,
          "a miss carries 0");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2ShapeId stale = {floor.index1, floor.generation + 1};
    m2Shape_SetMaterialId(world, stale, 3);
    CHECK(m2Shape_GetMaterialId(world, stale) == 0 &&
              m2World_GetCounters(world).misuseCount == misuse + 2 &&
              m2Shape_GetMaterialId(world, floor) == 12,
          "a stale id changes nothing, reads 0 and counts one misuse each way");

    m2Vec2 points[6] = {{-6.0f, 3.0f}, {-4.0f, 3.0f}, {-2.0f, 3.0f},
                        {0.0f, 3.0f},  {2.0f, 3.0f},  {4.0f, 3.0f}};
    m2SurfaceMaterial kinds[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        kinds[i] = m2DefaultSurfaceMaterial();
        kinds[i].friction = 0.1f * (float)(i + 1);
        kinds[i].restitution = 0.2f * (float)i;
        kinds[i].rollingResistance = 0.05f * (float)i;
        kinds[i].tangentSpeed = (float)i - 1.0f;
        kinds[i].materialId = 21u + (uint64_t)i;
    }
    m2SurfaceMaterial plain = m2DefaultSurfaceMaterial();
    CHECK(plain.friction == 0.6f && plain.restitution == 0.0f && plain.rollingResistance == 0.0f &&
              plain.tangentSpeed == 0.0f && plain.materialId == 0,
          "the default material is the default shape def's");
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = points;
    cd.count = 6;
    cd.materialId = 20;
    m2BodyDef chainBody = m2DefaultBodyDef();
    m2ChainId chain = m2_nullChainId;
    cd.materials = kinds;
    cd.materialCount = 2;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) == m2_errorInvalid,
          "a chain with one material too few is refused");
    cd.materialCount = 0;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) == m2_errorInvalid,
          "and so is a list without its count");
    cd.materialCount = 3;
    kinds[1].friction = NAN;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) != m2_success &&
              chain.index1 == 0,
          "and a list with a bad friction");
    kinds[1].friction = 0.2f;
    kinds[2].tangentSpeed = M2_SPEED_LIMIT * 2.0f;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) != m2_success &&
              chain.index1 == 0,
          "or a bad tangent speed");
    kinds[2].tangentSpeed = 1.0f;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) == m2_success,
          "a chain with one material per link is made");
    m2ShapeId links[3];
    CHECK(m2Chain_GetShapes(world, chain, links, 3) == 3, "it has three links");
    bool each = true;
    for (int32_t i = 0; i < 3; ++i)
    {
        // The links list in slot order, which is link order here.
        each = each && m2Shape_GetMaterialId(world, links[i]) == kinds[i].materialId &&
               m2Shape_GetFriction(world, links[i]) == kinds[i].friction &&
               m2Shape_GetRestitution(world, links[i]) == kinds[i].restitution &&
               m2Shape_GetRollingResistance(world, links[i]) == kinds[i].rollingResistance &&
               m2Shape_GetTangentSpeed(world, links[i]) == kinds[i].tangentSpeed;
    }
    CHECK(each, "each link takes its own material");
    m2DestroyWorld(world);
}

static void TestAllHitsBeyondSixtyFour(void)
{
    // A ray through 100 thin posts: every hit fits a 128-entry array,
    // so all 100 come back in order, none dropped.
    enum
    {
        POSTS = 100
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = POSTS + 4;
    def.shapeCapacity = POSTS + 4;
    m2World* world = NewWorld(&def);
    for (int32_t i = 0; i < POSTS; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){1.0 + (double)i, 0.0};
        m2BodyId post = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(0.1f, 1.0f);
        NewPolygonShape(world, post, &sd, &slab);
    }
    static m2CastHit hits[128];
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2Transform pose = {{0.0, 0.0}, {1.0f, 0.0f}};
    int32_t rays =
        m2World_CastRayAll(world, (m2Pos2){0.0, 0.0}, (m2Vec2){(float)POSTS + 1.0f, 0.0f},
                           m2DefaultQueryFilter(), hits, 128);
    bool ordered = true;
    for (int32_t i = 1; i < rays && i < 128; ++i)
    {
        ordered = ordered && hits[i - 1].fraction < hits[i].fraction;
    }
    CHECK(rays == POSTS && ordered, "a ray keeps all 100 hits in order");
    int32_t circles = m2World_CastCircleAll(world, &ball, pose, (m2Vec2){(float)POSTS + 1.0f, 0.0f},
                                            m2DefaultQueryFilter(), hits, 128);
    CHECK(circles == POSTS && hits[99].shapeId.index1 != 0, "a swept circle keeps all 100 too");
    m2DestroyWorld(world);
}

// Whether a list of hits names the expected shapes, in order.
static bool HitsAre(const m2CastHit* hits, const m2ShapeId* want, int32_t count)
{
    bool same = true;
    for (int32_t i = 0; i < count; ++i)
    {
        same = same && SameShape(hits[i].shapeId, want[i]);
    }
    return same;
}

// The kept hits come out in ascending (fraction, shape slot) order, at
// every capacity, whatever order the tree offers them in. A ray each way
// along a row of posts meets them nearest first one way and farthest first
// the other, and a twin post where another stands ties on the fraction and
// follows it, being in the higher slot.
static void TestAllHitsSortWhateverTheTreeOffers(void)
{
    enum
    {
        POSTS = 8,
        HITS = POSTS + 1
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = HITS;
    def.shapeCapacity = HITS;
    m2World* world = NewWorld(&def);
    m2QueryFilter all = m2DefaultQueryFilter();
    m2ShapeId posts[POSTS];
    for (int32_t i = 0; i < POSTS; ++i)
    {
        posts[i] = AddStaticBox(world, 1.0 + (double)i, 0.0, 0.1f, 1.0f);
    }
    m2ShapeId twin = AddStaticBox(world, 4.0, 0.0, 0.1f, 1.0f); // where posts[3] stands
    m2ShapeId east[HITS];
    m2ShapeId west[HITS];
    for (int32_t i = 0, e = 0, w = 0; i < POSTS; ++i)
    {
        east[e++] = posts[i];
        west[w++] = posts[POSTS - 1 - i];
        if (i == 3)
        {
            east[e++] = twin;
        }
        if (POSTS - 1 - i == 3)
        {
            west[w++] = twin;
        }
    }

    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    for (int32_t dir = 0; dir < 2; ++dir)
    {
        const m2ShapeId* want = dir == 0 ? east : west;
        m2Transform pose = {{dir == 0 ? 0.0 : (double)POSTS + 1.0, 0.0}, {1.0f, 0.0f}};
        m2Vec2 path = {dir == 0 ? (float)POSTS + 1.0f : -((float)POSTS + 1.0f), 0.0f};
        bool sorted = true;
        for (int32_t capacity = 1; capacity <= HITS; ++capacity)
        {
            m2CastHit rays[HITS];
            m2CastHit sweeps[HITS];
            int32_t rayCount = m2World_CastRayAll(world, pose.p, path, all, rays, capacity);
            int32_t sweepCount =
                m2World_CastCircleAll(world, &ball, pose, path, all, sweeps, capacity);
            sorted = sorted && rayCount == HITS && sweepCount == HITS &&
                     HitsAre(rays, want, capacity) && HitsAre(sweeps, want, capacity);
        }
        CHECK(sorted, dir == 0 ? "eastward casts keep the nearest hits, the twin after its post"
                               : "westward casts keep the nearest hits, the twin after its post");
    }
    m2DestroyWorld(world);
}

// A closest cast walks the static tree before the dynamic one, so a static
// box offers its hit first. A dynamic twin in the lower slot, standing where
// it stands, ties on the fraction and still wins; with the slots the other
// way round the static box keeps it.
static void TestClosestTiesWhateverTheTreeOrder(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2Capsule pill = {{-0.1f, 0.0f}, {0.1f, 0.0f}, 0.2f};
    m2Polygon block = m2MakeBox(0.2f, 0.2f);
    m2Transform start = {{0.0, 0.0}, {1.0f, 0.0f}};
    m2Vec2 path = {8.0f, 0.0f};
    for (int32_t dynamicFirst = 1; dynamicFirst >= 0; --dynamicFirst)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){4.0, 0.0};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.5f, 1.0f);
        m2ShapeId shapes[2];
        for (int32_t i = 0; i < 2; ++i)
        {
            bd.type = (i == 0) == (dynamicFirst != 0) ? m2_dynamicBody : m2_staticBody;
            shapes[i] = NewPolygonShape(world, NewBody(world, &bd), &sd, &box);
        }
        m2CastHit ray;
        m2CastHit circle;
        m2CastHit capsule;
        m2CastHit polygon;
        bool hits = m2World_CastRayClosest(world, start.p, path, all, &ray) &&
                    m2World_CastCircleClosest(world, &ball, start, path, all, &circle) &&
                    m2World_CastCapsuleClosest(world, &pill, start, path, all, &capsule) &&
                    m2World_CastPolygonClosest(world, &block, start, path, all, &polygon);
        CHECK(hits && SameShape(ray.shapeId, shapes[0]) && SameShape(circle.shapeId, shapes[0]) &&
                  SameShape(capsule.shapeId, shapes[0]) && SameShape(polygon.shapeId, shapes[0]),
              dynamicFirst != 0 ? "a dynamic box in the lower slot wins the tie"
                                : "a static box in the lower slot keeps the tie");
        m2DestroyWorld(world);
    }
}

// What a query's tree walk reaches but must not report: a shape its filter
// does not see, a shape whose box it crosses but whose body it misses, a
// shape it slides along or moves away from, and a chain link it touches
// from the ghost side. An all-hits sweep that
// starts inside a shape reports it at fraction 0, with a zero normal, at
// the sweep's start.
static void TestQueriesPassOverWhatTheyMustNotSee(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2QueryFilter all = m2DefaultQueryFilter();
    m2QueryFilter blind = all;
    blind.maskBits = 0;
    m2ShapeId disc = AddStaticCircle(world, 0.0, 0.0, 1.0f);

    m2Circle ball = {{0.0f, 0.0f}, 0.2f};
    m2Transform west = {{-3.0, 0.0}, {1.0f, 0.0f}};
    m2Vec2 east = {6.0f, 0.0f};
    m2CastHit hit;
    m2CastHit hits[2];
    CHECK(m2World_OverlapCircle(world, &ball, (m2Transform){{0.0, 0.0}, {1.0f, 0.0f}}, all, NULL,
                                0) == 1 &&
              m2World_CastCircleClosest(world, &ball, west, east, all, &hit) &&
              m2World_CastRayAll(world, west.p, east, all, NULL, 0) == 1 &&
              m2World_CastCircleAll(world, &ball, west, east, all, NULL, 0) == 1,
          "the disc stands in every query's way");
    CHECK(m2World_OverlapCircle(world, &ball, (m2Transform){{0.0, 0.0}, {1.0f, 0.0f}}, blind, NULL,
                                0) == 0 &&
              !m2World_CastCircleClosest(world, &ball, west, east, blind, &hit) &&
              m2World_CastRayAll(world, west.p, east, blind, NULL, 0) == 0 &&
              m2World_CastCircleAll(world, &ball, west, east, blind, NULL, 0) == 0,
          "a filter that sees nothing finds nothing");

    // Past the disc's rim, inside its box: x + y = 1.6 is 1.13 from its center.
    m2Circle speck = {{0.0f, 0.0f}, 0.05f};
    m2Transform corner = {{2.0, -0.4}, {1.0f, 0.0f}};
    m2Vec2 across = {-2.4f, 2.4f};
    m2Circle chip = {{0.0f, 0.0f}, 0.1f};
    CHECK(m2World_CastRayAll(world, corner.p, across, all, NULL, 0) == 0 &&
              m2World_CastCircleAll(world, &speck, corner, across, all, NULL, 0) == 0 &&
              m2World_OverlapCircle(world, &chip, (m2Transform){{0.8, 0.8}, {1.0f, 0.0f}}, all,
                                    NULL, 0) == 0,
          "crossing the disc's box past its rim is a miss");
    CHECK(!m2World_CastCircleClosest(world, &speck, corner, across, all, &hit),
          "for the closest sweep too");

    // A ceiling 5 cm above a sweep's path and a post just behind its start,
    // both inside the sweep's box: the ball slides along the one and moves
    // away from the other, so it hits neither.
    AddStaticBox(world, 0.0, 10.35, 5.0f, 0.1f);
    AddStaticCircle(world, -3.35, 10.0, 0.1f);
    m2Transform under = {{-3.0, 10.0}, {1.0f, 0.0f}};
    CHECK(!m2World_CastCircleClosest(world, &ball, under, east, all, &hit) &&
              m2World_CastCircleAll(world, &ball, under, east, all, NULL, 0) == 0,
          "a sweep that slides along a shape or leaves it is a miss");

    m2Transform inside = {{0.25, 0.0}, {1.0f, 0.0f}};
    CHECK(m2World_CastCircleAll(world, &ball, inside, east, all, hits, 2) == 1 &&
              SameShape(hits[0].shapeId, disc) && hits[0].fraction == 0.0f &&
              hits[0].normal.x == 0.0f && hits[0].normal.y == 0.0f && hits[0].point.x == 0.25 &&
              hits[0].point.y == 0.0,
          "a sweep from inside reports the disc where it starts");

    // A shelf whose solid side faces up, as in TestAllHits.
    m2BodyDef cd = m2DefaultBodyDef();
    cd.position = (m2Pos2){20.0, 0.0};
    m2BodyId shelfBody = NewBody(world, &cd);
    m2Vec2 pts[5] = {{2.5f, 2.0f}, {1.2f, 2.0f}, {0.0f, 2.0f}, {-1.2f, 2.0f}, {-2.5f, 2.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    NewChain(world, shelfBody, &chain);
    m2Circle pebble = {{0.0f, 0.0f}, 0.3f};
    CHECK(m2World_OverlapCircle(world, &pebble, (m2Transform){{20.6, 2.2}, {1.0f, 0.0f}}, all, NULL,
                                0) == 1,
          "a circle on the shelf's solid side touches its link");
    CHECK(m2World_OverlapCircle(world, &pebble, (m2Transform){{20.6, 1.8}, {1.0f, 0.0f}}, all, NULL,
                                0) == 0,
          "a circle on the ghost side touches nothing");

    m2DestroyWorld(world);
}

// A sensor blocks nothing in the step, so closest casts and the mover
// pass over it unless the filter asks it to block, while casts that list
// every hit and overlaps report it, marked as a sensor.
static void TestSensorsDoNotBlock(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2ShapeId wall = AddStaticBox(world, 6.0, 0.0, 0.5f, 2.0f);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){3.0, 0.0};
    m2BodyId zoneBody = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.isSensor = true;
    m2Polygon zoneBox = m2MakeBox(1.0f, 2.0f);
    m2ShapeId zone = NewPolygonShape(world, zoneBody, &sd, &zoneBox);
    m2QueryFilter passing = m2DefaultQueryFilter();
    m2QueryFilter blocking = passing;
    blocking.sensorsBlock = true;
    CHECK(!passing.sensorsBlock, "the default filter lets sensors pass");

    m2Pos2 origin = {0.0, 0.0};
    m2Vec2 east = {10.0f, 0.0f};
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    m2Transform pose = {origin, {1.0f, 0.0f}};
    m2CastHit hit;
    CHECK(m2World_CastRayClosest(world, origin, east, passing, &hit) &&
              SameShape(hit.shapeId, wall) && !hit.isSensor,
          "a closest ray passes the trigger zone and stops at the wall");
    CHECK(m2World_CastCircleClosest(world, &ball, pose, east, passing, &hit) &&
              SameShape(hit.shapeId, wall) && !hit.isSensor,
          "and so does a closest sweep");
    CHECK(m2World_CastRayClosest(world, origin, east, blocking, &hit) &&
              SameShape(hit.shapeId, zone) && hit.isSensor && hit.fraction > 0.19f &&
              hit.fraction < 0.21f,
          "a filter that lets sensors block stops the ray at the zone, marked");
    CHECK(m2World_CastCircleClosest(world, &ball, pose, east, blocking, &hit) &&
              SameShape(hit.shapeId, zone) && hit.isSensor,
          "and the sweep");
    CHECK(m2Shape_CastRay(world, zone, origin, east, &hit) && hit.isSensor,
          "a ray at the zone itself marks it as a sensor");

    m2CastHit hits[4];
    CHECK(m2World_CastRayAll(world, origin, east, passing, hits, 4) == 2 &&
              SameShape(hits[0].shapeId, zone) && hits[0].isSensor &&
              SameShape(hits[1].shapeId, wall) && !hits[1].isSensor,
          "every hit along a ray names the zone it passed before the wall");
    CHECK(m2World_CastCircleAll(world, &ball, pose, east, passing, hits, 4) == 2 &&
              SameShape(hits[0].shapeId, zone) && hits[0].isSensor && !hits[1].isSensor,
          "and so does every hit along a sweep");
    m2ShapeId found[2];
    m2Transform inZone = {{3.0, 0.0}, {1.0f, 0.0f}};
    CHECK(m2World_OverlapCircle(world, &ball, inZone, passing, found, 2) == 1 &&
              SameShape(found[0], zone) && m2Shape_IsSensor(world, found[0]),
          "an overlap lists the zone, which reads as a sensor");

    m2Capsule pill = {{0.0f, -0.3f}, {0.0f, 0.3f}, 0.25f};
    m2Transform atZone = {{1.74, 0.0}, {1.0f, 0.0f}};
    m2MoverPlane planes[2];
    CHECK(m2World_CollideMover(world, &pill, atZone, passing, planes, 2) == 0,
          "a character mover at the zone's edge meets no plane");
    CHECK(m2World_CollideMover(world, &pill, atZone, blocking, planes, 2) == 1 &&
              SameShape(planes[0].shapeId, zone) && planes[0].normal.x < -0.99f,
          "unless the filter lets sensors block");
    m2DestroyWorld(world);
}

// A ray that starts inside a rounded polygon hits where it starts, with
// no normal, like every other solid shape; from outside it meets the
// rounded corner.
static void TestRayInsideRoundedPolygon(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2Vec2 square[4] = {{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};
    m2Polygon rounded = MakePolygon(square, 4, 0.5f);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2ShapeId shape = NewPolygonShape(world, body, &sd, &rounded);
    CastResult inside = ShapeRay(world, shape, (m2Pos2){0.0, 0.0}, (m2Vec2){5.0f, 0.0f});
    CHECK(inside.hit && inside.fraction == 0.0f, "a ray from inside hits at its start");
    CHECK(inside.normal.x == 0.0f && inside.normal.y == 0.0f, "with no normal");
    CastResult corner = ShapeRay(world, shape, (m2Pos2){3.0, 3.0}, (m2Vec2){-3.0f, -3.0f});
    double expected = 1.0 + 0.5 * 0.70710678;
    CHECK(corner.hit && fabs(corner.point.x - expected) < 1.0e-4 &&
              fabs(corner.point.y - expected) < 1.0e-4,
          "a diagonal ray meets the rounded corner");
    CHECK(fabsf(corner.normal.x - 0.70710678f) < 1.0e-4f, "on the corner's normal");
    m2DestroyWorld(world);
}

// A ray that begins on the line that a capsule lies along begins outside of it, as from any
// other side: it meets the near end, or what stands before that, and nothing when it goes
// the other way.
static void TestRayAlongACapsule(void)
{
    static const m2Vec2 s_ways[] = {{1.0f, 0.0f},  {-1.0f, 0.0f}, {0.0f, 1.0f},
                                    {0.0f, -1.0f}, {1.0f, 1.0f},  {-1.0f, 1.0f}};
    m2QueryFilter all = m2DefaultQueryFilter();
    for (int32_t i = 0; i < (int32_t)(sizeof(s_ways) / sizeof(s_ways[0])); ++i)
    {
        m2Vec2 way = s_ways[i];
        float length = sqrtf(way.x * way.x + way.y * way.y);
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Capsule capsule = {{-way.x, -way.y}, way, 0.5f};
        m2ShapeId shape = NewCapsuleShape(world, body, &sd, &capsule);
        m2Pos2 from = {-5.0 * (double)way.x, -5.0 * (double)way.y};
        m2Vec2 on = {10.0f * way.x, 10.0f * way.y};
        CastResult hit = ShapeRay(world, shape, from, on);
        float expected = (4.0f - 0.5f / length) / 10.0f;
        CHECK(hit.hit && fabsf(hit.fraction - expected) < 1.0e-6f, "it meets the near end");
        CHECK(hit.normal.x * way.x + hit.normal.y * way.y < -0.999f * length, "head on");
        CHECK(!ShapeRay(world, shape, from, (m2Vec2){-on.x, -on.y}).hit, "not behind it");
        hit = ShapeRay(world, shape, (m2Pos2){0.0, 0.0}, on);
        CHECK(hit.hit && hit.fraction == 0.0f, "and from within it hits at its start");
        m2Circle post = {{-3.0f * way.x, -3.0f * way.y}, 0.25f};
        m2ShapeId before = NewCircleShape(world, body, &sd, &post);
        hit = RayClosest(world, from, on, all);
        CHECK(hit.hit && hit.shapeId.index1 == before.index1, "what stands before it is met first");
        m2DestroyWorld(world);
    }
}

typedef enum Seam
{
    seam_boxes, // each of a body of its own, turned its own way
    seam_boxesOfOneBody,
    seam_segments,
    seam_segmentsOfOneBody,
    seam_chain,
    seam_count,
} Seam;

static uint32_t s_seamSeed = 1;

static double DrawSeam(double low, double high)
{
    s_seamSeed = s_seamSeed * 1664525u + 1013904223u;
    return low + (high - low) * (double)(s_seamSeed >> 8) / 16777216.0;
}

// A floor through `at`, along `along`.
typedef struct Floor
{
    m2Pos2 at;
    m2Vec2 along;
} Floor;

static m2Pos2 OnFloor(Floor floor, double x, double up)
{
    return (m2Pos2){floor.at.x + x * (double)floor.along.x - up * (double)floor.along.y,
                    floor.at.y + x * (double)floor.along.y + up * (double)floor.along.x};
}

// A place of the world in a body's frame.
static m2Vec2 InBody(m2Pos2 origin, m2Rot q, m2Pos2 p)
{
    double x = p.x - origin.x;
    double y = p.y - origin.y;
    double size = (double)q.c * (double)q.c + (double)q.s * (double)q.s;
    return (m2Vec2){(float)(((double)q.c * x + (double)q.s * y) / size),
                    (float)(((double)q.c * y - (double)q.s * x) / size)};
}

// A piece of the floor from one place on it to another, as deep as h or a line, of a body
// that has its origin somewhere near and is turned in any way.
static void AddPiece(m2World* world, Floor floor, double left, double right, double h)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = OnFloor(floor, DrawSeam(left, right), -DrawSeam(0.0, h));
    bd.rotation = m2MakeRot((float)DrawSeam(-3.0, 3.0));
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Vec2 corners[4] = {InBody(bd.position, bd.rotation, OnFloor(floor, left, -h)),
                         InBody(bd.position, bd.rotation, OnFloor(floor, right, -h)),
                         InBody(bd.position, bd.rotation, OnFloor(floor, right, 0.0)),
                         InBody(bd.position, bd.rotation, OnFloor(floor, left, 0.0))};
    if (h > 0.0)
    {
        m2Polygon box = MakePolygon(corners, 4, 0.0f);
        NewPolygonShape(world, body, &sd, &box);
        return;
    }
    m2Segment segment = {corners[3], corners[2]};
    NewSegmentShape(world, body, &sd, &segment);
}

// Two pieces of one body, or links of a chain, that meet at the body's origin.
static void AddOneBody(m2World* world, Seam seam, Floor floor, float l, float h)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = floor.at;
    bd.rotation = (m2Rot){floor.along.x, floor.along.y};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    if (seam == seam_chain)
    {
        m2Vec2 points[5] = {
            {2.0f * l, 0.0f}, {l, 0.0f}, {0.0f, 0.0f}, {-l, 0.0f}, {-2.0f * l, 0.0f}};
        m2ChainDef cd = m2DefaultChainDef();
        cd.points = points;
        cd.count = 5;
        NewChain(world, body, &cd);
        return;
    }
    for (float x = -l; x < 1.0e-3f * l; x += l)
    {
        m2Vec2 corners[4] = {{x, -h}, {x + l, -h}, {x + l, 0.0f}, {x, 0.0f}};
        m2Polygon box = MakePolygon(corners, 4, 0.0f);
        m2Segment segment = {corners[3], corners[2]};
        if (seam == seam_boxesOfOneBody)
        {
            NewPolygonShape(world, body, &sd, &box);
        }
        else
        {
            NewSegmentShape(world, body, &sd, &segment);
        }
    }
}

static m2World* MakeSeam(Seam seam, Floor floor)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    double l = DrawSeam(0.3, 1.0) * (s_seamSeed % 3 == 0 ? 300.0 : 3.0);
    double h = DrawSeam(0.1, 1.5);
    if (seam == seam_boxes || seam == seam_segments)
    {
        AddPiece(world, floor, -l, 0.0, seam == seam_boxes ? h : 0.0);
        AddPiece(world, floor, 0.0, l, seam == seam_boxes ? h : 0.0);
    }
    else
    {
        AddOneBody(world, seam, floor, (float)l, (float)h);
    }
    return world;
}

static Floor DrawFloor(int32_t i)
{
    double out = i % 3 == 0 ? 5000.0 : 20.0;
    m2Rot q = m2MakeRot(i % 4 == 0 ? 0.0f : (float)DrawSeam(-3.0, 3.0));
    return (Floor){{DrawSeam(-out, out), DrawSeam(-out, out)}, {q.c, q.s}};
}

// A floor has no hole: a ray aimed at the very place where two of its pieces meet hits one of
// them, from any side above, however the floor is turned and wherever it lies. So does the
// ray that lists all it hits, and names no piece twice.
static void TestRayAtASeam(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    for (Seam seam = 0; seam < seam_count; seam = (Seam)(seam + 1))
    {
        int32_t through = 0;
        int32_t unlisted = 0;
        for (int32_t i = 0; i < 300; ++i)
        {
            Floor floor = DrawFloor(i);
            m2World* world = MakeSeam(seam, floor);
            for (int32_t k = 0; k < 20; ++k)
            {
                double far = DrawSeam(0.5, 20.0);
                double lean = k % 2 == 0 ? 0.0 : far * DrawSeam(-3.0, 3.0);
                m2Pos2 from = OnFloor(floor, lean, far);
                m2Vec2 way = {(float)(1.5 * (floor.at.x - from.x)),
                              (float)(1.5 * (floor.at.y - from.y))};
                CastResult hit = RayClosest(world, from, way, all);
                double left = (1.0 - 1.5 * (double)hit.fraction) * far; // above the floor
                through += hit.hit && left > -0.01 ? 0 : 1;
                m2CastHit hits[4] = {0};
                int32_t count = m2World_CastRayAll(world, from, way, all, hits, 4);
                bool isListed = count > 0 && hits[0].shapeId.index1 == hit.shapeId.index1 &&
                                hits[0].fraction == hit.fraction;
                bool isTwice = count > 1 && hits[0].shapeId.index1 == hits[1].shapeId.index1;
                unlisted += isListed && !isTwice ? 0 : 1;
            }
            m2DestroyWorld(world);
        }
        CHECK(through == 0, "no ray goes through where two pieces meet");
        CHECK(unlisted == 0, "and the list begins with the same hit");
    }
}

// A ray a hair beside a wall down to the tile at its foot comes to the tile, not to the wall.
static void TestRayDownAWall(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    int32_t otherwise = 0;
    for (int32_t i = 0; i < 400; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Floor floor = DrawFloor(i);
        // The wall stands on the left of the seam, and its top is high above.
        m2Pos2 foot = floor.at;
        floor.at = OnFloor(floor, 0.0, 30.0);
        AddPiece(world, floor, -1.0, 0.0, 31.0);
        floor.at = foot;
        AddPiece(world, floor, 0.0, 1.0, 1.0);
        for (int32_t k = 0; k < 10; ++k)
        {
            double up = DrawSeam(0.5, 20.0);
            m2Pos2 from = OnFloor(floor, 1.0e-7 * (double)k, up);
            m2Vec2 way = {(float)(2.0 * (floor.at.x - from.x)),
                          (float)(2.0 * (floor.at.y - from.y))};
            CastResult hit = RayClosest(world, from, way, all);
            bool isWithin = hit.hit && hit.normal.x == 0.0f && hit.normal.y == 0.0f;
            bool isFoot = hit.hit && fabsf(hit.fraction - 0.5f) < 0.01f &&
                          hit.normal.x * way.x + hit.normal.y * way.y < 0.0f;
            // By its rounding it may begin within the wall, or come in by its side.
            bool isWall = hit.hit && hit.shapeId.index1 == 1;
            m2CastHit own;
            bool hitsWall = isWall && m2Shape_CastRay(world, hit.shapeId, from, way, &own) &&
                            own.fraction == hit.fraction;
            otherwise += (isFoot && !isWithin) || hitsWall ? 0 : 1;
        }
        m2DestroyWorld(world);
    }
    CHECK(otherwise == 0, "it comes to the foot of the wall");
}

// From the place where a ray met a seam, rays that lead away run free.
static void TestRayAwayFromASeam(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    for (Seam seam = 0; seam < seam_count; seam = (Seam)(seam + 1))
    {
        int32_t stopped = 0;
        for (int32_t i = 0; i < 200; ++i)
        {
            Floor floor = DrawFloor(i);
            m2World* world = MakeSeam(seam, floor);
            for (int32_t k = 0; k < 20; ++k)
            {
                m2Pos2 from = OnFloor(floor, 0.0, 2.0e-7 * (double)(k % 5) * DrawSeam(0.0, 1.0));
                m2Pos2 to = OnFloor(floor, DrawSeam(-9.0, 9.0), DrawSeam(1.0, 9.0));
                m2Vec2 way = {(float)(to.x - from.x), (float)(to.y - from.y)};
                CastResult hit = RayClosest(world, from, way, all);
                if (hit.hit) // then a shape alone says so as well, where the ray begins in it
                {
                    m2CastHit own;
                    stopped += m2Shape_CastRay(world, hit.shapeId, from, way, &own) ? 0 : 1;
                }
            }
            m2DestroyWorld(world);
        }
        CHECK(stopped == 0, "a ray that leads away from a seam is not stopped by it");
    }
}

// A sensor beside a solid shape makes no floor with it: the list names neither.
static void TestSensorMakesNoSeam(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    int32_t apart = 0;
    int32_t listed = 0;
    for (int32_t i = 0; i < 300; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2Rot q = m2MakeRot((float)DrawSeam(-3.0, 3.0));
        for (int32_t side = -1; side <= 1; side += 2)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.position =
                (m2Pos2){0.5 * (double)side * (double)q.c, 0.5 * (double)side * (double)q.s};
            bd.rotation = q;
            m2ShapeDef sd = m2DefaultShapeDef();
            sd.isSensor = side > 0;
            m2Polygon box = m2MakeBox(0.5f, 0.5f);
            NewPolygonShape(world, NewBody(world, &bd), &sd, &box);
        }
        for (int32_t k = 0; k < 20; ++k)
        {
            double up = DrawSeam(1.0, 9.0);
            m2Pos2 from = {-up * (double)q.s, up * (double)q.c};
            m2Vec2 way = {(float)(-2.0 * from.x), (float)(-2.0 * from.y)};
            CastResult closest = RayClosest(world, from, way, all);
            m2CastHit hits[4] = {0};
            int32_t count = m2World_CastRayAll(world, from, way, all, hits, 4);
            bool isListed = false;
            for (int32_t h = 0; h < count; ++h)
            {
                isListed = isListed || !hits[h].isSensor;
            }
            listed += isListed ? 1 : 0;
            apart += isListed == closest.hit ? 0 : 1;
        }
        m2DestroyWorld(world);
    }
    CHECK(listed > 0 && listed < 6000, "some rays pass the wall by a hair, and some hit it");
    CHECK(apart == 0, "the list has the wall when the closest ray has");
}

// A ray that runs along a floor of tiles, a hair above it, passes each of them as it would
// the one of two that meet, and none on its other side. It goes on to the wall.
static void TestRayAlongAFloor(void)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    int32_t stopped = 0;
    for (int32_t i = 0; i < 300; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        Floor floor = {{DrawSeam(-20.0, 20.0), DrawSeam(-20.0, 20.0)}, {1.0f, 0.0f}};
        for (int32_t k = 0; k < 10; ++k)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.position = OnFloor(floor, (double)k + 0.5, -0.5);
            m2ShapeDef sd = m2DefaultShapeDef();
            m2Polygon tile = m2MakeBox(0.5f, 0.5f);
            NewPolygonShape(world, NewBody(world, &bd), &sd, &tile);
        }
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = OnFloor(floor, 11.0, 0.0);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon wall = m2MakeBox(0.5f, 2.0f);
        m2ShapeId last = NewPolygonShape(world, NewBody(world, &bd), &sd, &wall);
        for (int32_t k = 0; k < 10; ++k)
        {
            m2Pos2 from = OnFloor(floor, DrawSeam(0.0, 9.0), 2.0e-7 * (double)(k + 1));
            CastResult hit = RayClosest(world, from, (m2Vec2){20.0f, 0.0f}, all);
            stopped += hit.hit && hit.shapeId.index1 == last.index1 ? 0 : 1;
        }
        m2DestroyWorld(world);
    }
    CHECK(stopped == 0, "no tile stops a ray that runs along above it");
}

enum
{
    CLOSEST_CASTS = 5
};

// Runs every closest cast from origin along translation, each into its own
// hit filled first with a pattern no cast writes, and counts the hits.
static int32_t CastEveryClosest(const m2World* world, m2ShapeId shape, m2Pos2 origin,
                                m2Vec2 translation, m2CastHit* hits)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    m2Capsule rod = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f};
    m2Polygon chip = m2MakeBox(0.25f, 0.25f);
    m2Transform pose = {origin, {1.0f, 0.0f}};
    memset(hits, 0x5A, sizeof(m2CastHit) * CLOSEST_CASTS);
    int32_t count = 0;
    count += m2World_CastRayClosest(world, origin, translation, all, &hits[0]) ? 1 : 0;
    count += m2World_CastCircleClosest(world, &ball, pose, translation, all, &hits[1]) ? 1 : 0;
    count += m2World_CastCapsuleClosest(world, &rod, pose, translation, all, &hits[2]) ? 1 : 0;
    count += m2World_CastPolygonClosest(world, &chip, pose, translation, all, &hits[3]) ? 1 : 0;
    count += m2Shape_CastRay(world, shape, origin, translation, &hits[4]) ? 1 : 0;
    return count;
}

// Whether every field of the count hits is zero, with the null shape id.
static bool HitsZero(const m2CastHit* hits, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        const m2CastHit* h = &hits[i];
        if (h->shapeId.index1 != 0 || h->shapeId.generation != 0 || h->point.x != 0.0 ||
            h->point.y != 0.0 || h->normal.x != 0.0f || h->normal.y != 0.0f ||
            h->fraction != 0.0f || h->isSensor)
        {
            return false;
        }
    }
    return true;
}

// A closest cast says whether it hits and writes the hit. A miss, a
// refusal and a null world leave zeros, so a caller never reads an earlier
// hit as the answer, and a null hitOut is refused as a misuse.
static void TestCastHitOut(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(2.0f, 0.5f);
    m2ShapeId floor = NewPolygonShape(world, ground, &sd, &slab);
    m2Pos2 above = {0.0, 3.0};
    m2Vec2 down = {0.0f, -6.0f};
    m2CastHit hits[CLOSEST_CASTS];

    CHECK(CastEveryClosest(world, floor, above, down, hits) == CLOSEST_CASTS,
          "every cast that hits says so");
    bool wrote = true;
    for (int32_t i = 0; i < CLOSEST_CASTS; ++i)
    {
        wrote = wrote && hits[i].shapeId.index1 == floor.index1 && hits[i].normal.y == 1.0f;
    }
    CHECK(wrote, "and writes the hit");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(CastEveryClosest(world, floor, (m2Pos2){9.0, 3.0}, down, hits) == 0 &&
              HitsZero(hits, CLOSEST_CASTS),
          "a miss leaves zeros");
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "and counts no misuse");

    CHECK(CastEveryClosest(world, floor, (m2Pos2){(double)NAN, 3.0}, down, hits) == 0 &&
              HitsZero(hits, CLOSEST_CASTS),
          "a refused cast leaves zeros");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + CLOSEST_CASTS,
          "each counting one misuse");

    m2ShapeId stale = {floor.index1, floor.generation + 1u};
    m2CastHit staleHit;
    memset(&staleHit, 0x5A, sizeof(staleHit));
    CHECK(!m2Shape_CastRay(world, stale, above, down, &staleHit) && HitsZero(&staleHit, 1),
          "a cast at a stale shape leaves zeros");

    CHECK(CastEveryClosest(NULL, floor, above, down, hits) == 0 && HitsZero(hits, CLOSEST_CASTS),
          "a null world leaves zeros");

    m2QueryFilter all = m2DefaultQueryFilter();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    m2Capsule rod = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f};
    m2Polygon chip = m2MakeBox(0.25f, 0.25f);
    m2Transform pose = {above, {1.0f, 0.0f}};
    misuse = m2World_GetCounters(world).misuseCount;
    CHECK(!m2World_CastRayClosest(world, above, down, all, NULL) &&
              !m2World_CastCircleClosest(world, &ball, pose, down, all, NULL) &&
              !m2World_CastCapsuleClosest(world, &rod, pose, down, all, NULL) &&
              !m2World_CastPolygonClosest(world, &chip, pose, down, all, NULL) &&
              !m2Shape_CastRay(world, floor, above, down, NULL),
          "a null hitOut is refused");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + CLOSEST_CASTS,
          "each counting one misuse");
    m2DestroyWorld(world);
}

// A cast or overlap with a missing shape, or one with a NaN point or an
// infinite radius, is refused before it walks the tree: each counts one
// misuse and finds nothing, though the same call with a sound shape hits.
static void TestMalformedQueryShapesAreRefused(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(2.0f, 0.5f);
    NewPolygonShape(world, ground, &sd, &slab);
    m2QueryFilter all = m2DefaultQueryFilter();
    m2Transform pose = {{0.0, 3.0}, {1.0f, 0.0f}};
    m2Transform onFloor = {{0.0, 0.5}, {1.0f, 0.0f}};
    m2Vec2 down = {0.0f, -6.0f};
    m2Capsule rod = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f};
    m2Polygon chip = m2MakeBox(0.25f, 0.25f);
    m2CastHit hit;
    m2CastHit hits[2];
    m2ShapeId ids[2];
    CHECK(m2World_CastCapsuleClosest(world, &rod, pose, down, all, &hit) &&
              m2World_CastPolygonAll(world, &chip, pose, down, all, hits, 2) == 1 &&
              m2World_OverlapPolygon(world, &chip, onFloor, all, ids, 2) == 1,
          "a sound capsule and polygon find the floor");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(!m2World_CastCapsuleClosest(world, NULL, pose, down, all, &hit) &&
              m2World_CastCapsuleAll(world, NULL, pose, down, all, hits, 2) == 0 &&
              m2World_OverlapCapsule(world, NULL, onFloor, all, ids, 2) == 0,
          "a missing capsule is refused");
    m2Polygon torn = chip;
    torn.vertices[2].x = NAN;
    m2Capsule endless = rod;
    endless.radius = INFINITY;
    CHECK(!m2World_CastPolygonClosest(world, &torn, pose, down, all, &hit) &&
              m2World_CastPolygonAll(world, &torn, pose, down, all, hits, 2) == 0 &&
              m2World_OverlapPolygon(world, &torn, onFloor, all, ids, 2) == 0 &&
              m2World_OverlapCapsule(world, &endless, onFloor, all, ids, 2) == 0,
          "a polygon with a NaN point and a capsule of infinite radius are refused");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 7, "each counting one misuse");
    m2DestroyWorld(world);
}

enum
{
    LIST_CAPACITY = 3
};

// One array for each read that fills a caller list.
typedef struct ListArrays
{
    m2BodyId bodies[LIST_CAPACITY];
    m2JointId joints[LIST_CAPACITY];
    m2JointId bodyJoints[LIST_CAPACITY];
    m2ChainId chains[LIST_CAPACITY];
    m2ShapeId bodyShapes[LIST_CAPACITY];
    m2ShapeId chainShapes[LIST_CAPACITY];
    m2ShapeId sensed[LIST_CAPACITY];
    m2ParticleId particles[LIST_CAPACITY];
    m2ContactData contacts[LIST_CAPACITY];
    m2ShapeId overlaps[4][LIST_CAPACITY];
    m2CastHit hits[4][LIST_CAPACITY];
    m2MoverPlane planes[LIST_CAPACITY];
    m2ParticleId particlesInBox[LIST_CAPACITY];
} ListArrays;

// One of a's arrays, or null when a is null.
#define LIST(array) (a != NULL ? a->array : NULL)

// Runs every list read, the queries at `at`, each into its own array of
// a with the given capacity, or into null arrays when a is null, and
// returns the sum of the totals they report.
static int32_t ReadLists(const m2World* world, m2BodyId body, m2ChainId chain, m2ShapeId sensor,
                         m2Pos2 at, ListArrays* a, int32_t capacity)
{
    m2QueryFilter all = m2DefaultQueryFilter();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    m2Capsule rod = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f};
    m2Polygon chip = m2MakeBox(0.25f, 0.25f);
    m2Transform pose = {at, {1.0f, 0.0f}};
    m2Vec2 down = {0.0f, -1.0f};
    m2WorldAabb box = {{at.x - 1.0, at.y - 1.0}, {at.x + 1.0, at.y + 1.0}};
    int32_t total = 0;
    total += m2World_GetBodies(world, LIST(bodies), capacity);
    total += m2World_GetJoints(world, LIST(joints), capacity);
    total += m2Body_GetJoints(world, body, LIST(bodyJoints), capacity);
    total += m2World_GetChains(world, LIST(chains), capacity);
    total += m2Body_GetShapes(world, body, LIST(bodyShapes), capacity);
    total += m2Chain_GetShapes(world, chain, LIST(chainShapes), capacity);
    total += m2Shape_GetSensorOverlaps(world, sensor, LIST(sensed), capacity);
    total += m2World_GetParticles(world, LIST(particles), capacity);
    total += m2World_GetContactData(world, LIST(contacts), capacity);
    total += m2World_OverlapAabb(world, box, all, LIST(overlaps[0]), capacity);
    total += m2World_OverlapCircle(world, &ball, pose, all, LIST(overlaps[1]), capacity);
    total += m2World_OverlapCapsule(world, &rod, pose, all, LIST(overlaps[2]), capacity);
    total += m2World_OverlapPolygon(world, &chip, pose, all, LIST(overlaps[3]), capacity);
    total += m2World_CastRayAll(world, at, down, all, LIST(hits[0]), capacity);
    total += m2World_CastCircleAll(world, &ball, pose, down, all, LIST(hits[1]), capacity);
    total += m2World_CastCapsuleAll(world, &rod, pose, down, all, LIST(hits[2]), capacity);
    total += m2World_CastPolygonAll(world, &chip, pose, down, all, LIST(hits[3]), capacity);
    total += m2World_CollideMover(world, &rod, pose, all, LIST(planes), capacity);
    total += m2World_OverlapParticlesAabb(world, box, LIST(particlesInBox), capacity);
    return total;
}

#undef LIST

// Runs every list read, the queries at `at`, each into its own array
// filled first with a pattern no read writes.
static void ReadEveryList(const m2World* world, m2BodyId body, m2ChainId chain, m2ShapeId sensor,
                          m2Pos2 at, ListArrays* a)
{
    memset(a, 0x5A, sizeof(*a));
    (void)ReadLists(world, body, chain, sensor, at, a, LIST_CAPACITY);
}

static bool Zeroed(const void* items, size_t bytes)
{
    const unsigned char* b = (const unsigned char*)items;
    for (size_t i = 0; i < bytes; ++i)
    {
        if (b[i] != 0)
        {
            return false;
        }
    }
    return true;
}

#define ZEROED(array) Zeroed((array), sizeof(array))

// How many of the stale id reads' arrays are zeroed.
static int32_t StaleListsZeroed(const ListArrays* a)
{
    return ZEROED(a->bodyJoints) + ZEROED(a->bodyShapes) + ZEROED(a->chainShapes) +
           ZEROED(a->sensed);
}

// How many of the queries' arrays are zeroed.
static int32_t QueryListsZeroed(const ListArrays* a)
{
    int32_t zeroed = ZEROED(a->planes) + ZEROED(a->particlesInBox);
    for (int32_t i = 0; i < 4; ++i)
    {
        zeroed += ZEROED(a->overlaps[i]) + ZEROED(a->hits[i]);
    }
    return zeroed;
}

// A refused list read defines none of its items, so it zeroes the caller's
// array over its whole capacity: an item from an earlier call is never
// read as an answer, and zeroed ids are null ids.
// A world with a body holding a sensor and a chain, for the list reads.
typedef struct ListScene
{
    m2World* world;
    m2BodyId body;
    m2ShapeId sensor;
    m2ChainId chain;
} ListScene;

static ListScene NewListScene(void)
{
    ListScene scene;
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 4;
    scene.world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    scene.body = NewBody(scene.world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.isSensor = true;
    m2Polygon slab = m2MakeBox(2.0f, 0.5f);
    scene.sensor = NewPolygonShape(scene.world, scene.body, &sd, &slab);
    m2Vec2 pts[4] = {{3.0f, 2.0f}, {1.0f, 2.0f}, {-1.0f, 2.0f}, {-3.0f, 2.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = pts;
    cd.count = 4;
    scene.chain = NewChain(scene.world, scene.body, &cd);
    CHECK(scene.chain.index1 != 0, "the chain is made");
    return scene;
}

static void TestRefusedListsClear(void)
{
    ListScene scene = NewListScene();
    m2World* world = scene.world;
    m2BodyId body = scene.body;
    m2ShapeId sensor = scene.sensor;
    m2ChainId chain = scene.chain;
    m2Pos2 above = {0.0, 3.0};
    ListArrays a;

    ReadEveryList(NULL, body, chain, sensor, above, &a);
    CHECK(ZEROED(a.bodies) && ZEROED(a.joints) && ZEROED(a.chains) && ZEROED(a.particles) &&
              ZEROED(a.contacts) && StaleListsZeroed(&a) == 4 && QueryListsZeroed(&a) == 10,
          "every list read on a null world zeroes its array");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2BodyId staleBody = {body.index1, body.generation + 1u};
    m2ChainId staleChain = {chain.index1, chain.generation + 1u};
    m2ShapeId staleSensor = {sensor.index1, sensor.generation + 1u};
    ReadEveryList(world, staleBody, staleChain, staleSensor, above, &a);
    CHECK(StaleListsZeroed(&a) == 4, "a read with a stale id zeroes its array");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 4, "each counting one misuse");

    misuse = m2World_GetCounters(world).misuseCount;
    ReadEveryList(world, body, chain, sensor, (m2Pos2){(double)NAN, 3.0}, &a);
    CHECK(QueryListsZeroed(&a) == 10, "a refused query zeroes its array");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 10, "each counting one misuse");
    CHECK(StaleListsZeroed(&a) == 0 && !ZEROED(a.bodies),
          "and a read that succeeds writes only the items it defines");
    m2DestroyWorld(world);
}

// A null array with a capacity of 0 measures. A negative capacity, or a
// null array with a positive one, is a mistake: every list read refuses
// it, returns 0 and counts one misuse, and leaves an array it cannot
// know the length of untouched.
static void TestBadListCapacities(void)
{
    ListScene scene = NewListScene();
    m2World* world = scene.world;
    m2Pos2 above = {0.0, 3.0};
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(ReadLists(world, scene.body, scene.chain, scene.sensor, above, NULL, 0) > 0,
          "null arrays with a capacity of 0 measure");
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "and count no misuse");

    CHECK(ReadLists(world, scene.body, scene.chain, scene.sensor, above, NULL, 2) == 0,
          "null arrays with a capacity of 2 are refused");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 19, "each counting one misuse");

    ListArrays a;
    memset(&a, 0x5A, sizeof(a));
    ListArrays untouched;
    memcpy(&untouched, &a, sizeof(a)); // an assignment may leave the padding out
    CHECK(ReadLists(world, scene.body, scene.chain, scene.sensor, above, &a, -1) == 0,
          "a capacity of -1 is refused");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 38, "each counting one misuse");
    CHECK(memcmp(&a, &untouched, sizeof(a)) == 0, "and the arrays are left as they were");

    m2Vec2 square[4] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}};
    m2Polygon pieces[2];
    int32_t made = 0;
    CHECK(m2DecomposeOutline(square, 4, NULL, 0, &made) == m2_success && made == 1,
          "a decomposition measures with a null array and a capacity of 0");
    CHECK(m2DecomposeOutline(square, 4, NULL, 2, &made) == m2_errorInvalid &&
              m2DecomposeOutline(square, 4, pieces, -1, &made) == m2_errorInvalid,
          "and refuses a null array with a positive capacity, or a negative capacity");
    m2DestroyWorld(world);
}

// The mover kit's edges. The planes come back in ascending shape order
// even when a later tree holds the lower index, a filter hides what it
// excludes, and a capsule sunk into a shape is pushed out along its
// offset from the shape's origin, or skipped when it sits dead on it.
// The solver leaves the wish when it has no planes, ignores planes past
// M2_MAX_MOVER_PLANES, rests on one of two parallel planes, and leaves
// the wish where planes that squeeze from both sides overlap least.
static void TestMoverEdges(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef cd = m2DefaultBodyDef();
    cd.type = m2_dynamicBody;
    cd.position = (m2Pos2){1.0, 0.5};
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon crate = m2MakeBox(0.5f, 0.5f);
    m2ShapeId low = NewPolygonShape(world, NewBody(world, &cd), &sd, &crate);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2Polygon slab = m2MakeBox(8.0f, 0.5f);
    m2ShapeId high = NewPolygonShape(world, NewBody(world, &fd), &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){-5.0, 3.0};
    m2Polygon big = m2MakeBox(2.0f, 2.0f);
    m2ShapeId block = NewPolygonShape(world, NewBody(world, &bd), &sd, &big);

    m2Capsule mover = {{0.0f, -0.4f}, {0.0f, 0.4f}, 0.3f};
    m2QueryFilter all = m2DefaultQueryFilter();
    m2MoverPlane planes[4];
    m2Transform corner = {{0.19, 0.71}, {1.0f, 0.0f}};
    CHECK(m2World_CollideMover(world, &mover, corner, all, planes, 4) == 2 &&
              planes[0].shapeId.index1 == low.index1 && planes[1].shapeId.index1 == high.index1,
          "the dynamic crate's lower index comes first, though the static tree is walked first");
    m2QueryFilter blind = all;
    blind.maskBits = 0x2;
    CHECK(m2World_CollideMover(world, &mover, corner, blind, planes, 4) == 0,
          "a filter that excludes both shapes gathers nothing");
    m2Transform sunk = {{-4.5, 3.0}, {1.0f, 0.0f}};
    CHECK(m2World_CollideMover(world, &mover, sunk, all, planes, 4) == 1 &&
              planes[0].shapeId.index1 == block.index1 && planes[0].normal.x == 1.0f &&
              planes[0].normal.y == 0.0f && planes[0].separation == -0.3f,
          "a sunk capsule is pushed out along its offset, as deep as its radius");
    m2Transform centered = {{-5.0, 3.0}, {1.0f, 0.0f}};
    CHECK(m2World_CollideMover(world, &mover, centered, all, planes, 4) == 0,
          "one dead on the shape's origin has no way out and gets no plane");
    m2DestroyWorld(world);

    m2Vec2 down = {0.0f, -1.0f};
    m2MoverMove move = m2SolveMover(down, NULL, 3);
    CHECK(move.translation.x == 0.0f && move.translation.y == -1.0f && move.pressed == 0,
          "no planes leave the wish");
    m2MoverPlane floor = {.normal = {0.0f, 1.0f}, .separation = 0.0f};
    move = m2SolveMover((m2Vec2){NAN, 0.0f}, &floor, 1);
    CHECK(move.pressed == 0, "nor does a wish that is not finite");
    m2MoverPlane many[M2_MAX_MOVER_PLANES + 1];
    for (int32_t i = 0; i < M2_MAX_MOVER_PLANES; ++i)
    {
        many[i] = (m2MoverPlane){.normal = {1.0f, 0.0f}, .separation = 10.0f};
    }
    many[M2_MAX_MOVER_PLANES] = floor;
    move = m2SolveMover(down, many, M2_MAX_MOVER_PLANES + 1);
    CHECK(move.translation.y == -1.0f && move.pressed == 0,
          "a plane past M2_MAX_MOVER_PLANES takes no part");
    m2MoverPlane twins[2] = {floor, floor};
    twins[1].separation = 0.5f;
    move = m2SolveMover(down, twins, 2);
    CHECK(move.translation.x == 0.0f && move.translation.y == 0.0f && move.pressed == 1u,
          "two parallel planes: the move rests on the nearer one");
    m2MoverPlane squeeze[2] = {floor, floor};
    squeeze[0].separation = -0.1f;
    squeeze[1].normal = (m2Vec2){0.0f, -1.0f};
    squeeze[1].separation = -0.1f;
    move = m2SolveMover((m2Vec2){0.0f, 0.0f}, squeeze, 2);
    CHECK(move.translation.x == 0.0f && move.translation.y == 0.0f && move.pressed == 0,
          "planes that squeeze from both sides leave the wish, where both overlap least");

    m2Vec2 velocity = {2.0f, -1.0f};
    m2Vec2 kept = m2ClipMoverVelocity(velocity, &floor, 1, 0);
    CHECK(kept.x == 2.0f && kept.y == -1.0f, "a velocity resting on nothing keeps all of itself");
    kept = m2ClipMoverVelocity(velocity, NULL, 1, 1);
    CHECK(kept.x == 2.0f && kept.y == -1.0f, "and so does one given no planes");
}

// Twelve posts in a ring around a capsule, each on its own static body.
// Each post goes far away and comes back in a scrambled order, which
// reshapes the static tree while every pose and fat box returns. An array
// shorter than the planes still holds the planes of the lowest shape
// slots, the head of the full list, whatever order the tree yields them.
static void TestMoverKeepsTheLowestPlanes(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2BodyId posts[12];
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon post = m2MakeBox(0.1f, 0.1f);
    for (int32_t i = 0; i < 12; ++i)
    {
        m2Rot at = m2MakeRot(2.0f * M2_PI * (float)i / 12.0f);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){0.6 * (double)at.c, 0.6 * (double)at.s};
        posts[i] = NewBody(world, &bd);
        NewPolygonShape(world, posts[i], &sd, &post);
    }
    Step(world, 1.0f / 60.0f, 4);
    for (int32_t k = 0; k < 12; ++k)
    {
        m2Transform t = m2Body_GetTransform(world, posts[(k * 5) % 12]);
        m2Body_SetTransform(world, posts[(k * 5) % 12], (m2Pos2){t.p.x + 1000.0, t.p.y}, t.q);
    }
    for (int32_t k = 0; k < 12; ++k)
    {
        m2Transform t = m2Body_GetTransform(world, posts[(k * 7) % 12]);
        m2Body_SetTransform(world, posts[(k * 7) % 12], (m2Pos2){t.p.x - 1000.0, t.p.y}, t.q);
    }
    Step(world, 1.0f / 60.0f, 4);

    m2Capsule mover = {{0.0f, -0.1f}, {0.0f, 0.1f}, 0.5f};
    m2Transform origin = {{0.0, 0.0}, {1.0f, 0.0f}};
    m2MoverPlane all[12];
    m2MoverPlane three[3];
    CHECK(m2World_CollideMover(world, &mover, origin, m2DefaultQueryFilter(), all, 12) == 12,
          "the capsule touches all twelve posts");
    CHECK(m2World_CollideMover(world, &mover, origin, m2DefaultQueryFilter(), three, 3) == 12,
          "a short array still counts them all");
    bool head = true;
    for (int32_t i = 0; i < 3; ++i)
    {
        head = head && SameShape(three[i].shapeId, all[i].shapeId) &&
               three[i].separation == all[i].separation;
    }
    CHECK(head, "and holds the planes of the three lowest shape slots");
    m2DestroyWorld(world);
}

// A ball falling at 20 m/s moves a third of a meter a step, farther than
// its broadphase box's margin. Between steps, a ray through its center
// and a box query over its bottom 15 cm still find it.
static void TestQueriesSeeAMovingShape(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 10.0};
    bd.linearVelocity = (m2Vec2){0.0f, -20.0f};
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    m2ShapeId shape = NewCircleShape(world, NewBody(world, &bd), &sd, &ball);
    bool rays = true;
    bool boxes = true;
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2WorldAabb box = m2Shape_GetAabb(world, shape);
        double y = 0.5 * (box.lowerBound.y + box.upperBound.y);
        CastResult hit =
            RayClosest(world, (m2Pos2){-5.0, y}, (m2Vec2){10.0f, 0.0f}, m2DefaultQueryFilter());
        rays = rays && hit.hit && SameShape(hit.shapeId, shape);
        m2WorldAabb bottom = {box.lowerBound, {box.upperBound.x, box.lowerBound.y + 0.15}};
        m2ShapeId found;
        boxes = boxes &&
                m2World_OverlapAabb(world, bottom, m2DefaultQueryFilter(), &found, 1) == 1 &&
                SameShape(found, shape);
    }
    CHECK(rays, "a ray through the falling ball's center hits it after every step");
    CHECK(boxes, "and a box query over its bottom finds it");
    m2DestroyWorld(world);
}

// Thin floors of up to 400 m: a ball that all but touches one overlaps it, and a cast
// onto it finds its face and the face's normal.
static void TestLongFloors(void)
{
    static const float halves[] = {5.0f, 20.0f, 50.0f, 100.0f, 200.0f};
    m2QueryFilter all = m2DefaultQueryFilter();
    for (int32_t i = 0; i < 5; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.rotation = m2MakeRot(0.4f * (float)i);
        m2BodyId floor = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(halves[i], 0.01f);
        NewPolygonShape(world, floor, &sd, &slab);
        m2Circle ball = {{0.0f, 0.0f}, 0.1f};
        m2Vec2 up = m2Body_GetWorldVector(world, floor, (m2Vec2){0.0f, 1.0f});
        int32_t missed = 0;
        int32_t wrong = 0;
        for (int32_t k = 0; k < 400; ++k)
        {
            float x = halves[i] * 0.95f * ((float)k / 200.0f - 1.0f);
            float gap = 0.004f * (float)(k % 20) / 20.0f;
            m2Transform at = {m2Body_GetWorldPoint(world, floor, (m2Vec2){x, 0.11f + gap}),
                              {1.0f, 0.0f}};
            missed += m2World_OverlapCircle(world, &ball, at, all, NULL, 0) == 1 ? 0 : 1;
            at.p = m2Body_GetWorldPoint(world, floor, (m2Vec2){x, 1.11f});
            m2CastHit hit;
            bool lands = m2World_CastCircleClosest(world, &ball, at,
                                                   (m2Vec2){-2.0f * up.x, -2.0f * up.y}, all, &hit);
            wrong += lands && fabsf(hit.fraction - 0.5f) < 0.003f &&
                             fabsf(hit.normal.x - up.x) + fabsf(hit.normal.y - up.y) < 0.001f
                         ? 0
                         : 1;
        }
        CHECK(missed == 0, "a ball at the floor overlaps it");
        CHECK(wrong == 0, "a cast lands on its face");
        m2DestroyWorld(world);
    }
}

// The closest hit of a cast is the first in the list of all its hits, whichever shape
// the walk through the trees comes to first: long and short casts at every angle, from
// outside a pile and from within, near the origin and far from it.
static void TestClosestIsTheFirstOfAll(void)
{
    for (int32_t w = 0; w < 2; ++w)
    {
        double ox = w == 0 ? 0.0 : 1.0e6;
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 512;
        def.shapeCapacity = 512;
        m2World* world = NewWorld(&def);
        m2ShapeDef sd = m2DefaultShapeDef();
        for (int32_t i = 0; i < 400; ++i)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = i % 5 == 0 ? m2_staticBody : i % 7 == 0 ? m2_kinematicBody : m2_dynamicBody;
            bd.position = (m2Pos2){ox + 0.9 * (double)(i % 20), 0.9 * (double)(i / 20)};
            bd.rotation = m2MakeRot(0.7f * (float)i);
            m2BodyId body = NewBody(world, &bd);
            if (i % 2 == 0)
            {
                m2Circle circle = {{0.0f, 0.0f}, 0.3f};
                NewCircleShape(world, body, &sd, &circle);
            }
            else
            {
                m2Polygon box = m2MakeBox(0.35f, 0.2f);
                NewPolygonShape(world, body, &sd, &box);
            }
        }
        Step(world, 1.0f / 60.0f, 4);
        m2QueryFilter filter = m2DefaultQueryFilter();
        m2Circle ball = {{0.0f, 0.0f}, 0.2f};
        m2Polygon box = m2MakeBox(0.3f, 0.1f);
        int32_t hits = 0;
        int32_t differ = 0;
        for (int32_t i = 0; i < 3000; ++i)
        {
            float angle = 0.37f * (float)i;
            float length = i % 3 == 0 ? 0.5f : 30.0f;
            m2Rot way = m2MakeRot(angle);
            m2Vec2 move = {length * way.c, length * way.s};
            m2Pos2 from = {ox + 9.0 + (double)(i % 11 - 5) * 1.7, 9.0 + (double)(i % 13 - 6) * 1.7};
            m2Transform at = {from, way};
            m2CastHit all[1];
            m2CastHit closest;
            bool found;
            int32_t count;
            if (i % 4 == 0)
            {
                found = m2World_CastCircleClosest(world, &ball, at, move, filter, &closest);
                count = m2World_CastCircleAll(world, &ball, at, move, filter, all, 1);
            }
            else if (i % 4 == 1)
            {
                found = m2World_CastPolygonClosest(world, &box, at, move, filter, &closest);
                count = m2World_CastPolygonAll(world, &box, at, move, filter, all, 1);
            }
            else
            {
                found = m2World_CastRayClosest(world, from, move, filter, &closest);
                count = m2World_CastRayAll(world, from, move, filter, all, 1);
            }
            hits += found ? 1 : 0;
            differ += found != (count > 0) ||
                              (found && (closest.shapeId.index1 != all[0].shapeId.index1 ||
                                         closest.fraction != all[0].fraction))
                          ? 1
                          : 0;
        }
        CHECK(hits > 1500, "most casts hit something");
        CHECK(differ == 0, "the closest hit is the first of all");
        m2DestroyWorld(world);
    }
}

// A shape cast at another many kilometers away finds it where it stands: it neither
// takes it for an overlap at the start nor passes it by, and of two behind each other
// it names the nearer one, whichever has the lower slot.
static void TestFarShapeCasts(void)
{
    static const double places[] = {5.0e3, 3.0e4, 6.0e4, 1.0e5, 1.0e6};
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_kinematicBody;
    m2BodyId bodies[2] = {NewBody(world, &bd), NewBody(world, &bd)};
    m2ShapeId shapes[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        shapes[i] = NewPolygonShape(world, bodies[i], &sd, &box);
    }
    int32_t wrong = 0;
    for (int32_t n = 0; n < 5 * 60; ++n)
    {
        // Straight along x, and at an angle.
        m2Rot way = n % 2 == 0 ? (m2Rot){1.0f, 0.0f} : (m2Rot){0.6f, 0.8f};
        double distance = places[n / 60] + 0.0137 * (double)(n % 60);
        int32_t nearer = n % 4 < 2 ? 0 : 1;
        for (int32_t i = 0; i < 2; ++i)
        {
            double d = distance + (i == nearer ? 0.0 : 3.0);
            m2Pos2 at = {(double)way.c * d, (double)way.s * d};
            m2Body_SetTransform(world, bodies[i], at, way);
        }
        float length = (float)(1.5 * distance);
        m2Vec2 move = {length * way.c, length * way.s};
        m2Transform from = {{0.0, 0.0}, way};
        m2QueryFilter filter = m2DefaultQueryFilter();
        m2CastHit hit;
        m2CastHit all[2];
        bool found = n % 3 == 0 ? m2World_CastCircleClosest(world, &ball, from, move, filter, &hit)
                                : m2World_CastPolygonClosest(world, &box, from, move, filter, &hit);
        int32_t count = m2World_CastPolygonAll(world, &box, from, move, filter, all, 2);
        // The point lies on the nearer box, on the side toward the start.
        double toX = hit.point.x - (double)way.c * distance;
        double toY = hit.point.y - (double)way.s * distance;
        double along = (double)way.c * toX + (double)way.s * toY;
        bool right = found && hit.shapeId.index1 == shapes[nearer].index1 &&
                     fabs(along + 0.5) < 0.01 && count == 2;
        // The fraction is of the whole way, to what a float can say of it.
        right = right && fabs((double)hit.fraction * (double)length - (distance - 1.0)) < 0.2;
        for (int32_t i = 0; right && i < 2; ++i)
        {
            double gap = all[i].shapeId.index1 == shapes[nearer].index1 ? 1.0 : -2.0;
            right = fabs((double)all[i].fraction * (double)length - (distance - gap)) < 0.2;
        }
        wrong += right ? 0 : 1;
    }
    CHECK(wrong == 0, "far casts find the nearer box where it stands");
    m2DestroyWorld(world);
}

static m2Polygon BoxAt(float halfWidth, float halfHeight, m2Vec2 center)
{
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    for (int32_t i = 0; i < box.count; ++i)
    {
        box.vertices[i].x += center.x;
        box.vertices[i].y += center.y;
    }
    return box;
}

// A shape far from the origin of its own body, as in a level that is one static body, and
// one that is kilometers long are met where they stand.
static void TestCastsAtShapesFarFromTheirBody(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId level = NewBody(world, &bd);
    m2Polygon crate = BoxAt(0.5f, 0.5f, (m2Vec2){90000.0f, 0.0f});
    (void)NewPolygonShape(world, level, &sd, &crate);
    // Floors of 8 km and of 80 km, 200 m apart.
    static const float halves[] = {4000.0f, 40000.0f};
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Polygon floor = BoxAt(halves[i], 0.5f, (m2Vec2){0.0f, -200.0f * (float)i - 100.0f});
        (void)NewPolygonShape(world, level, &sd, &floor);
    }
    int32_t wrong = 0;
    for (int32_t n = 0; n < 200; ++n)
    {
        double off = 0.0037 * (double)n;
        m2QueryFilter filter = m2DefaultQueryFilter();
        m2CastHit hit;
        // Along x at the crate, 9 m on; its near face stands at 89,999.5.
        m2Transform from = {{89994.0 - off, 0.0}, m2MakeRot(0.0f)};
        bool found =
            m2World_CastPolygonClosest(world, &box, from, (m2Vec2){9.0f, 0.0f}, filter, &hit);
        bool right = found && hit.normal.x < -0.99f && fabs(hit.point.x - 89999.5) < 0.01 &&
                     fabs((double)hit.fraction * 9.0 - (5.0 + off)) < 0.02;
        // The same crate from the origin of the body, 90 km on.
        from.p.x = -off;
        found =
            m2World_CastPolygonClosest(world, &box, from, (m2Vec2){95000.0f, 0.0f}, filter, &hit);
        right = right && found && hit.normal.x < -0.99f && fabs(hit.point.x - 89999.5) < 0.01 &&
                fabs((double)hit.fraction * 95000.0 - (89999.0 + off)) < 0.02;
        // Down at each floor, from one end to the other; their tops stand at -99.5 and
        // -299.5.
        for (int32_t i = 0; i < 2; ++i)
        {
            double top = -200.0 * (double)i - 99.5;
            from.p.x = (double)halves[i] * (0.975 - 0.00975 * (double)n);
            from.p.y = top + 4.5 + off;
            found =
                m2World_CastPolygonClosest(world, &box, from, (m2Vec2){0.0f, -9.0f}, filter, &hit);
            // The point is as exact as the length of the floor allows.
            double most = 0.01 + 2.0e-6 * (double)halves[i];
            right = right && found && hit.normal.y > 0.99f && fabs(hit.point.y - top) < most &&
                    fabs(hit.point.x - from.p.x) < 0.6 &&
                    fabs((double)hit.fraction * 9.0 - (4.0 + off)) < 0.02;
        }
        wrong += right ? 0 : 1;
    }
    CHECK(wrong == 0, "a cast meets what lies far from its body where it stands");
    m2DestroyWorld(world);
}

// A character whose core line crosses a chain's floor is pushed out on its solid side,
// wherever the origin of the chain's body lies.
static void TestMoverComesOutOfAChain(void)
{
    for (int32_t i = 0; i < 3; ++i)
    {
        m2WorldDef def = m2DefaultWorldDef();
        m2World* world = NewWorld(&def);
        m2BodyDef cd = m2DefaultBodyDef();
        cd.position = (m2Pos2){0.0, i == 2 ? 30.0 : 0.0};
        cd.rotation = m2MakeRot(i == 1 ? 0.5f : 0.0f);
        float y = i == 2 ? -30.0f : 0.0f;
        m2Vec2 points[4] = {{20.0f, y}, {10.0f, y}, {-10.0f, y}, {-20.0f, y}};
        m2ChainDef chain = m2DefaultChainDef();
        chain.points = points;
        chain.count = 4;
        NewChain(world, NewBody(world, &cd), &chain);
        m2Capsule pill = {{0.0f, 0.3f}, {0.0f, 1.3f}, 0.3f};
        m2Vec2 up = {-cd.rotation.s, cd.rotation.c};
        m2Transform at = {{5.0 * (double)cd.rotation.c, 5.0 * (double)cd.rotation.s - 0.6},
                          m2MakeRot(0.0f)};
        m2MoverPlane plane;
        int32_t count = m2World_CollideMover(world, &pill, at, m2DefaultQueryFilter(), &plane, 1);
        CHECK(count == 1, "the floor pushes");
        CHECK(plane.normal.x * up.x + plane.normal.y * up.y > 0.999f, "to its solid side");
        m2DestroyWorld(world);
    }
}

int main(void)
{
    TestLongFloors();
    TestClosestIsTheFirstOfAll();
    TestFarShapeCasts();
    TestCastsAtShapesFarFromTheirBody();
    TestRayFromTheSurfaceHitsAtZero();
    TestFarAndLongRaysAtRoundShapes();
    TestCastHitOut();
    TestMalformedQueryShapesAreRefused();
    TestRefusedListsClear();
    TestBadListCapacities();
    TestRayInsideRoundedPolygon();
    TestRayAlongACapsule();
    TestRayAtASeam();
    TestRayAlongAFloor();
    TestRayDownAWall();
    TestRayAwayFromASeam();
    TestSensorMakesNoSeam();
    TestAllHitsBeyondSixtyFour();
    TestAllHitsSortWhateverTheTreeOffers();
    TestClosestTiesWhateverTheTreeOrder();
    TestQueriesPassOverWhatTheyMustNotSee();
    TestSensorsDoNotBlock();
    TestQueryFilters();
    TestContactData();
    TestMaterialIds();
    TestRayClosest();
    TestShapeCastsAndOverlaps();
    TestAllHits();
    TestChainAsksWhereTheShapeIs();
    TestFeetStayOnAChain();
    TestMoverKit();
    TestMoverEdges();
    TestMoverKeepsTheLowestPlanes();
    TestQueriesSeeAMovingShape();
    TestRayGeometries();
    TestRayFarFromOrigin();
    TestOverlap();
    TestQueriesAreReadOnly();
    TestMoverComesOutOfAChain();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
