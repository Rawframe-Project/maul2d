// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Solver gate: restitution bounce ratio, friction stick vs slide,
// pyramid settling without explosion or NaN, rollback replay with the
// solver active, and the solver evolution hash across CI cells.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2BodyId AddSlab(m2World* world, double y, float friction)
{
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, y};
    m2BodyId body = NewBody(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = friction;
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, body, &sd, &slab);
    return body;
}

static void TestRestitution(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5, 0.6f);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 4.0};
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.restitution = 0.8f;
    m2Circle circle = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(world, ball, &sd, &circle);

    // Drop, bounce, find the apex after the first bounce.
    double apex = 0.0;
    bool bounced = false;
    double previousY = 4.0;
    bool descending = true;
    for (int32_t i = 0; i < 400; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        double y = m2Body_GetPosition(world, ball).y;
        if (descending && y > previousY + 1.0e-6)
        {
            descending = false;
            bounced = true;
        }
        if (!descending)
        {
            apex = y > apex ? y : apex;
            if (y < previousY - 1.0e-6 && apex > 1.0)
            {
                break; // second descent underway
            }
        }
        previousY = y;
    }
    CHECK(bounced, "ball bounces");
    // Drop height ~3.5m; e=0.8 => energy ratio 0.64 => apex ~2.24 above
    // the surface. Generous band: solver softness eats a little energy.
    double reboundHeight = apex - 0.5; // center at rest sits at y=0.5
    CHECK(reboundHeight > 1.4 && reboundHeight < 2.6, "restitution rebound in band");

    m2DestroyWorld(world);
}

static void TestFriction(void)
{
    // Two slabs and two boxes given the same shove: high friction stops
    // short, frictionless keeps going.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5, 1.0f);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-10.0, 0.55};
    bd.linearVelocity = (m2Vec2){4.0f, 0.0f};
    m2BodyId gripBox = NewBody(world, &bd);
    m2ShapeDef gripShape = m2DefaultShapeDef();
    gripShape.friction = 0.9f;
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, gripBox, &gripShape, &unit);

    m2BodyDef bd2 = m2DefaultBodyDef();
    bd2.type = m2_dynamicBody;
    bd2.position = (m2Pos2){10.0, 0.55};
    bd2.linearVelocity = (m2Vec2){4.0f, 0.0f};
    m2BodyId iceBox = NewBody(world, &bd2);
    m2ShapeDef iceShape = m2DefaultShapeDef();
    iceShape.friction = 0.0f;
    NewPolygonShape(world, iceBox, &iceShape, &unit);

    for (int32_t i = 0; i < 180; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    double gripTravel = m2Body_GetPosition(world, gripBox).x - (-10.0);
    double iceTravel = m2Body_GetPosition(world, iceBox).x - 10.0;
    CHECK(gripTravel < 3.0, "high friction stops the box");
    CHECK(iceTravel > 8.0, "frictionless box keeps sliding");
    m2Vec2 gripVel = m2Body_GetLinearVelocity(world, gripBox);
    CHECK(gripVel.x * gripVel.x + gripVel.y * gripVel.y < 1.0e-2f, "gripped box at rest");

    m2DestroyWorld(world);
}

static void TestPyramid(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    m2World* world = NewWorld(&def);
    AddSlab(world, -0.5, 0.6f);

    enum
    {
        ROWS = 4
    };
    m2BodyId boxes[ROWS * (ROWS + 1) / 2];
    int32_t count = 0;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    for (int32_t row = 0; row < ROWS; ++row)
    {
        for (int32_t col = row; col < ROWS; ++col)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position =
                (m2Pos2){(double)col - 0.5 * (double)(ROWS + row) + 0.5, 0.55 + 1.02 * (double)row};
            boxes[count] = NewBody(world, &bd);
            NewPolygonShape(world, boxes[count], &sd, &unit);
            count += 1;
        }
    }

    for (int32_t i = 0; i < 300; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    float maxSpeed = 0.0f;
    double minY = 100.0;
    for (int32_t i = 0; i < count; ++i)
    {
        m2Vec2 v = m2Body_GetLinearVelocity(world, boxes[i]);
        float speed = v.x * v.x + v.y * v.y;
        maxSpeed = speed > maxSpeed ? speed : maxSpeed;
        double y = m2Body_GetPosition(world, boxes[i]).y;
        CHECK(y == y, "no NaN positions in the pyramid");
        minY = y < minY ? y : minY;
    }
    CHECK(maxSpeed < 0.05f, "pyramid settles (no popcorn)");
    CHECK(minY > 0.3, "no box sank through the slab");

    m2DestroyWorld(world);
}

enum
{
    OVERFLOW_BOXES = 40
};

// A dynamic plank on a slab carrying more boxes than there are graph
// colors, so the constraints past the last color take the serial
// overflow path. Returns the plank.
static m2BodyId AddOverflowPlank(m2World* world, m2BodyId boxes[OVERFLOW_BOXES])
{
    AddSlab(world, -0.5, 0.6f);
    m2BodyDef pd = m2DefaultBodyDef();
    pd.type = m2_dynamicBody;
    pd.position = (m2Pos2){0.0, 0.25};
    m2BodyId plank = NewBody(world, &pd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon board = m2MakeBox(16.0f, 0.25f);
    NewPolygonShape(world, plank, &sd, &board);

    m2Polygon small = m2MakeBox(0.3f, 0.3f);
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-15.6 + 0.8 * (double)i, 0.85};
        boxes[i] = NewBody(world, &bd);
        NewPolygonShape(world, boxes[i], &sd, &small);
    }
    return plank;
}

// Steps the world and returns the most constraints that overflowed the
// colors in any step.
static int32_t StepCountingOverflow(m2World* world, int32_t steps)
{
    int32_t overflow = 0;
    for (int32_t i = 0; i < steps; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        int32_t now = m2World_GetCounters(world).overflowCount;
        overflow = now > overflow ? now : overflow;
    }
    return overflow;
}

// The overflow's load must still come to rest on the plank.
static void TestColorOverflow(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    m2World* world = NewWorld(&def);
    m2BodyId boxes[OVERFLOW_BOXES];
    (void)AddOverflowPlank(world, boxes);

    CHECK(StepCountingOverflow(world, 120) > 0, "the plank's contacts overflow the colors");
    bool resting = true;
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        double y = m2Body_GetPosition(world, boxes[i]).y;
        m2Vec2 v = m2Body_GetLinearVelocity(world, boxes[i]);
        resting = resting && y > 0.78 && y < 0.81 && v.x * v.x + v.y * v.y < 1e-4f;
    }
    CHECK(resting, "every box rests on the plank");

    m2DestroyWorld(world);
}

// Gravity tilted well inside the friction cone: friction must hold every
// box where it landed on the plank, the overflow's contacts included.
static void TestColorOverflowHoldsFriction(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    def.gravity = (m2Vec2){2.0f, -10.0f};
    m2World* world = NewWorld(&def);
    m2BodyId boxes[OVERFLOW_BOXES];
    m2BodyId plank = AddOverflowPlank(world, boxes);

    CHECK(StepCountingOverflow(world, 30) > 0, "the plank's contacts overflow the colors");
    double settled[OVERFLOW_BOXES];
    double plankAt = m2Body_GetPosition(world, plank).x;
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        settled[i] = m2Body_GetPosition(world, boxes[i]).x - plankAt;
    }
    CHECK(StepCountingOverflow(world, 120) > 0, "the overflow lasts");
    double most = 0.0;
    plankAt = m2Body_GetPosition(world, plank).x;
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        double slid = fabs(m2Body_GetPosition(world, boxes[i]).x - plankAt - settled[i]);
        most = slid > most ? slid : most;
    }
    CHECK(most < 1e-3, "no box slides along the plank");

    m2DestroyWorld(world);
}

// Boxes dropped on an edge must turn flat, the overflow's included: its
// contacts turn a body as the lanes' do.
static void TestColorOverflowTurnsBodies(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    m2World* world = NewWorld(&def);
    m2BodyId boxes[OVERFLOW_BOXES];
    (void)AddOverflowPlank(world, boxes);
    m2Rot tilt = {0.96f, 0.28f};
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        m2Pos2 p = m2Body_GetPosition(world, boxes[i]);
        m2Body_SetTransform(world, boxes[i], (m2Pos2){p.x, 0.9}, tilt);
    }

    CHECK(StepCountingOverflow(world, 120) > 0, "the plank's contacts overflow the colors");
    bool flat = true;
    for (int32_t i = 0; i < OVERFLOW_BOXES; ++i)
    {
        float s = m2Body_GetTransform(world, boxes[i]).q.s;
        flat = flat && s > -0.01f && s < 0.01f;
    }
    CHECK(flat, "every box lies flat on the plank");

    m2DestroyWorld(world);
}

// What a call can change under a contact that stays as it is.
typedef enum ContactChange
{
    CHANGE_NOTHING,
    CHANGE_MASS,
    CHANGE_DENSITY,
    CHANGE_FRICTION,
    CHANGE_RESTITUTION,
    CHANGE_SPEED,
    CHANGE_ROLLING,
    CHANGE_BELT,
    CHANGE_DOMINANCE,
    CHANGE_TYPE,
    CHANGE_LOCKS,
    CHANGE_LOCK_OF_AXIS,
    CHANGE_STEP_LENGTH,
    CHANGE_COUNT
} ContactChange;

// Two boxes, one on the other, held by friction against a gravity that
// leans, on a slab. Their corners are round, since a shape without a radius
// has no rolling resistance.
typedef struct LeaningPile
{
    m2World* world;
    m2BodyId boxes[2];
    m2ShapeId shapes[2];
} LeaningPile;

static LeaningPile NewLeaningPile(void)
{
    LeaningPile pile;
    memset(&pile, 0, sizeof(pile));
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 16;
    def.gravity = (m2Vec2){2.0f, -10.0f};
    def.enableSleep = false;
    pile.world = NewWorld(&def);
    AddSlab(pile.world, -0.5, 0.6f);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.4f, 0.4f);
    box.radius = 0.1f;
    for (int32_t i = 0; i < 2; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.0, 0.5 + (double)i};
        pile.boxes[i] = NewBody(pile.world, &bd);
        pile.shapes[i] = NewPolygonShape(pile.world, pile.boxes[i], &sd, &box);
    }
    return pile;
}

static void ChangePile(const LeaningPile* pile, ContactChange change)
{
    m2World* world = pile->world;
    m2MassData heavy = {5.0f, {0.1f, 0.0f}, 2.0f};
    m2Vec2 down = {0.0f, -3.0f};
    switch (change)
    {
    case CHANGE_MASS:
        m2Body_SetMassData(world, pile->boxes[1], heavy);
        break;
    case CHANGE_DENSITY:
        m2Shape_SetDensity(world, pile->shapes[1], 7.0f);
        m2Body_ApplyMassFromShapes(world, pile->boxes[1]);
        break;
    case CHANGE_FRICTION:
        m2Shape_SetFriction(world, pile->shapes[1], 0.0f);
        break;
    case CHANGE_RESTITUTION:
        m2Shape_SetRestitution(world, pile->shapes[1], 0.9f);
        m2Body_SetLinearVelocity(world, pile->boxes[1], down);
        break;
    case CHANGE_SPEED:
        m2Body_SetLinearVelocity(world, pile->boxes[1], down);
        break;
    case CHANGE_ROLLING:
        m2Shape_SetRollingResistance(world, pile->shapes[1], 0.5f);
        break;
    case CHANGE_BELT:
        m2Shape_SetTangentSpeed(world, pile->shapes[0], 2.0f);
        break;
    case CHANGE_DOMINANCE:
        m2Body_SetDominance(world, pile->boxes[1], 1);
        break;
    case CHANGE_TYPE:
        m2Body_SetType(world, pile->boxes[0], m2_kinematicBody);
        break;
    case CHANGE_LOCKS:
        m2Body_SetMotionLocks(world, pile->boxes[1], (m2MotionLocks){.angularZ = true});
        break;
    case CHANGE_LOCK_OF_AXIS:
        m2Body_SetMotionLocks(world, pile->boxes[1], (m2MotionLocks){.linearX = true});
        break;
    case CHANGE_NOTHING:
    case CHANGE_STEP_LENGTH:
    case CHANGE_COUNT:
        break;
    }
}

M2_NODISCARD static bool SnapshotAndRestore(m2World* world, void (*between)(m2World* world))
{
    static uint8_t s_bytes[1 << 20];
    int64_t size = 0;
    if (m2World_Snapshot(world, s_bytes, (int64_t)sizeof(s_bytes), &size) != m2_success)
    {
        return false;
    }
    if (between != NULL)
    {
        between(world);
    }
    return m2World_Restore(world, s_bytes, size) == m2_success;
}

// Steps two piles that get the same change, the second one restored before
// every step, and says whether they stay alike.
M2_NODISCARD static bool TwinsSeeChange(ContactChange change)
{
    LeaningPile pile = NewLeaningPile();
    LeaningPile twin = NewLeaningPile();
    if (change == CHANGE_SPEED)
    {
        m2Shape_SetRestitution(pile.world, pile.shapes[1], 0.9f);
        m2Shape_SetRestitution(twin.world, twin.shapes[1], 0.9f);
    }
    bool same = true;
    for (int32_t step = 0; step < 90; ++step)
    {
        if (step == 60)
        {
            ChangePile(&pile, change);
            ChangePile(&twin, change);
        }
        float dt = change == CHANGE_STEP_LENGTH && step >= 60 ? 1.0f / 90.0f : 1.0f / 60.0f;
        same = same && SnapshotAndRestore(twin.world, NULL);
        Step(pile.world, dt, 4);
        Step(twin.world, dt, 4);
        same = same && m2World_Hash(pile.world) == m2World_Hash(twin.world);
    }
    m2DestroyWorld(pile.world);
    m2DestroyWorld(twin.world);
    return same;
}

// The solver brings the rows of a contact that stayed as it was up to the
// step instead of making them anew. A world restored before every step has
// none to go on from, so the two part as soon as a change goes unseen.
static void TestRestingContactsSeeEveryChange(void)
{
    for (int32_t change = 0; change < CHANGE_COUNT; ++change)
    {
        bool same = TwinsSeeChange((ContactChange)change);
        if (!same)
        {
            printf("change %d went unseen\n", (int)change);
        }
        CHECK(same, "a resting contact follows a change as one made anew does");
    }
}

// Makes every body five times as heavy for one step.
static void StepHeavier(m2World* world)
{
    m2BodyId bodies[8];
    int32_t count = m2World_GetBodies(world, bodies, 8);
    m2MassData heavy = {5.0f, {0.1f, 0.0f}, 2.0f};
    for (int32_t i = 0; i < count; ++i)
    {
        if (m2Body_GetType(world, bodies[i]) == m2_dynamicBody)
        {
            m2Body_SetMassData(world, bodies[i], heavy);
        }
    }
    Step(world, 1.0f / 60.0f, 4);
}

// What the solver keeps of a contact belongs to the steps just taken: a
// restore from a step with other masses must not go on with their rows.
static void TestRestoreDropsKeptRows(void)
{
    LeaningPile pile = NewLeaningPile();
    LeaningPile twin = NewLeaningPile();
    bool same = true;
    for (int32_t step = 0; step < 90; ++step)
    {
        same = same && (step < 60 || SnapshotAndRestore(twin.world, StepHeavier));
        Step(pile.world, 1.0f / 60.0f, 4);
        Step(twin.world, 1.0f / 60.0f, 4);
        same = same && m2World_Hash(pile.world) == m2World_Hash(twin.world);
    }
    CHECK(same, "a restored contact has the rows of its own past");
    m2DestroyWorld(pile.world);
    m2DestroyWorld(twin.world);
}

static void TestSpinsAboutCenterOfMass(void)
{
    // A body whose shape sits away from its origin must rotate about
    // the shape's center of mass: the COM stays put, the origin orbits.
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.0};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle offset = {{2.0f, 0.0f}, 0.5f}; // COM at local (2, 0)
    NewCircleShape(world, body, &sd, &offset);
    m2Body_SetAngularVelocity(world, body, 4.0f);

    double comX0 = 2.0;
    double comY0 = 0.0;
    double maxComDrift = 0.0;
    double maxOriginTravel = 0.0;
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2Transform xf = m2Body_GetTransform(world, body);
        double comX = xf.p.x + (double)(xf.q.c * 2.0f);
        double comY = xf.p.y + (double)(xf.q.s * 2.0f);
        double dx = comX - comX0;
        double dy = comY - comY0;
        double drift = dx * dx + dy * dy;
        maxComDrift = drift > maxComDrift ? drift : maxComDrift;
        double travel = xf.p.x * xf.p.x + xf.p.y * xf.p.y;
        maxOriginTravel = travel > maxOriginTravel ? travel : maxOriginTravel;
    }
    CHECK(maxComDrift < 1.0e-4, "the center of mass holds still while spinning");
    CHECK(maxOriginTravel > 1.0, "the origin orbits the center of mass");
    float w = m2Body_GetAngularVelocity(world, body);
    CHECK(w > 3.99f && w < 4.01f, "free spin keeps its rate");

    // Counterweight at (-2, 0) pulls the COM back onto the origin.
    m2Circle balance = {{-2.0f, 0.0f}, 0.5f};
    NewCircleShape(world, body, &sd, &balance);
    m2Transform mark = m2Body_GetTransform(world, body);
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Transform after = m2Body_GetTransform(world, body);
    double ox = after.p.x - mark.p.x;
    double oy = after.p.y - mark.p.y;
    CHECK(ox * ox + oy * oy < 1.0e-4, "balanced body spins in place again");

    m2DestroyWorld(world);
}

// The conveyor: a stopped box on a moving belt reaches belt speed
// through friction alone, follows a live reversal, and goes to
// sleep when the belt stops; restarting the belt wakes it.
static void TestConveyor(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.jointCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef beltBody = m2DefaultBodyDef();
    beltBody.position = (m2Pos2){0.0, -0.2};
    m2ShapeDef beltShape = m2DefaultShapeDef();
    beltShape.tangentSpeed = 2.0f;
    m2Polygon beltBox = m2MakeBox(10.0f, 0.2f);
    m2ShapeId belt = NewPolygonShape(world, NewBody(world, &beltBody), &beltShape, &beltBox);
    m2BodyDef crateBody = m2DefaultBodyDef();
    crateBody.type = m2_dynamicBody;
    crateBody.position = (m2Pos2){0.0, 0.31};
    m2BodyId crate = NewBody(world, &crateBody);
    m2ShapeDef crateShape = m2DefaultShapeDef();
    m2Polygon crateBox = m2MakeBox(0.3f, 0.3f);
    NewPolygonShape(world, crate, &crateShape, &crateBox);

    for (int32_t i = 0; i < 180; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float vx = m2Body_GetLinearVelocity(world, crate).x;
    CHECK(vx > 1.9f && vx < 2.1f, "the belt carries the crate to belt speed");
    CHECK(m2Shape_GetTangentSpeed(world, belt) == 2.0f, "the belt speed reads back");

    m2Shape_SetTangentSpeed(world, belt, -2.0f);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    vx = m2Body_GetLinearVelocity(world, crate).x;
    CHECK(vx < -1.9f && vx > -2.1f, "a live reversal turns the crate around");

    m2Shape_SetTangentSpeed(world, belt, 0.0f);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    vx = m2Body_GetLinearVelocity(world, crate).x;
    CHECK(vx > -0.05f && vx < 0.05f, "a stopped belt stops its rider");
    CHECK(!m2Body_IsAwake(world, crate), "the rider sleeps on the stopped belt");

    m2Shape_SetTangentSpeed(world, belt, 1.5f);
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetLinearVelocity(world, crate).x > 1.0f, "restarting the belt wakes the sleeper");
    m2DestroyWorld(world);
}

// Rolling resistance: a ball rolling at 5 m/s on flat ground keeps
// rolling without it, slows to a stop with it, as a capsule does, and the
// resistance reads back and refuses what is out of range.
static m2BodyId RollOnGround(m2World* world, double x, const m2ShapeDef* sd, bool capsule)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){x, 0.5};
    bd.linearVelocity = (m2Vec2){5.0f, 0.0f};
    bd.angularVelocity = -10.0f; // rolling without slipping
    m2BodyId body = NewBody(world, &bd);
    if (capsule)
    {
        // A capsule with a short core rolls, bumping a little as it turns.
        m2Capsule stub = {{0.0f, -0.05f}, {0.0f, 0.05f}, 0.45f};
        NewCapsuleShape(world, body, sd, &stub);
    }
    else
    {
        m2Circle ball = {{0.0f, 0.0f}, 0.5f};
        NewCircleShape(world, body, sd, &ball);
    }
    return body;
}

// A ball, and a wheel made of a very short capsule, that roll fast on a floor go
// their whole way at their speed, and neither sink into it nor leave it.
static void TestFastBallsRollOn(void)
{
    static const float radii[] = {0.1f, 0.25f, 0.5f, 1.0f};
    static const float speeds[] = {3.0f, 10.0f, 15.0f, 20.0f, 30.0f, 40.0f};
    for (int32_t i = 0; i < 4 * 6 * 2 * 2; ++i)
    {
        float radius = radii[i % 4];
        float speed = speeds[i / 4 % 6];
        bool wheel = i / 24 % 2 != 0;
        bool floorFirst = i / 48 == 0; // so that each side of the pair is round once
        if (speed / radius > 180.0f || (wheel && radius < 0.5f))
        {
            continue; // faster than a body may turn, or too short a capsule
        }
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, -10.0f};
        m2World* world = NewWorld(&def);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.position = (m2Pos2){0.0, -0.5};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon floor = m2MakeBox(200.0f, 0.5f);
        m2BodyId ground = NewBody(world, &bd);
        if (floorFirst)
        {
            NewPolygonShape(world, ground, &sd, &floor);
        }
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.0, (double)radius};
        bd.linearVelocity = (m2Vec2){speed, 0.0f};
        bd.angularVelocity = -speed / radius;
        m2BodyId ball = NewBody(world, &bd);
        m2Circle circle = {{0.0f, 0.0f}, radius};
        m2Capsule capsule = {{0.0f, 0.0f}, {0.02f * radius, 0.0f}, radius};
        if (!wheel)
        {
            NewCircleShape(world, ball, &sd, &circle);
        }
        else
        {
            NewCapsuleShape(world, ball, &sd, &capsule);
        }
        if (!floorFirst)
        {
            NewPolygonShape(world, ground, &sd, &floor);
        }
        double low = 0.0;
        double high = 0.0;
        for (int32_t n = 0; n < 120; ++n)
        {
            Step(world, 1.0f / 60.0f, 4);
            double off = m2Body_GetPosition(world, ball).y - (double)radius;
            low = off < low ? off : low;
            high = off > high ? off : high;
        }
        double room = wheel ? 0.004 + 0.05 * (double)radius : 0.001;
        CHECK(low > -room && high < room, "it stays on the floor");
        double way = m2Body_GetPosition(world, ball).x;
        double lost = wheel ? 0.12 : 0.01; // the wheel is not quite round, and hops
        CHECK(fabs(way - 2.0 * (double)speed) < lost * (double)speed, "it goes its whole way");
        m2DestroyWorld(world);
    }
}

// A ball held by its floor's rolling resistance against a torque. When both
// go, nothing turns it: the impulse that held it must not push on.
static void TestLostRollingResistancePushesNobody(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.enableSleep = false;
    m2World* world = NewWorld(&def);
    m2BodyDef groundBody = m2DefaultBodyDef();
    groundBody.position = (m2Pos2){0.0, -0.5};
    m2ShapeDef groundShape = m2DefaultShapeDef();
    groundShape.rollingResistance = 0.2f;
    m2Polygon groundBox = m2MakeBox(200.0f, 0.5f);
    m2ShapeId ground =
        NewPolygonShape(world, NewBody(world, &groundBody), &groundShape, &groundBox);
    m2BodyDef ballBody = m2DefaultBodyDef();
    ballBody.type = m2_dynamicBody;
    ballBody.position = (m2Pos2){0.0, 0.5};
    m2BodyId body = NewBody(world, &ballBody);
    m2ShapeDef ballShape = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(world, body, &ballShape, &ball);
    for (int32_t i = 0; i < 30; ++i)
    {
        m2Body_ApplyTorque(world, body, 0.4f);
        Step(world, 1.0f / 60.0f, 4);
    }
    float held = m2Body_GetAngularVelocity(world, body);
    CHECK(held > -0.05f && held < 0.05f, "the floor holds the ball against the torque");
    m2Shape_SetRollingResistance(world, ground, 0.0f);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float spin = m2Body_GetAngularVelocity(world, body);
    CHECK(spin > -0.1f && spin < 0.1f, "and it lies still when the resistance is gone");
    m2DestroyWorld(world);
}

static void TestRollingResistance(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef groundBody = m2DefaultBodyDef();
    groundBody.position = (m2Pos2){0.0, -0.5};
    m2ShapeDef groundShape = m2DefaultShapeDef();
    m2Polygon groundBox = m2MakeBox(200.0f, 0.5f);
    NewPolygonShape(world, NewBody(world, &groundBody), &groundShape, &groundBox);

    m2ShapeDef plain = m2DefaultShapeDef();
    m2ShapeDef resisting = m2DefaultShapeDef();
    resisting.rollingResistance = 0.2f;
    CHECK(plain.rollingResistance == 0.0f, "rolling resistance is off by default");
    m2BodyId free = RollOnGround(world, -100.0, &plain, false);
    m2BodyId slowed = RollOnGround(world, -50.0, &resisting, false);
    m2BodyId stub = RollOnGround(world, 0.0, &resisting, true);
    for (int32_t i = 0; i < 360; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float freeSpeed = m2Body_GetLinearVelocity(world, free).x;
    float slowedSpeed = m2Body_GetLinearVelocity(world, slowed).x;
    float stubSpeed = m2Body_GetLinearVelocity(world, stub).x;
    if (!(freeSpeed > 4.9f && slowedSpeed < 0.05f && stubSpeed < 0.05f))
    {
        printf("  after 6 s: free %.4f, resisting %.4f, stub %.4f m/s\n", (double)freeSpeed,
               (double)slowedSpeed, (double)stubSpeed);
    }
    CHECK(freeSpeed > 4.9f, "a ball rolls on without rolling resistance");
    CHECK(slowedSpeed > -0.05f && slowedSpeed < 0.05f, "a resisting ball rolls to a stop");
    CHECK(stubSpeed > -0.05f && stubSpeed < 0.05f, "so does a resisting capsule");

    m2ShapeId shape;
    CHECK(m2Body_GetShapes(world, free, &shape, 1) == 1, "the free ball has its shape");
    CHECK(m2Shape_GetRollingResistance(world, shape) == 0.0f, "the def's resistance reads back");
    m2Shape_SetRollingResistance(world, shape, 0.3f);
    CHECK(m2Shape_GetRollingResistance(world, shape) == 0.3f, "the set resistance reads back");
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Shape_SetRollingResistance(world, shape, -1.0f);
    m2Shape_SetRollingResistance(world, shape, M2_COEFFICIENT_LIMIT * 2.0f);
    m2Shape_SetRollingResistance(world, shape, NAN);
    CHECK(m2Shape_GetRollingResistance(world, shape) == 0.3f &&
              m2World_GetCounters(world).misuseCount == misuse + 3,
          "a resistance out of range changes nothing and counts one misuse each");
    for (int32_t i = 0; i < 360; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetLinearVelocity(world, free).x < 0.05f, "a live setter stops the free ball too");

    m2ShapeDef bad = m2DefaultShapeDef();
    bad.rollingResistance = -0.5f;
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2ShapeId refused = m2_nullShapeId;
    CHECK(m2CreateCircleShape(world, free, &bad, &ball, &refused) == m2_errorInvalid &&
              refused.index1 == 0,
          "a def with a negative resistance is refused");

    m2Vec2 points[4] = {{-3.0f, 2.0f}, {-1.0f, 2.0f}, {1.0f, 2.0f}, {3.0f, 2.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = points;
    cd.count = 4;
    cd.rollingResistance = 0.4f;
    m2BodyDef chainBody = m2DefaultBodyDef();
    chainBody.position = (m2Pos2){150.0, 0.0};
    m2ChainId chain = m2_nullChainId;
    CHECK(m2CreateChain(world, NewBody(world, &chainBody), &cd, &chain) == m2_success,
          "a chain with rolling resistance is made");
    m2ShapeId link;
    CHECK(m2Chain_GetShapes(world, chain, &link, 1) == 1 &&
              m2Shape_GetRollingResistance(world, link) == 0.4f,
          "every link takes the chain def's resistance");
    m2DestroyWorld(world);
}

static void TestImpulses(void)
{
    // Analytic: J at the COM moves without spin; J at an offset arm
    // spins by invI * cross(r, J); pure angular matches invI * L.
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.0};
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(world, ball, &sd, &circle);

    float mass = 3.14159265f * 0.25f; // rho=1, r=0.5
    m2Body_ApplyLinearImpulseAtPoint(world, ball, (m2Vec2){mass, 0.0f}, (m2Pos2){0.0, 0.0});
    m2Vec2 v = m2Body_GetLinearVelocity(world, ball);
    CHECK(v.x > 0.99f && v.x < 1.01f, "COM impulse gives J/m");
    CHECK(m2Body_GetAngularVelocity(world, ball) == 0.0f, "COM impulse does not spin");

    // Arm (0, 0.5): J=(mass,0) -> torque = -0.5*mass, w = -0.5*mass*invI.
    m2Body_ApplyLinearImpulseAtPoint(world, ball, (m2Vec2){mass, 0.0f}, (m2Pos2){0.0, 0.5});
    float w = m2Body_GetAngularVelocity(world, ball);
    CHECK(w < -0.1f, "offset impulse spins the ball");

    m2Body_ApplyAngularImpulse(world, ball, -w / m2Body_GetAngularVelocity(world, ball) * 0.0f);
    float before = m2Body_GetAngularVelocity(world, ball);
    m2Body_ApplyAngularImpulse(world, ball, 0.5f);
    CHECK(m2Body_GetAngularVelocity(world, ball) > before, "angular impulse adds spin");

    m2DestroyWorld(world);
}

// Bodies that spin, fall and damp in every way the integrator's lanes
// take, and some they do not: a speed and spins past a cap, a kinematic
// spinner, an off-center mass. With scalar set, every eighth body on the
// moving list is one with a locked axis, which sends each eight to the
// scalar path.
static int32_t AddMovers(m2World* world, m2BodyId* bodies, bool scalar)
{
    enum
    {
        MOVERS = 210
    };
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    for (int32_t i = 0; i < MOVERS; ++i)
    {
        if (scalar && i % 7 == 0)
        {
            m2BodyDef ld = m2DefaultBodyDef();
            ld.type = m2_dynamicBody;
            ld.position = (m2Pos2){-1000.0 - 5.0 * (double)i, 0.0};
            ld.motionLocks.angularZ = true;
            (void)NewBody(world, &ld);
        }
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = i % 50 == 17 ? m2_kinematicBody : m2_dynamicBody;
        // Far out, so that every f64 addition to a position rounds.
        bd.position =
            (m2Pos2){1.0e6 / 3.0 + 3.1 * (double)(i % 15), 1.0e6 / 7.0 + 3.1 * (double)(i / 15)};
        bd.rotation = m2MakeRot(0.7f * (float)i);
        bd.linearVelocity = (m2Vec2){0.3f * (float)(i % 11) - 1.5f, 0.2f * (float)(i % 7)};
        if (i == 27)
        {
            bd.linearVelocity = (m2Vec2){600.0f, 70.0f}; // over the 400 m/s cap
        }
        bd.angularVelocity = i % 40 == 9 ? 500.0f : 0.37f * (float)(i % 23) - 4.0f;
        bd.linearDamping = i % 3 == 0 ? 0.4f : 0.0f;
        bd.angularDamping = i % 4 == 0 ? 0.3f : 0.0f;
        bd.gravityScale = i % 5 == 0 ? 0.0f : 1.0f;
        bd.enableBullet = i % 13 == 0;
        bodies[i] = NewBody(world, &bd);
        ball.center = i % 6 == 0 ? (m2Vec2){0.4f, -0.3f} : (m2Vec2){0.0f, 0.0f};
        NewCircleShape(world, bodies[i], &sd, &ball);
    }
    return MOVERS;
}

// Among many falling bodies, one with a locked axis holds it still.
static void TestLockedAxesHoldAmongManyBodies(void)
{
    enum
    {
        FALLERS = 40
    };
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId bodies[FALLERS];
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.25f};
    for (int32_t i = 0; i < FALLERS; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){2.0 * (double)i, 5.0};
        bd.motionLocks.linearY = i % 11 == 4;
        bodies[i] = NewBody(world, &bd);
        NewCircleShape(world, bodies[i], &sd, &ball);
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    bool held = true;
    bool fell = true;
    for (int32_t i = 0; i < FALLERS; ++i)
    {
        double y = m2Body_GetPosition(world, bodies[i]).y;
        held = held && (i % 11 != 4 || y == 5.0);
        fell = fell && (i % 11 == 4 || y < 4.0);
    }
    CHECK(held, "a locked axis does not move");
    CHECK(fell, "the bodies beside it fall");
    m2DestroyWorld(world);
}

// The integrator's lanes give a body the bits the scalar path gives it.
static void TestBodyLanesMatchTheScalarPath(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.enableSleep = false;
    m2World* worlds[2] = {NewWorld(&def), NewWorld(&def)};
    m2BodyId bodies[2][256];
    int32_t count = AddMovers(worlds[0], bodies[0], false);
    CHECK(AddMovers(worlds[1], bodies[1], true) == count, "the same bodies twice");
    bool same = true;
    for (int32_t step = 0; step < 90; ++step)
    {
        for (int32_t w = 0; w < 2; ++w)
        {
            m2Body_ApplyForce(worlds[w], bodies[w][3], (m2Vec2){2.0f, 9.0f});
            m2Body_ApplyTorque(worlds[w], bodies[w][4], 0.5f);
            // Takes x past M2_SPEED_LIMIT in one substep. The cap then scales
            // both axes, so y shows whether x was held at the limit first.
            m2Body_ApplyForce(worlds[w], bodies[w][35], (m2Vec2){1.0e7f, 1.5e6f});
            Step(worlds[w], 1.0f / 60.0f, 4);
        }
        for (int32_t i = 0; i < count; ++i)
        {
            m2Transform a = m2Body_GetTransform(worlds[0], bodies[0][i]);
            m2Transform b = m2Body_GetTransform(worlds[1], bodies[1][i]);
            m2Vec2 va = m2Body_GetLinearVelocity(worlds[0], bodies[0][i]);
            m2Vec2 vb = m2Body_GetLinearVelocity(worlds[1], bodies[1][i]);
            float wa = m2Body_GetAngularVelocity(worlds[0], bodies[0][i]);
            float wb = m2Body_GetAngularVelocity(worlds[1], bodies[1][i]);
            same = same && memcmp(&a, &b, sizeof(a)) == 0 && memcmp(&va, &vb, sizeof(va)) == 0 &&
                   memcmp(&wa, &wb, sizeof(wa)) == 0;
        }
    }
    CHECK(same, "the lanes and the scalar path give the same bits");
    m2DestroyWorld(worlds[0]);
    m2DestroyWorld(worlds[1]);
}

// Fewer substeps a second than the 240 of the defaults, as a server takes them.
static const struct
{
    float hertz;
    int32_t substeps;
} s_coarse[] = {{30.0f, 4}, {60.0f, 2}};

static void PinBoxes(m2World* world, m2BodyId a, m2BodyId b, m2Vec2 anchorA, m2Vec2 anchorB)
{
    m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
    jd.bodyIdA = a;
    jd.bodyIdB = b;
    jd.localAnchorA = anchorA;
    jd.localAnchorB = anchorB;
    NewRevoluteJoint(world, &jd);
}

static m2BodyId AddPlank(m2World* world, double x, double y, float halfWidth, float halfHeight)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){x, y};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.groupIndex = -1;
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

// The fastest of some bodies.
static float Fastest(const m2World* world, const m2BodyId* bodies, int32_t count)
{
    float fastest = 0.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        m2Vec2 v = m2Body_GetLinearVelocity(world, bodies[i]);
        fastest = fmaxf(fastest, sqrtf(v.x * v.x + v.y * v.y));
    }
    return fastest;
}

// A bridge and a net hang still at fewer substeps. Joints as stiff as at 240 a second
// would throw them about for as long as the world runs.
static void TestJointsHoldAtFewSubsteps(void)
{
    enum
    {
        PLANKS = 30,
        SIDE = 10
    };
    for (int32_t k = 0; k < 2; ++k)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.enableSleep = false;
        m2World* world = NewWorld(&def);
        m2BodyDef gd = m2DefaultBodyDef();
        m2BodyId ground = NewBody(world, &gd);
        m2BodyId planks[PLANKS];
        for (int32_t i = 0; i < PLANKS; ++i)
        {
            planks[i] = AddPlank(world, -14.5 + (double)i, 10.0, 0.5f, 0.1f);
            PinBoxes(world, i == 0 ? ground : planks[i - 1], planks[i],
                     i == 0 ? (m2Vec2){-15.0f, 10.0f} : (m2Vec2){0.5f, 0.0f},
                     (m2Vec2){-0.5f, 0.0f});
        }
        PinBoxes(world, planks[PLANKS - 1], ground, (m2Vec2){0.5f, 0.0f}, (m2Vec2){15.0f, 10.0f});
        m2BodyId net[SIDE * SIDE];
        for (int32_t i = 0; i < SIDE * SIDE; ++i)
        {
            int32_t x = i % SIDE;
            int32_t y = i / SIDE;
            net[i] = AddPlank(world, 30.0 + 0.5 * x, 60.0 - 0.5 * y, 0.1f, 0.1f);
            if (x > 0)
            {
                PinBoxes(world, net[i - 1], net[i], (m2Vec2){0.25f, 0.0f}, (m2Vec2){-0.25f, 0.0f});
            }
            if (y > 0)
            {
                PinBoxes(world, net[i - SIDE], net[i], (m2Vec2){0.0f, -0.25f},
                         (m2Vec2){0.0f, 0.25f});
            }
            else if (x % (SIDE - 1) == 0)
            {
                PinBoxes(world, ground, net[i], (m2Vec2){30.0f + 0.5f * (float)x, 60.25f},
                         (m2Vec2){0.0f, 0.25f});
            }
        }
        int32_t steps = 20 * (int32_t)s_coarse[k].hertz;
        for (int32_t s = 0; s < steps; ++s)
        {
            Step(world, 1.0f / s_coarse[k].hertz, s_coarse[k].substeps);
        }
        CHECK(Fastest(world, planks, PLANKS) < 2.0f, "the bridge only sways");
        CHECK(Fastest(world, net, SIDE * SIDE) < 0.2f, "the net hangs still");
        m2Pos2 first = m2Body_GetPosition(world, net[0]);
        m2Pos2 last = m2Body_GetPosition(world, net[SIDE * SIDE - 1]);
        CHECK(fabs(first.x - last.x) < 6.0 && fabs(first.y - last.y) < 6.0, "in one piece");
        m2DestroyWorld(world);
    }
}

// Columns of loose boxes come to rest at fewer substeps. Where contacts are stiffer than
// they can carry, it is the low ones that shake, and never fall.
static void TestLowColumnsRestAtFewSubsteps(void)
{
    enum
    {
        HIGHEST = 8
    };
    for (int32_t i = 0; i < 2 * 2 * (HIGHEST - 1); ++i)
    {
        int32_t k = i % 2;
        float half = i / 2 % 2 == 0 ? 0.5f : 0.1f;
        int32_t high = 2 + i / 4;
        m2WorldDef def = m2DefaultWorldDef();
        def.enableSleep = false;
        m2World* world = NewWorld(&def);
        m2BodyDef gd = m2DefaultBodyDef();
        gd.position = (m2Pos2){0.0, -1.0};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(50.0f, 1.0f);
        NewPolygonShape(world, NewBody(world, &gd), &sd, &slab);
        m2BodyId boxes[HIGHEST];
        m2Polygon box = m2MakeBox(half, half);
        for (int32_t b = 0; b < high; ++b)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){0.0, (double)half * (double)(2 * b + 1)};
            boxes[b] = NewBody(world, &bd);
            NewPolygonShape(world, boxes[b], &sd, &box);
        }
        for (int32_t s = 0; s < 20 * (int32_t)s_coarse[k].hertz; ++s)
        {
            Step(world, 1.0f / s_coarse[k].hertz, s_coarse[k].substeps);
        }
        CHECK(Fastest(world, boxes, high) < 0.002f, "the column lies still");
        double top = m2Body_GetPosition(world, boxes[high - 1]).y;
        CHECK(top > (double)half * (2.0 * high - 2.0), "and stands");
        m2DestroyWorld(world);
    }
}

// A pyramid comes to rest at fewer substeps, down to one of a 60th of a second.
static void TestPyramidStandsAtFewSubsteps(void)
{
    enum
    {
        ROWS = 12
    };
    for (int32_t k = 0; k < 3; ++k)
    {
        float hertz = k < 2 ? s_coarse[k].hertz : 60.0f;
        int32_t substeps = k < 2 ? s_coarse[k].substeps : 1;
        m2WorldDef def = m2DefaultWorldDef();
        def.enableSleep = false;
        m2World* world = NewWorld(&def);
        m2BodyDef gd = m2DefaultBodyDef();
        gd.position = (m2Pos2){0.0, -1.0};
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(50.0f, 1.0f);
        NewPolygonShape(world, NewBody(world, &gd), &sd, &slab);
        m2BodyId boxes[ROWS * (ROWS + 1) / 2];
        int32_t count = 0;
        m2Polygon box = m2MakeBox(0.5f, 0.5f);
        for (int32_t i = 0; i < ROWS; ++i)
        {
            for (int32_t j = i; j < ROWS; ++j)
            {
                m2BodyDef bd = m2DefaultBodyDef();
                bd.type = m2_dynamicBody;
                bd.position = (m2Pos2){1.02 * ((double)j - 0.5 * (double)i), 0.5 + (double)i};
                boxes[count] = NewBody(world, &bd);
                NewPolygonShape(world, boxes[count], &sd, &box);
                count += 1;
            }
        }
        for (int32_t s = 0; s < 10 * (int32_t)hertz; ++s)
        {
            Step(world, 1.0f / hertz, substeps);
        }
        CHECK(Fastest(world, boxes, count) < 0.02f, "every box lies still");
        CHECK(m2Body_GetPosition(world, boxes[count - 1]).y > (double)ROWS - 1.5, "the top is up");
        m2DestroyWorld(world);
    }
}

static m2World* SmallWorld(void)
{
    m2WorldDef wd = m2DefaultWorldDef();
    wd.bodyCapacity = 16;
    wd.shapeCapacity = 16;
    return NewWorld(&wd);
}

// A column of boxes on a lift that goes up and down, and one that falls flat on a floor,
// stand where they stood: nothing pushes them aside, and neither point of a contact is the
// one that is solved last. They walked by centimeters a minute.
static void TestColumnsKeepTheirPlace(void)
{
    static const int32_t sizes[] = {1, 3, 10};
    for (int32_t i = 0; i < 12; ++i)
    {
        m2World* world = SmallWorld();
        float hertz = i % 2 == 0 ? 60.0f : 30.0f;
        bool isLift = i < 6;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_kinematicBody;
        m2BodyId floor = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(20.0f, 0.5f);
        m2Polygon box = m2MakeBox(0.5f, 0.5f);
        NewPolygonShape(world, floor, &sd, &slab);
        bd.type = m2_dynamicBody;
        m2BodyId boxes[10];
        int32_t count = sizes[i / 2 % 3];
        double gap = isLift ? 0.0 : 0.05;
        for (int32_t k = 0; k < count; ++k)
        {
            bd.position.y = (1.0 + gap) * (double)(k + 1);
            boxes[k] = NewBody(world, &bd);
            NewPolygonShape(world, boxes[k], &sd, &box);
        }
        // Up and down by 0.8 m, in a triangle of speeds: 5 m/s2 each way.
        int32_t quarter = (int32_t)hertz / 2;
        for (int32_t s = 0; s < 20 * (int32_t)hertz; ++s)
        {
            int32_t phase = s % (4 * quarter);
            int32_t ramp = phase < 2 * quarter ? phase - quarter : 3 * quarter - phase;
            float speed = isLift ? 5.0f * (float)ramp / hertz : 0.0f;
            m2Body_SetLinearVelocity(world, floor, (m2Vec2){0.0f, speed});
            Step(world, 1.0f / hertz, 4);
        }
        double off = 0.0;
        for (int32_t k = 0; k < count; ++k)
        {
            off = fmax(off, fabs(m2Body_GetPosition(world, boxes[k]).x));
        }
        CHECK(off < 1.0e-6, "nothing walks aside by itself");
        m2DestroyWorld(world);
    }
}

// A box that falls and tumbles, and its mirror image: the two go on as each other's image,
// whichever end of a side its contact's first point lies at.
static void TestMirrorImageFallsAlike(void)
{
    for (int32_t i = 0; i < 24; ++i)
    {
        m2World* world[2] = {SmallWorld(), SmallWorld()};
        m2BodyId boxes[2];
        for (int32_t k = 0; k < 2; ++k)
        {
            float side = k == 0 ? 1.0f : -1.0f;
            m2BodyDef bd = m2DefaultBodyDef();
            m2ShapeDef sd = m2DefaultShapeDef();
            sd.restitution = i % 3 == 0 ? 0.4f : 0.0f;
            m2Polygon floor = m2MakeBox(60.0f, 0.5f);
            NewPolygonShape(world[k], NewBody(world[k], &bd), &sd, &floor);
            bd.type = m2_dynamicBody;
            bd.position.y = 2.0 + 0.1 * (double)i;
            bd.rotation = m2MakeRot(0.13f * (float)(i + 1));
            bd.rotation.s *= side;
            bd.linearVelocity.x = side * (0.3f * (float)(i % 7) - 1.0f);
            bd.angularVelocity = side * (0.7f * (float)(i % 5) - 1.4f);
            boxes[k] = NewBody(world[k], &bd);
            m2Polygon box = m2MakeBox(0.2f + 0.02f * (float)(i % 11), 0.35f);
            NewPolygonShape(world[k], boxes[k], &sd, &box);
        }
        double apart = 0.0;
        for (int32_t s = 0; s < 300; ++s)
        {
            Step(world[0], 1.0f / 60.0f, 4);
            Step(world[1], 1.0f / 60.0f, 4);
            m2Pos2 p = m2Body_GetPosition(world[0], boxes[0]);
            m2Pos2 q = m2Body_GetPosition(world[1], boxes[1]);
            apart = fmax(apart, fmax(fabs(p.x + q.x), fabs(p.y - q.y)));
        }
        CHECK(apart < 1.0e-6, "its mirror image falls like its mirror image");
        m2DestroyWorld(world[0]);
        m2DestroyWorld(world[1]);
    }
}

// A body that is locked against one axis and pressed against a slope: the slope stops it as
// it stops a body without a lock, since its contact counts on the free axis alone. It sank
// through, a part of its speed in every substep.
static void TestSlopeStopsALockedBody(void)
{
    for (int32_t i = 0; i < 24; ++i)
    {
        m2World* world = SmallWorld();
        bool isBox = i % 2 == 1;
        bool locksX = i % 4 < 2;
        float angle = 0.35f + 0.2f * (float)(i / 4); // from 20 to 77 degrees
        m2BodyDef bd = m2DefaultBodyDef();
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.friction = 0.0f;
        bd.rotation = m2MakeRot(angle);
        m2Polygon slab = m2MakeBox(20.0f, 0.5f);
        NewPolygonShape(world, NewBody(world, &bd), &sd, &slab);
        float steep = locksX ? bd.rotation.c : bd.rotation.s;
        bd.type = m2_dynamicBody;
        double away = (0.5 + 0.3) / (double)steep;
        bd.position = locksX ? (m2Pos2){0.0, away} : (m2Pos2){-away, 0.0};
        bd.rotation = m2MakeRot(isBox ? angle : 0.0f);
        bd.linearVelocity = locksX ? (m2Vec2){0.0f, -6.0f} : (m2Vec2){6.0f, 0.0f};
        bd.motionLocks.linearX = locksX;
        bd.motionLocks.linearY = !locksX;
        bd.motionLocks.angularZ = true;
        m2BodyId body = NewBody(world, &bd);
        m2Circle ball = {{0.0f, 0.0f}, 0.2f};
        m2Polygon box = m2MakeBox(0.2f, 0.2f);
        if (isBox)
        {
            NewPolygonShape(world, body, &sd, &box);
        }
        else
        {
            NewCircleShape(world, body, &sd, &ball);
        }
        for (int32_t k = 0; k < 60; ++k)
        {
            m2Body_ApplyForce(world, body, locksX ? (m2Vec2){0.0f, -2.0f} : (m2Vec2){2.0f, 0.0f});
            Step(world, 1.0f / 60.0f, 4);
        }
        m2Pos2 p = m2Body_GetPosition(world, body);
        double rests = (0.5 + 0.2) / (double)steep;
        double at = locksX ? p.y : -p.x;
        CHECK(fabs(at - rests) < 0.02, "a slope holds a body that is locked against an axis");
        m2DestroyWorld(world);
    }
}

// How deep a box that falls at 4 m/s gets into a platform that stands, or that is locked
// against y and much lighter than the box.
static float DeepestFall(bool isLocked, float ratio, float tilt)
{
    m2World* world = SmallWorld();
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = isLocked ? m2_dynamicBody : m2_staticBody;
    bd.rotation = m2MakeRot(tilt);
    bd.motionLocks.linearY = isLocked;
    bd.motionLocks.angularZ = isLocked;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon plank = m2MakeBox(2.0f, 0.1f); // as large as the box
    NewPolygonShape(world, NewBody(world, &bd), &sd, &plank);
    bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.rotation = m2MakeRot(tilt);
    bd.position = (m2Pos2){0.0, 0.66};
    bd.linearVelocity = (m2Vec2){0.0f, -4.0f};
    sd.density = 0.8f * ratio;
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2BodyId body = NewBody(world, &bd);
    NewPolygonShape(world, body, &sd, &box);
    float lowest = 1.0f;
    for (int32_t k = 0; k < 60; ++k)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2Pos2 p = m2Body_GetPosition(world, body);
        m2Rot q = m2MakeRot(tilt);
        lowest = fminf(lowest, q.c * (float)p.y - q.s * (float)p.x);
    }
    m2DestroyWorld(world);
    return 0.6f - lowest;
}

static void TestLockedPlatformCarriesAHeavyBox(void)
{
    for (int32_t i = 0; i < 4; ++i)
    {
        float tilt = i < 2 ? 0.0f : 0.02f; // level, and all but level
        float ratio = i % 2 == 0 ? 10.0f : 100.0f;
        float stands = DeepestFall(false, ratio, tilt);
        float locked = DeepestFall(true, ratio, tilt);
        CHECK(fabsf(locked - stands) < 0.001f, "a locked platform carries as one that stands");
    }
}

int main(void)
{
    TestJointsHoldAtFewSubsteps();
    TestLowColumnsRestAtFewSubsteps();
    TestPyramidStandsAtFewSubsteps();
    TestColumnsKeepTheirPlace();
    TestMirrorImageFallsAlike();
    TestSlopeStopsALockedBody();
    TestLockedPlatformCarriesAHeavyBox();
    TestImpulses();
    TestConveyor();
    TestRollingResistance();
    TestFastBallsRollOn();
    TestLostRollingResistancePushesNobody();
    TestSpinsAboutCenterOfMass();
    TestRestitution();
    TestFriction();
    TestPyramid();
    TestColorOverflow();
    TestColorOverflowHoldsFriction();
    TestColorOverflowTurnsBodies();
    TestRestingContactsSeeEveryChange();
    TestRestoreDropsKeptRows();
    TestLockedAxesHoldAmongManyBodies();
    TestBodyLanesMatchTheScalarPath();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
