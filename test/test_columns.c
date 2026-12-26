// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts kept over steps (src/kept_contact.h): columns of boxes stand
// with sleep off, on any number of workers and from a snapshot, and each
// rule that ends a kept contact has a scene that goes wrong without it.

#include "helpers.h"
#include "kept_contact.h"
#include "test_harness.h"
#include "test_task_pool.h"
#include "world_internal.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static const float DT = 1.0f / 60.0f;

static m2WorldDef AwakeDef(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.enableSleep = false;
    def.bodyCapacity = 256;
    def.shapeCapacity = 256;
    def.gravity = (m2Vec2){0.0f, -9.81f};
    return def;
}

static m2BodyId BoxAt(m2World* world, m2BodyType type, m2Pos2 center, float halfWidth,
                      float halfHeight, m2ShapeId* shape)
{
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = type;
    bodyDef.position = center;
    m2BodyId body = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    shapeDef.friction = 0.6f;
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    m2ShapeId id = NewPolygonShape(world, body, &shapeDef, &box);
    if (shape != NULL)
    {
        *shape = id;
    }
    return body;
}

// --- Columns ----------------------------------------------------------------

typedef struct Column
{
    float side;
    int32_t count;
} Column;

// All but the one of ten of 1 m fell by themselves while every step made
// its contacts anew.
static const Column s_columns[] = {{0.05f, 10}, {0.1f, 10}, {0.1f, 20}, {0.2f, 10}, {0.2f, 20},
                                   {0.5f, 20},  {1.0f, 10}, {1.0f, 20}, {1.0f, 30}, {1.0f, 50}};

enum
{
    COLUMNS = sizeof(s_columns) / sizeof(s_columns[0]),
    // The last of them fell in the seventeenth second.
    COLUMN_STEPS = 1200,
    TWIN_STEPS = 120
};

// Columns side by side, each on a floor of its own.
static m2World* BuildColumns(const m2WorldDef* def, const Column* columns, int32_t count,
                             m2BodyId* tops)
{
    m2World* world = NewWorld(def);
    for (int32_t c = 0; c < count; ++c)
    {
        double x = 4.0 * (double)c;
        double side = (double)columns[c].side;
        BoxAt(world, m2_staticBody, (m2Pos2){x, -0.5}, 1.5f, 0.5f, NULL);
        for (int32_t i = 0; i < columns[c].count; ++i)
        {
            tops[c] = BoxAt(world, m2_dynamicBody, (m2Pos2){x, side * (0.5 + (double)i)},
                            0.5f * columns[c].side, 0.5f * columns[c].side, NULL);
        }
    }
    return world;
}

// Whether a column's top is no more than so many boxes aside.
static bool Stands(const m2World* world, m2BodyId top, int32_t place, Column column, double most)
{
    m2Pos2 p = m2Body_GetPosition(world, top);
    double side = (double)column.side;
    double aside = fabs(p.x - 4.0 * (double)place) / side;
    double high = p.y / side / (double)column.count;
    bool stands = aside < most && high > 0.6;
    if (!stands)
    {
        printf("  %d of %g m: %g aside, %g high\n", (int)column.count, side, aside, high);
    }
    return stands;
}

// Eight boxes whose origins lie at a corner, every other one of two shapes:
// their centers of mass are not at their origins.
static void AddOffCenterColumn(m2World* world, double x)
{
    BoxAt(world, m2_staticBody, (m2Pos2){x, -0.5}, 1.5f, 0.5f, NULL);
    for (int32_t i = 0; i < 8; ++i)
    {
        m2BodyDef bodyDef = m2DefaultBodyDef();
        bodyDef.type = m2_dynamicBody;
        bodyDef.position = (m2Pos2){x, 0.2 * (double)i};
        m2BodyId body = NewBody(world, &bodyDef);
        m2ShapeDef shapeDef = m2DefaultShapeDef();
        int32_t parts = 1 + i % 2;
        for (int32_t k = 0; k < parts; ++k)
        {
            float left = 0.2f * (float)k / (float)parts;
            float right = 0.2f * (float)(k + 1) / (float)parts;
            m2Vec2 corners[4] = {{left, 0.0f}, {right, 0.0f}, {right, 0.2f}, {left, 0.2f}};
            m2Polygon part = MakePolygon(corners, 4, 0.0f);
            NewPolygonShape(world, body, &shapeDef, &part);
        }
    }
}

static void TestColumnsStand(void)
{
    m2BodyId tops[COLUMNS];
    m2WorldDef def = AwakeDef();
    m2World* serial = BuildColumns(&def, s_columns, COLUMNS, tops);
    AddOffCenterColumn(serial, -4.0);
    int32_t eight = 8;
    m2WorldDef pooled = AwakeDef();
    TpUseWorkers(&pooled, &eight);
    m2World* workers = BuildColumns(&pooled, s_columns, COLUMNS, tops);
    AddOffCenterColumn(workers, -4.0);
    m2World* restored = NewWorld(&def);

    bool same = true;
    for (int32_t i = 0; i < TWIN_STEPS; ++i)
    {
        if (i == TWIN_STEPS / 2)
        {
            int64_t size = SnapshotBytes(serial);
            uint8_t* bytes = (uint8_t*)malloc((size_t)size);
            CHECK(bytes != NULL && Snapshot(serial, bytes, size) == size &&
                      Restore(restored, bytes, size),
                  "the standing columns restore into a fresh world");
            free(bytes);
        }
        Step(serial, DT, 4);
        Step(workers, DT, 4);
        uint64_t hash = m2World_Hash(serial);
        same = same && m2World_Hash(workers) == hash;
        if (i >= TWIN_STEPS / 2)
        {
            Step(restored, DT, 4);
            same = same && m2World_Hash(restored) == hash;
        }
    }
    CHECK(same, "serial, on eight workers and restored halfway, all step to the same bits");
    for (int32_t i = TWIN_STEPS; i < COLUMN_STEPS; ++i)
    {
        Step(serial, DT, 4);
    }
    for (int32_t c = 0; c < COLUMNS; ++c)
    {
        CHECK(Stands(serial, tops[c], c, s_columns[c], 0.05), "a column stands");
    }
    m2DestroyWorld(serial);
    m2DestroyWorld(workers);
    m2DestroyWorld(restored);
}

// Small boxes sag by much of their size and lean by more than a degree
// while they stand, so a column of them needs its arms kept past that.
static void TestSmallColumnsStand(void)
{
    static const Column columns[] = {{0.01f, 5}, {0.01f, 10}, {0.02f, 10}, {0.02f, 15}};
    m2BodyId tops[4];
    m2WorldDef def = AwakeDef();
    m2World* world = BuildColumns(&def, columns, 4, tops);
    for (int32_t i = 0; i < COLUMN_STEPS / 2; ++i)
    {
        Step(world, DT, 4);
    }
    for (int32_t c = 0; c < 4; ++c)
    {
        CHECK(Stands(world, tops[c], c, columns[c], 0.45), "a small column stands");
    }
    m2DestroyWorld(world);
}

// --- The rules ----------------------------------------------------------------

// A box on a platform that tilts by 0.1 rad/s: at how many degrees it has
// slid a distance along it, or 0 for not within ten seconds.
static float SlidesAt(float side, double distance)
{
    m2WorldDef def = AwakeDef();
    m2World* world = NewWorld(&def);
    double half = 0.5 * (double)side;
    m2BodyId platform =
        BoxAt(world, m2_kinematicBody, (m2Pos2){0.0, -half}, 10.0f * side, 0.5f * side, NULL);
    m2BodyId box =
        BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, half}, 0.5f * side, 0.5f * side, NULL);
    m2Body_SetAngularVelocity(world, platform, 0.1f);
    float degrees = 0.0f;
    for (int32_t i = 0; i < 600 && degrees == 0.0f; ++i)
    {
        Step(world, DT, 4);
        m2Rot q = m2Body_GetRotation(world, platform);
        m2Pos2 p = m2Body_GetPosition(world, box);
        m2Pos2 o = m2Body_GetPosition(world, platform);
        double along = (p.x - o.x) * (double)q.c + (p.y - o.y) * (double)q.s;
        degrees = fabs(along) > distance ? atan2f(q.s, q.c) * 57.29578f : 0.0f;
    }
    m2DestroyWorld(world);
    return degrees;
}

// Turns: a box slides off where friction lets go, at atan(0.6) = 31
// degrees. With a normal of ten degrees ago one of 2 cm clings to 40, and
// with arms of ten degrees ago one of 1 m creeps from the start.
static void TestTiltingPlatformLetsGo(void)
{
    float ofSmall = SlidesAt(0.02f, 0.002);
    CHECK(ofSmall > 30.0f && ofSmall < 34.0f, "a small box slides off where friction lets go");
    float ofLarge = SlidesAt(1.0f, 0.002);
    CHECK(ofLarge > 30.0f && ofLarge < 36.0f, "a large box does not creep before");
}

// Points close together: a box of 1 cm pushed over a floor of separate
// boxes catches on the first seam by the little it has sunk in, and goes on
// when the contact with the next box's side is made anew.
static void TestSmallBoxPassesSeams(void)
{
    m2WorldDef def = AwakeDef();
    m2World* world = NewWorld(&def);
    const float side = 0.01f;
    const float pitch = 1.5f * side;
    for (int32_t i = 0; i < 40; ++i)
    {
        BoxAt(world, m2_staticBody, (m2Pos2){(double)(pitch * (float)(i - 2)), -0.5 * 0.015},
              0.5f * pitch, 0.5f * pitch, NULL);
    }
    m2BodyId box =
        BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.005}, 0.5f * side, 0.5f * side, NULL);
    float push = m2Body_GetMass(world, box) * 9.81f * 0.65f;
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, DT, 4);
    }
    for (int32_t i = 0; i < 300; ++i)
    {
        m2Body_ApplyForce(world, box, (m2Vec2){push, 0.0f});
        Step(world, DT, 4);
    }
    CHECK(m2Body_GetPosition(world, box).x > 0.1, "a small box pushed over seams gets along");
    m2DestroyWorld(world);
}

// A move: a box that slides until its middle is just past an edge tips over
// it. With the contact it had on the floor it would stay up.
static void TestBoxTipsOverAnEdge(void)
{
    m2WorldDef def = AwakeDef();
    m2World* world = NewWorld(&def);
    BoxAt(world, m2_staticBody, (m2Pos2){-5.0, -1.0}, 5.0f, 1.0f, NULL);
    m2BodyId box = BoxAt(world, m2_dynamicBody, (m2Pos2){-2.0, 0.5}, 0.5f, 0.5f, NULL);
    m2Body_SetLinearVelocity(world, box, (m2Vec2){5.2f, 0.0f});
    for (int32_t i = 0; i < 300; ++i)
    {
        Step(world, DT, 4);
    }
    CHECK(m2Body_GetPosition(world, box).y < -1.0, "a box that slides over an edge falls off");
    m2DestroyWorld(world);
}

// The margin: the touch ends in the step the gap leaves it, 2 cm at 5 cm/s.
static void TestTouchEndsAtTheMargin(void)
{
    m2WorldDef def = AwakeDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId floor = BoxAt(world, m2_kinematicBody, (m2Pos2){0.0, -1.0}, 5.0f, 1.0f, NULL);
    BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.5}, 0.5f, 0.5f, NULL);
    m2Body_SetLinearVelocity(world, floor, (m2Vec2){0.0f, -0.05f});
    int32_t ended = -1;
    for (int32_t i = 0; i < 60 && ended < 0; ++i)
    {
        Step(world, DT, 4);
        ended = m2World_GetContactEvents(world).endCount > 0 ? i : -1;
    }
    CHECK(ended == 24 || ended == 25, "a touch ends as the gap leaves the margin");
    m2DestroyWorld(world);
}

// A sleeper: its pair makes its contact anew before it freezes, so that a
// restore, which holds a frozen manifold to its shapes, takes the snapshot.
static void TestSleepersKeepNoContact(void)
{
    m2WorldDef def = AwakeDef();
    def.enableSleep = true;
    m2World* world = NewWorld(&def);
    BoxAt(world, m2_staticBody, (m2Pos2){0.0, -1.0}, 5.0f, 1.0f, NULL);
    m2BodyId top = m2_nullBodyId;
    for (int32_t i = 0; i < 5; ++i)
    {
        top =
            BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.05 + 0.1 * (double)i}, 0.05f, 0.05f, NULL);
    }
    int32_t kept = 0;
    bool restores = true;
    int32_t asleep = 0;
    for (int32_t i = 0; i < 300 && asleep < 4; ++i)
    {
        Step(world, DT, 4);
        kept += m2IsKept(&world->contacts.keptContacts[0]) ? 1 : 0;
        asleep += m2Body_IsAwake(world, top) ? 0 : 1;
        int64_t size = SnapshotBytes(world);
        uint8_t* bytes = (uint8_t*)malloc((size_t)size);
        restores = restores && bytes != NULL && Snapshot(world, bytes, size) == size &&
                   Restore(world, bytes, size);
        free(bytes);
    }
    CHECK(kept > 10 && asleep == 4, "a small column keeps its contacts, and then sleeps");
    CHECK(!m2IsKept(&world->contacts.keptContacts[0]), "asleep it keeps none");
    CHECK(restores, "and every step's snapshot restores");
    m2DestroyWorld(world);
}

// A new shape: a box cut to half its height comes down to the floor.
static void TestNewGeometryEndsAKeptContact(void)
{
    m2WorldDef def = AwakeDef();
    m2World* world = NewWorld(&def);
    BoxAt(world, m2_staticBody, (m2Pos2){0.0, -1.0}, 5.0f, 1.0f, NULL);
    m2ShapeId shape = m2_nullShapeId;
    m2BodyId box = BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.5}, 0.5f, 0.5f, &shape);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, DT, 4);
    }
    CHECK(m2IsKept(&world->contacts.keptContacts[0]), "a box at rest keeps its contact");
    m2Polygon half = m2MakeBox(0.5f, 0.25f);
    m2Shape_SetPolygon(world, shape, &half);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, DT, 4);
    }
    double y = m2Body_GetPosition(world, box).y;
    CHECK(y > 0.24 && y < 0.26, "a box cut lower comes down to the floor");
    m2DestroyWorld(world);
}

// A sensor pushes nothing, so its pairs keep no contact.
static void TestSensorKeepsNoContact(void)
{
    m2WorldDef def = AwakeDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    shapeDef.isSensor = true;
    m2Polygon zone = m2MakeBox(1.0f, 1.0f);
    NewPolygonShape(world, NewBody(world, &bodyDef), &shapeDef, &zone);
    BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 1.0}, 0.5f, 0.5f, NULL);
    for (int32_t i = 0; i < 4; ++i)
    {
        Step(world, DT, 4);
    }
    CHECK(world->contacts.pairCount == 1 && world->contacts.manifolds[0].pointCount == 2,
          "the box is in the zone");
    CHECK(!m2IsKept(&world->contacts.keptContacts[0]), "and their pair keeps nothing");
    m2DestroyWorld(world);
}

// A 2 cm box on a floor, without gravity, so that nothing moves by itself.
static m2World* BoxOnFloor(m2BodyId* ground, m2BodyId* box, m2Rot lean)
{
    m2WorldDef def = AwakeDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    *ground = BoxAt(world, m2_staticBody, (m2Pos2){0.0, 0.0}, 0.1f, 0.01f, NULL);
    *box = BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.0}, 0.01f, 0.01f, NULL);
    m2Body_SetTransform(world, *ground, (m2Pos2){0.0, 0.0}, lean);
    m2Rot q = m2Body_GetRotation(world, *ground);
    m2Body_SetTransform(world, *box, (m2Pos2){-0.02 * (double)q.s, 0.02 * (double)q.c}, q);
    Step(world, DT, 4);
    CHECK(m2IsKept(&world->contacts.keptContacts[0]), "the box keeps its contact");
    return world;
}

static void ExpectOwnSnapshotRestores(m2World* world, const char* what)
{
    int64_t size = SnapshotBytes(world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(world, bytes, size) == size && Restore(world, bytes, size),
          what);
    free(bytes);
}

// A floor given a rotation at the edge of what a call takes for a unit one,
// and a box that turns past the degree its normal is kept for.
static void TestLooseRotationRestores(void)
{
    m2BodyId ground;
    m2BodyId box;
    m2World* world = BoxOnFloor(&ground, &box, (m2Rot){0.94f, 0.342f});
    m2Rot turned = m2MulRot(m2Body_GetRotation(world, box), m2MakeRot(0.035f));
    m2Body_SetTransform(world, box, m2Body_GetPosition(world, box), turned);
    Step(world, DT, 4);
    CHECK(m2IsKept(&world->contacts.keptContacts[0]) &&
              world->contacts.keptContacts[0].rotationB.s != turned.s,
          "the box keeps its arms and has its normal anew");
    ExpectOwnSnapshotRestores(world, "and the world takes its own snapshot");
    m2DestroyWorld(world);
}

// Two points as far out as a restore takes them, one to each side, whose
// middle has not moved: their separations would come out past what a
// restore takes, so the contact is made anew.
static void TestFarPointsAreTestedAnew(void)
{
    m2BodyId ground;
    m2BodyId box;
    m2World* world = BoxOnFloor(&ground, &box, (m2Rot){1.0f, 0.0f});
    const float out = 7.0e5f;
    m2ManifoldPoint* p = world->contacts.manifolds[0].points;
    p[0].anchorA.y += out;
    p[0].anchorB.y -= out;
    p[1].anchorA.y -= out;
    p[1].anchorB.y += out;
    world->contacts.keptContacts[0].rotationA = m2MakeRot(0.035f);
    ExpectOwnSnapshotRestores(world, "far points on both sides restore");
    Step(world, DT, 4);
    CHECK(m2AbsF(world->contacts.manifolds[0].points[0].anchorA.y) < 1.0f,
          "the next step tests the two shapes anew");
    ExpectOwnSnapshotRestores(world, "and its snapshot restores");
    m2DestroyWorld(world);
}

// What a contact is kept by decides later steps, so the hash holds it.
static void TestHashHoldsKeptContacts(void)
{
    m2WorldDef def = AwakeDef();
    m2World* world = NewWorld(&def);
    BoxAt(world, m2_staticBody, (m2Pos2){0.0, -1.0}, 5.0f, 1.0f, NULL);
    BoxAt(world, m2_dynamicBody, (m2Pos2){0.0, 0.5}, 0.5f, 0.5f, NULL);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, DT, 4);
    }
    m2KeptContact* kept = &world->contacts.keptContacts[0];
    CHECK(m2IsKept(kept), "a box at rest keeps its contact");
    uint64_t hash = m2World_Hash(world);
    float* fields = (float*)kept;
    for (int32_t f = 0; f < (int32_t)(sizeof(*kept) / sizeof(float)); ++f)
    {
        float was = fields[f];
        fields[f] = was + 0.25f;
        CHECK(m2World_Hash(world) != hash, "the hash sees each number of a kept contact");
        fields[f] = was;
    }
    m2DestroyWorld(world);
}

// A restored world has measured no shape yet, so its first step asks every
// corner whether a contact goes on. A box that slowly turns off a floor,
// without gravity, has to go on from each step's snapshot as without one.
static void TestTurningBoxGoesOnFromASnapshot(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.enableSleep = false;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2World* other = NewWorld(&def);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.position = (m2Pos2){0.0, -1.0};
    m2Polygon floor = m2MakeBox(10.0f, 1.0f);
    NewPolygonShape(world, NewBody(world, &bodyDef), &shapeDef, &floor);
    bodyDef.type = m2_dynamicBody;
    bodyDef.position = (m2Pos2){0.0, 0.5};
    m2Polygon box = m2MakeBox(1.0f, 0.5f);
    m2BodyId body = NewBody(world, &bodyDef);
    NewPolygonShape(world, body, &shapeDef, &box);
    int64_t capacity = SnapshotBytes(world) + 65536;
    void* buffer = malloc((size_t)capacity);
    bool same = buffer != NULL;
    for (int32_t i = 0; i < 240 && same; ++i)
    {
        if (i % 40 == 0)
        {
            m2Body_SetTransform(world, body, (m2Pos2){0.0, 0.5}, (m2Rot){1.0f, 0.0f});
            m2Body_SetLinearVelocity(world, body, (m2Vec2){0.0f, 0.0f});
            m2Body_SetAngularVelocity(world, body, 0.01f * (float)(1 + i / 40));
        }
        same = Restore(other, buffer, Snapshot(world, buffer, capacity));
        Step(world, 1.0f / 60.0f, 4);
        Step(other, 1.0f / 60.0f, 4);
        same = same && m2World_Hash(world) == m2World_Hash(other);
    }
    CHECK(same, "a turning box goes on from every snapshot to the same bits");
    free(buffer);
    m2DestroyWorld(world);
    m2DestroyWorld(other);
}

int main(void)
{
    TestTurningBoxGoesOnFromASnapshot();
    TestColumnsStand();
    TestSmallColumnsStand();
    TestTiltingPlatformLetsGo();
    TestSmallBoxPassesSeams();
    TestBoxTipsOverAnEdge();
    TestTouchEndsAtTheMargin();
    TestSleepersKeepNoContact();
    TestNewGeometryEndsAKeptContact();
    TestSensorKeepsNoContact();
    TestLooseRotationRestores();
    TestFarPointsAreTestedAnew();
    TestHashHoldsKeptContacts();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
