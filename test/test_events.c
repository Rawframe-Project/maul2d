// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Event gate: begin/end symmetry across the full contact lifecycle
// (land, launch, destroy-while-touching, between-step destroy), canonical
// order, restore-clears-buffers with identical re-emission on replay,
// and the event stream hash across CI cells.

#include "helpers.h"
#include "test_harness.h"

#include "maul2d/base.h"
#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2BodyId AddSlab(m2World* world)
{
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId body = NewBody(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, body, &sd, &slab);
    return body;
}

static void TestLifecycleSymmetry(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 2.0};
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.4f};
    m2ShapeId ballShape = NewCircleShape(world, ball, &sd, &circle);

    // Fall until begin fires; exactly one begin, no end yet.
    int32_t begins = 0;
    int32_t ends = 0;
    int32_t beginStep = -1;
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2ContactEvents ev = m2World_GetContactEvents(world);
        begins += ev.beginCount;
        ends += ev.endCount;
        if (ev.beginCount > 0 && beginStep < 0)
        {
            beginStep = i;
            CHECK(ev.beginEvents[0].shapeIdB.index1 == ballShape.index1 ||
                      ev.beginEvents[0].shapeIdA.index1 == ballShape.index1,
                  "begin event names the ball shape");
        }
    }
    CHECK(begins == 1 && ends == 0, "landing produces exactly one begin");

    // Launch it away: exactly one end.
    m2Body_SetLinearVelocity(world, ball, (m2Vec2){0.0f, 30.0f});
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2ContactEvents ev = m2World_GetContactEvents(world);
        begins += ev.beginCount;
        ends += ev.endCount;
    }
    CHECK(begins == 1 && ends == 1, "launch produces exactly one end");

    m2DestroyWorld(world);
}

static void TestDestroyBookending(void)
{
    // Destroying a touching body must emit the end event, with the
    // ids as they were - and a between-step destroy must surface in the
    // next drained window, never vanish.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.85};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    m2ShapeId boxShape = NewPolygonShape(world, box, &sd, &unit);

    int32_t begins = 0;
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        begins += m2World_GetContactEvents(world).beginCount;
    }
    CHECK(begins == 1, "box landed");

    // Destroy BETWEEN steps, while touching.
    uint32_t generationAtDestroy = boxShape.generation;
    DestroyBody(world, box);
    Step(world, 1.0f / 60.0f, 4);
    m2ContactEvents ev = m2World_GetContactEvents(world);
    CHECK(ev.endCount == 1, "destroy-while-touching emits the end event");
    if (ev.endCount == 1)
    {
        bool namesBox = ev.endEvents[0].shapeIdA.index1 == boxShape.index1 ||
                        ev.endEvents[0].shapeIdB.index1 == boxShape.index1;
        CHECK(namesBox, "end event names the destroyed shape");
        uint32_t gen = ev.endEvents[0].shapeIdA.index1 == boxShape.index1
                           ? ev.endEvents[0].shapeIdA.generation
                           : ev.endEvents[0].shapeIdB.generation;
        CHECK(gen == generationAtDestroy, "end event carries the pre-destroy generation");
    }

    m2DestroyWorld(world);
}

static void TestRestoreClearsAndReplays(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    AddSlab(world);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.restitution = 0.6f;
    for (int32_t i = 0; i < 4; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-2.0 + 1.4 * (double)i, 1.0 + 0.8 * (double)i};
        m2BodyId body = NewBody(world, &bd);
        m2Circle c = {{0.0f, 0.0f}, 0.35f};
        NewCircleShape(world, body, &sd, &c);
    }

    int64_t size = m2World_GetSnapshotSize(world);
    void* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "snapshot");

    // Record the event stream (bouncy balls churn begins/ends).
    uint64_t streamA = M2_HASH_INIT;
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2ContactEvents ev = m2World_GetContactEvents(world);
        streamA = m2Hash64(streamA, ev.beginEvents,
                           (int64_t)ev.beginCount * (int64_t)sizeof(m2ContactBeginEvent));
        streamA = m2Hash64(streamA, ev.endEvents,
                           (int64_t)ev.endCount * (int64_t)sizeof(m2ContactEndEvent));
    }

    CHECK(Restore(world, snap, size), "restore");
    m2ContactEvents cleared = m2World_GetContactEvents(world);
    CHECK(cleared.beginCount == 0 && cleared.endCount == 0, "restore clears event buffers");

    uint64_t streamB = M2_HASH_INIT;
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2ContactEvents ev = m2World_GetContactEvents(world);
        streamB = m2Hash64(streamB, ev.beginEvents,
                           (int64_t)ev.beginCount * (int64_t)sizeof(m2ContactBeginEvent));
        streamB = m2Hash64(streamB, ev.endEvents,
                           (int64_t)ev.endCount * (int64_t)sizeof(m2ContactEndEvent));
    }
    CHECK(streamA == streamB, "re-simulation re-emits the identical event stream");

    free(snap);
    m2DestroyWorld(world);
}

// Whether two steps delivered the same end events.
static bool SameEnds(m2ContactEvents a, m2SensorEvents as, m2ContactEvents b, m2SensorEvents bs)
{
    return a.endCount == b.endCount && as.endCount == bs.endCount &&
           memcmp(a.endEvents, b.endEvents, (size_t)a.endCount * sizeof(*a.endEvents)) == 0 &&
           memcmp(as.endEvents, bs.endEvents, (size_t)as.endCount * sizeof(*as.endEvents)) == 0;
}

static void TestRestoreKeepsQueuedEnds(void)
{
    // A destroy between steps queues the end events of its touching
    // pairs for the next step. A snapshot taken in between carries them:
    // the step after its restore delivers the same ends the original
    // did. A snapshot from before the destroy carries none.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    AddSlab(world);
    m2BodyDef zd = m2DefaultBodyDef();
    zd.position = (m2Pos2){0.0, 0.5};
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon zone = m2MakeBox(1.0f, 1.0f);
    NewPolygonShape(world, zoneBody, &zs, &zone);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.6};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    m2ShapeId boxShape = NewPolygonShape(world, box, &sd, &unit);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    int64_t size = m2World_GetSnapshotSize(world);
    void* before = malloc((size_t)size);
    void* between = malloc((size_t)size);
    CHECK(Snapshot(world, before, size) == size, "snapshot before the destroy");
    DestroyShape(world, boxShape);
    CHECK(Snapshot(world, between, size) == size, "snapshot between the destroy and the step");
    Step(world, 1.0f / 60.0f, 4);
    m2ContactEvents ends = m2World_GetContactEvents(world);
    m2SensorEvents sensorEnds = m2World_GetSensorEvents(world);
    CHECK(ends.endCount == 1 && sensorEnds.endCount == 1,
          "the step after the destroy ends the box's contact and its overlap");
    m2ContactEndEvent end = ends.endEvents[0];
    m2SensorEndEvent sensorEnd = sensorEnds.endEvents[0];
    uint64_t hash = m2World_Hash(world);

    CHECK(Restore(world, between, size), "restore between the destroy and the step");
    Step(world, 1.0f / 60.0f, 4);
    m2ContactEvents again = m2World_GetContactEvents(world);
    m2SensorEvents sensorAgain = m2World_GetSensorEvents(world);
    CHECK(again.endCount == 1 && sensorAgain.endCount == 1 &&
              memcmp(&again.endEvents[0], &end, sizeof(end)) == 0 &&
              memcmp(&sensorAgain.endEvents[0], &sensorEnd, sizeof(sensorEnd)) == 0,
          "the step after the restore delivers the same ends");
    CHECK(m2World_Hash(world) == hash, "and reaches the same state");

    // A fresh world that restores the same snapshot delivers the same ends:
    // they travel in the snapshot's bytes, not in the world's memory.
    m2World* twin = NewWorld(&def);
    CHECK(Restore(twin, between, size), "a fresh world restores the same snapshot");
    Step(twin, 1.0f / 60.0f, 4);
    CHECK(
        SameEnds(m2World_GetContactEvents(twin), m2World_GetSensorEvents(twin), again, sensorAgain),
        "a fresh world's step delivers the same ends");

    CHECK(Restore(world, before, size), "restore before the destroy");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetContactEvents(world).endCount == 0 &&
              m2World_GetSensorEvents(world).endCount == 0,
          "an abandoned timeline's ends never arrive");

    free(before);
    free(between);
    m2DestroyWorld(twin);
    m2DestroyWorld(world);
}

static void TestDestroyShapeBookends(void)
{
    // Destroying one shape of a
    // two-shape body must end its touching contact and lighten the
    // body, while the body itself lives on.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.55};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon foot = m2MakeBox(0.4f, 0.4f);
    m2ShapeId footId = NewPolygonShape(world, body, &sd, &foot);
    m2Circle hat = {{0.0f, 0.9f}, 0.3f};
    m2ShapeId hatId = NewCircleShape(world, body, &sd, &hat);

    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    // Destroy the touching foot between steps.
    DestroyShape(world, footId);
    CHECK(!m2Shape_IsValid(world, footId), "destroyed shape id dies");
    CHECK(m2Shape_IsValid(world, hatId), "sibling shape lives");
    CHECK(m2Body_IsValid(world, body), "body survives losing a shape");

    Step(world, 1.0f / 60.0f, 4);
    m2ContactEvents events = m2World_GetContactEvents(world);
    bool sawEnd = false;
    for (int32_t i = 0; i < events.endCount; ++i)
    {
        sawEnd = sawEnd || events.endEvents[i].shapeIdA.index1 == footId.index1 ||
                 events.endEvents[i].shapeIdB.index1 == footId.index1;
    }
    CHECK(sawEnd, "destroying a touching shape emits its end event");

    m2DestroyWorld(world);
}

static void TestTypeChangeBookends(void)
{
    // Two touching dynamics; turn BOTH static and the pair stops
    // making sense, and its end must be witnessed.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.55};
    m2BodyId a = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    m2ShapeId shapeA = NewPolygonShape(world, a, &sd, &unit);
    bd.position = (m2Pos2){0.0, 1.37};
    m2BodyId b = NewBody(world, &bd);
    m2ShapeId shapeB = NewPolygonShape(world, b, &sd, &unit);

    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    m2Body_SetType(world, a, m2_staticBody);
    m2Body_SetType(world, b, m2_staticBody);
    Step(world, 1.0f / 60.0f, 4);
    m2ContactEvents events = m2World_GetContactEvents(world);
    bool sawEnd = false;
    for (int32_t i = 0; i < events.endCount; ++i)
    {
        bool hasA = events.endEvents[i].shapeIdA.index1 == shapeA.index1 ||
                    events.endEvents[i].shapeIdB.index1 == shapeA.index1;
        bool hasB = events.endEvents[i].shapeIdA.index1 == shapeB.index1 ||
                    events.endEvents[i].shapeIdB.index1 == shapeB.index1;
        sawEnd = sawEnd || (hasA && hasB);
    }
    CHECK(sawEnd, "a pair that stops making sense emits its end");

    m2DestroyWorld(world);
}

static bool SameShape(m2ShapeId a, m2ShapeId b)
{
    return a.index1 == b.index1 && a.generation == b.generation;
}

static void TestSensors(void)
{
    // A checkpoint zone: the runner falls through it (no response),
    // the zone reports enter and exit on the SENSOR stream only, the
    // contact stream never hears about it, and a body parked inside a
    // sensor still earns its sleep.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    m2BodyDef zd = m2DefaultBodyDef();
    zd.position = (m2Pos2){0.0, 3.0};
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon zone = m2MakeBox(1.5f, 0.5f);
    m2ShapeId zoneId = NewPolygonShape(world, zoneBody, &zs, &zone);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 6.0};
    m2BodyId runner = NewBody(world, &bd);
    m2ShapeDef rs = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.3f};
    m2ShapeId runnerId = NewCircleShape(world, runner, &rs, &ball);

    bool sawEnter = false;
    bool sawExit = false;
    bool contactStreamPolluted = false;
    uint64_t enterStep = 0;
    for (int32_t i = 0; i < 180; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2SensorEvents sensor = m2World_GetSensorEvents(world);
        for (int32_t k = 0; k < sensor.beginCount; ++k)
        {
            const m2SensorBeginEvent* e = &sensor.beginEvents[k];
            if (SameShape(e->sensorShapeId, zoneId) && SameShape(e->visitorShapeId, runnerId))
            {
                sawEnter = true;
                enterStep = e->step;
            }
        }
        for (int32_t k = 0; k < sensor.endCount; ++k)
        {
            sawExit = sawExit || (SameShape(sensor.endEvents[k].sensorShapeId, zoneId) &&
                                  SameShape(sensor.endEvents[k].visitorShapeId, runnerId));
        }
        m2ContactEvents contact = m2World_GetContactEvents(world);
        for (int32_t k = 0; k < contact.beginCount; ++k)
        {
            contactStreamPolluted = contactStreamPolluted ||
                                    contact.beginEvents[k].shapeIdA.index1 == zoneId.index1 ||
                                    contact.beginEvents[k].shapeIdB.index1 == zoneId.index1;
        }
    }
    CHECK(sawEnter, "the zone reports the runner entering");
    CHECK(sawExit, "and leaving out the bottom");
    CHECK(!contactStreamPolluted, "the contact stream never hears about sensors");
    CHECK(m2Body_GetPosition(world, runner).y < 1.0, "the runner fell straight through the zone");
    CHECK(enterStep > 0, "the sensor begin carries its step");

    // A box parked inside a sensor zone still sleeps (sensors never
    // hold anyone awake).
    m2BodyDef pd = m2DefaultBodyDef();
    pd.position = (m2Pos2){5.0, 0.6};
    m2BodyId parkZoneBody = NewBody(world, &pd);
    m2ShapeDef ps = m2DefaultShapeDef();
    ps.isSensor = true;
    m2Polygon parkZone = m2MakeBox(1.0f, 1.0f);
    NewPolygonShape(world, parkZoneBody, &ps, &parkZone);
    bd.position = (m2Pos2){5.0, 0.45};
    m2BodyId parked = NewBody(world, &bd);
    m2ShapeDef qs = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, parked, &qs, &unit);
    bool slept = false;
    for (int32_t i = 0; i < 300 && !slept; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        slept = !m2Body_IsAwake(world, parked);
    }
    CHECK(slept, "a body parked inside a sensor still sleeps");

    // For sensors: destroy the park zone while overlapped - the
    // sensor end must be witnessed in the next window.
    DestroyBody(world, parkZoneBody);
    Step(world, 1.0f / 60.0f, 4);
    m2SensorEvents after = m2World_GetSensorEvents(world);
    bool sawDestroyEnd = false;
    for (int32_t k = 0; k < after.endCount; ++k)
    {
        sawDestroyEnd = true;
    }
    CHECK(sawDestroyEnd, "destroying an overlapped sensor emits its end");

    m2DestroyWorld(world);
}

static void TestSensorEventRoles(void)
{
    // The sensor is created after the shape it senses, so it has the
    // higher index and the second place in the pair; the events still
    // name it as the sensor, on the step's stream and on the destroy queue.
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 2.0};
    bd.gravityScale = 0.0f;
    m2BodyId visitorBody = NewBody(world, &bd);
    m2ShapeDef vs = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.3f};
    m2ShapeId visitor = NewCircleShape(world, visitorBody, &vs, &ball);
    m2BodyDef zd = m2DefaultBodyDef();
    zd.position = (m2Pos2){0.0, 2.0};
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon area = m2MakeBox(1.0f, 1.0f);
    m2ShapeId zone = NewPolygonShape(world, zoneBody, &zs, &area);

    Step(world, 1.0f / 60.0f, 4);
    m2SensorEvents begin = m2World_GetSensorEvents(world);
    CHECK(begin.beginCount == 1 && SameShape(begin.beginEvents[0].sensorShapeId, zone) &&
              SameShape(begin.beginEvents[0].visitorShapeId, visitor) &&
              begin.beginEvents[0].step + 1 == m2World_GetStepCount(world),
          "a sensor of higher index is named as the sensor on its begin");

    DestroyBody(world, visitorBody);
    Step(world, 1.0f / 60.0f, 4);
    m2SensorEvents end = m2World_GetSensorEvents(world);
    CHECK(end.endCount == 1 && SameShape(end.endEvents[0].sensorShapeId, zone) &&
              SameShape(end.endEvents[0].visitorShapeId, visitor),
          "and on the end a destroyed visitor queues");
    m2DestroyWorld(world);
}

static void TestBeginEventPayload(void)
{
    // A ball dropped from a known height: the begin event must say
    // where it hit, which way, how hard and on what - and the physics
    // answer sqrt(2gh) is checkable to a few percent.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){50.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    fs.materialId = 4;
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){50.0, 2.25}; // ball bottom 2m above the floor top
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef bs = m2DefaultShapeDef();
    bs.materialId = 9;
    m2Circle circle = {{0.0f, 0.0f}, 0.25f};
    NewCircleShape(world, ball, &bs, &circle);

    bool sawBegin = false;
    m2ContactBeginEvent hit;
    memset(&hit, 0, sizeof(hit));
    for (int32_t i = 0; i < 120 && !sawBegin; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        m2ContactEvents events = m2World_GetContactEvents(world);
        if (events.beginCount > 0)
        {
            hit = events.beginEvents[0];
            sawBegin = true;
        }
    }
    CHECK(sawBegin, "the drop produces a begin event");
    CHECK(hit.pointCount >= 1, "the event carries contact points");
    float ny = hit.normal.y;
    CHECK(ny == 1.0f || ny == -1.0f, "the normal is vertical");
    CHECK(hit.points[0].x > 49.9 && hit.points[0].x < 50.1, "the hit lands where it should");
    CHECK(hit.points[0].y > -0.15 && hit.points[0].y < 0.15, "on the floor's surface");
    // v = sqrt(2*10*2) = 6.32 m/s; speculative contact fires a touch
    // early, so accept a small undershoot band.
    CHECK(hit.approachSpeed > 5.6f && hit.approachSpeed < 6.6f,
          "approach speed tells the impact story");
    CHECK(hit.materialIdA == 4 && hit.materialIdB == 9,
          "and each shape's surface type, the floor's first as its shape is");

    m2DestroyWorld(world);
}

// A sensor counts a shape that overlaps it, not one merely near it: a
// ball held 0.015 m above a sensor, within the 0.02 m a solid contact
// reaches ahead, is outside; one 0.01 m into it is inside from the first
// step.
static void TestSensorCountsOnlyOverlap(void)
{
    const float gaps[2] = {0.015f, -0.01f};
    for (int32_t g = 0; g < 2; ++g)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = 4;
        def.shapeCapacity = 4;
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyDef zd = m2DefaultBodyDef();
        m2BodyId zoneBody = NewBody(world, &zd);
        m2ShapeDef zs = m2DefaultShapeDef();
        zs.isSensor = true;
        m2Polygon zone = m2MakeBox(1.0f, 0.25f);
        m2ShapeId zoneId = NewPolygonShape(world, zoneBody, &zs, &zone);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.0, 0.35 + (double)gaps[g]};
        m2BodyId ball = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle circle = {{0.0f, 0.0f}, 0.1f};
        NewCircleShape(world, ball, &sd, &circle);
        Step(world, 1.0f / 60.0f, 4);
        int32_t begins = m2World_GetSensorEvents(world).beginCount;
        int32_t inside = m2Shape_GetSensorOverlaps(world, zoneId, NULL, 0);
        if (g == 0)
        {
            CHECK(begins == 0 && inside == 0, "a ball 0.015 m outside a sensor is not inside it");
        }
        else
        {
            CHECK(begins == 1 && inside == 1, "a ball 0.01 m into it is, from the first step");
        }
        m2DestroyWorld(world);
    }
}

// A sensor reports who is inside after the step: a ball falling through
// one is listed exactly on the steps whose end pose overlaps the sensor,
// and its begin and end events come on the first step in and out.
static void TestSensorReportsTheStepsEnd(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef zd = m2DefaultBodyDef();
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon zone = m2MakeBox(1.0f, 0.25f);
    m2ShapeId zoneId = NewPolygonShape(world, zoneBody, &zs, &zone);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 3.0};
    m2BodyId ball = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.1f};
    NewCircleShape(world, ball, &sd, &circle);
    bool agrees = true;
    bool wasInside = false;
    int32_t begins = 0;
    int32_t ends = 0;
    bool timely = true;
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        double y = m2Body_GetPosition(world, ball).y;
        bool overlapping = y - 0.1 < 0.25 && y + 0.1 > -0.25;
        int32_t listed = m2Shape_GetSensorOverlaps(world, zoneId, NULL, 0);
        agrees = agrees && listed == (overlapping ? 1 : 0);
        m2SensorEvents events = m2World_GetSensorEvents(world);
        begins += events.beginCount;
        ends += events.endCount;
        timely = timely && events.beginCount == (overlapping && !wasInside ? 1 : 0) &&
                 events.endCount == (!overlapping && wasInside ? 1 : 0);
        wasInside = overlapping;
    }
    CHECK(agrees, "the overlap list matches the ball's pose after every step");
    CHECK(begins == 1 && ends == 1, "one begin and one end");
    CHECK(timely, "each on the first step in and the first step out");
    m2DestroyWorld(world);
}

// A visitor teleported far out of a sensor between steps loses its pair
// at the next step's start; the end it is owed is a sensor event, never a
// contact end.
static void TestTeleportedVisitorEndsAsSensorEvent(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2BodyDef zd = m2DefaultBodyDef();
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon zone = m2MakeBox(1.0f, 1.0f);
    NewPolygonShape(world, zoneBody, &zs, &zone);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_kinematicBody;
    m2BodyId visitor = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 0.0f}, 0.2f};
    NewCircleShape(world, visitor, &sd, &circle);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetSensorEvents(world).beginCount == 1, "the visitor begins inside");
    m2Body_SetTransform(world, visitor, (m2Pos2){100.0, 0.0}, m2MakeRot(0.0f));
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetSensorEvents(world).endCount == 1, "its end is a sensor event");
    CHECK(m2World_GetContactEvents(world).endCount == 0, "and no contact end");
    m2DestroyWorld(world);
}

static void TestSensorOverlapQuery(void)
{
    // Two visitors inside the zone, one outside: the list names
    // exactly the two, in canonical order, with a truthful total.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    def.bodyCapacity = 8;

    m2BodyDef zd = m2DefaultBodyDef();
    zd.position = (m2Pos2){0.0, 0.0};
    m2BodyId zoneBody = NewBody(world, &zd);
    m2ShapeDef zs = m2DefaultShapeDef();
    zs.isSensor = true;
    m2Polygon zone = m2MakeBox(2.0f, 2.0f);
    m2ShapeId zoneId = NewPolygonShape(world, zoneBody, &zs, &zone);

    m2ShapeId visitors[3];
    double xs[3] = {-0.5, 0.5, 10.0}; // third is far away
    for (int32_t i = 0; i < 3; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_kinematicBody; // hang in place, no gravity fall
        bd.position = (m2Pos2){xs[i], 0.0};
        m2BodyId body = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Circle c = {{0.0f, 0.0f}, 0.3f};
        visitors[i] = NewCircleShape(world, body, &sd, &c);
    }
    for (int32_t i = 0; i < 5; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    m2ShapeId inside[4];
    int32_t total = m2Shape_GetSensorOverlaps(world, zoneId, inside, 4);
    CHECK(total == 2, "two visitors inside");
    CHECK(inside[0].index1 == visitors[0].index1 && inside[1].index1 == visitors[1].index1,
          "canonical order");
    CHECK(m2Shape_GetSensorOverlaps(world, zoneId, inside, 1) == 2, "truthful beyond capacity");
    CHECK(m2Shape_GetSensorOverlaps(world, zoneId, NULL, 0) == 2,
          "a null array with a capacity of 0 measures");
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(m2Shape_GetSensorOverlaps(world, visitors[0], inside, 4) == 0,
          "a solid shape, the wrong kind, lists nothing");
    CHECK(inside[0].index1 == 0 && inside[1].index1 == 0 && inside[2].index1 == 0 &&
              inside[3].index1 == 0,
          "and clears the array over its capacity");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 1, "and counts one misuse");

    m2DestroyWorld(world);
}

int main(void)
{
    TestSensorOverlapQuery();
    TestBeginEventPayload();
    TestSensors();
    TestSensorEventRoles();
    TestTypeChangeBookends();
    TestDestroyShapeBookends();
    TestLifecycleSymmetry();
    TestDestroyBookending();
    TestRestoreClearsAndReplays();
    TestRestoreKeepsQueuedEnds();
    TestSensorCountsOnlyOverlap();
    TestSensorReportsTheStepsEnd();
    TestTeleportedVisitorEndsAsSensorEvent();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
