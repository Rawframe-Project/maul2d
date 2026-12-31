// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// World suite: the rollback identity (hash-sequence equality plus
// snapshot -> restore -> re-snapshot byte-compare), id semantics
// (generation staleness, FIFO reuse, replay re-minting, a stale world
// id), refusals and out-of-memory creation, counters and validation,
// and the world-level behavior of bodies: teleports, type changes,
// gravity, wind, explosions, sleep, mass, shatter, dominance, motion
// locks and water volumes.

#include "helpers.h"
#include "test_harness.h"
#include "test_task_pool.h"

#include "maul2d/maul2d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m2World* MakeTestWorld(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 256;
    return NewWorld(&def);
}

static void SpawnScene(m2World* world)
{
    m2BodyDef groundDef = m2DefaultBodyDef();
    groundDef.position = (m2Pos2){0.0, -1.0};
    NewBody(world, &groundDef);

    for (int32_t i = 0; i < 50; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){1.0e6 + 0.1 * (double)(i % 10), 5.0 + 1.1 * (double)(i / 10)};
        bd.rotation = m2MakeRot(0.05f * (float)i);
        bd.linearVelocity = (m2Vec2){0.25f * (float)(i % 5) - 0.5f, 0.0f};
        bd.angularVelocity = 0.3f * (float)(i % 3) - 0.3f;
        bd.userData = (uint64_t)i;
        NewBody(world, &bd);
    }
}

static void TestRollbackIdentity(void)
{
    m2World* world = MakeTestWorld();
    CHECK(world != NULL, "world creation");
    SpawnScene(world);

    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    int64_t size = m2World_GetSnapshotSize(world);
    void* snapA = malloc((size_t)size);
    void* snapB = malloc((size_t)size);
    CHECK(Snapshot(world, snapA, size) == size, "snapshot A");

    // Immediate restore + re-snapshot must be byte-identical (oracle 2).
    CHECK(Restore(world, snapA, size), "restore A");
    CHECK(Snapshot(world, snapB, size) == size, "snapshot B");
    CHECK(memcmp(snapA, snapB, (size_t)size) == 0, "restore->re-snapshot byte-compare");

    // Trajectory identity: continue, record hashes; restore, re-run, compare.
    uint64_t hashes[60];
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        hashes[i] = m2World_Hash(world);
    }
    CHECK(Restore(world, snapA, size), "restore for replay");
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        CHECK(m2World_Hash(world) == hashes[i], "rollback identity: hash sequence must match");
    }

    // Post-restore create/destroy determinism:
    // the same commands after restore must mint bit-identical ids.
    CHECK(Restore(world, snapA, size), "restore for id re-mint");
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    m2BodyId mintedA = NewBody(world, &bd);
    CHECK(Restore(world, snapA, size), "restore again");
    m2BodyId mintedB = NewBody(world, &bd);
    CHECK(mintedA.index1 == mintedB.index1 && mintedA.generation == mintedB.generation,
          "replay re-mints identical ids");

    free(snapA);
    free(snapB);
    m2DestroyWorld(world);
}

// Destroying the null world does nothing.
static void TestDestroyNullWorld(void)
{
    m2DestroyWorld(NULL);
    CHECK(true, "destroying the null world returns");
}

static void TestIdSemantics(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId a = NewBody(world, &bd);
    m2BodyId b = NewBody(world, &bd);
    CHECK(m2Body_IsValid(world, a) && m2Body_IsValid(world, b), "created ids valid");

    DestroyBody(world, a);
    CHECK(!m2Body_IsValid(world, a), "destroyed id is stale");

    // FIFO reuse: the freed slot goes to the queue tail, so the next two
    // creates use fresh slots before slot 0 comes around again.
    m2BodyId c = NewBody(world, &bd);
    m2BodyId d = NewBody(world, &bd);
    CHECK(c.index1 != a.index1 && d.index1 != a.index1, "FIFO reuse distance");
    m2BodyId e = NewBody(world, &bd);
    CHECK(e.index1 == a.index1 && e.generation != a.generation,
          "recycled slot carries a bumped generation");
    CHECK(!m2Body_IsValid(world, a), "stale id stays stale after slot reuse");
    CHECK(NewBody(world, &bd).index1 == 0, "capacity exhaustion returns the null id");

    Step(world, 1.0f / 60.0f, 1); // step with dead slots present
    m2DestroyWorld(world);
}

// awakeCount counts enabled, awake dynamic bodies, as maul3d's does:
// static and kinematic bodies never sleep, so counting them would make a
// world whose every box sleeps look awake.
static void TestAwakeCountIsDynamicOnly(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &groundDef);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    boxDef.position = (m2Pos2){0.0, 1.0};
    m2BodyId box = NewBody(world, &boxDef);
    CHECK(m2Body_IsValid(world, ground) && m2World_GetCounters(world).awakeCount == 1,
          "a static ground and an awake box count one");
    m2Body_SetAwake(world, box, false);
    m2Counters counters = m2World_GetCounters(world);
    CHECK(counters.bodyCount == 2 && counters.awakeCount == 0,
          "a static ground and a sleeping box count none");

    boxDef.type = m2_kinematicBody;
    NewBody(world, &boxDef);
    CHECK(m2World_GetCounters(world).awakeCount == 0, "nor does a kinematic body");
    m2Body_SetAwake(world, box, true);
    m2Body_Enable(world, box, false);
    CHECK(m2World_GetCounters(world).awakeCount == 0, "nor a disabled dynamic one");
    m2Body_Enable(world, box, true);
    CHECK(m2World_GetCounters(world).awakeCount == 1, "enabled again, the box counts");
    m2DestroyWorld(world);
}

static void TestCountersAndProfile(void)
{
    // Counters are deterministic; neither they nor the wall-clock profile
    // may touch the simulation hash.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);

    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &fd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(15.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);
    m2BodyId lifted = m2_nullBodyId;
    for (int32_t i = 0; i < 6; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-2.5 + (double)i, 0.55};
        m2BodyId body = NewBody(world, &bd);
        lifted = i == 0 ? body : lifted;
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.45f, 0.45f);
        NewPolygonShape(world, body, &sd, &box);
    }

    for (int32_t i = 0; i < 10; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }

    m2Counters counters = m2World_GetCounters(world);
    CHECK(counters.bodyCount == 7 && counters.shapeCount == 7, "body and shape counts");
    CHECK(counters.awakeCount == 6, "every box still awake early on, the static slab not counted");
    CHECK(counters.jointCount == 0, "no joints in this scene");
    CHECK(counters.touchingCount == 6, "six boxes rest on the slab");
    CHECK(counters.contactCount >= counters.touchingCount,
          "speculative pairs may outnumber touching ones");
    CHECK(counters.constraintCount == 6, "one constraint per touching pair");
    CHECK(counters.colorCount >= 1 && counters.overflowCount == 0, "colored without overflow");
    CHECK(counters.stepCount == 10, "step count mirrors the world");

    // Diagnostics never touch the simulation: hash before == after.
    uint64_t before = m2World_Hash(world);
    for (int32_t i = 0; i < 25; ++i)
    {
        m2World_GetCounters(world);
        m2World_GetProfile(world);
    }
    CHECK(m2World_Hash(world) == before, "diagnostics are read-only");

    // Twin world, same ops: counters identical (determinism).
    m2World* twin = NewWorld(&def);
    m2BodyId floor2 = NewBody(twin, &fd);
    NewPolygonShape(twin, floor2, &fs, &slab);
    for (int32_t i = 0; i < 6; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){-2.5 + (double)i, 0.55};
        m2BodyId body = NewBody(twin, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.45f, 0.45f);
        NewPolygonShape(twin, body, &sd, &box);
    }
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(twin, 1.0f / 60.0f, 4);
    }
    m2Counters twinCounters = m2World_GetCounters(twin);
    CHECK(SameCounters(&counters, &twinCounters), "twin worlds report identical counters");

    // A restore brings back the counts of what the world holds and leaves
    // the last-step counts, which describe the last step this world took.
    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "snapshot at step 10");
    m2World* fresh = NewWorld(&def);
    CHECK(Restore(fresh, snap, size), "a fresh world takes the snapshot");
    m2Counters restored = m2World_GetCounters(fresh);
    CHECK(restored.bodyCount == 7 && restored.touchingCount == 6 &&
              restored.contactCount == counters.contactCount && restored.stepCount == 10,
          "the held counts come back with the state");
    CHECK(restored.constraintCount == 0 && restored.colorCount == 0,
          "a world that never stepped has no last step to count");
    m2Body_SetTransform(world, lifted, (m2Pos2){-2.5, 5.0}, (m2Rot){.c = 1.0f, .s = 0.0f});
    Step(world, 1.0f / 60.0f, 4);
    m2Counters stepped = m2World_GetCounters(world);
    CHECK(stepped.constraintCount == 5, "the lifted box left its constraint");
    CHECK(Restore(world, snap, size), "the world rolls back to step 10");
    m2Counters rolled = m2World_GetCounters(world);
    CHECK(rolled.touchingCount == 6 && rolled.stepCount == 10, "the held counts roll back");
    CHECK(rolled.constraintCount == stepped.constraintCount &&
              rolled.colorCount == stepped.colorCount,
          "the last-step counts still describe the step before the rollback");
    Step(world, 1.0f / 60.0f, 4);
    Step(fresh, 1.0f / 60.0f, 4);
    rolled = m2World_GetCounters(world);
    restored = m2World_GetCounters(fresh);
    CHECK(SameCounters(&rolled, &restored), "after a step both report the same counters");

    m2DestroyWorld(fresh);
    m2DestroyWorld(twin);
    m2DestroyWorld(world);
    free(snap);
}

static void TestKineticEnergy(void)
{
    // Analytic: one ball, known mass, known velocity. Then the energy
    // must be twin-identical and vanish with sleep.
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
    m2Body_SetLinearVelocity(world, ball, (m2Vec2){3.0f, 4.0f}); // speed 5

    double mass = 3.14159265358979 * 0.25; // rho=1, r=0.5
    double expected = 0.5 * mass * 25.0;
    double energy = m2World_GetKineticEnergy(world);
    double err = energy - expected;
    CHECK(err > -1.0e-4 && err < 1.0e-4, "kinetic energy matches the hand computation");

    m2DestroyWorld(world);

    // A settling stack: energy decays to exactly zero once asleep,
    // and twin worlds agree to the bit the whole way down.
    m2WorldDef def2 = m2DefaultWorldDef();
    def2.bodyCapacity = 16;
    def2.shapeCapacity = 16;
    m2World* a = NewWorld(&def2);
    m2World* b = NewWorld(&def2);
    for (int32_t twin = 0; twin < 2; ++twin)
    {
        m2World* w = twin == 0 ? a : b;
        m2BodyDef fd = m2DefaultBodyDef();
        fd.position = (m2Pos2){0.0, -0.5};
        m2BodyId floor = NewBody(w, &fd);
        m2ShapeDef fs = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(10.0f, 0.5f);
        NewPolygonShape(w, floor, &fs, &slab);
        for (int32_t i = 0; i < 4; ++i)
        {
            m2BodyDef box = m2DefaultBodyDef();
            box.type = m2_dynamicBody;
            box.position = (m2Pos2){0.0, 0.7 + 1.05 * (double)i};
            m2BodyId body = NewBody(w, &box);
            m2ShapeDef bs = m2DefaultShapeDef();
            m2Polygon unit = m2MakeBox(0.45f, 0.45f);
            NewPolygonShape(w, body, &bs, &unit);
        }
    }
    bool everAwake = false;
    for (int32_t i = 0; i < 300; ++i)
    {
        Step(a, 1.0f / 60.0f, 4);
        Step(b, 1.0f / 60.0f, 4);
        double ea = m2World_GetKineticEnergy(a);
        double eb = m2World_GetKineticEnergy(b);
        CHECK(ea == eb, "twin worlds agree on energy to the bit");
        everAwake = everAwake || ea > 0.0;
    }
    CHECK(everAwake, "the stack had energy while falling");
    CHECK(m2World_GetKineticEnergy(a) == 0.0, "sleep zeroes the ledger");
    m2DestroyWorld(a);
    m2DestroyWorld(b);
}

static void TestTeleport(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 5.0};
    bd.linearVelocity = (m2Vec2){1.5f, 0.0f};
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle c = {{0.0f, 0.0f}, 0.4f};
    NewCircleShape(world, body, &sd, &c);

    m2Body_SetTransform(world, body, (m2Pos2){100.0, -3.0}, m2MakeRot(0.5f));
    m2Pos2 p = m2Body_GetPosition(world, body);
    CHECK(p.x == 100.0 && p.y == -3.0, "teleport moves the origin exactly");
    m2Vec2 v = m2Body_GetLinearVelocity(world, body);
    CHECK(v.x == 1.5f && v.y == 0.0f, "teleport leaves velocity untouched");

    // Ray finds it at the new home immediately (broadphase refreshed).
    CastResult hit =
        RayClosest(world, (m2Pos2){100.0, 2.0}, (m2Vec2){0.0f, -6.0f}, m2DefaultQueryFilter());
    CHECK(hit.hit, "queries see the teleported body at once");

    CHECK(m2World_GetJournalBaseSize(world) == 24 + m2World_GetSnapshotSize(world),
          "journal base size is header plus snapshot");

    m2DestroyWorld(world);
}

static void TestSetType(void)
{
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

    // A falling box freezes mid-air when it turns static...
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 4.0};
    m2BodyId shelf = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.1f);
    NewPolygonShape(world, shelf, &sd, &unit);
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Body_SetType(world, shelf, m2_staticBody);
    double frozenY = m2Body_GetPosition(world, shelf).y;
    m2Vec2 v = m2Body_GetLinearVelocity(world, shelf);
    CHECK(v.x == 0.0f && v.y == 0.0f, "becoming static zeroes velocity");
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, shelf).y == frozenY, "a static shelf hangs mid-air");

    // ...carries a dynamic guest on its migrated proxy...
    m2BodyDef gd = m2DefaultBodyDef();
    gd.type = m2_dynamicBody;
    gd.position = (m2Pos2){0.0, frozenY + 0.5};
    m2BodyId guest = NewBody(world, &gd);
    m2Polygon g = m2MakeBox(0.3f, 0.3f);
    NewPolygonShape(world, guest, &sd, &g);
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, guest).y > frozenY + 0.3, "a guest rests on the frozen shelf");

    // ...and drops like anyone else once it is dynamic again.
    m2Body_SetType(world, shelf, m2_dynamicBody);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, shelf).y < frozenY - 0.5, "dynamic again, it falls");
    CHECK(m2Body_GetPosition(world, shelf).y > 0.0, "and lands on the real floor");

    m2DestroyWorld(world);
}

static void TestRuntimeGravity(void)
{
    // Flip gravity over a sleeping box: it must wake and rise, not
    // float against the new gravity.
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
    for (int32_t i = 0; i < 200; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, box), "asleep under the old sky");

    m2World_SetGravity(world, (m2Vec2){0.0f, 10.0f});
    m2Vec2 g = m2World_GetGravity(world);
    CHECK(g.y == 10.0f, "the getter reads the new sky");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_IsAwake(world, box), "the sleeper feels the flip");
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, box).y > 3.0, "and falls upward");

    m2DestroyWorld(world);
}

// Destroying a body must wake whoever was resting on it, the same
// rule teleports and type changes already obey; otherwise sleepers
// would float on nothing.
static void TestDestroyWakesSleepers(void)
{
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
    for (int32_t i = 0; i < 250; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, box), "box sleeps on the floor");

    DestroyBody(world, floor);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_IsAwake(world, box), "yanking the floor wakes the sleeper");
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, box).y < -5.0, "and it falls");
    m2DestroyWorld(world);
}

// The integrator walk: an editor or engine layer must be able to
// enumerate every live object from a bare world id, read types and
// filters back, and see destroys reflected. Ascending slot order,
// truthful totals.
static void TestEnumerationWalk(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.jointCapacity = 8;
    m2World* world = NewWorld(&def);

    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -1.0};
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef gs = m2DefaultShapeDef();
    m2Polygon slabPoly = m2MakeBox(8.0f, 0.5f);
    m2ShapeId slab = NewPolygonShape(world, ground, &gs, &slabPoly);
    m2Vec2 pts[6] = {{6.0f, 2.0f}, {4.0f, 2.0f},  {2.0f, 2.0f},
                     {0.0f, 2.0f}, {-2.0f, 2.0f}, {-4.0f, 2.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 6;
    m2ChainId ledge = NewChain(world, ground, &chain);

    m2BodyDef hd = m2DefaultBodyDef();
    hd.position = (m2Pos2){0.0, 6.0};
    m2BodyId hook = NewBody(world, &hd);

    m2BodyDef ad = m2DefaultBodyDef();
    ad.type = m2_dynamicBody;
    ad.position = (m2Pos2){0.0, 4.0};
    m2BodyId boxA = NewBody(world, &ad);
    m2ShapeDef asd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, boxA, &asd, &unit);

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){3.0, 0.5};
    m2BodyId boxB = NewBody(world, &bd);
    NewPolygonShape(world, boxB, &asd, &unit);
    m2ShapeDef sensorDef = m2DefaultShapeDef();
    sensorDef.isSensor = true;
    m2Circle aura = {{0.0f, 0.0f}, 1.5f};
    m2ShapeId auraShape = NewCircleShape(world, boxB, &sensorDef, &aura);

    m2DistanceJointDef dj = m2DefaultDistanceJointDef();
    dj.bodyIdA = hook;
    dj.bodyIdB = boxA;
    m2JointId rope = NewDistanceJoint(world, &dj);
    m2RevoluteJointDef rj = m2DefaultRevoluteJointDef();
    rj.bodyIdA = ground;
    rj.bodyIdB = boxB;
    m2JointId pin = NewRevoluteJoint(world, &rj);

    // Totals are truthful regardless of capacity.
    CHECK(m2World_GetBodies(world, NULL, 0) == 4, "four live bodies");
    m2BodyId two[2];
    CHECK(m2World_GetBodies(world, two, 2) == 4, "small capacity still reports four");
    m2BodyId bodies[8];
    int32_t n = m2World_GetBodies(world, bodies, 8);
    CHECK(n == 4, "the full walk finds four");
    bool ascending = true;
    for (int32_t i = 1; i < n; ++i)
    {
        ascending = ascending && bodies[i - 1].index1 < bodies[i].index1;
    }
    CHECK(ascending, "bodies arrive in ascending slot order");
    CHECK(m2World_GetJoints(world, NULL, 0) == 2, "two joints");
    CHECK(m2World_GetChains(world, NULL, 0) == 1, "one chain");

    // Per-body shape walks.
    CHECK(m2Body_GetShapes(world, ground, NULL, 0) == 4, "slab plus three chain segments");
    m2ShapeId groundShapes[8];
    int32_t gn = m2Body_GetShapes(world, ground, groundShapes, 8);
    int32_t segments = 0;
    for (int32_t i = 0; i < gn; ++i)
    {
        segments += m2Shape_GetType(world, groundShapes[i]) == m2_chainSegmentShape ? 1 : 0;
    }
    CHECK(segments == 3, "and the walk can tell which are chain links");
    CHECK(m2Body_GetShapes(world, boxB, NULL, 0) == 2, "box B carries body and aura");

    // Types and flags read back.
    CHECK(m2Body_GetType(world, ground) == m2_staticBody, "ground reads static");
    CHECK(m2Body_GetType(world, boxA) == m2_dynamicBody, "box A reads dynamic");
    m2Body_SetType(world, boxA, m2_kinematicBody);
    CHECK(m2Body_GetType(world, boxA) == m2_kinematicBody, "and follows SetType");
    m2Body_SetType(world, boxA, m2_dynamicBody);
    CHECK(m2Shape_GetType(world, slab) == m2_polygonShape, "slab reads polygon");
    CHECK(m2Shape_GetType(world, auraShape) == m2_circleShape, "aura reads circle");
    CHECK(m2Shape_IsSensor(world, auraShape), "aura reads sensor");
    CHECK(!m2Shape_IsSensor(world, slab), "slab does not");

    // Filter round-trip, including NULL out-params.
    m2Shape_SetFilter(world, slab, 0x4u, 0xF0u, -3);
    uint64_t category = 0;
    uint64_t mask = 0;
    int32_t group = 0;
    m2Shape_GetFilter(world, slab, &category, &mask, &group);
    CHECK(category == 0x4u && mask == 0xF0u && group == -3, "filter reads back exactly");
    m2Shape_GetFilter(world, slab, NULL, NULL, &group);
    CHECK(group == -3, "partial reads are fine");

    // Joint introspection.
    CHECK(m2Joint_GetType(world, rope) == m2_distanceJoint, "rope reads distance");
    CHECK(m2Joint_GetType(world, pin) == m2_revoluteJoint, "pin reads revolute");
    m2BodyId ja = m2Joint_GetBodyA(world, rope);
    m2BodyId jb = m2Joint_GetBodyB(world, rope);
    CHECK(ja.index1 == hook.index1 && ja.generation == hook.generation, "rope body A is the hook");
    CHECK(jb.index1 == boxA.index1 && jb.generation == boxA.generation, "rope body B is box A");

    // Destroys are reflected immediately.
    DestroyBody(world, boxA);
    CHECK(m2World_GetBodies(world, NULL, 0) == 3, "three bodies after the destroy");
    CHECK(m2World_GetJoints(world, NULL, 0) == 1, "the rope died with its body");
    DestroyChain(world, ledge);
    CHECK(m2World_GetChains(world, NULL, 0) == 0, "no chains after demolition");
    CHECK(m2Body_GetShapes(world, ground, NULL, 0) == 1, "the slab is all that remains");

    m2DestroyWorld(world);
}

// THE MIRROR TEST: rebuild a world using nothing but the public
// readback surface, then demand hash equality at creation and through
// 90 steps. Any parameter the getters cannot carry breaks the mirror,
// so this test IS the completeness proof of the integrator surface.
// Bit-identity requires replaying the source's creation order, which
// the ascending walks reproduce for destroy-free worlds.

static m2BodyId MirrorOf(const m2BodyId* src, const m2BodyId* dst, int32_t n, m2BodyId find)
{
    for (int32_t i = 0; i < n; ++i)
    {
        if (src[i].index1 == find.index1 && src[i].generation == find.generation)
        {
            return dst[i];
        }
    }
    m2BodyId null = {0, 0};
    return null;
}

static m2World* MirrorWorld(m2World* source, const m2WorldDef* def)
{
    m2World* mirror = NewWorld(def);
    m2BodyId bodies[16];
    m2BodyId mirrored[16];
    int32_t bodyCount = m2World_GetBodies(source, bodies, 16);
    m2ChainId chains[8];
    int32_t chainCount = m2World_GetChains(source, chains, 8);

    for (int32_t i = 0; i < bodyCount; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2Body_GetType(source, bodies[i]);
        m2Transform tf = m2Body_GetTransform(source, bodies[i]);
        bd.position = tf.p;
        bd.rotation = tf.q;
        bd.linearVelocity = m2Body_GetLinearVelocity(source, bodies[i]);
        bd.angularVelocity = m2Body_GetAngularVelocity(source, bodies[i]);
        bd.gravityScale = m2Body_GetGravityScale(source, bodies[i]);
        bd.enableBullet = m2Body_IsBulletEnabled(source, bodies[i]);
        bd.userData = m2Body_GetUserData(source, bodies[i]);
        bd.dominance = m2Body_GetDominance(source, bodies[i]);
        mirrored[i] = NewBody(mirror, &bd);

        m2ShapeId shapes[16];
        int32_t shapeCount = m2Body_GetShapes(source, bodies[i], shapes, 16);
        for (int32_t s = 0; s < shapeCount; ++s)
        {
            m2ShapeType type = m2Shape_GetType(source, shapes[s]);
            if (type == m2_chainSegmentShape)
            {
                continue; // rebuilt with its chain below
            }
            m2ShapeDef sd = m2DefaultShapeDef();
            sd.density = m2Shape_GetDensity(source, shapes[s]);
            sd.friction = m2Shape_GetFriction(source, shapes[s]);
            sd.restitution = m2Shape_GetRestitution(source, shapes[s]);
            sd.tangentSpeed = m2Shape_GetTangentSpeed(source, shapes[s]);
            sd.rollingResistance = m2Shape_GetRollingResistance(source, shapes[s]);
            sd.materialId = m2Shape_GetMaterialId(source, shapes[s]);
            sd.oneWay = m2Shape_GetOneWay(source, shapes[s], &sd.oneWayMargin);
            sd.isSensor = m2Shape_IsSensor(source, shapes[s]);
            m2Shape_GetFilter(source, shapes[s], &sd.categoryBits, &sd.maskBits, &sd.groupIndex);
            sd.userData = m2Shape_GetUserData(source, shapes[s]);
            if (type == m2_circleShape)
            {
                m2Circle g = m2CircleShape_GetCircle(source, shapes[s]);
                NewCircleShape(mirror, mirrored[i], &sd, &g);
            }
            else if (type == m2_capsuleShape)
            {
                m2Capsule g = m2CapsuleShape_GetCapsule(source, shapes[s]);
                NewCapsuleShape(mirror, mirrored[i], &sd, &g);
            }
            else if (type == m2_polygonShape)
            {
                m2Polygon g = m2PolygonShape_GetPolygon(source, shapes[s]);
                NewPolygonShape(mirror, mirrored[i], &sd, &g);
            }
            else
            {
                m2Segment g = m2SegmentShape_GetSegment(source, shapes[s]);
                NewSegmentShape(mirror, mirrored[i], &sd, &g);
            }
        }

        for (int32_t c = 0; c < chainCount; ++c)
        {
            m2ShapeId links[8];
            int32_t linkCount = m2Chain_GetShapes(source, chains[c], links, 8);
            if (linkCount == 0)
            {
                continue;
            }
            m2BodyId owner = m2Shape_GetBody(source, links[0]);
            if (owner.index1 != bodies[i].index1)
            {
                continue;
            }
            // Open-chain polyline from the links: leading ghost, each
            // link's first point, trailing point, trailing ghost.
            m2Vec2 pts[16];
            m2ChainSegment firstLink = m2ChainSegmentShape_GetChainSegment(source, links[0]);
            m2ChainSegment lastLink =
                m2ChainSegmentShape_GetChainSegment(source, links[linkCount - 1]);
            pts[0] = firstLink.ghost1;
            for (int32_t k = 0; k < linkCount; ++k)
            {
                pts[k + 1] = m2ChainSegmentShape_GetChainSegment(source, links[k]).segment.point1;
            }
            pts[linkCount + 1] = lastLink.segment.point2;
            pts[linkCount + 2] = lastLink.ghost2;
            m2SurfaceMaterial materials[8];
            for (int32_t k = 0; k < linkCount; ++k)
            {
                materials[k].friction = m2Shape_GetFriction(source, links[k]);
                materials[k].restitution = m2Shape_GetRestitution(source, links[k]);
                materials[k].rollingResistance = m2Shape_GetRollingResistance(source, links[k]);
                materials[k].tangentSpeed = m2Shape_GetTangentSpeed(source, links[k]);
                materials[k].materialId = m2Shape_GetMaterialId(source, links[k]);
            }
            m2ChainDef cd = m2DefaultChainDef();
            cd.points = pts;
            cd.count = linkCount + 3;
            cd.materials = materials;
            cd.materialCount = linkCount;
            m2Shape_GetFilter(source, links[0], &cd.categoryBits, &cd.maskBits, &cd.groupIndex);
            cd.userData = m2Shape_GetUserData(source, links[0]);
            NewChain(mirror, mirrored[i], &cd);
        }
    }

    m2JointId joints[8];
    int32_t jointCount = m2World_GetJoints(source, joints, 8);
    for (int32_t j = 0; j < jointCount; ++j)
    {
        m2JointId id = joints[j];
        m2BodyId a = MirrorOf(bodies, mirrored, bodyCount, m2Joint_GetBodyA(source, id));
        m2BodyId b = MirrorOf(bodies, mirrored, bodyCount, m2Joint_GetBodyB(source, id));
        m2JointId made = {0, 0};
        m2JointType type = m2Joint_GetType(source, id);
        if (type == m2_filterJoint)
        {
            m2FilterJointDef jd = m2DefaultFilterJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            made = NewFilterJoint(mirror, &jd);
        }
        else if (type == m2_ratchetJoint)
        {
            m2RatchetJointDef jd = m2DefaultRatchetJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.toothAngle = m2RatchetJoint_GetToothAngle(source, id);
            jd.phase = m2RatchetJoint_GetPhase(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewRatchetJoint(mirror, &jd);
        }
        else if (type == m2_pulleyJoint)
        {
            m2PulleyJointDef jd = m2DefaultPulleyJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.groundAnchorA = m2PulleyJoint_GetGroundAnchorA(source, id);
            jd.groundAnchorB = m2PulleyJoint_GetGroundAnchorB(source, id);
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.ratio = m2PulleyJoint_GetRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewPulleyJoint(mirror, &jd);
        }
        else if (type == m2_gearJoint)
        {
            m2GearJointDef jd = m2DefaultGearJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.ratio = m2GearJoint_GetRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewGearJoint(mirror, &jd);
        }
        else if (type == m2_motorJoint)
        {
            m2MotorJointDef jd = m2DefaultMotorJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.linearOffset = m2MotorJoint_GetLinearOffset(source, id);
            jd.angularOffset = m2MotorJoint_GetAngularOffset(source, id);
            jd.maxForce = m2MotorJoint_GetMaxForce(source, id);
            jd.maxTorque = m2Joint_GetMaxMotorEffort(source, id);
            jd.correctionFactor = m2MotorJoint_GetCorrectionFactor(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewMotorJoint(mirror, &jd);
        }
        else if (type == m2_mouseJoint)
        {
            m2MouseJointDef jd = m2DefaultMouseJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.target = m2MouseJoint_GetTarget(source, id);
            jd.springHertz = m2Joint_GetSpringHertz(source, id);
            jd.springDampingRatio = m2Joint_GetSpringDampingRatio(source, id);
            jd.maxForce = m2MouseJoint_GetMaxForce(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewMouseJoint(mirror, &jd);
        }
        else if (type == m2_distanceJoint)
        {
            m2DistanceJointDef jd = m2DefaultDistanceJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.length = m2DistanceJoint_GetLength(source, id);
            m2DistanceJoint_GetLengthRange(source, id, &jd.minLength, &jd.maxLength);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            jd.springHertz = m2Joint_GetSpringHertz(source, id);
            jd.springDampingRatio = m2Joint_GetSpringDampingRatio(source, id);
            jd.enableSpring = m2Joint_IsSpringEnabled(source, id);
            made = NewDistanceJoint(mirror, &jd);
        }
        else if (type == m2_revoluteJoint)
        {
            m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.constraintHertz = m2Joint_GetConstraintHertz(source, id);
            jd.constraintDampingRatio = m2Joint_GetConstraintDampingRatio(source, id);
            jd.springHertz = m2Joint_GetSpringHertz(source, id);
            jd.springDampingRatio = m2Joint_GetSpringDampingRatio(source, id);
            jd.enableSpring = m2Joint_IsSpringEnabled(source, id);
            jd.enableMotor = m2Joint_IsMotorEnabled(source, id);
            jd.motorSpeed = m2Joint_GetMotorSpeed(source, id);
            jd.maxMotorEffort = m2Joint_GetMaxMotorEffort(source, id);
            jd.enableLimit = m2Joint_IsLimitEnabled(source, id);
            m2Joint_GetLimits(source, id, &jd.lowerAngle, &jd.upperAngle);
            jd.limitHertz = m2Joint_GetLimitHertz(source, id);
            jd.limitDampingRatio = m2Joint_GetLimitDampingRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewRevoluteJoint(mirror, &jd);
        }
        else if (type == m2_prismaticJoint)
        {
            m2PrismaticJointDef jd = m2DefaultPrismaticJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.localAxisA = m2Joint_GetLocalAxisA(source, id);
            jd.constraintHertz = m2Joint_GetConstraintHertz(source, id);
            jd.constraintDampingRatio = m2Joint_GetConstraintDampingRatio(source, id);
            jd.enableMotor = m2Joint_IsMotorEnabled(source, id);
            jd.motorSpeed = m2Joint_GetMotorSpeed(source, id);
            jd.maxMotorEffort = m2Joint_GetMaxMotorEffort(source, id);
            jd.enableLimit = m2Joint_IsLimitEnabled(source, id);
            m2Joint_GetLimits(source, id, &jd.lowerTranslation, &jd.upperTranslation);
            jd.limitHertz = m2Joint_GetLimitHertz(source, id);
            jd.limitDampingRatio = m2Joint_GetLimitDampingRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewPrismaticJoint(mirror, &jd);
        }
        else if (type == m2_weldJoint)
        {
            m2WeldJointDef jd = m2DefaultWeldJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.linearSpringHertz = m2WeldJoint_GetLinearSpringHertz(source, id);
            jd.linearSpringDampingRatio = m2WeldJoint_GetLinearSpringDampingRatio(source, id);
            jd.angularSpringHertz = m2WeldJoint_GetAngularSpringHertz(source, id);
            jd.angularSpringDampingRatio = m2WeldJoint_GetAngularSpringDampingRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewWeldJoint(mirror, &jd);
        }
        else
        {
            m2WheelJointDef jd = m2DefaultWheelJointDef();
            jd.bodyIdA = a;
            jd.bodyIdB = b;
            jd.localAnchorA = m2Joint_GetLocalAnchorA(source, id);
            jd.localAnchorB = m2Joint_GetLocalAnchorB(source, id);
            jd.localAxisA = m2Joint_GetLocalAxisA(source, id);
            jd.enableSpring = m2Joint_IsSpringEnabled(source, id);
            jd.springHertz = m2Joint_GetSpringHertz(source, id);
            jd.springDampingRatio = m2Joint_GetSpringDampingRatio(source, id);
            jd.enableMotor = m2Joint_IsMotorEnabled(source, id);
            jd.motorSpeed = m2Joint_GetMotorSpeed(source, id);
            jd.maxMotorEffort = m2Joint_GetMaxMotorEffort(source, id);
            jd.enableLimit = m2Joint_IsLimitEnabled(source, id);
            m2Joint_GetLimits(source, id, &jd.lowerTranslation, &jd.upperTranslation);
            jd.limitHertz = m2Joint_GetLimitHertz(source, id);
            jd.limitDampingRatio = m2Joint_GetLimitDampingRatio(source, id);
            jd.enableConnectedCollision = m2Joint_IsConnectedCollisionEnabled(source, id);
            made = NewWheelJoint(mirror, &jd);
        }
        float breakForce = 0.0f;
        float breakTorque = 0.0f;
        m2Joint_GetBreakLimits(source, id, &breakForce, &breakTorque);
        if (breakForce != 0.0f || breakTorque != 0.0f)
        {
            m2Joint_SetBreakLimits(mirror, made, breakForce, breakTorque);
        }
    }
    return mirror;
}

static void TestMirrorRebuild(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.jointCapacity = 8;
    m2World* world = NewWorld(&def);

    // One of everything, with deliberately non-default numbers, built
    // body by body so the mirror's walk replays the creation order.
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -1.0};
    gd.userData = 11;
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef gs = m2DefaultShapeDef();
    gs.friction = 0.8f;
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, ground, &gs, &slab);
    m2Vec2 pts[6] = {{6.0f, 1.0f}, {4.0f, 1.0f},  {2.0f, 1.0f},
                     {0.0f, 1.0f}, {-2.0f, 1.0f}, {-4.0f, 1.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 6;
    chain.friction = 0.9f;
    chain.restitution = 0.1f;
    chain.categoryBits = 0x2u;
    chain.maskBits = 0xFFu;
    chain.groupIndex = 5;
    chain.userData = 77;
    NewChain(world, ground, &chain);

    m2BodyDef hd = m2DefaultBodyDef();
    hd.position = (m2Pos2){0.0, 8.0};
    m2BodyId hook = NewBody(world, &hd);

    m2BodyDef ad = m2DefaultBodyDef();
    ad.type = m2_dynamicBody;
    ad.position = (m2Pos2){0.0, 5.0};
    ad.linearVelocity = (m2Vec2){1.5f, 2.0f};
    ad.angularVelocity = 3.0f;
    ad.gravityScale = 0.7f;
    ad.enableBullet = true;
    ad.userData = 21;
    ad.dominance = 2;
    m2BodyId boxA = NewBody(world, &ad);
    m2ShapeDef asd = m2DefaultShapeDef();
    asd.density = 2.0f;
    asd.friction = 0.4f;
    asd.restitution = 0.3f;
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, boxA, &asd, &unit);

    m2BodyDef bd2 = m2DefaultBodyDef();
    bd2.type = m2_dynamicBody;
    bd2.position = (m2Pos2){3.0, 2.0};
    bd2.rotation = (m2Rot){0.9553365f, 0.29552022f}; // cos/sin of 0.3, pinned
    m2BodyId boxB = NewBody(world, &bd2);
    m2Capsule pill = {{-0.4f, 0.0f}, {0.4f, 0.0f}, 0.25f};
    NewCapsuleShape(world, boxB, &asd, &pill);
    m2ShapeDef sensorDef = m2DefaultShapeDef();
    sensorDef.isSensor = true;
    sensorDef.userData = 42;
    m2Circle aura = {{0.0f, 0.0f}, 1.2f};
    NewCircleShape(world, boxB, &sensorDef, &aura);

    m2BodyDef cd2 = m2DefaultBodyDef();
    cd2.type = m2_dynamicBody;
    cd2.position = (m2Pos2){-3.0, 2.0};
    m2BodyId boxC = NewBody(world, &cd2);
    NewPolygonShape(world, boxC, &asd, &unit);

    m2BodyDef dd = m2DefaultBodyDef();
    dd.type = m2_dynamicBody;
    dd.position = (m2Pos2){-6.0, 2.0};
    m2BodyId boxD = NewBody(world, &dd);
    m2Circle wheelDisc = {{0.0f, 0.0f}, 0.35f};
    NewCircleShape(world, boxD, &asd, &wheelDisc);

    m2DistanceJointDef dj = m2DefaultDistanceJointDef();
    dj.bodyIdA = hook;
    dj.bodyIdB = boxA;
    dj.enableSpring = true;
    dj.springHertz = 4.0f;
    dj.springDampingRatio = 0.6f;
    dj.minLength = 0.5f;
    dj.maxLength = 4.0f;
    m2JointId rope = NewDistanceJoint(world, &dj);
    m2Joint_SetBreakLimits(world, rope, 60.0f, 0.0f);
    m2RevoluteJointDef rj = m2DefaultRevoluteJointDef();
    rj.bodyIdA = ground;
    rj.bodyIdB = boxB;
    rj.enableMotor = true;
    rj.motorSpeed = 1.2f;
    rj.maxMotorEffort = 20.0f;
    rj.enableLimit = true;
    rj.lowerAngle = -0.5f;
    rj.upperAngle = 0.7f;
    NewRevoluteJoint(world, &rj);
    m2PrismaticJointDef pj = m2DefaultPrismaticJointDef();
    pj.bodyIdA = ground;
    pj.bodyIdB = boxC;
    pj.localAxisA = (m2Vec2){0.0f, 1.0f};
    pj.enableMotor = true;
    pj.motorSpeed = -0.5f;
    pj.maxMotorEffort = 30.0f;
    pj.enableLimit = true;
    pj.lowerTranslation = -1.0f;
    pj.upperTranslation = 2.0f;
    NewPrismaticJoint(world, &pj);
    m2WeldJointDef wj = m2DefaultWeldJointDef();
    wj.bodyIdA = boxA;
    wj.bodyIdB = boxB;
    wj.linearSpringHertz = 3.0f;
    wj.linearSpringDampingRatio = 0.5f;
    wj.angularSpringHertz = 6.0f;
    wj.angularSpringDampingRatio = 0.8f;
    NewWeldJoint(world, &wj);
    m2RatchetJointDef pawl = m2DefaultRatchetJointDef();
    pawl.bodyIdA = boxB;
    pawl.bodyIdB = boxD;
    pawl.toothAngle = 0.4f;
    pawl.phase = 0.1f;
    NewRatchetJoint(world, &pawl);
    m2PulleyJointDef hoist = m2DefaultPulleyJointDef();
    hoist.bodyIdA = boxB;
    hoist.bodyIdB = boxD;
    hoist.groundAnchorA = (m2Pos2){-1.0, 9.0};
    hoist.groundAnchorB = (m2Pos2){3.0, 9.0};
    hoist.ratio = 1.5f;
    NewPulleyJoint(world, &hoist);
    m2GearJointDef cog = m2DefaultGearJointDef();
    cog.bodyIdA = boxB;
    cog.bodyIdB = boxD;
    cog.ratio = 1.5f;
    NewGearJoint(world, &cog);
    m2MotorJointDef chase = m2DefaultMotorJointDef();
    chase.bodyIdA = hook;
    chase.bodyIdB = boxC;
    chase.linearOffset = (m2Vec2){0.5f, -0.25f};
    chase.angularOffset = 0.2f;
    chase.maxForce = 77.0f;
    chase.maxTorque = 33.0f;
    chase.correctionFactor = 0.4f;
    NewMotorJoint(world, &chase);
    m2MouseJointDef grip = m2DefaultMouseJointDef();
    grip.bodyIdA = ground;
    grip.bodyIdB = boxD;
    grip.target = (m2Pos2){-6.0, 2.5};
    grip.springHertz = 5.0f;
    grip.springDampingRatio = 0.8f;
    grip.maxForce = 44.0f;
    grip.enableConnectedCollision = true;
    NewMouseJoint(world, &grip);
    m2FilterJointDef pact = m2DefaultFilterJointDef();
    pact.bodyIdA = boxA;
    pact.bodyIdB = boxC;
    NewFilterJoint(world, &pact);
    m2WheelJointDef whj = m2DefaultWheelJointDef();
    whj.bodyIdA = ground;
    whj.bodyIdB = boxD;
    whj.localAxisA = (m2Vec2){0.0f, 1.0f};
    whj.enableSpring = true;
    whj.springHertz = 2.5f;
    whj.springDampingRatio = 0.7f;
    whj.enableMotor = true;
    whj.motorSpeed = 4.0f;
    whj.maxMotorEffort = 15.0f;
    whj.enableLimit = true;
    whj.lowerTranslation = -0.3f;
    whj.upperTranslation = 0.3f;
    whj.limitHertz = 8.0f;
    whj.limitDampingRatio = 0.6f;
    whj.enableConnectedCollision = true;
    NewWheelJoint(world, &whj);

    m2World* mirror = MirrorWorld(world, &def);
    CHECK(m2World_Hash(mirror) == m2World_Hash(world), "the mirror is bit-identical at creation");

    bool tracked = true;
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        Step(mirror, 1.0f / 60.0f, 4);
        tracked = tracked && m2World_Hash(mirror) == m2World_Hash(world);
    }
    CHECK(tracked, "and tracks the original for 90 steps");

    m2DestroyWorld(mirror);
    m2DestroyWorld(world);
}

// The body dynamics pack: forces with one-step lifetime,
// Pade damping, fixed rotation as a mass property, and sleep control
// at both scopes, through the journaled channels and the snapshot.
static void TestBodyDynamicsPack(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2World_SetGravity(world, (m2Vec2){0.0f, 0.0f}); // isolate the pack

    // Force: F = m*a, integrated over a second.
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 10.0};
    m2BodyId pushed = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f); // 0.64 kg at density 1
    NewPolygonShape(world, pushed, &sd, &unit);
    for (int32_t i = 0; i < 60; ++i)
    {
        m2Body_ApplyForce(world, pushed, (m2Vec2){6.4f, 0.0f}); // a = 10
        Step(world, 1.0f / 60.0f, 4);
    }
    float vx = m2Body_GetLinearVelocity(world, pushed).x;
    CHECK(vx > 9.0f && vx < 11.0f, "one second of F=ma reaches ten");

    // One-step lifetime: no further force, velocity coasts.
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float coast = m2Body_GetLinearVelocity(world, pushed).x;
    CHECK(coast > vx - 0.01f && coast < vx + 0.01f, "forces die with their step");

    // Damping: exp(-c*t) via Pade, c=4 over one second leaves ~e^-4.
    m2Body_SetLinearDamping(world, pushed, 4.0f);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float damped = m2Body_GetLinearVelocity(world, pushed).x;
    CHECK(damped > 0.05f && damped < 0.5f, "damping decays as v / (1 + h d) per substep");

    // Torque spins, angular damping stills.
    m2Body_ApplyTorque(world, pushed, 5.0f);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_GetAngularVelocity(world, pushed) > 0.0f, "torque spins");
    m2Body_SetAngularDamping(world, pushed, 8.0f);
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    float spin = m2Body_GetAngularVelocity(world, pushed);
    CHECK(spin < 0.05f, "angular damping stills the spin");

    // The angular lock: an off-center impulse must not rotate it.
    m2BodyDef fdd = m2DefaultBodyDef();
    fdd.type = m2_dynamicBody;
    fdd.position = (m2Pos2){5.0, 10.0};
    fdd.motionLocks.angularZ = true;
    m2BodyId upright = NewBody(world, &fdd);
    NewPolygonShape(world, upright, &sd, &unit);
    m2Body_ApplyLinearImpulseAtPoint(world, upright, (m2Vec2){0.0f, 2.0f}, (m2Pos2){5.4, 10.0});
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_GetAngularVelocity(world, upright) == 0.0f, "an angular lock never spins");
    CHECK(m2Body_GetMotionLocks(world, upright).angularZ, "and reads back");
    // A spin set on the locked body holds still too, as a velocity set
    // along a locked linear axis does, and reads 0 after the step.
    m2Rot before = m2Body_GetRotation(world, upright);
    m2Body_SetAngularVelocity(world, upright, 3.0f);
    Step(world, 1.0f / 60.0f, 4);
    m2Rot after = m2Body_GetRotation(world, upright);
    CHECK(after.c == before.c && after.s == before.s &&
              m2Body_GetAngularVelocity(world, upright) == 0.0f,
          "a spin set on an angular lock never turns it");
    m2BodyDef turntable = m2DefaultBodyDef();
    turntable.type = m2_kinematicBody;
    turntable.position = (m2Pos2){-5.0, 10.0};
    turntable.motionLocks.angularZ = true;
    m2BodyId platter = NewBody(world, &turntable);
    NewPolygonShape(world, platter, &sd, &unit);
    m2Body_SetAngularVelocity(world, platter, 3.0f);
    Step(world, 1.0f / 60.0f, 4);
    m2Rot platterQ = m2Body_GetRotation(world, platter);
    CHECK(platterQ.c == 1.0f && platterQ.s == 0.0f &&
              m2Body_GetAngularVelocity(world, platter) == 0.0f,
          "nor a kinematic body's");
    m2Body_SetMotionLocks(world, upright, (m2MotionLocks){false, false, false});
    m2Body_ApplyLinearImpulseAtPoint(world, upright, (m2Vec2){0.0f, 2.0f}, (m2Pos2){5.4, 10.0});
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2Body_GetAngularVelocity(world, upright) != 0.0f, "released, it spins again");

    m2DestroyWorld(world);

    // Sleep control at both scopes, on a world with real gravity.
    m2World* nap = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(nap, &gd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(nap, floor, &fs, &slab);
    m2BodyDef nd = m2DefaultBodyDef();
    nd.type = m2_dynamicBody;
    nd.position = (m2Pos2){-2.0, 0.45};
    m2BodyId sleeper = NewBody(nap, &nd);
    NewPolygonShape(nap, sleeper, &sd, &unit);
    m2BodyDef id2 = nd;
    id2.position = (m2Pos2){2.0, 0.45};
    id2.enableSleep = false;
    m2BodyId insomniac = NewBody(nap, &id2);
    NewPolygonShape(nap, insomniac, &sd, &unit);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(nap, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(nap, sleeper), "the plain twin sleeps");
    CHECK(m2Body_IsAwake(nap, insomniac), "the flagged twin never does");
    CHECK(!m2Body_IsSleepEnabled(nap, insomniac), "and reads back");

    CHECK(m2World_IsSleepEnabled(nap), "sleep starts on");
    m2World_EnableSleep(nap, false);
    CHECK(!m2World_IsSleepEnabled(nap), "the master switch reads back off");
    CHECK(m2Body_IsAwake(nap, sleeper), "killing the master switch wakes the sleeper");
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(nap, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_IsAwake(nap, sleeper), "and nobody sleeps while it is off");
    m2World_EnableSleep(nap, true);
    CHECK(m2World_IsSleepEnabled(nap), "and back on");
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(nap, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(nap, sleeper), "switch back on, naps resume");
    m2DestroyWorld(nap);

    // The same master switch, given at creation.
    m2WorldDef awakeDef = def;
    awakeDef.enableSleep = false;
    m2World* wakeful = NewWorld(&awakeDef);
    NewPolygonShape(wakeful, NewBody(wakeful, &gd), &fs, &slab);
    m2BodyId restless = NewBody(wakeful, &nd);
    NewPolygonShape(wakeful, restless, &sd, &unit);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(wakeful, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_IsAwake(wakeful, restless), "a world created without sleep never naps");
    m2DestroyWorld(wakeful);
}

// Integration extras (parity sprint 4a): dormancy that ends contacts
// and wakes riders, mass overrides with a documented lifetime, and
// one deterministic blast.
static void TestDormancyMassAndExplosions(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &gd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    // Dormancy: a pedestal with a sleeper on top goes dormant; the
    // rider wakes and falls (the destroy-path wake law, third user).
    m2BodyDef pd = m2DefaultBodyDef();
    pd.position = (m2Pos2){0.0, 0.75};
    m2BodyId pedestal = NewBody(world, &pd);
    m2Polygon post = m2MakeBox(0.6f, 0.75f);
    NewPolygonShape(world, pedestal, &fs, &post);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 1.95};
    m2BodyId rider = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, rider, &sd, &unit);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, rider), "the rider sleeps on the pedestal");
    m2Body_Enable(world, pedestal, false);
    CHECK(!m2Body_IsEnabled(world, pedestal), "dormancy reads back");
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, rider).y < 0.6, "the rider wakes and lands on the floor");
    CastResult probe =
        RayClosest(world, (m2Pos2){0.0, 5.0}, (m2Vec2){0.0f, -4.0f}, m2DefaultQueryFilter());
    CHECK(!probe.hit, "a dormant body is invisible to queries");
    m2Body_Enable(world, pedestal, true);
    probe = RayClosest(world, (m2Pos2){0.0, 5.0}, (m2Vec2){0.0f, -4.5f}, m2DefaultQueryFilter());
    CHECK(probe.hit, "and reappears where it stood");

    // Mass override: twice the mass, same impulse, half the speed.
    m2BodyDef md = m2DefaultBodyDef();
    md.type = m2_dynamicBody;
    md.position = (m2Pos2){8.0, 5.0};
    m2BodyId heavy = NewBody(world, &md);
    NewPolygonShape(world, heavy, &sd, &unit);
    m2MassData original = m2Body_GetMassData(world, heavy);
    m2MassData doubled = original;
    doubled.mass = original.mass * 2.0f;
    doubled.centralInertia = original.centralInertia * 2.0f;
    m2Body_SetMassData(world, heavy, doubled);
    CHECK(m2Body_GetMass(world, heavy) > original.mass * 1.9f, "the override sticks");
    m2Body_ApplyLinearImpulseAtPoint(world, heavy, (m2Vec2){original.mass * 2.0f, 0.0f},
                                     m2Body_GetPosition(world, heavy));
    float vx = m2Body_GetLinearVelocity(world, heavy).x;
    CHECK(vx > 0.9f && vx < 1.1f, "twice the mass takes half the speed");
    m2Body_ApplyMassFromShapes(world, heavy);
    m2MassData back = m2Body_GetMassData(world, heavy);
    CHECK(back.mass < original.mass * 1.1f, "shapes take the mass back on request");

    // Explosion: two crates flank the blast inside the radius, a third
    // sits in the falloff band, a fourth is filtered out by mask.
    double bx = 20.0;
    m2BodyId crates[4];
    double at[4] = {bx - 1.0, bx + 1.0, bx + 3.0, bx - 1.0};
    double ay[4] = {0.45, 0.45, 0.45, 1.6};
    for (int32_t i = 0; i < 4; ++i)
    {
        m2BodyDef cd = m2DefaultBodyDef();
        cd.type = m2_dynamicBody;
        cd.position = (m2Pos2){at[i], ay[i]};
        crates[i] = NewBody(world, &cd);
        m2ShapeDef xs = m2DefaultShapeDef();
        if (i == 3)
        {
            xs.categoryBits = 0x8000u; // outside the blast mask
        }
        NewPolygonShape(world, crates[i], &xs, &unit);
    }
    m2ExplosionDef boom = m2DefaultExplosionDef();
    boom.position = (m2Pos2){bx, 0.45};
    boom.radius = 1.5f;
    boom.falloff = 2.0f;
    boom.impulse = 3.0f;
    boom.maskBits = 0x1u;
    m2World_Explode(world, &boom);
    float vLeft = m2Body_GetLinearVelocity(world, crates[0]).x;
    float vRight = m2Body_GetLinearVelocity(world, crates[1]).x;
    float vFar = m2Body_GetLinearVelocity(world, crates[2]).x;
    CHECK(vLeft < -1.0f, "the left crate flies left");
    CHECK(vRight > 1.0f, "the right crate flies right");
    CHECK(vFar > 0.1f && vFar < vRight, "the falloff crate gets a weaker push");
    float vMasked = m2Body_GetLinearVelocity(world, crates[3]).x;
    CHECK(vMasked == 0.0f, "the masked crate never feels it");

    m2DestroyWorld(world);
}

// A shape with the blast inside it, its rounding included, is pushed in
// the direction from the blast to its body's center of mass; a blast
// inside it at the center of mass itself pushes nothing.
static void TestBlastInsideAShape(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, box, &sd, &unit);
    m2ExplosionDef boom = m2DefaultExplosionDef();
    boom.position = (m2Pos2){0.25, 0.0};
    m2World_Explode(world, &boom);
    m2Vec2 v = m2Body_GetLinearVelocity(world, box);
    CHECK(v.x < -0.5f && v.y == 0.0f && m2Body_GetAngularVelocity(world, box) == 0.0f,
          "a blast inside the box, right of its center, pushes it straight left");
    m2Body_SetLinearVelocity(world, box, (m2Vec2){0.0f, 0.0f});
    uint64_t hash = m2World_Hash(world);
    boom.position = (m2Pos2){0.0, 0.0};
    m2World_Explode(world, &boom);
    v = m2Body_GetLinearVelocity(world, box);
    CHECK(v.x == 0.0f && v.y == 0.0f && m2Body_GetAngularVelocity(world, box) == 0.0f &&
              m2World_Hash(world) == hash,
          "a blast at its center of mass leaves it still");
    m2DestroyWorld(world);
}

// The world readers that take a null world read zero.
static void TestNullWorldReadsZero(void)
{
    m2Profile profile = m2World_GetProfile(NULL);
    m2Counters counters = m2World_GetCounters(NULL);
    m2WorldHashParts parts = m2World_GetHashParts(NULL);
    CHECK(profile.step == 0.0f && profile.broadphase == 0.0f && profile.narrowphase == 0.0f &&
              profile.solve == 0.0f && profile.sleep == 0.0f,
          "a null world's profile is zeroed");
    CHECK(m2World_GetKineticEnergy(NULL) == 0.0, "a null world has no kinetic energy");
    CHECK(counters.bodyCount == 0 && counters.shapeCount == 0 && counters.jointCount == 0 &&
              counters.misuseCount == 0,
          "a null world's counters are zeroed");
    CHECK(parts.world == 0 && parts.bodies == 0 && parts.contacts == 0 && parts.joints == 0 &&
              parts.particles == 0 && parts.volumes == 0,
          "and so are its hash parts");
}

// Small-basket readers and mutators (parity sprint 4b): frame
// helpers, the per-body joint walk, runtime geometry, and chain
// materials.
static void TestSmallBasket(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.jointCapacity = 8;
    m2World* world = NewWorld(&def);

    // Frame helpers on a rotated, offset body.
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){100.0, 50.0};
    bd.rotation = (m2Rot){0.0f, 1.0f}; // ninety degrees
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(world, body, &sd, &unit);
    m2Pos2 wp = m2Body_GetWorldPoint(world, body, (m2Vec2){1.0f, 0.0f});
    CHECK(wp.x > 99.9 && wp.x < 100.1 && wp.y > 50.9 && wp.y < 51.1,
          "a local x step becomes a world y step under ninety degrees");
    m2Vec2 back = m2Body_GetLocalPoint(world, body, wp);
    CHECK(back.x > 0.99f && back.x < 1.01f && back.y > -0.01f && back.y < 0.01f,
          "and comes back local");
    m2Vec2 wv = m2Body_GetWorldVector(world, body, (m2Vec2){1.0f, 0.0f});
    CHECK(wv.y > 0.99f, "vectors rotate the same way");
    m2Vec2 lv = m2Body_GetLocalVector(world, body, wv);
    CHECK(lv.x > 0.99f && lv.x < 1.01f && lv.y > -0.01f && lv.y < 0.01f, "and come back local");
    m2Body_SetAngularVelocity(world, body, 2.0f);
    m2Vec2 pv = m2Body_GetWorldPointVelocity(
        world, body, m2Body_GetWorldPoint(world, body, (m2Vec2){1.0f, 0.0f}));
    CHECK(pv.x < -1.9f && pv.x > -2.1f, "point velocity is w cross r");
    m2Vec2 lpv = m2Body_GetLocalPointVelocity(world, body, (m2Vec2){1.0f, 0.0f});
    CHECK(lpv.x == pv.x && lpv.y == pv.y, "and the same from the body-local point");

    // A body's box is the union of its shapes' boxes: a segment out to the
    // right and the unit box, both in the rotated frame.
    m2Segment arm = {{0.0f, 0.0f}, {2.0f, 0.0f}};
    m2ShapeId armShape = NewSegmentShape(world, body, &sd, &arm);
    m2Segment readArm = m2SegmentShape_GetSegment(world, armShape);
    CHECK(memcmp(&readArm, &arm, sizeof(arm)) == 0, "the segment reads back");
    m2WorldAabb both = m2Body_ComputeAabb(world, body);
    CHECK(both.lowerBound.x > 99.5 && both.lowerBound.x < 99.7 && both.upperBound.x > 100.3 &&
              both.upperBound.x < 100.5 && both.lowerBound.y > 49.5 && both.lowerBound.y < 49.7 &&
              both.upperBound.y > 51.9 && both.upperBound.y < 52.1,
          "the body's box spans the box and the arm");

    // Per-body joint walk.
    m2BodyDef ad = m2DefaultBodyDef();
    ad.position = (m2Pos2){104.0, 50.0};
    m2BodyId post = NewBody(world, &ad);
    m2DistanceJointDef dj = m2DefaultDistanceJointDef();
    dj.bodyIdA = post;
    dj.bodyIdB = body;
    m2JointId rope = NewDistanceJoint(world, &dj);
    m2MotorJointDef mj = m2DefaultMotorJointDef();
    mj.bodyIdA = post;
    mj.bodyIdB = body;
    m2JointId chase = NewMotorJoint(world, &mj);
    CHECK(m2Body_GetJoints(world, body, NULL, 0) == 2, "the body names both joints");
    m2JointId list[4];
    int32_t n = m2Body_GetJoints(world, post, list, 4);
    CHECK(n == 2 && list[0].index1 == rope.index1 && list[1].index1 == chase.index1,
          "ascending and correct");

    // Runtime geometry: a floor shrinks under a sleeper.
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &gd);
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(6.0f, 0.5f);
    m2ShapeId ground = NewPolygonShape(world, floor, &fs, &slab);
    m2BodyDef cd = m2DefaultBodyDef();
    cd.type = m2_dynamicBody;
    cd.position = (m2Pos2){4.0, 0.45};
    m2BodyId crate = NewBody(world, &cd);
    NewPolygonShape(world, crate, &sd, &unit);
    for (int32_t i = 0; i < 240; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(world, crate), "the crate sleeps at the slab's edge");
    m2Polygon stub = m2MakeBox(1.0f, 0.5f);
    m2Shape_SetPolygon(world, ground, &stub);
    CHECK(m2PolygonShape_GetPolygon(world, ground).count == 4,
          "geometry reads back after the swap");
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, crate).y < -1.0, "the sleeper wakes and falls off the stub");

    // Type change: the stub becomes a circle and reports it.
    m2Circle dome = {{0.0f, 0.0f}, 0.8f};
    m2Shape_SetCircle(world, ground, &dome);
    CHECK(m2Shape_GetType(world, ground) == m2_circleShape, "runtime type change reads back");

    // Chain materials: every link picks up the new values.
    m2Vec2 pts[5] = {{22.0f, 0.0f}, {20.0f, 0.0f}, {18.0f, 0.0f}, {16.0f, 0.0f}, {14.0f, 0.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    chain.friction = 0.3f;
    chain.restitution = 0.2f;
    m2ChainId ledge = NewChain(world, floor, &chain);
    CHECK(m2Chain_GetFriction(world, ledge) == 0.3f && m2Chain_GetRestitution(world, ledge) == 0.2f,
          "a chain's material reads back as its def gave it");
    m2Chain_SetFriction(world, ledge, 0.85f);
    m2Chain_SetRestitution(world, ledge, 0.35f);
    m2ShapeId links[4];
    int32_t linkCount = m2Chain_GetShapes(world, ledge, links, 4);
    bool allSet = linkCount == 2;
    for (int32_t i = 0; i < linkCount; ++i)
    {
        allSet = allSet && m2Shape_GetFriction(world, links[i]) == 0.85f &&
                 m2Shape_GetRestitution(world, links[i]) == 0.35f;
    }
    CHECK(allSet, "chain materials reach every link");
    CHECK(m2Chain_GetFriction(world, ledge) == 0.85f &&
              m2Chain_GetRestitution(world, ledge) == 0.35f,
          "and as the chain setters last set it");
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Chain_SetFriction(world, ledge, -1.0f);
    m2Chain_SetRestitution(world, ledge, 1.5f);
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 2 &&
              m2Chain_GetFriction(world, ledge) == 0.85f &&
              m2Chain_GetRestitution(world, ledge) == 0.35f,
          "a refused value leaves the chain's material as it is");
    m2Shape_SetFriction(world, links[0], 0.1f);
    m2Shape_SetRestitution(world, links[0], 0.9f);
    CHECK(m2Shape_GetFriction(world, links[0]) == 0.1f &&
              m2Chain_GetFriction(world, ledge) == 0.85f &&
              m2Chain_GetRestitution(world, ledge) == 0.35f,
          "retuning one link leaves the chain's own material");
    CHECK(m2DestroyShape(world, links[0]) == m2_success &&
              m2DestroyShape(world, links[1]) == m2_success &&
              m2Chain_GetSegmentCount(world, ledge) == 0,
          "the chain's links go");
    CHECK(m2Chain_GetFriction(world, ledge) == 0.85f &&
              m2Chain_GetRestitution(world, ledge) == 0.35f,
          "and the chain keeps its material without them");
    m2Chain_SetFriction(world, ledge, 0.4f);
    CHECK(m2Chain_GetFriction(world, ledge) == 0.4f, "which a chain with no links still takes");
    int64_t size = m2World_GetSnapshotSize(world);
    void* snapshot = malloc((size_t)size);
    CHECK(snapshot != NULL && Snapshot(world, snapshot, size) == size, "the snapshot is taken");
    m2Chain_SetFriction(world, ledge, 0.6f);
    m2Chain_SetRestitution(world, ledge, 0.7f);
    CHECK(snapshot != NULL && Restore(world, snapshot, size) &&
              m2Chain_GetFriction(world, ledge) == 0.4f &&
              m2Chain_GetRestitution(world, ledge) == 0.35f,
          "a restore brings the chain's material back");
    free(snapshot);

    m2DestroyWorld(world);
}

// The leftover basket (audit appendix bucket 1): every small reader
// and setter of the full surface, exercised end to end.
static void TestLeftoverBasket(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.jointCapacity = 8;
    m2World* world = NewWorld(&def);
    m2World_SetGravity(world, (m2Vec2){0.0f, 0.0f});

    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 5.0};
    m2BodyId box = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon unit = m2MakeBox(0.4f, 0.4f);
    m2ShapeId boxShape = NewPolygonShape(world, box, &sd, &unit);

    // Impulse to center: speed without spin.
    m2Body_ApplyLinearImpulse(world, box, (m2Vec2){0.64f, 0.0f});
    CHECK(m2Body_GetLinearVelocity(world, box).x > 0.9f &&
              m2Body_GetAngularVelocity(world, box) == 0.0f,
          "center impulse moves without spin");

    // Manual sleep: stilled instantly, then woken on demand.
    m2Body_SetAwake(world, box, false);
    CHECK(!m2Body_IsAwake(world, box) && m2Body_GetLinearVelocity(world, box).x == 0.0f,
          "forced sleep stills the body");
    m2Body_SetAwake(world, box, true);
    CHECK(m2Body_IsAwake(world, box), "and it wakes on demand");

    // Runtime flags and data.
    m2Body_EnableBullet(world, box, true);
    CHECK(m2Body_IsBulletEnabled(world, box), "bullet flag flips at runtime");
    m2Body_SetUserData(world, box, 777);
    m2Shape_SetUserData(world, boxShape, 888);
    CHECK(m2Body_GetUserData(world, box) == 777 && m2Shape_GetUserData(world, boxShape) == 888,
          "user data round-trips at runtime");
    float massBefore = m2Body_GetMass(world, box);
    m2Shape_SetDensity(world, boxShape, 2.0f);
    CHECK(m2Body_GetMass(world, box) > massBefore * 1.9f, "density doubles the mass");

    // Mass and frame readers.
    m2Pos2 com = m2Body_GetWorldCenterOfMass(world, box);
    CHECK(com.x > -0.01 && com.x < 0.01 && com.y > 4.99 && com.y < 5.01,
          "world center of mass sits on the centered box");
    CHECK(m2Body_GetCentralInertia(world, box) > 0.0f, "inertia reads positive");
    m2WorldAabb ab = m2Body_ComputeAabb(world, box);
    CHECK(ab.lowerBound.x < -0.39 && ab.upperBound.x > 0.39 && ab.upperBound.y > 5.39,
          "the body AABB hugs the shape");
    m2WorldAabb sab = m2Shape_GetAabb(world, boxShape);
    CHECK(sab.lowerBound.y < 4.61 && sab.upperBound.y > 5.39, "the shape AABB agrees");

    // One-shape queries.
    CHECK(m2Shape_TestPoint(world, boxShape, (m2Pos2){0.0, 5.0}), "the center is inside");
    CHECK(!m2Shape_TestPoint(world, boxShape, (m2Pos2){2.0, 5.0}), "two meters out is not");
    m2Pos2 closest = m2Shape_GetClosestPoint(world, boxShape, (m2Pos2){3.0, 5.0});
    CHECK(closest.x > 0.35 && closest.x < 0.45, "closest point sits on the face");
    CastResult ray = ShapeRay(world, boxShape, (m2Pos2){3.0, 5.0}, (m2Vec2){-5.0f, 0.0f});
    CHECK(ray.hit && ray.normal.x > 0.99f, "the one-shape ray hits the right face");

    // Chain parentage.
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){10.0, 0.0};
    m2BodyId ground = NewBody(world, &gd);
    m2Vec2 pts[5] = {{4.0f, 0.0f}, {2.0f, 0.0f}, {0.0f, 0.0f}, {-2.0f, 0.0f}, {-4.0f, 0.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = pts;
    chain.count = 5;
    m2ChainId ledge = NewChain(world, ground, &chain);
    m2ShapeId links[4];
    m2Chain_GetShapes(world, ledge, links, 4);
    m2ChainId parent = m2Shape_GetParentChain(world, links[0]);
    CHECK(parent.index1 == ledge.index1 && parent.generation == ledge.generation,
          "links name their chain");
    CHECK(m2Shape_GetParentChain(world, boxShape).index1 == 0, "plain shapes name none");

    // Joint extras: user data and drift readers.
    m2BodyDef hd = m2DefaultBodyDef();
    hd.position = (m2Pos2){0.0, 8.0};
    m2BodyId hook = NewBody(world, &hd);
    m2DistanceJointDef dj = m2DefaultDistanceJointDef();
    dj.bodyIdA = hook;
    dj.bodyIdB = box;
    dj.userData = 4242;
    m2JointId rope = NewDistanceJoint(world, &dj);
    CHECK(m2Joint_GetUserData(world, rope) == 4242, "joint user data arrives from the def");
    m2Joint_SetUserData(world, rope, 5151);
    CHECK(m2Joint_GetUserData(world, rope) == 5151, "and flips at runtime");
    // Teleport the box a meter outward: the rope reads that meter.
    m2Body_SetTransform(world, box, (m2Pos2){0.0, 1.0}, (m2Rot){1.0f, 0.0f});
    float stretch = m2Joint_GetLinearSeparation(world, rope);
    CHECK(stretch > 3.9f && stretch < 4.1f, "linear separation reads the stretch");
    CHECK(m2Joint_GetAngularSeparation(world, rope) == 0.0f, "a rope pins no angle");

    // Kinematic follow: one step to the target pose.
    m2BodyDef kd = m2DefaultBodyDef();
    kd.type = m2_kinematicBody;
    kd.position = (m2Pos2){20.0, 0.0};
    m2BodyId mover = NewBody(world, &kd);
    NewPolygonShape(world, mover, &sd, &unit);
    CHECK(m2Body_SetTargetTransform(world, mover, (m2Pos2){21.0, 0.5}, (m2Rot){1.0f, 0.0f},
                                    1.0f / 60.0f) == m2_success,
          "target transform accepts a reachable pose");
    Step(world, 1.0f / 60.0f, 4);
    m2Pos2 landed = m2Body_GetPosition(world, mover);
    CHECK(landed.x > 20.9 && landed.x < 21.1 && landed.y > 0.4 && landed.y < 0.6,
          "target transform lands in one step");

    m2DestroyWorld(world);
}

// The one-shape point queries on a bare segment: a point within the slop
// of the line touches it, one half a meter off does not, and the closest
// point lies on the line, or at its end past it.
static void TestSegmentShapePointQueries(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){0.0, 5.0};
    m2BodyId ground = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Segment line = {{-2.0f, 0.0f}, {2.0f, 0.0f}};
    m2ShapeId shape = NewSegmentShape(world, ground, &sd, &line);
    CHECK(m2Shape_TestPoint(world, shape, (m2Pos2){1.0, 5.001}), "a point on the line touches it");
    CHECK(!m2Shape_TestPoint(world, shape, (m2Pos2){1.0, 5.5}), "one half a meter off does not");
    m2Pos2 above = m2Shape_GetClosestPoint(world, shape, (m2Pos2){1.0, 6.0});
    m2Pos2 beyond = m2Shape_GetClosestPoint(world, shape, (m2Pos2){3.0, 5.0});
    CHECK(above.x > 0.9999 && above.x < 1.0001 && above.y > 4.9999 && above.y < 5.0001,
          "the closest point lies straight below on the line");
    CHECK(beyond.x > 1.9999 && beyond.x < 2.0001 && beyond.y > 4.9999 && beyond.y < 5.0001,
          "past its end, the closest point is the end");
    m2DestroyWorld(world);
}

// A point inside a shape, or within its radius, is its own closest point;
// one just outside comes back on the surface.
static void TestClosestPointFromInside(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.position = (m2Pos2){0.0, 5.0};
    m2BodyId ground = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon block = m2MakeBox(1.0f, 1.0f);
    m2ShapeId box = NewPolygonShape(world, ground, &sd, &block);
    m2Capsule rod = {{3.0f, 0.0f}, {5.0f, 0.0f}, 0.5f};
    m2ShapeId capsule = NewCapsuleShape(world, ground, &sd, &rod);
    m2Pos2 inside = m2Shape_GetClosestPoint(world, box, (m2Pos2){0.25, 5.5});
    CHECK(inside.x == 0.25 && inside.y == 5.5, "a point inside the box comes back as it is");
    m2Pos2 rounded = m2Shape_GetClosestPoint(world, capsule, (m2Pos2){4.0, 5.25});
    CHECK(rounded.x == 4.0 && rounded.y == 5.25,
          "so does a point within the capsule's radius of its core");
    m2Pos2 outside = m2Shape_GetClosestPoint(world, box, (m2Pos2){1.5, 5.5});
    CHECK(outside.x > 0.9999 && outside.x < 1.0001 && outside.y > 5.4999 && outside.y < 5.5001,
          "a point just outside comes back on the surface");
    m2DestroyWorld(world);
}

// Dominance: the higher body cannot be
// pushed by the lower one in contacts, statics outrank everyone,
// joints stay symmetric.
// The diagnostics surface: a healthy world validates, quiet facts
// count, and typed-path misuse counts without asserting.
static void TestValidateAndCounters(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.jointCapacity = 4;
    def.particleCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef fd = m2DefaultBodyDef();
    fd.position = (m2Pos2){0.0, -0.5};
    m2ShapeDef fs = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(4.0f, 0.5f);
    NewPolygonShape(world, NewBody(world, &fd), &fs, &slab);
    m2BodyDef ad = m2DefaultBodyDef();
    m2BodyId hook = NewBody(world, &ad);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 1.0};
    m2BodyId bob = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle disc = {{0.0f, 0.0f}, 0.3f};
    NewCircleShape(world, bob, &sd, &disc);
    m2DistanceJointDef dj = m2DefaultDistanceJointDef();
    dj.bodyIdA = hook;
    dj.bodyIdB = bob;
    m2JointId rope = NewDistanceJoint(world, &dj);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Validate(world), "a healthy world validates");
    CHECK(!m2World_Validate(NULL), "a null world does not");
    uint64_t before = m2World_Hash(world);
    m2World_Validate(world);
    CHECK(m2World_Hash(world) == before, "the validator is a pure reader");

    // Quiet facts count: fill the pool past its brim.
    for (int32_t i = 0; i < 12; ++i)
    {
        EmitParticle(world, (m2Pos2){(double)i, 5.0}, (m2Vec2){0.0f, 0.0f}, 0);
    }
    m2Counters counters = m2World_GetCounters(world);
    CHECK(counters.particleCreatesRefused == 4, "refused emits are on the scoreboard");

    // Typed-path misuse counts without asserting: a gear getter on a
    // distance joint is quiet in every build, and countable.
    CHECK(m2GearJoint_GetRatio(world, rope) == 0.0f, "the wrong-type getter answers zero");
    counters = m2World_GetCounters(world);
    CHECK(counters.misuseCount >= 1, "the wrong-type read is on the scoreboard");
    m2DestroyWorld(world);
}

// A host allocator that refuses once a budget of successful calls is
// spent, and counts live blocks so a leak shows up as a nonzero total.
static int32_t s_allocBudget = 0;
static int32_t s_allocLive = 0;

static void* FailingAlloc(size_t bytes, size_t alignment, void* context)
{
    (void)alignment;
    (void)context;
    if (s_allocBudget <= 0)
    {
        return NULL;
    }
    s_allocBudget -= 1;
    void* memory = malloc(bytes);
    s_allocLive += memory != NULL ? 1 : 0;
    return memory;
}

static void FailingFree(void* memory, size_t bytes, size_t alignment, void* context)
{
    (void)bytes;
    (void)alignment;
    (void)context;
    if (memory != NULL)
    {
        s_allocLive -= 1;
        free(memory);
    }
}

static void TestCreateWorldOutOfMemory(void)
{
    // Refuse each allocation of world creation in turn, with fluids on so
    // every array kind is allocated. Every attempt must refuse cleanly
    // with nothing left allocated, or succeed and destroy cleanly.
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.particleCapacity = 32;
    def.waterVolumeCapacity = 2;
    def.allocator.alloc = FailingAlloc;
    def.allocator.free = FailingFree;
    int32_t refusals = 0;
    bool created = false;
    for (int32_t budget = 0; budget < 1024 && !created; ++budget)
    {
        s_allocBudget = budget;
        s_allocLive = 0;
        m2World* world = NULL;
        m2Result result = m2CreateWorld(&def, &world);
        if (result == m2_success)
        {
            created = true;
            m2DestroyWorld(world);
        }
        else
        {
            refusals += 1;
            CHECK(result == m2_errorCapacity && world == NULL,
                  "a refused allocation reports capacity and the null world");
        }
        if (s_allocLive != 0)
        {
            printf("FAIL: %d block(s) leaked with an allocation budget of %d\n", s_allocLive,
                   budget);
            s_failures += 1;
            break;
        }
    }
    CHECK(created, "world creation succeeds once the allocator stops refusing");
    CHECK(refusals > 100, "every allocation of world creation was refused once");
}

static void TestInfiniteInputIsRefused(void)
{
    // NaN was refused before; infinity slipped through the x == x
    // check. Both are refused now.
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 8;
    m2World* world = NewWorld(&def);
    float inf = INFINITY;
    m2ParticleId p = m2_nullParticleId;
    m2ParticleDef particleDef = m2DefaultParticleDef();
    particleDef.position = (m2Pos2){0.0, (double)inf};
    CHECK(m2CreateParticle(world, &particleDef, &p) == m2_errorInvalid && p.index1 == 0,
          "an infinite position is refused");
    m2World_SetWind(world, (m2Vec2){inf, 0.0f}, 0.1f);
    m2Vec2 wind = {1.0f, 1.0f};
    m2World_GetWind(world, &wind, NULL);
    CHECK(wind.x == 0.0f && wind.y == 0.0f, "an infinite wind is refused");
    m2DestroyWorld(world);
}

// A def field a snapshot would refuse is refused at creation, so a world
// never writes a snapshot it cannot restore. Each bad def changes one
// field; the edge values that pass round-trip through a snapshot.
static m2BodyDef BadBodyDef(int32_t field)
{
    m2BodyDef def = m2DefaultBodyDef();
    def.type = m2_dynamicBody;
    switch (field)
    {
    case 0:
        def.type = (m2BodyType)-1;
        break;
    case 1:
        def.type = (m2BodyType)3;
        break;
    case 2:
        def.position.x = (double)NAN;
        break;
    case 3:
        def.position.y = (double)INFINITY;
        break;
    case 4:
        def.rotation.c = NAN;
        break;
    case 5:
        def.rotation.s = -INFINITY;
        break;
    case 6:
        def.linearVelocity.x = NAN;
        break;
    case 7:
        def.linearVelocity.y = INFINITY;
        break;
    case 8:
        def.angularVelocity = NAN;
        break;
    case 9:
        def.gravityScale = INFINITY;
        break;
    case 10:
        def.linearDamping = -1.0f;
        break;
    case 11:
        def.linearDamping = NAN;
        break;
    case 12:
        def.angularDamping = -INFINITY;
        break;
    case 13:
        def.angularDamping = INFINITY;
        break;
    case 14:
        def.linearVelocity.x = nextafterf(M2_SPEED_LIMIT, INFINITY);
        break;
    case 15:
        def.angularVelocity = -nextafterf(M2_SPEED_LIMIT, INFINITY);
        break;
    case 16:
        def.gravityScale = nextafterf(M2_GRAVITY_SCALE_LIMIT, INFINITY);
        break;
    case 17:
        def.angularDamping = nextafterf(M2_RATE_LIMIT, INFINITY);
        break;
    default:
        def.rotation = (m2Rot){0.0f, -0.0f}; // no direction
        break;
    }
    return def;
}

static m2WorldDef BadWorldDef(int32_t field)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 8;
    float* strengths[] = {&def.particlePressureStrength, &def.particleDampingStrength,
                          &def.particleViscousStrength,  &def.particlePowderStrength,
                          &def.particleSpringStrength,   &def.particleElasticStrength,
                          &def.particleCohesionStrength, &def.particleNearPressureStrength};
    switch (field)
    {
    case 0:
        def.gravity.x = NAN;
        break;
    case 1:
        def.gravity.y = -INFINITY;
        break;
    case 2:
        def.particleRadius = INFINITY;
        break;
    case 3:
        def.particleDensity = INFINITY;
        break;
    case 4:
        def.particleGravityScale = NAN;
        break;
    default:
        *strengths[field - 5] = INFINITY;
        break;
    }
    return def;
}

// A NaN, or a value outside its field's own domain, is invalid; an
// infinity or a value past a published bound is past a limit.
static m2Result BadWorldDefStatus(int32_t field)
{
    return field == 0 || field == 4 ? m2_errorInvalid : m2_errorLimit;
}

static m2Result BadBodyDefStatus(int32_t field)
{
    const bool limit[19] = {[7] = true,  [9] = true,  [13] = true, [14] = true,
                            [15] = true, [16] = true, [17] = true};
    return limit[field] ? m2_errorLimit : m2_errorInvalid;
}

static void TestDefsMatchWhatARestoreAccepts(void)
{
    for (int32_t field = 0; field < 13; ++field)
    {
        m2WorldDef def = BadWorldDef(field);
        m2World* refused = NULL;
        CHECK(m2CreateWorld(&def, &refused) == BadWorldDefStatus(field) && refused == NULL,
              "a world def with a field out of range is refused");
        if (refused != NULL)
        {
            m2DestroyWorld(refused);
        }
        // Without particles too: the world keeps the settings, and a
        // snapshot carries the radius, which a restore compares, so a NaN
        // radius would make the world refuse its own snapshots.
        def.particleCapacity = 0;
        CHECK(m2CreateWorld(&def, &refused) == BadWorldDefStatus(field) && refused == NULL,
              "and so it is in a world without particles");
        if (refused != NULL)
        {
            m2DestroyWorld(refused);
        }
    }

    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){-M2_ACCEL_LIMIT, M2_ACCEL_LIMIT};
    def.particleCapacity = 8;
    def.particleRadius = 0.02f;
    def.particleDensity = 2.0e-6f; // a particle of 1.8e-9 kg, near M2_MIN_MASS
    def.particleViscousStrength = M2_COEFFICIENT_LIMIT;
    def.particleCohesionStrength = 0.0f;
    m2World* world = NewWorld(&def);
    for (int32_t field = 0; field < 19; ++field)
    {
        m2BodyDef bodyDef = BadBodyDef(field);
        uint64_t misuse = m2World_GetCounters(world).misuseCount;
        m2BodyId body = {7, 7};
        CHECK(m2CreateBody(world, &bodyDef, &body) == BadBodyDefStatus(field) && body.index1 == 0 &&
                  m2World_GetCounters(world).misuseCount == misuse + 1,
              "a body def with a field out of range is refused and counted");
    }

    m2BodyDef edge = m2DefaultBodyDef();
    edge.position = (m2Pos2){DBL_MAX, -DBL_MAX};
    edge.rotation = (m2Rot){0.0f, 1.0e-30f};
    edge.gravityScale = -M2_GRAVITY_SCALE_LIMIT;
    edge.linearDamping = -0.0f;
    edge.angularDamping = M2_RATE_LIMIT;
    edge.dominance = INT8_MIN;
    for (int32_t type = m2_staticBody; type <= m2_dynamicBody; ++type)
    {
        edge.type = (m2BodyType)type;
        bool still = edge.type == m2_staticBody; // a static def has no velocity
        edge.linearVelocity =
            still ? (m2Vec2){-0.0f, 0.0f} : (m2Vec2){M2_SPEED_LIMIT, -M2_SPEED_LIMIT};
        edge.angularVelocity = still ? -0.0f : -M2_SPEED_LIMIT;
        m2Rot q = m2Body_GetRotation(world, NewBody(world, &edge));
        CHECK(q.c == 0.0f && q.s == 1.0f, "a tiny rotation keeps its direction");
    }
    edge.rotation = (m2Rot){FLT_MAX, -FLT_MAX};
    m2Rot huge = m2Body_GetRotation(world, NewBody(world, &edge));
    edge.rotation = (m2Rot){1.0e20f, 1.0e20f};
    m2Rot diagonal = m2Body_GetRotation(world, NewBody(world, &edge));
    CHECK(huge.c == diagonal.c && huge.s == -diagonal.s && m2IsNormalizedRot(diagonal) &&
              fabsf(diagonal.c - 0.70710678f) < 1.0e-6f && diagonal.c == diagonal.s,
          "a huge rotation keeps its direction");

    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* first = (uint8_t*)malloc((size_t)size);
    uint8_t* second = (uint8_t*)malloc((size_t)size);
    CHECK(first != NULL && second != NULL, "snapshot buffers");
    int64_t written = Snapshot(world, first, size);
    CHECK(written == size && Restore(world, first, written), "edge values restore");
    CHECK(Snapshot(world, second, size) == size && memcmp(first, second, (size_t)size) == 0,
          "a restored world snapshots the same bytes");
    CHECK(m2World_Validate(world), "edge values keep the world valid");
    free(second);
    free(first);
    m2DestroyWorld(world);
}

// A rotation near unit length is taken at unit length by every call that
// keeps or uses one, and what a getter gives sets the same bits again.
static void TestRotationsAreTakenAtUnitLength(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_kinematicBody;
    m2BodyId body = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Circle wheel = {{1000.0f, 0.0f}, 1.0f};
    NewCircleShape(world, body, &shapeDef, &wheel);
    const m2Rot loose[] = {{0.94f, 0.342f}, {0.6f, 0.7997f}};
    for (int32_t i = 0; i < 2; ++i)
    {
        m2Rot unit = m2NormalizeRot(loose[i]);
        m2Body_SetTransform(world, body, (m2Pos2){0.0, 0.0}, loose[i]);
        m2Rot held = m2Body_GetRotation(world, body);
        CHECK(memcmp(&held, &unit, sizeof(held)) == 0, "a teleport takes a rotation at length one");
        m2Circle ball = {{1000.0f, 0.0f}, 0.5f};
        m2Vec2 aside = {-4.0f * unit.s, 4.0f * unit.c};
        m2Pos2 from = {-(double)aside.x, -(double)aside.y};
        CastResult exact =
            CircleClosest(world, &ball, (m2Transform){from, unit}, aside, m2DefaultQueryFilter());
        CastResult cast = CircleClosest(world, &ball, (m2Transform){from, loose[i]}, aside,
                                        m2DefaultQueryFilter());
        CHECK(exact.hit && cast.hit && cast.fraction == exact.fraction &&
                  cast.point.x == exact.point.x && cast.point.y == exact.point.y,
              "a cast from a loose rotation is the cast from the unit one");
    }
    // Normalizing twice moves the last bit of some of these.
    int32_t moved = 0;
    for (int32_t i = 0; i < 1000; ++i)
    {
        m2Body_SetTransform(world, body, (m2Pos2){0.0, 0.0}, m2MakeRot(0.003f * (float)i));
        m2Rot held = m2Body_GetRotation(world, body);
        m2Body_SetTransform(world, body, (m2Pos2){0.0, 0.0}, held);
        m2Rot again = m2Body_GetRotation(world, body);
        moved += memcmp(&held, &again, sizeof(held)) == 0 ? 0 : 1;
    }
    CHECK(moved == 0, "what a getter gives sets the same rotation");
    m2DestroyWorld(world);
}

// A snapshot whose body rotation is not of unit length is refused like
// any other bad bytes: no count, nothing changed. The body's transform is
// found in the snapshot by its bytes.
static void TestRestoreRefusesANonUnitRotation(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.position = (m2Pos2){123.25, -77.5};
    bodyDef.rotation = (m2Rot){0.6f, 0.8f};
    m2BodyId body = NewBody(world, &bodyDef);
    m2Transform xf = {m2Body_GetPosition(world, body), m2Body_GetRotation(world, body)};

    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(world, bytes, size) == size, "the world snapshots");
    int32_t at = -1;
    for (int32_t i = 0; i + (int32_t)sizeof(xf) <= size; ++i)
    {
        if (memcmp(bytes + i, &xf, sizeof(xf)) == 0)
        {
            CHECK(at < 0, "the transform appears once");
            at = i;
        }
    }
    CHECK(at >= 0, "the transform is in the snapshot");

    uint64_t hash = m2World_Hash(world);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    const m2Rot bad[] = {{0.0f, 0.0f}, {2.0f, 0.0f}, {0.6f, 0.6f}, {0.6f, 0.8002f}};
    for (size_t k = 0; at >= 0 && k < sizeof(bad) / sizeof(bad[0]); ++k)
    {
        memcpy(bytes + at + (int32_t)sizeof(m2Pos2), &bad[k], sizeof(bad[k]));
        CHECK(m2World_Restore(world, bytes, size) == m2_errorFormat,
              "a rotation that is not of unit length is refused");
    }
    CHECK(m2World_Hash(world) == hash && m2World_GetCounters(world).misuseCount == misuse,
          "the refusal changes nothing and counts nothing");
    CHECK(m2World_Validate(world), "the world stays valid");
    free(bytes);
    m2DestroyWorld(world);
}

// A step takes at most M2_MAX_SUBSTEPS substeps, from a program or from
// a tape. fuzz_journal found a one-byte edit of a tape's step record that
// asked for millions and stalled the replay.
static void TestSubstepCap(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(m2World_Step(world, 1.0f / 60.0f, M2_MAX_SUBSTEPS + 1) == m2_errorLimit,
          "a step above the cap is past a published bound");
    CHECK(m2World_GetStepCount(world) == 0 && m2World_GetCounters(world).misuseCount == misuse + 1,
          "and changes nothing but one misuse");
    CHECK(m2World_Step(world, 1.0f / 60.0f, M2_MAX_SUBSTEPS) == m2_success,
          "a step at the cap runs");
    CHECK(m2World_GetStepCount(world) == 1 && m2World_GetCounters(world).misuseCount == misuse + 1,
          "and counts itself, no misuse");

    int64_t capacity = m2World_GetJournalBaseSize(world) + 1024;
    uint8_t* tape = (uint8_t*)malloc((size_t)capacity);
    CHECK(tape != NULL && StartJournal(world, tape, capacity), "the journal starts");
    Step(world, 1.0f / 60.0f, 4);
    int64_t bytes = StopJournal(world);
    // The step record's payload: dt, then the substep count.
    struct
    {
        float dt;
        int32_t substepCount;
    } record = {1.0f / 60.0f, 4};
    int32_t at = -1;
    for (int32_t i = 0; i + (int32_t)sizeof(record) <= bytes; ++i)
    {
        if (memcmp(tape + i, &record, sizeof(record)) == 0)
        {
            at = i;
        }
    }
    CHECK(at >= 0, "the tape holds the step record");
    record.substepCount = 0x00B30004;
    if (at >= 0)
    {
        memcpy(tape + at, &record, sizeof(record)); // the fuzz input's edit
    }
    m2World* replica = NewWorld(&def);
    misuse = m2World_GetCounters(replica).misuseCount;
    CHECK(m2World_ReplayJournal(replica, tape, bytes) == m2_errorFormat &&
              m2World_GetStepCount(replica) == 0,
          "the tape's oversized step refuses the whole tape");
    CHECK(m2World_GetCounters(replica).misuseCount == misuse, "and counts nothing");
    m2DestroyWorld(replica);
    free(tape);
    m2DestroyWorld(world);
}

// Host code a world runs, a task hook or a debug draw callback, tries to
// change the world it serves. Every writer refuses: a status writer with
// m2_errorBusy, a void writer by counting one misuse. A busy shatter leaves
// its count, which the host may be filling, and gives null ids, and a busy
// m2DestroyWorld leaves the world whole.
typedef struct Intruder
{
    m2World* world;
    m2BodyId body;
    int32_t calls;
    m2Result created;
    m2Result destroyed;
    m2Result restored;
    m2Result shattered;
    m2Result stepped;
    m2BodyId pieces[2];
    int32_t pieceCount;
    uint64_t stepsSeen;
} Intruder;

static void Intrude(Intruder* in)
{
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId made = m2_nullBodyId;
    in->created = m2CreateBody(in->world, &bd, &made);
    in->destroyed = m2DestroyBody(in->world, in->body);
    uint8_t snapshot[16] = {0};
    in->restored = m2World_Restore(in->world, snapshot, (int32_t)sizeof(snapshot));
    m2Polygon piece = m2MakeBox(0.25f, 0.25f);
    in->pieceCount = 7;
    in->shattered = m2Body_Shatter(in->world, in->body, &piece, 1, in->pieces, 2, &in->pieceCount);
    m2Body_SetLinearVelocity(in->world, in->body, (m2Vec2){5.0f, 0.0f});
    in->stepped = m2World_Step(in->world, 1.0f / 60.0f, 1);
    m2DestroyWorld(in->world);
    in->stepsSeen = m2World_GetStepCount(in->world); // readers stay open
}

static void* IntrudingEnqueue(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                              void* taskContext, void* userContext)
{
    (void)minRange;
    Intruder* in = (Intruder*)userContext;
    if (in->calls++ == 0)
    {
        Intrude(in);
    }
    task(0, itemCount, taskContext);
    return NULL;
}

static void IntrudingFinish(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

static void IntrudingDraw(m2Pos2 p1, m2Pos2 p2, uint32_t color, void* context)
{
    (void)p1;
    (void)p2;
    (void)color;
    Intruder* in = (Intruder*)context;
    if (in->calls++ == 0)
    {
        Intrude(in);
    }
}

static void TestHostCodeCannotWrite(void)
{
    m2BodyId kept = {77, 7};
    Intruder in = {NULL,       m2_nullBodyId, 0, m2_success, m2_success, m2_success, m2_success,
                   m2_success, {kept, kept},  0, 0};
    m2WorldDef def = m2DefaultWorldDef();
    def.enqueueTask = IntrudingEnqueue;
    def.finishTask = IntrudingFinish;
    def.userTaskContext = &in;
    in.world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    m2Polygon slab = m2MakeBox(4.0f, 0.5f);
    m2ShapeDef sd = m2DefaultShapeDef();
    NewPolygonShape(in.world, NewBody(in.world, &gd), &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.99};
    in.body = NewBody(in.world, &bd);
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(in.world, in.body, &sd, &ball);

    // The ball rests on the slab, so the step has contacts to solve and
    // hands them to the task hook.
    uint64_t misuse = m2World_GetCounters(in.world).misuseCount;
    Step(in.world, 1.0f / 60.0f, 4);
    CHECK(in.calls > 0, "the step ran the task hook");
    CHECK(in.created == m2_errorBusy, "a create inside a task refuses with m2_errorBusy");
    CHECK(in.destroyed == m2_errorBusy, "so does a destroy");
    CHECK(in.restored == m2_errorBusy, "and a restore, before it reads the bytes");
    CHECK(in.shattered == m2_errorBusy && in.pieceCount == 7,
          "and a shatter, which leaves its count");
    CHECK(in.pieces[0].index1 == 0 && in.pieces[1].index1 == 0,
          "and gives null ids for the bodies it did not make");
    CHECK(in.stepped == m2_errorBusy && in.stepsSeen == 0,
          "a nested step refuses with m2_errorBusy, and readers still answer");
    CHECK(m2World_GetCounters(in.world).misuseCount == misuse + 7,
          "each refusal, the void ones and the world's destroy too, counts one misuse");
    CHECK(m2Body_IsValid(in.world, in.body), "the body survived its destroy");
    CHECK(m2Body_GetLinearVelocity(in.world, in.body).x < 1.0f, "the velocity never landed");
    CHECK(m2World_GetStepCount(in.world) == 1, "only the outer step counts");

    // A debug draw is host code too, and the world is writable again after.
    in.calls = 0;
    in.stepsSeen = 99;
    m2DebugDraw draw = {0};
    draw.drawSegment = IntrudingDraw;
    draw.drawAabbs = true;
    draw.context = &in;
    m2World_Draw(in.world, &draw);
    CHECK(in.calls > 0, "the draw ran its callback");
    CHECK(in.created == m2_errorBusy && in.destroyed == m2_errorBusy,
          "writers refuse inside a draw callback");
    CHECK(in.stepped == m2_errorBusy && in.stepsSeen == 1, "a step inside a draw does not run");
    CHECK(m2Body_IsValid(in.world, in.body), "and the world outlives its destroy inside a draw");

    m2BodyId after = m2_nullBodyId;
    CHECK(m2CreateBody(in.world, &bd, &after) == m2_success, "outside host code writers work");
    m2DestroyWorld(in.world);
}

// Every public writer refuses inside host code, not only the few the test
// above tries: a debug draw callback calls each once on live ids, the
// world's destroy last. Each call counts one misuse, each status writer
// says m2_errorBusy, and the world, its journal included, stays as it was.
// A void writer given an object it refuses would count one misuse with or
// without its busy check, so a control pass makes the same void calls on a
// twin outside host code and proves each counts none: every void writer
// gets an object of a kind it accepts.
typedef struct Sweep
{
    m2World* world;
    m2BodyId body;
    m2BodyId other;
    m2ShapeId shape;
    m2JointId weld;
    m2JointId revolute;
    m2JointId distance;
    m2JointId motor;
    m2JointId gear;
    m2JointId pulley;
    m2JointId mouse;
    m2ChainId chain;
    m2WaterVolumeId volume;
    m2ParticleId particle;
    bool control; // the void calls only, outside host code
    int32_t calls;
    int32_t statusCalls;
    int32_t busy;
    int32_t voidCalls;
} Sweep;

#define M2_SWEEP_STATUS(call)                                                                      \
    (sw->control ? (void)0                                                                         \
                 : (void)(sw->statusCalls += 1, sw->busy += (call) == m2_errorBusy ? 1 : 0))
#define M2_SWEEP_VOID(call) (sw->voidCalls += 1, (call))

static void SweepBodyWriters(Sweep* sw)
{
    m2World* w = sw->world;
    m2BodyId b = sw->body;
    m2Pos2 at = m2Body_GetPosition(w, b);
    m2Rot q = m2Body_GetRotation(w, b);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId made = m2_nullBodyId;
    M2_SWEEP_STATUS(m2CreateBody(w, &bd, &made));
    M2_SWEEP_STATUS(m2DestroyBody(w, sw->other));
    M2_SWEEP_STATUS(m2Body_SetTargetTransform(w, b, at, q, 1.0f / 60.0f));
    m2Polygon piece = m2MakeBox(0.25f, 0.25f);
    m2BodyId pieces[2] = {m2_nullBodyId, m2_nullBodyId};
    int32_t pieceCount = 0;
    M2_SWEEP_STATUS(m2Body_Shatter(w, sw->other, &piece, 1, pieces, 2, &pieceCount));
    M2_SWEEP_VOID(m2Body_SetAwake(w, b, false));
    M2_SWEEP_VOID(m2Body_EnableBullet(w, b, true));
    M2_SWEEP_VOID(m2Body_SetUserData(w, b, 9));
    M2_SWEEP_VOID(m2Body_SetDominance(w, b, 3));
    M2_SWEEP_VOID(m2Body_SetMassData(w, b, m2Body_GetMassData(w, sw->other)));
    M2_SWEEP_VOID(m2Body_ApplyMassFromShapes(w, b));
    M2_SWEEP_VOID(m2Body_Enable(w, b, false));
    M2_SWEEP_VOID(m2Body_SetLinearVelocity(w, b, (m2Vec2){1.0f, 0.0f}));
    M2_SWEEP_VOID(m2Body_SetAngularVelocity(w, b, 1.0f));
    M2_SWEEP_VOID(m2Body_SetTransform(w, b, (m2Pos2){at.x + 1.0, at.y}, q));
    M2_SWEEP_VOID(m2Body_ApplyLinearImpulseAtPoint(w, b, (m2Vec2){1.0f, 0.0f}, at));
    M2_SWEEP_VOID(m2Body_ApplyLinearImpulse(w, b, (m2Vec2){1.0f, 0.0f}));
    M2_SWEEP_VOID(m2Body_ApplyForceAtPoint(w, b, (m2Vec2){1.0f, 0.0f}, at));
    M2_SWEEP_VOID(m2Body_ApplyForce(w, b, (m2Vec2){1.0f, 0.0f}));
    M2_SWEEP_VOID(m2Body_ApplyForceKeepAsleep(w, b, (m2Vec2){1.0f, 0.0f}));
    M2_SWEEP_VOID(m2Body_ApplyTorque(w, b, 1.0f));
    M2_SWEEP_VOID(m2Body_ApplyAngularImpulse(w, b, 1.0f));
    M2_SWEEP_VOID(m2Body_SetLinearDamping(w, b, 0.5f));
    M2_SWEEP_VOID(m2Body_SetAngularDamping(w, b, 0.5f));
    M2_SWEEP_VOID(m2Body_SetGravityScale(w, b, 2.0f));
    M2_SWEEP_VOID(m2Body_SetMotionLocks(w, b, (m2MotionLocks){true, true, true}));
    M2_SWEEP_VOID(m2Body_EnableSleep(w, b, false));
    M2_SWEEP_VOID(m2Body_SetSleepThreshold(w, b, 0.1f));
    M2_SWEEP_VOID(m2Body_SetType(w, b, m2_kinematicBody)); // last: a kinematic body takes no force
}

static void SweepJointCreates(Sweep* sw)
{
    m2World* w = sw->world;
    m2JointId made = m2_nullJointId;
#define M2_SWEEP_JOINT(kind)                                                                       \
    do                                                                                             \
    {                                                                                              \
        m2##kind##JointDef def = m2Default##kind##JointDef();                                      \
        def.bodyIdA = sw->body;                                                                    \
        def.bodyIdB = sw->other;                                                                   \
        M2_SWEEP_STATUS(m2Create##kind##Joint(w, &def, &made));                                    \
    } while (0)
    M2_SWEEP_JOINT(Distance);
    M2_SWEEP_JOINT(Revolute);
    M2_SWEEP_JOINT(Prismatic);
    M2_SWEEP_JOINT(Weld);
    M2_SWEEP_JOINT(Wheel);
    M2_SWEEP_JOINT(Filter);
    M2_SWEEP_JOINT(Gear);
    M2_SWEEP_JOINT(Pulley);
    M2_SWEEP_JOINT(Ratchet);
    M2_SWEEP_JOINT(Motor);
    M2_SWEEP_JOINT(Mouse);
#undef M2_SWEEP_JOINT
}

static void SweepJointWriters(Sweep* sw)
{
    m2World* w = sw->world;
    m2JointId hinge = sw->revolute;
    m2JointId rope = sw->distance;
    m2JointId weld = sw->weld;
    SweepJointCreates(sw);
    M2_SWEEP_VOID(m2Joint_SetMotorSpeed(w, hinge, 1.0f));
    M2_SWEEP_VOID(m2Joint_SetMaxMotorEffort(w, hinge, 1.0f));
    M2_SWEEP_VOID(m2Joint_EnableMotor(w, hinge, true));
    M2_SWEEP_VOID(m2Joint_EnableLimit(w, hinge, true));
    M2_SWEEP_VOID(m2Joint_SetLimits(w, hinge, -1.0f, 1.0f));
    M2_SWEEP_VOID(m2Joint_SetLimitHertz(w, hinge, 2.0f));
    M2_SWEEP_VOID(m2Joint_SetLimitDampingRatio(w, hinge, 0.5f));
    M2_SWEEP_VOID(m2Joint_SetBreakLimits(w, weld, 10.0f, 10.0f));
    M2_SWEEP_VOID(m2Joint_SetConstraintHertz(w, hinge, 30.0f));
    M2_SWEEP_VOID(m2Joint_SetConstraintDampingRatio(w, hinge, 1.0f));
    M2_SWEEP_VOID(m2Joint_SetSpringHertz(w, rope, 2.0f));
    M2_SWEEP_VOID(m2Joint_SetSpringDampingRatio(w, rope, 0.5f));
    M2_SWEEP_VOID(m2WeldJoint_SetLinearSpringHertz(w, weld, 2.0f));
    M2_SWEEP_VOID(m2WeldJoint_SetLinearSpringDampingRatio(w, weld, 0.5f));
    M2_SWEEP_VOID(m2WeldJoint_SetAngularSpringHertz(w, weld, 2.0f));
    M2_SWEEP_VOID(m2WeldJoint_SetAngularSpringDampingRatio(w, weld, 0.5f));
    M2_SWEEP_VOID(m2DistanceJoint_SetLength(w, rope, 1.0f));
    M2_SWEEP_VOID(m2DistanceJoint_SetLengthRange(w, rope, 0.5f, 2.0f));
    M2_SWEEP_VOID(m2Joint_EnableSpring(w, rope, true));
    M2_SWEEP_VOID(m2Joint_EnableConnectedCollision(w, weld, true));
    M2_SWEEP_VOID(m2Joint_SetUserData(w, weld, 9));
    M2_SWEEP_VOID(m2MotorJoint_SetOffsets(w, sw->motor, (m2Vec2){1.0f, 0.0f}, 0.5f));
    M2_SWEEP_VOID(m2MotorJoint_SetMaxForce(w, sw->motor, 2.0f));
    M2_SWEEP_VOID(m2MotorJoint_SetMaxTorque(w, sw->motor, 2.0f));
    M2_SWEEP_VOID(m2GearJoint_SetRatio(w, sw->gear, 2.0f));
    M2_SWEEP_VOID(m2PulleyJoint_SetRatio(w, sw->pulley, 2.0f));
    M2_SWEEP_VOID(m2MouseJoint_SetTarget(w, sw->mouse, (m2Pos2){1.0, 1.0}));
    M2_SWEEP_STATUS(m2DestroyJoint(w, weld));
}

static void SweepShapeWriters(Sweep* sw)
{
    m2World* w = sw->world;
    m2ShapeId s = sw->shape;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2ShapeId made = m2_nullShapeId;
    m2Circle circle = {{0.0f, 0.0f}, 0.25f};
    m2Capsule capsule = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f};
    m2Polygon box = m2MakeBox(0.25f, 0.25f);
    m2Segment segment = {{-0.25f, 0.0f}, {0.25f, 0.0f}};
    M2_SWEEP_STATUS(m2CreateCircleShape(w, sw->body, &sd, &circle, &made));
    M2_SWEEP_STATUS(m2CreateCapsuleShape(w, sw->body, &sd, &capsule, &made));
    M2_SWEEP_STATUS(m2CreatePolygonShape(w, sw->body, &sd, &box, &made));
    M2_SWEEP_STATUS(m2CreateSegmentShape(w, sw->body, &sd, &segment, &made));
    M2_SWEEP_VOID(m2Shape_SetFriction(w, s, 0.1f));
    M2_SWEEP_VOID(m2Shape_SetRestitution(w, s, 0.5f));
    M2_SWEEP_VOID(m2Shape_SetTangentSpeed(w, s, 1.0f));
    M2_SWEEP_VOID(m2Shape_SetRollingResistance(w, s, 0.1f));
    M2_SWEEP_VOID(m2Shape_SetMaterialId(w, s, 5));
    M2_SWEEP_VOID(m2Shape_SetOneWay(w, s, (m2Vec2){0.0f, 1.0f}, 0.1f));
    M2_SWEEP_VOID(m2Shape_SetFilter(w, s, 2, 2, -1));
    M2_SWEEP_VOID(m2Shape_SetCircle(w, s, &circle));
    M2_SWEEP_VOID(m2Shape_SetCapsule(w, s, &capsule));
    M2_SWEEP_VOID(m2Shape_SetPolygon(w, s, &box));
    M2_SWEEP_VOID(m2Shape_SetSegment(w, s, &segment));
    M2_SWEEP_VOID(m2Shape_SetDensity(w, s, 5.0f));
    M2_SWEEP_VOID(m2Shape_SetUserData(w, s, 9));
    M2_SWEEP_STATUS(m2DestroyShape(w, s));
    m2Vec2 ledge[4] = {{-1.0f, 0.0f}, {-0.5f, 0.0f}, {0.5f, 0.0f}, {1.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    m2ChainId chain = m2_nullChainId;
    M2_SWEEP_STATUS(m2CreateChain(w, sw->body, &cd, &chain));
    M2_SWEEP_VOID(m2Chain_SetFriction(w, sw->chain, 0.1f));
    M2_SWEEP_VOID(m2Chain_SetRestitution(w, sw->chain, 0.5f));
    M2_SWEEP_STATUS(m2DestroyChain(w, sw->chain));
}

static void SweepWorldWriters(Sweep* sw)
{
    m2World* w = sw->world;
    m2ParticleDef pd = ParticleDef((m2Pos2){0.0, 3.0}, (m2Vec2){0.0f, 0.0f}, m2_waterParticle);
    m2ParticleId particle = m2_nullParticleId;
    m2Polygon box = m2MakeBox(0.25f, 0.25f);
    int32_t filled = 0;
    M2_SWEEP_STATUS(m2CreateParticle(w, &pd, &particle));
    M2_SWEEP_STATUS(m2CreateParticlesInPolygon(w, &pd, &box, &filled));
    M2_SWEEP_VOID(m2Particle_SetLifetime(w, sw->particle, 1.0f));
    M2_SWEEP_VOID(m2Particle_SetUserData(w, sw->particle, 9));
    M2_SWEEP_VOID(m2Particle_SetVelocity(w, sw->particle, (m2Vec2){1.0f, 0.0f}));
    M2_SWEEP_STATUS(m2DestroyParticle(w, sw->particle));
    m2WaterVolumeDef vd = m2DefaultWaterVolumeDef();
    vd.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    m2WaterVolumeId volume = m2_nullWaterVolumeId;
    M2_SWEEP_STATUS(m2CreateWaterVolume(w, &vd, &volume));
    M2_SWEEP_VOID(m2WaterVolume_SetSurface(w, sw->volume, 2.0));
    M2_SWEEP_VOID(m2WaterVolume_SetUserData(w, sw->volume, 2));
    M2_SWEEP_STATUS(m2DestroyWaterVolume(w, sw->volume));
    m2ExplosionDef ed = m2DefaultExplosionDef();
    M2_SWEEP_VOID(m2World_SetGravity(w, (m2Vec2){0.0f, 5.0f}));
    M2_SWEEP_VOID(m2World_SetWind(w, (m2Vec2){5.0f, 0.0f}, 0.5f));
    M2_SWEEP_VOID(m2World_Explode(w, &ed));
    M2_SWEEP_VOID(m2World_EnableSleep(w, false));
    M2_SWEEP_STATUS(m2World_Step(w, 1.0f / 60.0f, 4));
    uint8_t bytes[64] = {0};
    int64_t size = 7;
    M2_SWEEP_STATUS(m2World_Restore(w, bytes, (int64_t)sizeof(bytes)));
    M2_SWEEP_STATUS(m2World_StartJournal(w, bytes, (int64_t)sizeof(bytes)));
    M2_SWEEP_STATUS(m2World_StopJournal(w, &size));
    M2_SWEEP_STATUS(m2World_ReplayJournal(w, bytes, (int64_t)sizeof(bytes)));
    if (!sw->control)
    {
        M2_SWEEP_VOID(m2DestroyWorld(w));
    }
}

#undef M2_SWEEP_STATUS
#undef M2_SWEEP_VOID

static void SweepWriters(Sweep* sw)
{
    SweepBodyWriters(sw);
    SweepJointWriters(sw);
    SweepShapeWriters(sw);
    SweepWorldWriters(sw);
}

static void SweepingDraw(m2Pos2 p1, m2Pos2 p2, uint32_t color, void* context)
{
    (void)p1;
    (void)p2;
    (void)color;
    Sweep* sw = (Sweep*)context;
    if (sw->calls++ == 0)
    {
        SweepWriters(sw);
    }
}

// The bodies, a joint of each kind a void joint writer needs, and one of
// every other kind of object, then a step.
static void SweepJoints(Sweep* sw, m2BodyId ground)
{
    m2World* w = sw->world;
    m2WeldJointDef wd = m2DefaultWeldJointDef();
    wd.bodyIdA = sw->body;
    wd.bodyIdB = sw->other;
    sw->weld = NewWeldJoint(w, &wd);
    m2RevoluteJointDef rd = m2DefaultRevoluteJointDef();
    rd.bodyIdA = ground;
    rd.bodyIdB = sw->body;
    sw->revolute = NewRevoluteJoint(w, &rd);
    m2DistanceJointDef dd = m2DefaultDistanceJointDef();
    dd.bodyIdA = ground;
    dd.bodyIdB = sw->other;
    dd.length = 1.0f;
    sw->distance = NewDistanceJoint(w, &dd);
    m2MotorJointDef md = m2DefaultMotorJointDef();
    md.bodyIdA = ground;
    md.bodyIdB = sw->other;
    sw->motor = NewMotorJoint(w, &md);
    m2GearJointDef gd = m2DefaultGearJointDef();
    gd.bodyIdA = sw->body;
    gd.bodyIdB = sw->other;
    sw->gear = NewGearJoint(w, &gd);
    m2PulleyJointDef pd = m2DefaultPulleyJointDef();
    pd.bodyIdA = sw->body;
    pd.bodyIdB = sw->other;
    pd.groundAnchorA = (m2Pos2){-1.0, 4.0};
    pd.groundAnchorB = (m2Pos2){1.0, 4.0};
    sw->pulley = NewPulleyJoint(w, &pd);
    m2MouseJointDef ud = m2DefaultMouseJointDef();
    ud.bodyIdA = ground;
    ud.bodyIdB = sw->body;
    ud.target = (m2Pos2){-1.0, 1.0};
    sw->mouse = NewMouseJoint(w, &ud);
    CHECK(m2Joint_GetType(w, sw->weld) == m2_weldJoint &&
              m2Joint_GetType(w, sw->revolute) == m2_revoluteJoint &&
              m2Joint_GetType(w, sw->distance) == m2_distanceJoint &&
              m2Joint_GetType(w, sw->motor) == m2_motorJoint &&
              m2Joint_GetType(w, sw->gear) == m2_gearJoint &&
              m2Joint_GetType(w, sw->pulley) == m2_pulleyJoint &&
              m2Joint_GetType(w, sw->mouse) == m2_mouseJoint,
          "a joint of each kind the writers need is live");
}

static void SweepScene(Sweep* sw)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 8;
    def.waterVolumeCapacity = 2;
    memset(sw, 0, sizeof(*sw));
    sw->world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(sw->world, &gd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(4.0f, 0.5f);
    NewPolygonShape(sw->world, ground, &sd, &slab);
    m2Vec2 ledge[4] = {{-4.0f, 2.0f}, {-2.0f, 2.0f}, {2.0f, 2.0f}, {4.0f, 2.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    sw->chain = NewChain(sw->world, ground, &cd);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-1.0, 1.0};
    sw->body = NewBody(sw->world, &bd);
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    sw->shape = NewCircleShape(sw->world, sw->body, &sd, &ball);
    bd.position = (m2Pos2){1.0, 1.0};
    sw->other = NewBody(sw->world, &bd);
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(sw->world, sw->other, &sd, &box);
    SweepJoints(sw, ground);
    m2WaterVolumeDef vd = m2DefaultWaterVolumeDef();
    vd.bounds = (m2WorldAabb){{-4.0, -1.0}, {4.0, 0.5}};
    sw->volume = NewWaterVolume(sw->world, &vd);
    sw->particle =
        EmitParticle(sw->world, (m2Pos2){0.0, 3.0}, (m2Vec2){0.0f, 0.0f}, m2_waterParticle);
    CHECK(m2Chain_IsValid(sw->world, sw->chain) && m2WaterVolume_IsValid(sw->world, sw->volume) &&
              m2Particle_IsValid(sw->world, sw->particle),
          "every kind of object is live");
    Step(sw->world, 1.0f / 60.0f, 4);
}

static void TestEveryWriterRefusesInHostCode(void)
{
    // The control: outside host code, every void call is one the world
    // accepts.
    Sweep twin;
    SweepScene(&twin);
    twin.control = true;
    uint64_t twinMisuse = m2World_GetCounters(twin.world).misuseCount;
    SweepWriters(&twin);
    CHECK(twin.voidCalls == 75 && twin.statusCalls == 0,
          "the control made every void call but the destroy");
    CHECK(m2World_GetCounters(twin.world).misuseCount == twinMisuse,
          "and the world accepted each one, counting no misuse");
    m2DestroyWorld(twin.world);

    Sweep sw;
    SweepScene(&sw);

    // The journal records from before the draw; a tape of nothing is the
    // one to match.
    int64_t capacity = m2World_GetJournalBaseSize(sw.world) + 4096;
    uint8_t* during = malloc((size_t)capacity);
    uint8_t* idle = malloc((size_t)capacity);
    CHECK(during != NULL && idle != NULL && StartJournal(sw.world, during, capacity),
          "the journal starts");
    uint64_t hash = m2World_Hash(sw.world);
    uint64_t misuse = m2World_GetCounters(sw.world).misuseCount;
    m2DebugDraw draw = {0};
    draw.drawSegment = SweepingDraw;
    draw.drawAabbs = true;
    draw.context = &sw;
    m2World_Draw(sw.world, &draw);
    CHECK(sw.calls > 0 && sw.statusCalls == 33 && sw.voidCalls == 76,
          "the draw swept every writer");
    CHECK(sw.busy == sw.statusCalls, "every status writer said m2_errorBusy");
    CHECK(m2World_GetCounters(sw.world).misuseCount ==
              misuse + (uint64_t)(sw.statusCalls + sw.voidCalls),
          "and every writer counted one misuse");
    CHECK(m2World_Hash(sw.world) == hash, "the world is as it was");
    int64_t duringBytes = StopJournal(sw.world);
    CHECK(StartJournal(sw.world, idle, capacity), "a second journal starts");
    int64_t idleBytes = StopJournal(sw.world);
    CHECK(duringBytes > 0 && duringBytes == idleBytes &&
              memcmp(during, idle, (size_t)duringBytes) == 0,
          "and the journal recorded nothing");
    free(idle);
    free(during);
    m2DestroyWorld(sw.world);
}

// The allocator is host code too: one that tries to change the world it
// serves, from inside alloc or free, is refused, during a replay's scratch
// allocations and a destroy's frees alike.
typedef struct Meddler
{
    m2World* target;
    m2BodyId body;
    int32_t allocCalls;
    int32_t allocRefused;
    int32_t freeCalls;
    int32_t freeRefused;
} Meddler;

static void* MeddlingAlloc(size_t size, size_t alignment, void* context)
{
    (void)alignment;
    Meddler* m = (Meddler*)context;
    if (m->target != NULL)
    {
        m->allocCalls += 1;
        m2BodyDef bd = m2DefaultBodyDef();
        m2BodyId made = m2_nullBodyId;
        m->allocRefused += m2CreateBody(m->target, &bd, &made) == m2_errorBusy ? 1 : 0;
    }
    return malloc(size);
}

static void MeddlingFree(void* memory, size_t size, size_t alignment, void* context)
{
    (void)size;
    (void)alignment;
    Meddler* m = (Meddler*)context;
    if (m->target != NULL)
    {
        m->freeCalls += 1;
        m->freeRefused += m2DestroyBody(m->target, m->body) == m2_errorBusy ? 1 : 0;
        m2DestroyWorld(m->target);
    }
    free(memory);
}

static void TestAllocatorCannotWrite(void)
{
    Meddler quiet = {NULL, m2_nullBodyId, 0, 0, 0, 0};
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 32;
    def.allocator.alloc = MeddlingAlloc;
    def.allocator.free = MeddlingFree;
    def.allocator.context = &quiet;
    m2World* world = NewWorld(&def);

    // A tape whose replay allocates scratch: a chain and a shatter.
    int64_t capacity = m2World_GetJournalBaseSize(world) + (1 << 14);
    void* tape = malloc((size_t)capacity);
    CHECK(StartJournal(world, tape, capacity), "the journal starts");
    m2BodyDef gd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &gd);
    m2Vec2 ledge[4] = {{-4.0f, 0.0f}, {-2.0f, 0.0f}, {2.0f, 0.0f}, {4.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    CHECK(NewChain(world, ground, &cd).index1 != 0, "the chain is recorded");
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 2.0};
    m2BodyId crate = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, crate, &sd, &box);
    m2Vec2 left[4] = {{-0.5f, -0.5f}, {0.0f, -0.5f}, {0.0f, 0.5f}, {-0.5f, 0.5f}};
    m2Vec2 right[4] = {{0.0f, -0.5f}, {0.5f, -0.5f}, {0.5f, 0.5f}, {0.0f, 0.5f}};
    m2Polygon halves[2] = {MakePolygon(left, 4, 0.0f), MakePolygon(right, 4, 0.0f)};
    CHECK(ShatterBody(world, crate, halves, 2, NULL, 0) == 2, "the shatter is recorded");
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 0, "the journal stops");

    Meddler meddler = {NULL, m2_nullBodyId, 0, 0, 0, 0};
    def.allocator.context = &meddler;
    m2World* fresh = NewWorld(&def);
    meddler.body = NewBody(fresh, &gd);
    meddler.target = fresh;
    uint64_t misuse = m2World_GetCounters(fresh).misuseCount;
    CHECK(ReplayJournal(fresh, tape, bytes), "the tape replays");
    CHECK(meddler.allocCalls >= 3, "the replay allocated its backup, the chain and the pieces");
    CHECK(meddler.allocRefused == meddler.allocCalls, "every create from inside alloc refused");
    CHECK(meddler.freeCalls >= 3 && meddler.freeRefused == meddler.freeCalls,
          "every destroy from inside free refused, the world's own too");
    CHECK(m2World_GetCounters(fresh).misuseCount ==
              misuse + (uint64_t)(meddler.allocCalls + 2 * meddler.freeCalls),
          "host code calling back counts as misuse, mid-replay too");
    CHECK(m2World_Hash(fresh) == m2World_Hash(world), "and the replay is untouched by it");

    // Destroying the world frees through the same allocator.
    meddler.freeCalls = 0;
    meddler.freeRefused = 0;
    m2DestroyWorld(fresh);
    CHECK(meddler.freeCalls > 1 && meddler.freeRefused == meddler.freeCalls,
          "a destroy's frees cannot change the world, nor destroy it a second time");
    m2DestroyWorld(world);
    free(tape);
}

// Host code a replay runs is the caller's: a task hook that reads a stale
// id while a tape's step replays counts misuse as it would anywhere else.
typedef struct Peeker
{
    m2World* world;
    m2BodyId stale;
    int32_t calls;
} Peeker;

static void* PeekingEnqueue(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                            void* taskContext, void* userContext)
{
    (void)minRange;
    Peeker* peek = (Peeker*)userContext;
    if (peek->world != NULL)
    {
        peek->calls += 1;
        (void)m2Body_GetLinearVelocity(peek->world, peek->stale);
    }
    task(0, itemCount, taskContext);
    return NULL;
}

static void PeekingFinish(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

// An allocator that gives out a set number of blocks; -1 never runs out.
typedef struct Ration
{
    int32_t left;
} Ration;

static void* RationedAlloc(size_t size, size_t alignment, void* context)
{
    (void)alignment;
    Ration* ration = (Ration*)context;
    if (ration->left == 0)
    {
        return NULL;
    }
    ration->left -= ration->left > 0 ? 1 : 0;
    return malloc(size);
}

static void RationedFree(void* memory, size_t size, size_t alignment, void* context)
{
    (void)size;
    (void)alignment;
    (void)context;
    free(memory);
}

static void TestReplayScratchRefusedIsCapacity(void)
{
    // A replay whose backup, chain record's points or link materials, or
    // shatter record's scratch the allocator refuses is out of memory,
    // not a malformed tape.
    Ration ration = {-1};
    m2WorldDef def = m2DefaultWorldDef();
    def.allocator.alloc = RationedAlloc;
    def.allocator.free = RationedFree;
    def.allocator.context = &ration;
    m2World* world = NewWorld(&def);
    int64_t capacity = m2World_GetJournalBaseSize(world) + (1 << 12);
    void* tape = malloc((size_t)capacity);
    CHECK(StartJournal(world, tape, capacity), "the journal starts");
    m2BodyDef gd = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &gd);
    m2Vec2 ledge[4] = {{-4.0f, 0.0f}, {-2.0f, 0.0f}, {2.0f, 0.0f}, {4.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    m2SurfaceMaterial link = m2DefaultSurfaceMaterial();
    cd.materials = &link;
    cd.materialCount = 1;
    CHECK(NewChain(world, ground, &cd).index1 != 0, "the chain is recorded");
    m2BodyDef rd = m2DefaultBodyDef();
    rd.type = m2_dynamicBody;
    rd.position = (m2Pos2){0.0, 3.0};
    m2BodyId rock = NewBody(world, &rd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon block = m2MakeBox(1.0f, 0.5f);
    NewPolygonShape(world, rock, &sd, &block);
    m2Polygon pieces[2] = {m2MakeBox(0.5f, 0.5f), m2MakeBox(0.5f, 0.5f)};
    m2BodyId made[2];
    int32_t madeCount = 0;
    CHECK(m2Body_Shatter(world, rock, pieces, 2, made, 2, &madeCount) == m2_success,
          "the shatter is recorded");
    int64_t bytes = StopJournal(world);

    m2World* fresh = NewWorld(&def);
    uint64_t hash = m2World_Hash(fresh);
    uint64_t misuse = m2World_GetCounters(fresh).misuseCount;
    ration.left = 0; // not even the backup
    CHECK(m2World_ReplayJournal(fresh, tape, bytes) == m2_errorCapacity &&
              m2World_Hash(fresh) == hash,
          "a refused backup is m2_errorCapacity and touches nothing");
    ration.left = 1; // the backup, and nothing after it
    CHECK(m2World_ReplayJournal(fresh, tape, bytes) == m2_errorCapacity,
          "a refused chain scratch is m2_errorCapacity");
    ration.left = 2; // the backup and the chain's points
    CHECK(m2World_ReplayJournal(fresh, tape, bytes) == m2_errorCapacity,
          "a refused chain material scratch is m2_errorCapacity");
    ration.left = 3; // the backup and the chain's points and materials
    CHECK(m2World_ReplayJournal(fresh, tape, bytes) == m2_errorCapacity,
          "a refused shatter scratch is m2_errorCapacity");
    ration.left = -1;
    CHECK(m2World_Hash(fresh) == hash && m2World_GetCounters(fresh).misuseCount == misuse,
          "and the world is as it was, with no misuse counted");
    CHECK(ReplayJournal(fresh, tape, bytes), "with memory, the same tape replays");
    free(tape);
    m2DestroyWorld(fresh);
    m2DestroyWorld(world);
}

static void TestHostCodeMistakesCountMidReplay(void)
{
    Peeker peek = {NULL, {9u, 1u}, 0};
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.enqueueTask = PeekingEnqueue;
    def.finishTask = PeekingFinish;
    def.userTaskContext = &peek;
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    m2Polygon slab = m2MakeBox(4.0f, 0.5f);
    m2ShapeDef sd = m2DefaultShapeDef();
    NewPolygonShape(world, NewBody(world, &gd), &sd, &slab);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 0.99};
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(world, NewBody(world, &bd), &sd, &ball);

    // The ball rests on the slab, so the recorded step hands work to the
    // task hook, and so does its replay.
    int64_t capacity = m2World_GetJournalBaseSize(world) + 1024;
    void* tape = malloc((size_t)capacity);
    CHECK(StartJournal(world, tape, capacity), "the journal starts");
    Step(world, 1.0f / 60.0f, 4);
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 0, "the journal stops");

    m2World* fresh = NewWorld(&def);
    peek.world = fresh;
    uint64_t misuse = m2World_GetCounters(fresh).misuseCount;
    CHECK(ReplayJournal(fresh, tape, bytes), "the tape replays");
    CHECK(peek.calls > 0, "the replayed step ran the task hook");
    CHECK(m2World_GetCounters(fresh).misuseCount == misuse + (uint64_t)peek.calls,
          "each stale read from the hook counts, mid-replay too");
    peek.world = NULL;
    m2DestroyWorld(fresh);
    m2DestroyWorld(world);
    free(tape);
}

// Untrusted bytes are refused with a status and count no misuse: a
// corrupt snapshot, a corrupt tape, and a tape op whose value the setter
// refuses during the replay.
static void TestCorruptInputIsNotMisuse(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    m2BodyId box = NewBody(world, &bd);

    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "a snapshot is taken");
    int64_t capacity = m2World_GetJournalBaseSize(world) + 256;
    uint8_t* tape = malloc((size_t)capacity);
    CHECK(StartJournal(world, tape, capacity), "the journal starts");
    m2Body_SetLinearDamping(world, box, 0.25f);
    int64_t bytes = StopJournal(world);

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    snap[0] ^= 0xFF;
    CHECK(m2World_Restore(world, snap, size) == m2_errorFormat, "a corrupt snapshot refuses");
    CHECK(m2World_Restore(world, snap, 3) == m2_errorFormat, "so does a truncated one");
    // The last record is the body-param op; its channel byte sits four
    // bytes from the end. An unknown channel is refused by the setter the
    // replay calls.
    tape[bytes - 4] = 200;
    CHECK(m2World_ReplayJournal(world, tape, bytes) == m2_errorFormat, "a corrupt tape refuses");
    tape[0] ^= 0xFF;
    CHECK(m2World_ReplayJournal(world, tape, bytes) == m2_errorFormat,
          "and so does one with a broken header");
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "none of it counts as misuse");

    CHECK(m2World_Restore(world, NULL, size) == m2_errorInvalid, "a null buffer refuses");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 1, "and that is misuse");
    free(tape);
    free(snap);
    m2DestroyWorld(world);
}

// A call that returns a status reports a stale id as m2_errorStale and
// counts it; a getter returns the zeroed value and counts it.
static void TestStaleIdsInStatusCalls(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 4;
    def.waterVolumeCapacity = 1;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bd);
    m2BodyId other = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2ShapeId shape = NewCircleShape(world, body, &sd, &ball);
    m2DistanceJointDef jd = m2DefaultDistanceJointDef();
    jd.bodyIdA = body;
    jd.bodyIdB = other;
    m2JointId joint = NewDistanceJoint(world, &jd);
    m2ParticleId particle = EmitParticle(world, (m2Pos2){0.0, 0.0}, (m2Vec2){0.0f, 0.0f}, 0);
    m2WaterVolumeDef vd = m2DefaultWaterVolumeDef();
    vd.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    m2WaterVolumeId volume = NewWaterVolume(world, &vd);

    CHECK(m2DestroyShape(world, shape) == m2_success, "a live shape destroys");
    CHECK(m2DestroyShape(world, shape) == m2_errorStale, "a stale shape is m2_errorStale");
    CHECK(m2DestroyJoint(world, joint) == m2_success, "a live joint destroys");
    CHECK(m2DestroyJoint(world, joint) == m2_errorStale, "a stale joint is m2_errorStale");
    CHECK(m2DestroyParticle(world, particle) == m2_success, "a live particle destroys");
    CHECK(m2DestroyParticle(world, particle) == m2_errorStale, "a stale particle is m2_errorStale");
    CHECK(m2DestroyWaterVolume(world, volume) == m2_success, "a live volume destroys");
    CHECK(m2DestroyWaterVolume(world, volume) == m2_errorStale, "a stale volume is m2_errorStale");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(m2DestroyBody(world, body) == m2_success, "a live body destroys");
    m2ShapeId made = shape;
    CHECK(m2CreateCircleShape(world, body, &sd, &ball, &made) == m2_errorStale,
          "a shape on a stale body is m2_errorStale");
    CHECK(made.index1 == 0, "and leaves the null id");
    jd.bodyIdA = body;
    m2JointId madeJoint = joint;
    CHECK(m2CreateDistanceJoint(world, &jd, &madeJoint) == m2_errorStale,
          "a joint to a stale body is m2_errorStale");
    CHECK(madeJoint.index1 == 0, "and leaves the null id");
    CHECK(m2Body_SetTargetTransform(world, body, (m2Pos2){1.0, 0.0}, (m2Rot){1.0f, 0.0f},
                                    1.0f / 60.0f) == m2_errorStale,
          "a target transform on a stale body is m2_errorStale");
    CHECK(m2Body_GetPosition(world, body).x == 0.0 && m2Body_GetMass(world, body) == 0.0f,
          "a stale getter returns the zeroed value");
    CHECK(!m2Body_IsValid(world, body), "a validity query counts nothing");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 5, "each stale use counts once");
    m2DestroyWorld(world);
}

// A static body never moves: the velocity setters refuse it and count one
// misuse each, while a kinematic body takes them.
static void TestStaticBodiesHaveNoVelocity(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId wall = NewBody(world, &bd);
    bd.type = m2_kinematicBody;
    m2BodyId lift = NewBody(world, &bd);

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Body_SetLinearVelocity(world, wall, (m2Vec2){1.0f, 0.0f});
    m2Body_SetAngularVelocity(world, wall, 1.0f);
    CHECK(m2Body_SetTargetTransform(world, wall, (m2Pos2){1.0, 0.0}, (m2Rot){1.0f, 0.0f},
                                    1.0f / 60.0f) == m2_errorInvalid,
          "a target transform on a static body is refused");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 3,
          "each call on a static body counts");
    CHECK(m2Body_GetLinearVelocity(world, wall).x == 0.0f &&
              m2Body_GetAngularVelocity(world, wall) == 0.0f,
          "and leaves it still");

    m2Body_SetLinearVelocity(world, lift, (m2Vec2){0.0f, 1.0f});
    m2Body_SetAngularVelocity(world, lift, 0.5f);
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 3, "a kinematic body takes them");
    CHECK(m2Body_GetLinearVelocity(world, lift).y == 1.0f, "and moves");

    m2BodyDef moving = m2DefaultBodyDef();
    moving.linearVelocity = (m2Vec2){0.0f, 1.0f};
    m2BodyId made = {7, 7};
    CHECK(m2CreateBody(world, &moving, &made) == m2_errorInvalid && made.index1 == 0,
          "a static def with a linear velocity is refused");
    moving.linearVelocity = (m2Vec2){0.0f, 0.0f};
    moving.angularVelocity = 1.0f;
    CHECK(m2CreateBody(world, &moving, &made) == m2_errorInvalid && made.index1 == 0,
          "and one with an angular velocity");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 5, "each counts one misuse");
    moving.type = m2_kinematicBody;
    CHECK(m2CreateBody(world, &moving, &made) == m2_success, "a kinematic def keeps its velocity");
    m2DestroyWorld(world);
}

// Every call that takes an id counts a stale one, the getters and void
// writers included; only the validity queries stay silent.
static void TestStaleIdsCountInEveryCall(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.waterVolumeCapacity = 1;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    m2BodyId body = NewBody(world, &bd);
    m2BodyId other = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.isSensor = true;
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2ShapeId sensor = NewCircleShape(world, body, &sd, &ball);
    m2DistanceJointDef jd = m2DefaultDistanceJointDef();
    jd.bodyIdA = body;
    jd.bodyIdB = other;
    m2JointId joint = NewDistanceJoint(world, &jd);
    m2Vec2 ledge[4] = {{-4.0f, 0.0f}, {-2.0f, 0.0f}, {2.0f, 0.0f}, {4.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    m2ChainId chain = NewChain(world, other, &cd);
    m2WaterVolumeDef vd = m2DefaultWaterVolumeDef();
    vd.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    m2WaterVolumeId volume = NewWaterVolume(world, &vd);
    CHECK(m2DestroyWaterVolume(world, volume) == m2_success, "the volume goes");
    CHECK(m2DestroyJoint(world, joint) == m2_success, "the joint goes");
    CHECK(m2DestroyChain(world, chain) == m2_success, "the chain goes");
    CHECK(m2DestroyBody(world, body) == m2_success, "the body goes, and its sensor with it");

    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Body_SetAwake(world, body, true);
    m2Body_Enable(world, body, false);
    m2Body_Enable(world, body, true);
    m2Body_SetSleepThreshold(world, body, 0.1f);
    CHECK(!m2Body_IsEnabled(world, body), "a stale body is not enabled");
    CHECK(m2Body_GetSleepThreshold(world, body) == 0.0f, "nor a sleep threshold");
    CHECK(m2Body_GetLinearDamping(world, body) == 0.0f, "nor damped");
    CHECK(m2Body_GetAngularDamping(world, body) == 0.0f, "in either way");
    CHECK(!m2Body_GetMotionLocks(world, body).linearX, "nor locked");
    CHECK(!m2Body_IsSleepEnabled(world, body), "nor sleepy");
    CHECK(m2Shape_GetSensorOverlaps(world, sensor, NULL, 0) == 0, "a stale sensor lists nothing");
    CHECK(m2Shape_GetTangentSpeed(world, sensor) == 0.0f, "a stale shape reads zero");
    CHECK(m2Shape_GetFriction(world, sensor) == 0.0f, "for friction");
    CHECK(m2Shape_GetRestitution(world, sensor) == 0.0f, "and restitution");
    CHECK(m2Shape_GetRollingResistance(world, sensor) == 0.0f, "and rolling resistance");
    CHECK(m2Shape_GetMaterialId(world, sensor) == 0, "and its surface type");
    float margin = 1.0f;
    CHECK(m2Shape_GetOneWay(world, sensor, &margin).y == 0.0f && margin == 0.0f, "and its way");
    CHECK(m2Joint_GetReactionForce(world, joint) == 0.0f, "a stale joint carries no force");
    CHECK(m2Joint_GetReactionTorque(world, joint) == 0.0f, "nor torque");
    CHECK(m2WaterVolume_GetSurface(world, volume) == 0.0, "a stale volume has no surface");
    CHECK(m2WaterVolume_GetUserData(world, volume) == 0, "nor data");
    CHECK(m2Chain_GetShapes(world, chain, NULL, 0) == 0, "a stale chain has no links");
    CHECK(m2Chain_GetFriction(world, chain) == 0.0f, "nor friction");
    CHECK(m2Chain_GetRestitution(world, chain) == 0.0f, "nor restitution");
    m2Vec2 local = m2Body_GetLocalPointVelocity(world, body, (m2Vec2){1.0f, 0.0f});
    m2Vec2 global = m2Body_GetWorldPointVelocity(world, body, (m2Pos2){1.0, 0.0});
    CHECK(local.x == 0.0f && local.y == 0.0f && global.x == 0.0f && global.y == 0.0f,
          "a stale body's points do not move");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 26,
          "each of the 26 calls counts once");
    m2DestroyWorld(world);
}

// The calls TestStaleIdsCountInEveryCall leaves out: every other reader
// answers a stale id with the value its header names, every other writer
// changes nothing, and each counts one misuse.
static bool IsZeroVec(m2Vec2 v)
{
    return v.x == 0.0f && v.y == 0.0f;
}

static bool IsOrigin(m2Pos2 p)
{
    return p.x == 0.0 && p.y == 0.0;
}

static void TestStaleIdsCountInEveryOtherCall(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.waterVolumeCapacity = 1;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    m2BodyId body = NewBody(world, &bd);
    m2BodyId other = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2ShapeId shape = NewCircleShape(world, body, &sd, &ball);
    m2DistanceJointDef jd = m2DefaultDistanceJointDef();
    jd.bodyIdA = body;
    jd.bodyIdB = other;
    m2JointId joint = NewDistanceJoint(world, &jd);
    m2MouseJointDef md = m2DefaultMouseJointDef();
    md.bodyIdA = other;
    md.bodyIdB = body;
    m2JointId mouse = NewMouseJoint(world, &md);
    m2Vec2 ledge[4] = {{-4.0f, 0.0f}, {-2.0f, 0.0f}, {2.0f, 0.0f}, {4.0f, 0.0f}};
    m2ChainDef cd = m2DefaultChainDef();
    cd.points = ledge;
    cd.count = 4;
    m2ChainId chain = NewChain(world, other, &cd);
    m2WaterVolumeDef vd = m2DefaultWaterVolumeDef();
    vd.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    m2WaterVolumeId volume = NewWaterVolume(world, &vd);
    CHECK(m2DestroyWaterVolume(world, volume) == m2_success, "the volume goes");
    CHECK(m2DestroyChain(world, chain) == m2_success, "the chain goes");
    CHECK(m2DestroyBody(world, body) == m2_success, "the body goes, its shape and joints with it");
    uint64_t before = m2World_Hash(world);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;

    CHECK(!m2Body_IsAwake(world, body) && m2Body_GetType(world, body) == m2_staticBody &&
              m2Body_GetDominance(world, body) == 0 && !m2Body_IsBulletEnabled(world, body),
          "a stale body reads asleep, static, without dominance and no bullet");
    m2MassData mass = m2Body_GetMassData(world, body);
    CHECK(mass.mass == 0.0f && IsZeroVec(mass.center) && mass.centralInertia == 0.0f &&
              IsZeroVec(m2Body_GetLocalCenter(world, body)) &&
              IsOrigin(m2Body_GetWorldCenterOfMass(world, body)) &&
              m2Body_GetCentralInertia(world, body) == 0.0f &&
              m2Body_GetGravityScale(world, body) == 0.0f,
          "and has no mass, center, inertia or gravity scale");
    m2WorldAabb box = m2Body_ComputeAabb(world, body);
    CHECK(IsOrigin(box.lowerBound) && IsOrigin(box.upperBound) &&
              m2Body_GetUserData(world, body) == 0,
          "nor a box or data");
    CHECK(IsOrigin(m2Body_GetWorldPoint(world, body, (m2Vec2){1.0f, 2.0f})) &&
              IsZeroVec(m2Body_GetLocalPoint(world, body, (m2Pos2){1.0, 2.0})) &&
              IsZeroVec(m2Body_GetWorldVector(world, body, (m2Vec2){1.0f, 2.0f})) &&
              IsZeroVec(m2Body_GetLocalVector(world, body, (m2Vec2){1.0f, 2.0f})),
          "and maps every point and vector to zero");
    m2Body_EnableBullet(world, body, true);
    m2Body_SetDominance(world, body, 3);
    m2Body_ApplyMassFromShapes(world, body);
    m2Body_SetUserData(world, body, 7u);
    m2Body_ApplyForceAtPoint(world, body, (m2Vec2){1.0f, 0.0f}, (m2Pos2){0.0, 1.0});
    m2Body_ApplyLinearImpulseAtPoint(world, body, (m2Vec2){1.0f, 0.0f}, (m2Pos2){0.0, 1.0});
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 21, "each body call counts once");

    misuse = m2World_GetCounters(world).misuseCount;
    uint64_t category = 1u;
    uint64_t mask = 1u;
    int32_t group = 1;
    m2Shape_GetFilter(world, shape, &category, &mask, &group);
    CHECK(category == 0u && mask == 0u && group == 0, "a stale shape's filter reads zeros");
    CHECK(m2Shape_GetBody(world, shape).index1 == 0 && m2Shape_GetUserData(world, shape) == 0 &&
              IsOrigin(m2Shape_GetClosestPoint(world, shape, (m2Pos2){1.0, 1.0})) &&
              m2Shape_GetParentChain(world, shape).index1 == 0 &&
              !m2Shape_TestPoint(world, shape, (m2Pos2){0.0, 0.0}) &&
              m2Shape_GetType(world, shape) == m2_circleShape && !m2Shape_IsSensor(world, shape) &&
              m2Shape_GetDensity(world, shape) == 0.0f,
          "and it has no body, data, surface, chain, inside, type, sensor or density");
    m2Shape_SetUserData(world, shape, 7u);
    m2Shape_SetFilter(world, shape, 2u, 2u, 0);
    m2Shape_SetCircle(world, shape, &ball);
    m2Capsule pill = {{-0.5f, 0.0f}, {0.5f, 0.0f}, 0.25f};
    m2Shape_SetCapsule(world, shape, &pill);
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    m2Shape_SetPolygon(world, shape, &square);
    m2Segment edge = {{-0.5f, 0.0f}, {0.5f, 0.0f}};
    m2Shape_SetSegment(world, shape, &edge);
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 15, "each shape call counts once");

    misuse = m2World_GetCounters(world).misuseCount;
    CHECK(!m2Joint_IsConnectedCollisionEnabled(world, joint) &&
              m2Joint_GetBodyA(world, joint).index1 == 0 &&
              m2Joint_GetBodyB(world, joint).index1 == 0 &&
              m2Joint_GetType(world, joint) == m2_distanceJoint &&
              m2Joint_GetUserData(world, joint) == 0 &&
              m2Joint_GetLinearSeparation(world, joint) == 0.0f &&
              m2Joint_GetAngularSeparation(world, joint) == 0.0f,
          "a stale joint has no bodies, type, data or separation");
    m2Joint_SetUserData(world, joint, 7u);
    m2Joint_SetBreakLimits(world, joint, 10.0f, 10.0f);
    m2Joint_SetConstraintHertz(world, joint, 30.0f);
    m2DistanceJoint_SetLengthRange(world, joint, 0.5f, 2.0f);
    m2MouseJoint_SetTarget(world, mouse, (m2Pos2){1.0, 1.0});
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 12, "each joint call counts once");

    misuse = m2World_GetCounters(world).misuseCount;
    m2Chain_SetFriction(world, chain, 0.5f);
    m2Chain_SetRestitution(world, chain, 0.5f);
    m2WaterVolume_SetSurface(world, volume, 0.5);
    m2WaterVolume_SetUserData(world, volume, 5u);
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 4,
          "a stale chain or volume counts once per call");
    CHECK(m2World_Hash(world) == before, "and no refused writer changed the world");
    m2DestroyWorld(world);
}

// Every create refuses its own arguments the same way: a null out pointer,
// a null def and a def not made by its default function are invalid, a
// stale body is stale and one body twice in a joint is invalid. Each
// counts one misuse, leaves the out id null and creates nothing.
typedef enum CreateMode
{
    CREATE_OK,
    CREATE_NULL_OUT,
    CREATE_NULL_DEF,
    CREATE_NO_COOKIE,
    CREATE_STALE_BODY,
    CREATE_SAME_BODY,
    CREATE_MODES
} CreateMode;

typedef struct CreateScene
{
    m2BodyId a;
    m2BodyId b;
    m2BodyId stale;
} CreateScene;

typedef m2Result CreateCall(m2World* world, const CreateScene* scene, CreateMode mode,
                            uint32_t* madeOut);

#define M2_TEST_JOINT_CREATE(kind, ...)                                                            \
    static m2Result Create##kind(m2World* world, const CreateScene* scene, CreateMode mode,        \
                                 uint32_t* madeOut)                                                \
    {                                                                                              \
        m2##kind##JointDef def = m2Default##kind##JointDef();                                      \
        def.bodyIdA = scene->a;                                                                    \
        def.bodyIdB = mode == CREATE_STALE_BODY  ? scene->stale                                    \
                      : mode == CREATE_SAME_BODY ? scene->a                                        \
                                                 : scene->b;                                       \
        __VA_ARGS__;                                                                               \
        def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;                      \
        m2JointId id = {7u, 7u};                                                                   \
        m2Result result = m2Create##kind##Joint(world, mode == CREATE_NULL_DEF ? NULL : &def,      \
                                                mode == CREATE_NULL_OUT ? NULL : &id);             \
        *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;                                       \
        return result;                                                                             \
    }

M2_TEST_JOINT_CREATE(Distance, (void)0)
M2_TEST_JOINT_CREATE(Revolute, (void)0)
M2_TEST_JOINT_CREATE(Prismatic, (void)0)
M2_TEST_JOINT_CREATE(Weld, (void)0)
M2_TEST_JOINT_CREATE(Wheel, (void)0)
M2_TEST_JOINT_CREATE(Filter, (void)0)
M2_TEST_JOINT_CREATE(Motor, (void)0)
M2_TEST_JOINT_CREATE(Mouse, def.target = (m2Pos2){1.0, 0.0})
M2_TEST_JOINT_CREATE(Gear, (void)0)
M2_TEST_JOINT_CREATE(Pulley, def.groundAnchorA = (m2Pos2){0.0, 3.0};
                     def.groundAnchorB = (m2Pos2){1.0, 3.0})
M2_TEST_JOINT_CREATE(Ratchet, (void)0)

#define M2_TEST_SHAPE_CREATE(kind, ...)                                                            \
    static m2Result Create##kind##Shape_(m2World* world, const CreateScene* scene,                 \
                                         CreateMode mode, uint32_t* madeOut)                       \
    {                                                                                              \
        m2ShapeDef def = m2DefaultShapeDef();                                                      \
        def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;                      \
        __VA_ARGS__;                                                                               \
        m2ShapeId id = {7u, 7u};                                                                   \
        m2Result result = m2Create##kind##Shape(                                                   \
            world, mode == CREATE_STALE_BODY ? scene->stale : scene->a,                            \
            mode == CREATE_NULL_DEF ? NULL : &def, &shape, mode == CREATE_NULL_OUT ? NULL : &id);  \
        *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;                                       \
        return result;                                                                             \
    }

M2_TEST_SHAPE_CREATE(Circle, m2Circle shape = {{0.0f, 0.0f}, 0.25f})
M2_TEST_SHAPE_CREATE(Capsule, m2Capsule shape = {{-0.25f, 0.0f}, {0.25f, 0.0f}, 0.1f})
M2_TEST_SHAPE_CREATE(Polygon, m2Polygon shape = m2MakeBox(0.25f, 0.25f))
M2_TEST_SHAPE_CREATE(Segment, m2Segment shape = {{-0.25f, 0.0f}, {0.25f, 0.0f}})

static m2Result CreateChain_(m2World* world, const CreateScene* scene, CreateMode mode,
                             uint32_t* madeOut)
{
    static const m2Vec2 points[4] = {{-3.0f, -2.0f}, {-1.0f, -2.0f}, {1.0f, -2.0f}, {3.0f, -2.0f}};
    m2ChainDef def = m2DefaultChainDef();
    def.points = points;
    def.count = 4;
    def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;
    m2ChainId id = {7u, 7u};
    m2Result result =
        m2CreateChain(world, mode == CREATE_STALE_BODY ? scene->stale : scene->a,
                      mode == CREATE_NULL_DEF ? NULL : &def, mode == CREATE_NULL_OUT ? NULL : &id);
    *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;
    return result;
}

static m2Result CreateBody_(m2World* world, const CreateScene* scene, CreateMode mode,
                            uint32_t* madeOut)
{
    (void)scene;
    m2BodyDef def = m2DefaultBodyDef();
    def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;
    m2BodyId id = {7u, 7u};
    m2Result result = m2CreateBody(world, mode == CREATE_NULL_DEF ? NULL : &def,
                                   mode == CREATE_NULL_OUT ? NULL : &id);
    *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;
    return result;
}

static m2Result CreateWaterVolume_(m2World* world, const CreateScene* scene, CreateMode mode,
                                   uint32_t* madeOut)
{
    (void)scene;
    m2WaterVolumeDef def = m2DefaultWaterVolumeDef();
    def.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;
    m2WaterVolumeId id = {7u, 7u};
    m2Result result = m2CreateWaterVolume(world, mode == CREATE_NULL_DEF ? NULL : &def,
                                          mode == CREATE_NULL_OUT ? NULL : &id);
    *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;
    return result;
}

static m2Result CreateParticle_(m2World* world, const CreateScene* scene, CreateMode mode,
                                uint32_t* madeOut)
{
    (void)scene;
    m2ParticleDef def = m2DefaultParticleDef();
    def.internalValue = mode == CREATE_NO_COOKIE ? 0 : def.internalValue;
    m2ParticleId id = {7u, 7u};
    m2Result result = m2CreateParticle(world, mode == CREATE_NULL_DEF ? NULL : &def,
                                       mode == CREATE_NULL_OUT ? NULL : &id);
    *madeOut = mode == CREATE_NULL_OUT ? 0u : id.index1;
    return result;
}

static void TestCreatesRefuseTheirArguments(void)
{
    // takesBodies: 0 none, 1 one body, 2 a joint's two.
    static const struct
    {
        const char* name;
        CreateCall* create;
        int32_t takesBodies;
    } kCreates[] = {
        {"body", CreateBody_, 0},
        {"circle", CreateCircleShape_, 1},
        {"capsule", CreateCapsuleShape_, 1},
        {"polygon", CreatePolygonShape_, 1},
        {"segment", CreateSegmentShape_, 1},
        {"chain", CreateChain_, 1},
        {"distance", CreateDistance, 2},
        {"revolute", CreateRevolute, 2},
        {"prismatic", CreatePrismatic, 2},
        {"weld", CreateWeld, 2},
        {"wheel", CreateWheel, 2},
        {"filter", CreateFilter, 2},
        {"motor", CreateMotor, 2},
        {"mouse", CreateMouse, 2},
        {"gear", CreateGear, 2},
        {"pulley", CreatePulley, 2},
        {"ratchet", CreateRatchet, 2},
        {"water volume", CreateWaterVolume_, 0},
        {"particle", CreateParticle_, 0},
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 16;
    def.jointCapacity = 4;
    def.particleCapacity = 4;
    def.waterVolumeCapacity = 2;
    for (size_t i = 0; i < sizeof(kCreates) / sizeof(kCreates[0]); ++i)
    {
        for (int32_t mode = CREATE_OK; mode < CREATE_MODES; ++mode)
        {
            if ((mode == CREATE_STALE_BODY && kCreates[i].takesBodies == 0) ||
                (mode == CREATE_SAME_BODY && kCreates[i].takesBodies < 2))
            {
                continue;
            }
            m2World* world = NewWorld(&def);
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            CreateScene scene;
            scene.a = NewBody(world, &bd);
            bd.position = (m2Pos2){1.0, 0.0};
            scene.b = NewBody(world, &bd);
            scene.stale = NewBody(world, &bd);
            DestroyBody(world, scene.stale);
            uint64_t misuse = m2World_GetCounters(world).misuseCount;
            uint64_t hash = m2World_Hash(world);
            uint32_t made = 0u;
            m2Result result = kCreates[i].create(world, &scene, (CreateMode)mode, &made);
            uint64_t counted = m2World_GetCounters(world).misuseCount - misuse;
            if (mode == CREATE_OK)
            {
                CHECK(result == m2_success && made != 0u && counted == 0u, kCreates[i].name);
                m2DestroyWorld(world);
                continue;
            }
            m2Result want = mode == CREATE_STALE_BODY ? m2_errorStale : m2_errorInvalid;
            CHECK(result == want, kCreates[i].name);
            CHECK(made == 0u && counted == 1u && m2World_Hash(world) == hash,
                  "a refused create counts once, gives the null id and changes nothing");
            m2DestroyWorld(world);
        }
    }
}

// Each joint type measures its own separation: B moves by (0.3, 0.4) and
// turns by 0.2 radians from where the joint was made, before any step.
// Point joints read the 0.5 anchor gap, sliders the gap off their axis, a
// distance joint its length error, a mouse the gap to its target; welds,
// motors and prismatic joints read the turn, and a filter holds nothing.
static m2JointId SeparationJoint(m2World* world, m2BodyId a, m2BodyId b, m2JointType type)
{
    const m2Vec2 anchorA = {1.0f, 0.0f};
    switch (type)
    {
    case m2_distanceJoint:
    {
        m2DistanceJointDef def = m2DefaultDistanceJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.length = 1.0f;
        return NewDistanceJoint(world, &def);
    }
    case m2_revoluteJoint:
    {
        m2RevoluteJointDef def = m2DefaultRevoluteJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.localAnchorA = anchorA;
        return NewRevoluteJoint(world, &def);
    }
    case m2_prismaticJoint:
    {
        m2PrismaticJointDef def = m2DefaultPrismaticJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.localAnchorA = anchorA;
        return NewPrismaticJoint(world, &def);
    }
    case m2_weldJoint:
    {
        m2WeldJointDef def = m2DefaultWeldJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.localAnchorA = anchorA;
        return NewWeldJoint(world, &def);
    }
    case m2_wheelJoint:
    {
        m2WheelJointDef def = m2DefaultWheelJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.localAnchorA = anchorA;
        return NewWheelJoint(world, &def);
    }
    case m2_motorJoint:
    {
        m2MotorJointDef def = m2DefaultMotorJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.linearOffset = anchorA;
        return NewMotorJoint(world, &def);
    }
    case m2_mouseJoint:
    {
        m2MouseJointDef def = m2DefaultMouseJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.target = (m2Pos2){1.0, 0.0};
        return NewMouseJoint(world, &def);
    }
    default:
    {
        m2FilterJointDef def = m2DefaultFilterJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        return NewFilterJoint(world, &def);
    }
    }
}

static void TestSeparationOfEveryJoint(void)
{
    static const struct
    {
        m2JointType type;
        float linear;
        float angular;
    } kCases[] = {
        {m2_distanceJoint, 0.36015260f, 0.0f}, // |(1.3, 0.4)| - 1
        {m2_revoluteJoint, 0.5f, 0.0f},
        {m2_prismaticJoint, 0.4f, 0.2f}, // off the x axis
        {m2_weldJoint, 0.5f, 0.2f},
        {m2_wheelJoint, 0.3f, 0.0f}, // off the y axis
        {m2_motorJoint, 0.5f, 0.2f},
        {m2_mouseJoint, 0.5f, 0.0f},
        {m2_filterJoint, 0.0f, 0.0f},
    };
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.jointCapacity = 2;
    for (size_t i = 0; i < sizeof(kCases) / sizeof(kCases[0]); ++i)
    {
        m2World* world = NewWorld(&def);
        m2BodyDef groundDef = m2DefaultBodyDef();
        m2BodyId ground = NewBody(world, &groundDef);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){1.0, 0.0};
        m2BodyId body = NewBody(world, &bd);
        m2Circle ball = {{0.0f, 0.0f}, 0.25f};
        m2ShapeDef sd = m2DefaultShapeDef();
        NewCircleShape(world, body, &sd, &ball);
        m2JointId joint = SeparationJoint(world, ground, body, kCases[i].type);
        m2Body_SetTransform(world, body, (m2Pos2){1.3, 0.4}, m2MakeRot(0.2f));
        float linear = m2Joint_GetLinearSeparation(world, joint);
        float angular = m2Joint_GetAngularSeparation(world, joint);
        CHECK(fabsf(linear - kCases[i].linear) < 1.0e-5f, "the joint reads its linear separation");
        CHECK(fabsf(angular - kCases[i].angular) < 1.0e-5f,
              "and its angular separation where it holds an angle");
        m2DestroyWorld(world);
    }
}

static void TestEveryRefusalHasAReason(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2BodyId a = NewBody(world, &bd);
    m2BodyId b = NewBody(world, &bd);
    CHECK(m2Body_IsValid(world, a) && m2Body_IsValid(world, b), "two bodies fit");

    m2BodyId third = m2_nullBodyId;
    CHECK(m2CreateBody(world, &bd, &third) == m2_errorCapacity,
          "a third body is refused because the pool is full");
    CHECK(third.index1 == 0, "and the out id is the null id");

    uint64_t misuseBefore = m2World_GetCounters(world).misuseCount;
    DestroyBody(world, b);
    CHECK(!m2Body_IsValid(world, b), "a validity query on a stale id is not misuse");
    CHECK(m2World_GetCounters(world).misuseCount == misuseBefore, "so it is not counted");
    CHECK(m2DestroyBody(world, b) == m2_errorStale, "destroying a stale id is refused as stale");
    m2Body_SetLinearVelocity(world, b, (m2Vec2){1.0f, 0.0f});
    CHECK(m2World_GetCounters(world).misuseCount == misuseBefore + 2, "and both refusals count");

    m2BodyDef badDef = m2DefaultBodyDef();
    badDef.internalValue = 0;
    CHECK(m2CreateBody(world, &badDef, &third) == m2_errorInvalid,
          "an uninitialized def is refused as invalid");

    // Bad step arguments and stale joint reads refuse in every build;
    // they are caller input, not internal invariants.
    misuseBefore = m2World_GetCounters(world).misuseCount;
    uint64_t stepsBefore = m2World_GetStepCount(world);
    CHECK(m2World_Step(world, 0.0f, 4) == m2_errorInvalid &&
              m2World_Step(world, -1.0f / 60.0f, 4) == m2_errorInvalid &&
              m2World_Step(world, NAN, 4) == m2_errorInvalid &&
              m2World_Step(world, 1.0f / 60.0f, 0) == m2_errorInvalid,
          "a dt of 0 or below, a NaN dt and zero substeps are invalid");
    CHECK(m2World_Step(world, INFINITY, 4) == m2_errorLimit, "an infinite dt is past the bound");
    CHECK(m2World_GetStepCount(world) == stepsBefore, "and none of them steps");
    CHECK(m2World_Step(NULL, 1.0f / 60.0f, 4) == m2_errorInvalid, "a null world is invalid");
    // A writer with a valid output argument still refuses a null world and
    // zeroes what it would have written.
    m2Polygon piece = m2MakeBox(0.5f, 0.5f);
    int32_t pieceCount = 7;
    CHECK(m2Body_Shatter(NULL, a, &piece, 1, NULL, 0, &pieceCount) == m2_errorInvalid &&
              pieceCount == 0,
          "a shatter in a null world is invalid and makes no body");
    int64_t tapeBytes = 7;
    CHECK(m2World_StopJournal(NULL, &tapeBytes) == m2_errorInvalid && tapeBytes == 0,
          "stopping a null world's journal is invalid and gives no tape");
    m2JointId staleJoint = {1, 1};
    CHECK(m2DistanceJoint_GetLength(world, staleJoint) == 0.0f, "a stale joint read returns zero");
    CHECK(m2World_GetCounters(world).misuseCount == misuseBefore + 6,
          "and each refusal with a world counts once");
    m2DestroyWorld(world);
}

// Subsystem hashes: twins agree part by part, and a nudge to one
// subsystem splits exactly that part.
static void TestHashParts(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.jointCapacity = 4;
    def.particleCapacity = 32;
    m2World* a = NewWorld(&def);
    m2World* b = NewWorld(&def);
    for (int32_t w = 0; w < 2; ++w)
    {
        m2World* world = w == 0 ? a : b;
        m2BodyDef fd = m2DefaultBodyDef();
        fd.position = (m2Pos2){0.0, -0.5};
        m2ShapeDef fs = m2DefaultShapeDef();
        m2Polygon slab = m2MakeBox(5.0f, 0.5f);
        NewPolygonShape(world, NewBody(world, &fd), &fs, &slab);
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){0.0, 1.0};
        m2BodyId box = NewBody(world, &bd);
        m2ShapeDef sd = m2DefaultShapeDef();
        m2Polygon crate = m2MakeBox(0.4f, 0.4f);
        NewPolygonShape(world, box, &sd, &crate);
        EmitParticle(world, (m2Pos2){50.0, 1.0}, (m2Vec2){0.0f, 0.0f}, 0);
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
    }
    m2WorldHashParts pa = m2World_GetHashParts(a);
    m2WorldHashParts pb = m2World_GetHashParts(b);
    CHECK(pa.world == pb.world && pa.bodies == pb.bodies && pa.contacts == pb.contacts &&
              pa.joints == pb.joints && pa.particles == pb.particles,
          "twin worlds agree part by part");

    // Nudge one subsystem in one twin: only its part splits (before
    // any step folds the change into the rest).
    m2BodyId bodies[4];
    m2World_GetBodies(b, bodies, 4);
    m2Body_SetLinearVelocity(b, bodies[1], (m2Vec2){0.5f, 0.0f});
    pb = m2World_GetHashParts(b);
    CHECK(pa.bodies != pb.bodies, "a body nudge splits the bodies part");
    CHECK(pa.contacts == pb.contacts, "the contacts part holds");
    CHECK(pa.particles == pb.particles, "the particles part holds");
    CHECK(pa.world == pb.world, "the world part holds");

    m2ParticleId drops[4];
    m2World_GetParticles(a, drops, 4);
    m2Particle_SetVelocity(a, drops[0], (m2Vec2){0.0f, 1.0f});
    m2WorldHashParts pa2 = m2World_GetHashParts(a);
    CHECK(pa2.particles != pa.particles, "a particle nudge splits the particles part");
    CHECK(pa2.bodies == pa.bodies, "the bodies part holds against a particle nudge");

    // The read-only law: a parts storm moves nothing.
    uint64_t before = m2World_Hash(b);
    for (int32_t i = 0; i < 50; ++i)
    {
        m2World_GetHashParts(b);
    }
    CHECK(m2World_Hash(b) == before, "the parts storm leaves the world untouched");
    m2DestroyWorld(a);
    m2DestroyWorld(b);
}

// The destruction road: a spinning crate shatters into four
// triangles that carry its rigid velocity field, the wreck rolls
// back out of existence, and the whole thing replays from tape.
// Particle-free water: a light box floats, a dense box sinks, a
// flow current carries a drifter, the waterline moves at runtime,
// and the whole thing rolls back and replays from tape.
// Archimedes at equilibrium: a body of half the water's density floats
// with half its area under the surface. A symmetric shape then sits
// with its center on the waterline, whatever the shape: a circle, a
// capsule and a rounded box (whose rounded corners count at their true
// area).
static void TestFloatingDraft(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.waterVolumeCapacity = 2;
    m2World* world = NewWorld(&def);
    m2WaterVolumeDef fd = m2DefaultWaterVolumeDef();
    fd.bounds = (m2WorldAabb){{-20.0, -20.0}, {20.0, 20.0}};
    fd.surface = 0.0;
    fd.density = 2.0f;
    fd.linearDrag = 3.0f;
    fd.angularDrag = 3.0f;
    NewWaterVolume(world, &fd);

    m2ShapeDef sd = m2DefaultShapeDef();
    sd.density = 1.0f;
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.motionLocks.angularZ = true;
    bd.position = (m2Pos2){-4.0, 0.3};
    m2BodyId ball = NewBody(world, &bd);
    m2Circle circle = {{0.0f, 0.0f}, 0.4f};
    NewCircleShape(world, ball, &sd, &circle);
    bd.position = (m2Pos2){0.0, 0.3};
    m2BodyId log = NewBody(world, &bd);
    m2Capsule capsule = {{-0.6f, 0.0f}, {0.6f, 0.0f}, 0.25f};
    NewCapsuleShape(world, log, &sd, &capsule);
    bd.position = (m2Pos2){4.0, 0.3};
    m2BodyId crate = NewBody(world, &bd);
    m2Vec2 core[4] = {{-0.25f, -0.15f}, {0.25f, -0.15f}, {0.25f, 0.15f}, {-0.25f, 0.15f}};
    m2Polygon rounded = MakePolygon(core, 4, 0.15f);
    NewPolygonShape(world, crate, &sd, &rounded);

    for (int32_t i = 0; i < 900; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(fabs(m2Body_GetPosition(world, ball).y) < 0.005,
          "a half-density circle floats half under");
    CHECK(fabs(m2Body_GetPosition(world, log).y) < 0.005,
          "a half-density capsule floats half under");
    CHECK(fabs(m2Body_GetPosition(world, crate).y) < 0.005,
          "a half-density rounded box floats half under, corners at their true area");
    m2DestroyWorld(world);
}

// A rounded regular octagon turns an eighth of a turn at each corner,
// little enough that the water fans each corner in two steps. Fully
// under still water, its lift is the water's density times the fan's
// area, so at half the water's density it gains g dt upward in one step
// when the fan keeps the corners' true area; 1e-4 square meters lost at
// each corner costs about 4e-4 m/s. At the surface it floats with its
// center on the waterline, as the rounded box above does.
static void TestFloatingRoundedOctagon(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.waterVolumeCapacity = 2;
    m2World* world = NewWorld(&def);
    m2WaterVolumeDef fd = m2DefaultWaterVolumeDef();
    fd.bounds = (m2WorldAabb){{-20.0, -20.0}, {20.0, 20.0}};
    fd.surface = 0.0;
    fd.density = 2.0f;
    fd.linearDrag = 3.0f;
    fd.angularDrag = 3.0f;
    NewWaterVolume(world, &fd);
    m2WaterVolumeDef still = fd;
    still.bounds = (m2WorldAabb){{30.0, -20.0}, {50.0, 20.0}};
    still.linearDrag = 0.0f;
    still.angularDrag = 0.0f;
    NewWaterVolume(world, &still);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.density = 1.0f;
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.motionLocks.angularZ = true;
    bd.position = (m2Pos2){0.0, 0.3};
    m2BodyId buoy = NewBody(world, &bd);
    bd.position = (m2Pos2){40.0, -5.0};
    m2BodyId diver = NewBody(world, &bd);
    m2Vec2 core[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        double angle = ((double)i + 0.5) * 3.14159265358979 / 4.0;
        core[i] = (m2Vec2){(float)(0.4 * cos(angle)), (float)(0.4 * sin(angle))};
    }
    m2Polygon octagon = MakePolygon(core, 8, 0.1f);
    NewPolygonShape(world, buoy, &sd, &octagon);
    NewPolygonShape(world, diver, &sd, &octagon);
    Step(world, 1.0f / 60.0f, 4);
    double rise = -(double)m2World_GetGravity(world).y / 60.0;
    CHECK(fabs((double)m2Body_GetLinearVelocity(world, diver).y - rise) < 1.0e-5,
          "under water, a half-density rounded octagon gains g dt: its corners keep their area");
    for (int32_t i = 1; i < 900; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    double y = m2Body_GetPosition(world, buoy).y;
    CHECK(fabs(y) < 0.005, "a half-density rounded octagon floats half under");
    m2DestroyWorld(world);
}

// Where a half-density box and rounded box come to rest in water whose
// surface is at y = 0, placed x meters from the world origin.
static void RestingDepths(double x, double* boxY, double* roundedY)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.waterVolumeCapacity = 1;
    m2World* world = NewWorld(&def);
    m2WaterVolumeDef fd = m2DefaultWaterVolumeDef();
    fd.bounds = (m2WorldAabb){{x - 20.0, -20.0}, {x + 20.0, 20.0}};
    fd.surface = 0.0;
    fd.density = 2.0f;
    fd.linearDrag = 3.0f;
    fd.angularDrag = 3.0f;
    NewWaterVolume(world, &fd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.density = 1.0f;
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.motionLocks.angularZ = true;
    bd.position = (m2Pos2){x - 2.0, 0.2};
    m2BodyId box = NewBody(world, &bd);
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, box, &sd, &square);
    bd.position = (m2Pos2){x + 2.0, 0.2};
    m2BodyId crate = NewBody(world, &bd);
    m2Vec2 core[4] = {{-0.25f, -0.15f}, {0.25f, -0.15f}, {0.25f, 0.15f}, {-0.25f, 0.15f}};
    m2Polygon rounded = MakePolygon(core, 4, 0.15f);
    NewPolygonShape(world, crate, &sd, &rounded);
    for (int32_t i = 0; i < 900; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    *boxY = m2Body_GetPosition(world, box).y;
    *roundedY = m2Body_GetPosition(world, crate).y;
    m2DestroyWorld(world);
}

// World positions are 64-bit and unbounded, so water lifts a body the
// same wherever it floats: 10, 100 and 10,000 km from the world origin,
// a box and a rounded box rest within a nanometer of the depth they rest
// at beside it.
static void TestFloatingFarOut(void)
{
    double boxHere = 0.0;
    double roundedHere = 0.0;
    RestingDepths(0.0, &boxHere, &roundedHere);
    CHECK(fabs(boxHere) < 0.01 && fabs(roundedHere) < 0.01,
          "beside the origin, both float about half under");
    const double distances[3] = {1.0e4, 1.0e5, 1.0e7};
    for (int32_t i = 0; i < 3; ++i)
    {
        double boxThere = 0.0;
        double roundedThere = 0.0;
        RestingDepths(distances[i], &boxThere, &roundedThere);
        CHECK(fabs(boxThere - boxHere) < 1.0e-9,
              "far out, the box rests where it does beside the origin");
        CHECK(fabs(roundedThere - roundedHere) < 1.0e-9,
              "far out, the rounded box rests where it does beside the origin");
    }
}

static void TestWaterVolume(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.jointCapacity = 4;
    def.waterVolumeCapacity = 4;
    m2World* world = NewWorld(&def);
    m2WaterVolumeDef fd = m2DefaultWaterVolumeDef();
    fd.bounds = (m2WorldAabb){{-10.0, -10.0}, {10.0, 10.0}};
    fd.surface = 0.0;
    fd.density = 2.0f;
    fd.linearDrag = 2.0f;
    fd.userData = 42;
    m2WaterVolumeId vol = NewWaterVolume(world, &fd);
    CHECK(m2WaterVolume_IsValid(world, vol), "the volume is live");
    CHECK(m2WaterVolume_GetSurface(world, vol) == 0.0, "the surface reads back");
    CHECK(m2WaterVolume_GetUserData(world, vol) == 42, "userData reads back");
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2WaterVolume_SetUserData(world, vol, UINT64_MAX);
    CHECK(m2WaterVolume_GetUserData(world, vol) == UINT64_MAX &&
              m2World_GetCounters(world).misuseCount == misuse,
          "and changes to any value");

    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2BodyDef ld = m2DefaultBodyDef();
    ld.type = m2_dynamicBody;
    ld.position = (m2Pos2){-2.0, -3.0};
    m2BodyId light = NewBody(world, &ld);
    m2ShapeDef ls = m2DefaultShapeDef();
    ls.density = 0.5f;
    NewPolygonShape(world, light, &ls, &box);
    m2BodyDef hd = m2DefaultBodyDef();
    hd.type = m2_dynamicBody;
    hd.position = (m2Pos2){2.0, -1.0};
    m2BodyId heavy = NewBody(world, &hd);
    m2ShapeDef hs = m2DefaultShapeDef();
    hs.density = 5.0f;
    NewPolygonShape(world, heavy, &hs, &box);

    int64_t size = m2World_GetSnapshotSize(world);
    void* snap = malloc((size_t)size);
    Snapshot(world, snap, size);

    for (int32_t i = 0; i < 400; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, light).y > -0.6 && m2Body_GetPosition(world, light).y < 0.6,
          "the light box floats at the waterline");
    CHECK(m2Body_GetPosition(world, heavy).y < -3.0, "the dense box sinks past the light one");

    // Rollback: the boxes return to their launch and re-float exactly.
    uint64_t future = m2World_Hash(world);
    CHECK(Restore(world, snap, size), "the pre-float snapshot restores");
    for (int32_t i = 0; i < 400; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Hash(world) == future, "buoyancy replays bit for bit after rollback");

    // Runtime waterline: drain it below the boxes and they fall.
    m2WaterVolume_SetSurface(world, vol, -20.0);
    CHECK(m2WaterVolume_GetSurface(world, vol) == -20.0, "the drained surface reads back");
    double lightBefore = m2Body_GetPosition(world, light).y;
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, light).y < lightBefore - 0.5, "a drained tank drops its cargo");
    free(snap);
    m2DestroyWorld(world);

    // Tape: record a volume plus a float, replay onto identical bits.
    m2World* rec = NewWorld(&def);
    int32_t cap = 1 << 20;
    void* tape = malloc((size_t)cap);
    StartJournal(rec, tape, cap);
    m2WaterVolumeDef rfd = m2DefaultWaterVolumeDef();
    rfd.bounds = (m2WorldAabb){{-10.0, -10.0}, {10.0, 10.0}};
    rfd.surface = 0.0;
    m2WaterVolumeId rv = NewWaterVolume(rec, &rfd);
    m2BodyDef rb = m2DefaultBodyDef();
    rb.type = m2_dynamicBody;
    rb.position = (m2Pos2){0.0, -2.0};
    m2BodyId rbody = NewBody(rec, &rb);
    m2ShapeDef rs = m2DefaultShapeDef();
    rs.density = 0.5f;
    NewPolygonShape(rec, rbody, &rs, &box);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(rec, 1.0f / 60.0f, 4);
    }
    m2WaterVolume_SetSurface(rec, rv, 1.0);
    m2WaterVolume_SetUserData(rec, rv, 0xFEEDu);
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(rec, 1.0f / 60.0f, 4);
    }
    int64_t used = StopJournal(rec);
    uint64_t recorded = m2World_Hash(rec);
    m2World* fresh = NewWorld(&def);
    CHECK(ReplayJournal(fresh, tape, used), "the buoyancy tape replays");
    CHECK(m2World_Hash(fresh) == recorded, "the recorded float replays bit for bit");
    CHECK(m2WaterVolume_GetUserData(fresh, rv) == 0xFEEDu, "and so does the volume's game data");
    m2DestroyWorld(fresh);
    m2DestroyWorld(rec);
    free(tape);
}

static void TestShatterBody(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.jointCapacity = 4;
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){10.0, 5.0};
    bd.linearVelocity = (m2Vec2){2.0f, 1.0f};
    bd.angularVelocity = 3.0f;
    m2BodyId crate = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.9f;
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, crate, &sd, &box);

    int64_t size = m2World_GetSnapshotSize(world);
    void* snap = malloc((size_t)size);
    Snapshot(world, snap, size);

    // Four triangles fanned around the center.
    m2Vec2 c[4] = {{-0.5f, -0.5f}, {0.5f, -0.5f}, {0.5f, 0.5f}, {-0.5f, 0.5f}};
    m2Polygon shards[4];
    for (int32_t i = 0; i < 4; ++i)
    {
        m2Vec2 tri[3] = {{0.0f, 0.0f}, c[i], c[(i + 1) % 4]};
        shards[i] = MakePolygon(tri, 3, 0.0f);
        CHECK(shards[i].count == 3, "each shard validates");
    }
    m2BodyId out[4];
    int32_t made = 0;
    CHECK(m2Body_Shatter(world, crate, shards, 4, out, 4, &made) == m2_success,
          "the crate shatters");
    CHECK(made == 4, "into four");
    CHECK(!m2Body_IsValid(world, crate), "the parent is gone");
    float mass = 0.0f;
    for (int32_t i = 0; i < 4; ++i)
    {
        CHECK(m2Body_IsValid(world, out[i]), "every shard lives");
        CHECK(m2Body_GetAngularVelocity(world, out[i]) == 3.0f, "shards inherit the spin");
        mass += m2Body_GetMass(world, out[i]);
        m2ShapeId shardShapes[2];
        CHECK(m2Body_GetShapes(world, out[i], shardShapes, 2) == 1, "one shape per shard");
        CHECK(m2Shape_GetFriction(world, shardShapes[0]) == 0.9f,
              "shards wear the parent's material");
        // The rigid field: v_piece = v + w x r about the parent COM.
        m2Pos2 com = m2Body_GetWorldCenterOfMass(world, out[i]);
        float rx = (float)(com.x - 10.0);
        float ry = (float)(com.y - 5.0);
        m2Vec2 v = m2Body_GetLinearVelocity(world, out[i]);
        CHECK(v.x > 2.0f - 3.0f * ry - 0.001f && v.x < 2.0f - 3.0f * ry + 0.001f,
              "the shard rides the field in x");
        CHECK(v.y > 1.0f + 3.0f * rx - 0.001f && v.y < 1.0f + 3.0f * rx + 0.001f,
              "the shard rides the field in y");
    }
    CHECK(mass > 0.99f && mass < 1.01f, "the shards keep the parent's mass");

    // Step the wreck, then roll it back out of existence.
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(Restore(world, snap, size), "the pre-wreck snapshot restores");
    CHECK(m2Body_IsValid(world, crate), "the crate is whole again");
    CHECK(!m2Body_IsValid(world, out[0]), "the shards never happened");

    // The tape: record a shatter, replay it onto the same bits.
    int32_t cap = 1 << 20;
    void* tape = malloc((size_t)cap);
    CHECK(StartJournal(world, tape, cap), "the tape starts");
    made = ShatterBody(world, crate, shards, 4, NULL, 0);
    CHECK(made == 4, "the recorded shatter lands");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    int64_t used = StopJournal(world);
    uint64_t recorded = m2World_Hash(world);
    m2World* fresh = NewWorld(&def);
    CHECK(ReplayJournal(fresh, tape, used), "the shatter tape replays");
    CHECK(m2World_Hash(fresh) == recorded, "the wreck replays bit for bit");
    m2DestroyWorld(fresh);
    free(tape);
    free(snap);

    // All or nothing: a world too full to seat the pieces refuses
    // without touching anything.
    m2WorldDef tight = m2DefaultWorldDef();
    tight.bodyCapacity = 2;
    tight.shapeCapacity = 4;
    tight.jointCapacity = 4;
    m2World* small = NewWorld(&tight);
    m2BodyDef sb = m2DefaultBodyDef();
    sb.type = m2_dynamicBody;
    sb.position = (m2Pos2){0.0, 1.0};
    m2BodyId lone = NewBody(small, &sb);
    m2ShapeDef ss = m2DefaultShapeDef();
    NewPolygonShape(small, lone, &ss, &box);
    uint64_t before = m2World_Hash(small);
    uint64_t misuseBefore = m2World_GetCounters(small).misuseCount;
    m2BodyId kept[2] = {lone, lone};
    int32_t count = 7;
    CHECK(m2Body_Shatter(small, lone, shards, 4, kept, 2, &count) == m2_errorCapacity,
          "a full world refuses with m2_errorCapacity");
    CHECK(count == 0 && kept[0].index1 == 0 && kept[1].index1 == 0, "and clears the outputs");
    CHECK(m2World_GetCounters(small).misuseCount == misuseBefore, "a full pool is not misuse");
    m2Polygon bent = shards[0];
    bent.count = M2_MAX_POLYGON_VERTICES + 1;
    CHECK(m2Body_Shatter(small, lone, &bent, 1, NULL, 0, &count) == m2_errorLimit,
          "a piece past M2_MAX_POLYGON_VERTICES refuses with m2_errorLimit");
    CHECK(m2World_GetCounters(small).misuseCount == misuseBefore + 1, "as misuse");
    bent = shards[0];
    bent.vertices[1] = bent.vertices[0];
    CHECK(m2Body_Shatter(small, lone, &bent, 1, NULL, 0, &count) == m2_errorInvalid,
          "a degenerate piece refuses with m2_errorInvalid");
    misuseBefore += 1;
    CHECK(m2World_GetCounters(small).misuseCount == misuseBefore + 1, "as misuse");
    CHECK(m2World_Hash(small) == before, "a refusal moves no bits");
    m2BodyDef fixed = m2DefaultBodyDef();
    m2BodyId wall = NewBody(small, &fixed);
    CHECK(m2Body_Shatter(small, wall, shards, 1, NULL, 0, &count) == m2_errorInvalid,
          "a static body does not shatter");
    DestroyBody(small, wall);
    before = m2World_Hash(small); // the wall moved the body pool on
    CHECK(m2Body_Shatter(small, wall, shards, 1, NULL, 0, &count) == m2_errorStale,
          "a stale body is m2_errorStale");
    kept[0] = lone;
    kept[1] = lone;
    CHECK(m2Body_Shatter(small, lone, shards, 1, kept, 2, NULL) == m2_errorInvalid &&
              kept[0].index1 == 0 && kept[1].index1 == 0,
          "a missing count is m2_errorInvalid, and still clears the bodies");
    count = 7;
    CHECK(m2Body_Shatter(small, lone, shards, 1, NULL, -1, &count) == m2_errorInvalid && count == 0,
          "a negative capacity is refused and clears the count");
    count = 7;
    CHECK(m2Body_Shatter(small, lone, shards, 1, NULL, 2, &count) == m2_errorInvalid && count == 0,
          "a null bodiesOut with room is refused and clears the count");
    CHECK(m2World_GetCounters(small).misuseCount == misuseBefore + 6, "each a misuse");
    CHECK(m2Body_IsValid(small, lone), "the refused parent is untouched");
    CHECK(m2World_Hash(small) == before, "nor do the later refusals");
    m2DestroyWorld(small);
    m2DestroyWorld(world);
}

static void TestDominance(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -0.5};
    m2BodyId floor = NewBody(world, &gd);
    m2ShapeDef fs = m2DefaultShapeDef();
    fs.friction = 0.2f;
    m2Polygon slab = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, floor, &fs, &slab);

    // A heavy runaway crate slams into a plain twin and into a
    // dominant twin; only the plain one gets shoved.
    m2BodyId targets[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        double x = (double)i * 12.0;
        m2BodyDef td = m2DefaultBodyDef();
        td.type = m2_dynamicBody;
        td.position = (m2Pos2){x, 0.45};
        if (i == 1)
        {
            td.dominance = 5;
        }
        targets[i] = NewBody(world, &td);
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.friction = 0.2f;
        m2Polygon unit = m2MakeBox(0.4f, 0.4f);
        NewPolygonShape(world, targets[i], &sd, &unit);

        m2BodyDef rd = m2DefaultBodyDef();
        rd.type = m2_dynamicBody;
        rd.position = (m2Pos2){x - 3.0, 0.45};
        rd.linearVelocity = (m2Vec2){8.0f, 0.0f};
        m2BodyId ram = NewBody(world, &rd);
        m2ShapeDef rs = m2DefaultShapeDef();
        rs.density = 4.0f;
        rs.friction = 0.2f;
        m2Polygon heavy = m2MakeBox(0.5f, 0.4f);
        NewPolygonShape(world, ram, &rs, &heavy);
    }
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    double plainMoved = m2Body_GetPosition(world, targets[0]).x - 0.0;
    double bossMoved = m2Body_GetPosition(world, targets[1]).x - 12.0;
    CHECK(plainMoved > 0.5, "the plain crate gets shoved");
    CHECK(bossMoved < 0.05 && bossMoved > -0.05, "the dominant crate does not budge");
    CHECK(m2Body_GetDominance(world, targets[1]) == 5, "dominance reads back");

    // The dominant crate still falls (gravity is not a contact) and
    // still rests on the floor (statics outrank it).
    m2Body_SetTransform(world, targets[1], (m2Pos2){12.0, 3.0}, (m2Rot){1.0f, 0.0f});
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, targets[1]).y < 0.6, "the boss still lands on the floor");

    // Runtime demotion: drop the crown and the crate shoves again.
    m2Body_SetDominance(world, targets[1], 0);
    m2BodyDef rd2 = m2DefaultBodyDef();
    rd2.type = m2_dynamicBody;
    rd2.position = (m2Pos2){9.0, 0.45};
    rd2.linearVelocity = (m2Vec2){8.0f, 0.0f};
    m2BodyId ram2 = NewBody(world, &rd2);
    m2ShapeDef rs2 = m2DefaultShapeDef();
    rs2.density = 4.0f;
    m2Polygon heavy2 = m2MakeBox(0.5f, 0.4f);
    NewPolygonShape(world, ram2, &rs2, &heavy2);
    for (int32_t i = 0; i < 90; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, targets[1]).x > 12.3, "demoted, it gets shoved like anyone");

    m2DestroyWorld(world);
}

// A dominant bar spins about its center of mass, two meters from its
// origin, under a ball one meter from that center. The ball must leave at
// the bar's speed there, and the bar must not feel it, whichever of the
// two came first.
static void TestDominantBarSpinsOn(void)
{
    for (int32_t barFirst = 0; barFirst < 2; ++barFirst)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.gravity = (m2Vec2){0.0f, 0.0f};
        m2World* world = NewWorld(&def);
        m2BodyId bar = {0};
        m2BodyId ball = {0};
        m2ShapeDef sd = m2DefaultShapeDef();
        sd.friction = 0.0f;
        for (int32_t i = 0; i < 2; ++i)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            if (i == barFirst)
            {
                bd.position = (m2Pos2){3.0, 0.5};
                ball = NewBody(world, &bd);
                m2Circle round = {{0.0f, 0.0f}, 0.25f};
                NewCircleShape(world, ball, &sd, &round);
                continue;
            }
            bd.dominance = 1;
            bar = NewBody(world, &bd);
            m2Polygon board = m2MakeBox(1.5f, 0.25f);
            for (int32_t k = 0; k < board.count; ++k)
            {
                board.vertices[k].x += 2.0f;
            }
            NewPolygonShape(world, bar, &sd, &board);
            m2Body_SetAngularVelocity(world, bar, 1.0f);
        }
        Step(world, 1.0f / 60.0f, 4);
        float speed = m2Body_GetLinearVelocity(world, ball).y;
        CHECK(speed > 0.9f && speed < 1.1f, "the ball leaves at the bar's speed under it");
        m2Vec2 v = m2Body_GetLinearVelocity(world, bar);
        CHECK(v.x == 0.0f && v.y == 0.0f && m2Body_GetAngularVelocity(world, bar) == 1.0f,
              "the bar spins on as if nothing touched it");
        m2DestroyWorld(world);
    }
}

static m2BodyId LockedBody(m2World* world, m2MotionLocks locks)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){5.0, 10.0};
    bd.linearVelocity = (m2Vec2){20.0f, 0.0f}; // free y falls under gravity
    bd.angularVelocity = 8.0f;
    bd.motionLocks = locks;
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

static void TestMotionLocks(void)
{
    // A locked axis holds still: the velocity is zeroed each substep so
    // gravity, contacts and the initial shove cannot move the body along
    // it, while the free axes behave normally.
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyId xLock = LockedBody(world, (m2MotionLocks){true, false, false});
    for (int32_t i = 0; i < 60; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Pos2 p = m2Body_GetPosition(world, xLock);
    CHECK(p.x == 5.0, "a linear-X lock holds the x position exactly");
    CHECK(p.y < 8.0, "the free y axis still falls under gravity");
    CHECK(m2Body_GetLinearVelocity(world, xLock).x == 0.0f, "the locked-x velocity is zero");
    m2MotionLocks got = m2Body_GetMotionLocks(world, xLock);
    CHECK(got.linearX && !got.linearY && !got.angularZ, "the locks read back as set");
    m2DestroyWorld(world);

    // angularZ holds the rotation still.
    world = NewWorld(&def);
    m2BodyId aLock = LockedBody(world, (m2MotionLocks){false, false, true});
    CHECK(m2Body_GetMotionLocks(world, aLock).angularZ, "the angular lock reads back");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetAngularVelocity(world, aLock) == 0.0f, "the angular lock stops the spin");
    m2DestroyWorld(world);

    // Runtime setter through the journal, plus a snapshot round-trip on the
    // Snapshot round trip and a worker-count twin: bit-exact.
    uint64_t hashes[2];
    for (int32_t wc = 0; wc < 2; ++wc)
    {
        m2WorldDef d2 = m2DefaultWorldDef();
        static int32_t s_twinWorkers[2] = {1, 4};
        TpUseWorkers(&d2, &s_twinWorkers[wc]);
        m2World* w = NewWorld(&d2);
        m2BodyId b = LockedBody(w, (m2MotionLocks){false, false, false});
        for (int32_t i = 0; i < 20; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        m2Body_SetMotionLocks(w, b,
                              (m2MotionLocks){true, true, false}); // lock both linear axes now
        int64_t size = m2World_GetSnapshotSize(w);
        void* snap = malloc((size_t)size);
        CHECK(Snapshot(w, snap, size) == size, "the snapshot fits");
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        uint64_t after = m2World_Hash(w);
        CHECK(Restore(w, snap, size), "the snapshot restores");
        // The locks survive the round-trip, so the frozen body stays frozen.
        CHECK(m2Body_GetMotionLocks(w, b).linearX && m2Body_GetMotionLocks(w, b).linearY,
              "the restored body keeps its locks");
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        CHECK(m2World_Hash(w) == after, "a locked-body timeline replays bit for bit");
        hashes[wc] = after;
        free(snap);
        m2DestroyWorld(w);
    }
    CHECK(hashes[0] == hashes[1], "motion locks are worker-count deterministic");
}

static m2BodyId WindBody(m2World* world, m2Pos2 pos)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = pos;
    bd.gravityScale = 0.0f; // isolate wind from gravity in the test
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

static void TestWind(void)
{
    // With gravity off, a still body in a +x wind drifts downwind and its
    // speed approaches the wind speed without passing it. Wind set before
    // the first step, so the body stays awake and feels it (asleep bodies
    // skip wind by design).
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyId body = WindBody(world, (m2Pos2){0.0, 0.0});
    m2World_SetWind(world, (m2Vec2){10.0f, 0.0f}, 2.0f);
    m2Vec2 gv;
    float gd;
    m2World_GetWind(world, &gv, &gd);
    CHECK(gv.x == 10.0f && gv.y == 0.0f && gd == 2.0f, "wind reads back as set");
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Vec2 vel = m2Body_GetLinearVelocity(world, body);
    CHECK(m2Body_GetPosition(world, body).x > 0.5, "the body drifts downwind");
    CHECK(vel.x > 0.0f && vel.x < 10.0f, "it accelerates toward but not past the wind speed");
    CHECK(vel.y > -1.0e-4f && vel.y < 1.0e-4f, "a pure +x wind adds no y motion");
    m2DestroyWorld(world);

    // Wind off (the default) is a true no-op: a still body never drifts.
    world = NewWorld(&def);
    m2BodyId calm = WindBody(world, (m2Pos2){3.0, 0.0});
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, calm).x == 3.0, "no wind, no drift");
    m2DestroyWorld(world);

    // Wind pulls in proportion to area: a body with no shape, or with only
    // a segment, has none and keeps still in a gale.
    world = NewWorld(&def);
    m2World_SetWind(world, (m2Vec2){10.0f, 0.0f}, 2.0f);
    m2BodyDef bare = m2DefaultBodyDef();
    bare.type = m2_dynamicBody;
    bare.gravityScale = 0.0f;
    bare.position = (m2Pos2){-3.0, 0.0};
    m2BodyId shapeless = NewBody(world, &bare);
    bare.position = (m2Pos2){3.0, 0.0};
    m2BodyId stick = NewBody(world, &bare);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Segment line = {{-0.5f, 0.0f}, {0.5f, 0.0f}};
    NewSegmentShape(world, stick, &sd, &line);
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2Body_GetPosition(world, shapeless).x == -3.0 &&
              m2Body_GetPosition(world, stick).x == 3.0,
          "a body without area catches no wind");
    m2DestroyWorld(world);

    // The snapshot round trip carries the wind; the worker-count twin is
    // bit-exact.
    uint64_t hashes[2];
    for (int32_t wc = 0; wc < 2; ++wc)
    {
        m2WorldDef d2 = m2DefaultWorldDef();
        d2.gravity = (m2Vec2){0.0f, 0.0f};
        static int32_t s_twinWorkers[2] = {1, 4};
        TpUseWorkers(&d2, &s_twinWorkers[wc]);
        m2World* w = NewWorld(&d2);
        m2BodyId b = WindBody(w, (m2Pos2){0.0, 0.0});
        (void)b;
        m2World_SetWind(w, (m2Vec2){0.0f, -8.0f}, 1.5f);
        for (int32_t i = 0; i < 20; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        int64_t size = m2World_GetSnapshotSize(w);
        void* snap = malloc((size_t)size);
        CHECK(Snapshot(w, snap, size) == size, "the snapshot fits");
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        uint64_t after = m2World_Hash(w);
        CHECK(Restore(w, snap, size), "the snapshot restores");
        m2Vec2 rv;
        float rd;
        m2World_GetWind(w, &rv, &rd);
        CHECK(rv.y == -8.0f && rd == 1.5f, "the restored world keeps its wind");
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(w, 1.0f / 60.0f, 4);
        }
        CHECK(m2World_Hash(w) == after, "a windy timeline replays bit for bit");
        hashes[wc] = after;
        free(snap);
        m2DestroyWorld(w);
    }
    CHECK(hashes[0] == hashes[1], "wind is worker-count deterministic");
}

// m2Body_SetMassData refuses mass data the world could not keep: each
// refusal counts one misuse and leaves the mass data as it was, bit for
// bit. Data read back from a body sets again whenever its mass and
// inertia read back finite, which only an extreme density can break.
static void TestSetMassDataChecksEveryField(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    m2BodyId body = NewBody(world, &bodyDef);
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    NewPolygonShape(world, body, &shapeDef, &box);
    const m2MassData good = {2.0f, {0.5f, 0.0f}, 1.0f};
    m2Body_SetMassData(world, body, good);
    const m2MassData before = m2Body_GetMassData(world, body);

    m2MassData bad[10];
    for (int32_t i = 0; i < 10; ++i)
    {
        bad[i] = good;
    }
    bad[0].center.x = NAN;
    bad[1].center.x = 2.0f * M2_LOCAL_LIMIT;
    bad[2].centralInertia = NAN;
    bad[3].centralInertia = INFINITY;
    bad[4].mass = 1e-45f; // its inverse overflows
    bad[5].mass = INFINITY;
    bad[6].centralInertia = -1.0f;
    bad[7].centralInertia = 1e-45f; // below M2_MIN_INERTIA; its inverse overflows
    bad[8] = (m2MassData){FLT_MAX, {0.0f, 0.0f}, 1.0f}; // its inverse's inverse overflows
    bad[9] = (m2MassData){1.0f, {0.0f, 0.0f}, FLT_MAX}; // so does the inertia's
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    for (int32_t i = 0; i < 10; ++i)
    {
        m2Body_SetMassData(world, body, bad[i]);
        m2MassData after = m2Body_GetMassData(world, body);
        if (m2World_GetCounters(world).misuseCount != misuse + (uint64_t)i + 1 ||
            memcmp(&after, &before, sizeof(after)) != 0)
        {
            printf("mass data case %d\n", (int)i);
            CHECK(false, "bad mass data is refused, counted and changes nothing");
        }
    }

    // A body with its angular lock reads back a central inertia of 0, and a
    // far center keeps its own: both set again.
    m2Body_SetMotionLocks(world, body, (m2MotionLocks){false, false, true});
    m2MassData fixed = m2Body_GetMassData(world, body);
    m2Body_SetMassData(world, body, fixed);
    m2Body_SetMotionLocks(world, body, (m2MotionLocks){false, false, false});
    m2MassData distant = {1.0f, {M2_LOCAL_LIMIT, 0.0f}, 1.0f};
    m2Body_SetMassData(world, body, distant);
    m2MassData back = m2Body_GetMassData(world, body);
    m2Body_SetMassData(world, body, back);
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 10, "data read back sets again");

    // Any override the setter accepts is one a restore accepts: extreme
    // masses and inertias either set and round-trip, or are refused.
    const float extremes[] = {1e-30f, 1e-20f, 1.0f, 1e30f, 1e38f, 3e38f, FLT_MAX};
    const int32_t extremeCount = (int32_t)(sizeof(extremes) / sizeof(extremes[0]));
    int64_t size = m2World_GetSnapshotSize(world);
    void* snapshot = malloc((size_t)size);
    for (int32_t i = 0; i < extremeCount && snapshot != NULL; ++i)
    {
        for (int32_t k = 0; k < extremeCount; ++k)
        {
            uint64_t counted = m2World_GetCounters(world).misuseCount;
            m2Body_SetMassData(world, body, (m2MassData){extremes[i], {0.0f, 0.0f}, extremes[k]});
            bool accepted = m2World_GetCounters(world).misuseCount == counted;
            if (accepted &&
                !(Snapshot(world, snapshot, size) == size && Restore(world, snapshot, size) &&
                  m2Body_GetMass(world, body) <= FLT_MAX))
            {
                printf("mass %g, inertia %g\n", (double)extremes[i], (double)extremes[k]);
                CHECK(false, "an accepted override restores and reads back finite");
            }
        }
    }
    free(snapshot);

    m2Body_SetMassData(world, body, good);
    snapshot = malloc((size_t)size);
    CHECK(snapshot != NULL && Snapshot(world, snapshot, size) == size &&
              Restore(world, snapshot, size),
          "a body with an override snapshots and restores");
    free(snapshot);
    m2DestroyWorld(world);
}

// Mass data takes the inertia about the center of mass, so a small one
// beside a far center is kept as given: a 1 kg body with its center 1 m
// from its origin and a central inertia of 1e-10 is accepted, reads back
// unchanged and turns at the rate that inertia gives.
static void TestSmallCentralInertiaIsKept(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    m2BodyId body = NewBody(world, &bodyDef);
    const m2MassData data = {1.0f, {1.0f, 0.0f}, 1.0e-10f};
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    m2Body_SetMassData(world, body, data);
    CHECK(m2World_GetCounters(world).misuseCount == misuse, "the mass data is accepted");
    m2MassData back = m2Body_GetMassData(world, body);
    float kept = 1.0f / (1.0f / data.centralInertia);
    CHECK(back.mass == data.mass && back.center.x == data.center.x &&
              back.center.y == data.center.y && back.centralInertia == kept &&
              m2Body_GetCentralInertia(world, body) == kept,
          "and reads back as given");
    m2Body_ApplyAngularImpulse(world, body, 1.0e-10f);
    float spin = m2Body_GetAngularVelocity(world, body);
    CHECK(spin > 0.99f && spin < 1.01f,
          "an angular impulse turns it at the rate its inertia gives");
    m2DestroyWorld(world);
}

// A body whose shapes all sit at M2_LOCAL_LIMIT has its center there: the
// weighted mean's rounding must not carry it past the bound the snapshot
// checks, whatever the density.
static void TestCentersAtTheBoundRestore(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 128;
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    const m2Circle edge = {{M2_LOCAL_LIMIT, -M2_LOCAL_LIMIT}, 0.1f};
    for (int32_t i = 0; i < 64; ++i)
    {
        bodyDef.position = (m2Pos2){(double)i * 10.0, 0.0};
        m2BodyId body = NewBody(world, &bodyDef);
        shapeDef.density = 0.1f + 0.37f * (float)i;
        NewCircleShape(world, body, &shapeDef, &edge);
        NewCircleShape(world, body, &shapeDef, &edge);
        m2Vec2 center = m2Body_GetLocalCenter(world, body);
        CHECK(center.x <= M2_LOCAL_LIMIT && center.y >= -M2_LOCAL_LIMIT,
              "the center stays within M2_LOCAL_LIMIT");
    }
    int64_t size = m2World_GetSnapshotSize(world);
    void* snapshot = malloc((size_t)size);
    CHECK(snapshot != NULL && Snapshot(world, snapshot, size) == size &&
              Restore(world, snapshot, size),
          "and the world's snapshot restores");
    free(snapshot);
    m2DestroyWorld(world);
}

// One of everything a setter can tune: two dynamic bodies on a ground
// with a chain, joints of each tunable type between them, a water volume.
typedef struct HashScene
{
    m2World* world;
    m2BodyId ground;
    m2BodyId a;
    m2BodyId b;
    m2ShapeId shape;
    m2ChainId chain;
    m2JointId revolute;
    m2JointId distance;
    m2JointId mouse;
    m2JointId motor;
    m2JointId gear;
    m2JointId pulley;
} HashScene;

enum
{
    HASH_SCENE_PLAIN,
    HASH_SCENE_COLLIDE,     // the revolute joint collides its bodies
    HASH_SCENE_VOLUME_DRAG, // the water volume drags harder
};

static HashScene MakeHashScene(int32_t variant)
{
    HashScene scene;
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 8;
    def.waterVolumeCapacity = 2;
    scene.world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    scene.ground = NewBody(scene.world, &bodyDef);
    m2Vec2 points[4] = {{-8.0f, 0.0f}, {-4.0f, 0.0f}, {4.0f, 0.0f}, {8.0f, 0.0f}};
    m2ChainDef chainDef = m2DefaultChainDef();
    chainDef.points = points;
    chainDef.count = 4;
    scene.chain = NewChain(scene.world, scene.ground, &chainDef);
    bodyDef.type = m2_dynamicBody;
    bodyDef.position = (m2Pos2){-1.0, 2.0};
    scene.a = NewBody(scene.world, &bodyDef);
    bodyDef.position = (m2Pos2){1.0, 2.0};
    scene.b = NewBody(scene.world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    scene.shape = NewPolygonShape(scene.world, scene.a, &shapeDef, &box);
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    NewCircleShape(scene.world, scene.b, &shapeDef, &ball);

    m2RevoluteJointDef revolute = m2DefaultRevoluteJointDef();
    revolute.bodyIdA = scene.a;
    revolute.bodyIdB = scene.b;
    revolute.localAnchorA = (m2Vec2){1.0f, 0.0f};
    revolute.localAnchorB = (m2Vec2){-1.0f, 0.0f};
    revolute.enableConnectedCollision = variant == HASH_SCENE_COLLIDE;
    scene.revolute = NewRevoluteJoint(scene.world, &revolute);
    m2DistanceJointDef distance = m2DefaultDistanceJointDef();
    distance.bodyIdA = scene.a;
    distance.bodyIdB = scene.b;
    scene.distance = NewDistanceJoint(scene.world, &distance);
    m2MouseJointDef mouse = m2DefaultMouseJointDef();
    mouse.bodyIdA = scene.ground;
    mouse.bodyIdB = scene.b;
    mouse.target = (m2Pos2){1.0, 2.0};
    scene.mouse = NewMouseJoint(scene.world, &mouse);
    m2MotorJointDef motor = m2DefaultMotorJointDef();
    motor.bodyIdA = scene.ground;
    motor.bodyIdB = scene.a;
    motor.linearOffset = (m2Vec2){-1.0f, 2.0f};
    scene.motor = NewMotorJoint(scene.world, &motor);
    m2GearJointDef gear = m2DefaultGearJointDef();
    gear.bodyIdA = scene.a;
    gear.bodyIdB = scene.b;
    gear.ratio = 1.0f;
    scene.gear = NewGearJoint(scene.world, &gear);
    m2PulleyJointDef pulley = m2DefaultPulleyJointDef();
    pulley.bodyIdA = scene.a;
    pulley.bodyIdB = scene.b;
    pulley.groundAnchorA = (m2Pos2){-1.0, 5.0};
    pulley.groundAnchorB = (m2Pos2){1.0, 5.0};
    scene.pulley = NewPulleyJoint(scene.world, &pulley);

    m2WaterVolumeDef volume = m2DefaultWaterVolumeDef();
    volume.bounds = (m2WorldAabb){{-10.0, -5.0}, {10.0, 1.0}};
    volume.surface = 1.0;
    volume.linearDrag = variant == HASH_SCENE_VOLUME_DRAG ? 2.0f : 1.0f;
    NewWaterVolume(scene.world, &volume);
    return scene;
}

typedef enum HashPart
{
    PART_WORLD,
    PART_BODIES,
    PART_JOINTS,
    PART_PARTICLES,
    PART_VOLUMES,
} HashPart;

static uint64_t PartOf(m2WorldHashParts parts, int32_t part)
{
    switch (part)
    {
    case PART_WORLD:
        return parts.world;
    case PART_BODIES:
        return parts.bodies;
    case PART_JOINTS:
        return parts.joints;
    case PART_PARTICLES:
        return parts.particles;
    default:
        return parts.volumes;
    }
}

typedef struct HashCase
{
    const char* name;
    int32_t variant;                        // the scene the changed world starts from
    void (*change)(const HashScene* scene); // NULL: the variant is the change
    int32_t part;                           // the HashPart that must differ
} HashCase;

static void ChangeWind(const HashScene* s)
{
    m2World_SetWind(s->world, (m2Vec2){1.0f, 0.0f}, 0.5f);
}
static void ChangeSleeping(const HashScene* s)
{
    m2World_EnableSleep(s->world, false);
}
static void ChangeGravityScale(const HashScene* s)
{
    m2Body_SetGravityScale(s->world, s->a, 0.5f);
}
static void ChangeSleepThreshold(const HashScene* s)
{
    m2Body_SetSleepThreshold(s->world, s->a, 0.5f);
}
static void ChangeLinearDamping(const HashScene* s)
{
    m2Body_SetLinearDamping(s->world, s->a, 0.5f);
}
static void ChangeAngularDamping(const HashScene* s)
{
    m2Body_SetAngularDamping(s->world, s->a, 0.5f);
}
static void ChangeMotionLocks(const HashScene* s)
{
    m2Body_SetMotionLocks(s->world, s->a, (m2MotionLocks){true, false, false});
}
static void ChangeDominance(const HashScene* s)
{
    m2Body_SetDominance(s->world, s->a, 3);
}
static void ChangeBodySleep(const HashScene* s)
{
    m2Body_EnableSleep(s->world, s->a, false);
}
static void ChangeForce(const HashScene* s)
{
    m2Body_ApplyForce(s->world, s->a, (m2Vec2){1.0f, 0.0f});
}
static void ChangeTorque(const HashScene* s)
{
    m2Body_ApplyTorque(s->world, s->a, 1.0f);
}
static void ChangeFriction(const HashScene* s)
{
    m2Shape_SetFriction(s->world, s->shape, 0.9f);
}
static void ChangeRestitution(const HashScene* s)
{
    m2Shape_SetRestitution(s->world, s->shape, 0.5f);
}
static void ChangeTangentSpeed(const HashScene* s)
{
    m2Shape_SetTangentSpeed(s->world, s->shape, 1.0f);
}
static void ChangeRollingResistance(const HashScene* s)
{
    m2Shape_SetRollingResistance(s->world, s->shape, 0.5f);
}
static void ChangeOneWay(const HashScene* s)
{
    m2Shape_SetOneWay(s->world, s->shape, (m2Vec2){0.0f, 1.0f}, 0.05f);
}
static void ChangeOneWayMargin(const HashScene* s)
{
    m2Shape_SetOneWay(s->world, s->shape, (m2Vec2){0.0f, 0.0f}, 0.1f);
}
static void ChangeFilter(const HashScene* s)
{
    m2Shape_SetFilter(s->world, s->shape, 2u, ~0ull, 0);
}
static void ChangeChainFriction(const HashScene* s)
{
    m2Chain_SetFriction(s->world, s->chain, 0.1f);
}
static void ChangeLimits(const HashScene* s)
{
    m2Joint_SetLimits(s->world, s->revolute, -0.25f, 0.25f);
}
static void ChangeLimitSwitch(const HashScene* s)
{
    m2Joint_EnableLimit(s->world, s->revolute, true);
}
static void ChangeMotorSwitch(const HashScene* s)
{
    m2Joint_EnableMotor(s->world, s->revolute, true);
}
static void ChangeMotorSpeed(const HashScene* s)
{
    m2Joint_SetMotorSpeed(s->world, s->revolute, 2.0f);
}
static void ChangeMaxMotor(const HashScene* s)
{
    m2Joint_SetMaxMotorEffort(s->world, s->revolute, 5.0f);
}
static void ChangeRevoluteSpring(const HashScene* s)
{
    m2Joint_SetSpringHertz(s->world, s->revolute, 3.0f);
}
static void ChangeRevoluteSpringDamping(const HashScene* s)
{
    m2Joint_SetSpringDampingRatio(s->world, s->revolute, 0.3f);
}
static void ChangeConstraint(const HashScene* s)
{
    m2Joint_SetConstraintHertz(s->world, s->revolute, 30.0f);
}
static void ChangeConstraintDamping(const HashScene* s)
{
    m2Joint_SetConstraintDampingRatio(s->world, s->revolute, 0.3f);
}
static void ChangeSpring(const HashScene* s)
{
    m2Joint_SetSpringHertz(s->world, s->distance, 3.0f);
}
static void ChangeSpringDamping(const HashScene* s)
{
    m2Joint_SetSpringDampingRatio(s->world, s->distance, 0.3f);
}
static void ChangeBreakLimits(const HashScene* s)
{
    m2Joint_SetBreakLimits(s->world, s->revolute, 100.0f, 100.0f);
}
static void ChangeLength(const HashScene* s)
{
    m2DistanceJoint_SetLength(s->world, s->distance, 3.0f);
}
static void ChangeLengthRange(const HashScene* s)
{
    m2DistanceJoint_SetLengthRange(s->world, s->distance, 1.0f, 4.0f);
}
static void ChangeMouseTarget(const HashScene* s)
{
    m2MouseJoint_SetTarget(s->world, s->mouse, (m2Pos2){2.0, 2.0});
}
static void ChangeMotorOffsets(const HashScene* s)
{
    m2MotorJoint_SetOffsets(s->world, s->motor, (m2Vec2){-1.0f, 3.0f}, 0.5f);
}
static void ChangeMotorForce(const HashScene* s)
{
    m2MotorJoint_SetMaxForce(s->world, s->motor, 3.0f);
}
static void ChangeMotorTorque(const HashScene* s)
{
    m2MotorJoint_SetMaxTorque(s->world, s->motor, 3.0f);
}
static void ChangeGearRatio(const HashScene* s)
{
    m2GearJoint_SetRatio(s->world, s->gear, 2.0f);
}
static void ChangePulleyRatio(const HashScene* s)
{
    m2PulleyJoint_SetRatio(s->world, s->pulley, 2.0f);
}

// Every setting the step reads moves the hash, and the part that holds it,
// at once: two worlds that differ in one setting never hash the same.
static void TestHashCoversEverySetting(void)
{
    static const HashCase cases[] = {
        {"wind", HASH_SCENE_PLAIN, ChangeWind, PART_WORLD},
        {"world sleeping", HASH_SCENE_PLAIN, ChangeSleeping, PART_WORLD},
        {"gravity scale", HASH_SCENE_PLAIN, ChangeGravityScale, PART_BODIES},
        {"linear damping", HASH_SCENE_PLAIN, ChangeLinearDamping, PART_BODIES},
        {"sleep threshold", HASH_SCENE_PLAIN, ChangeSleepThreshold, PART_BODIES},
        {"angular damping", HASH_SCENE_PLAIN, ChangeAngularDamping, PART_BODIES},
        {"motion locks", HASH_SCENE_PLAIN, ChangeMotionLocks, PART_BODIES},
        {"dominance", HASH_SCENE_PLAIN, ChangeDominance, PART_BODIES},
        {"body sleeping", HASH_SCENE_PLAIN, ChangeBodySleep, PART_BODIES},
        {"force", HASH_SCENE_PLAIN, ChangeForce, PART_BODIES},
        {"torque", HASH_SCENE_PLAIN, ChangeTorque, PART_BODIES},
        {"friction", HASH_SCENE_PLAIN, ChangeFriction, PART_BODIES},
        {"restitution", HASH_SCENE_PLAIN, ChangeRestitution, PART_BODIES},
        {"tangent speed", HASH_SCENE_PLAIN, ChangeTangentSpeed, PART_BODIES},
        {"rolling resistance", HASH_SCENE_PLAIN, ChangeRollingResistance, PART_BODIES},
        {"one way", HASH_SCENE_PLAIN, ChangeOneWay, PART_BODIES},
        {"one-way margin", HASH_SCENE_PLAIN, ChangeOneWayMargin, PART_BODIES},
        {"filter", HASH_SCENE_PLAIN, ChangeFilter, PART_BODIES},
        {"chain friction", HASH_SCENE_PLAIN, ChangeChainFriction, PART_BODIES},
        {"limits", HASH_SCENE_PLAIN, ChangeLimits, PART_JOINTS},
        {"limit switch", HASH_SCENE_PLAIN, ChangeLimitSwitch, PART_JOINTS},
        {"motor switch", HASH_SCENE_PLAIN, ChangeMotorSwitch, PART_JOINTS},
        {"motor speed", HASH_SCENE_PLAIN, ChangeMotorSpeed, PART_JOINTS},
        {"motor budget", HASH_SCENE_PLAIN, ChangeMaxMotor, PART_JOINTS},
        {"revolute spring", HASH_SCENE_PLAIN, ChangeRevoluteSpring, PART_JOINTS},
        {"revolute spring damping", HASH_SCENE_PLAIN, ChangeRevoluteSpringDamping, PART_JOINTS},
        {"constraint softness", HASH_SCENE_PLAIN, ChangeConstraint, PART_JOINTS},
        {"constraint damping", HASH_SCENE_PLAIN, ChangeConstraintDamping, PART_JOINTS},
        {"spring", HASH_SCENE_PLAIN, ChangeSpring, PART_JOINTS},
        {"spring damping", HASH_SCENE_PLAIN, ChangeSpringDamping, PART_JOINTS},
        {"break limits", HASH_SCENE_PLAIN, ChangeBreakLimits, PART_JOINTS},
        {"length", HASH_SCENE_PLAIN, ChangeLength, PART_JOINTS},
        {"length range", HASH_SCENE_PLAIN, ChangeLengthRange, PART_JOINTS},
        {"mouse target", HASH_SCENE_PLAIN, ChangeMouseTarget, PART_JOINTS},
        {"motor offsets", HASH_SCENE_PLAIN, ChangeMotorOffsets, PART_JOINTS},
        {"motor force budget", HASH_SCENE_PLAIN, ChangeMotorForce, PART_JOINTS},
        {"motor torque budget", HASH_SCENE_PLAIN, ChangeMotorTorque, PART_JOINTS},
        {"gear ratio", HASH_SCENE_PLAIN, ChangeGearRatio, PART_JOINTS},
        {"pulley ratio", HASH_SCENE_PLAIN, ChangePulleyRatio, PART_JOINTS},
        {"collide connected", HASH_SCENE_COLLIDE, NULL, PART_JOINTS},
        {"volume drag", HASH_SCENE_VOLUME_DRAG, NULL, PART_VOLUMES},
    };
    HashScene base = MakeHashScene(HASH_SCENE_PLAIN);
    uint64_t hash = m2World_Hash(base.world);
    m2WorldHashParts parts = m2World_GetHashParts(base.world);
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        HashScene changed = MakeHashScene(cases[i].variant);
        if (cases[i].change != NULL)
        {
            cases[i].change(&changed);
        }
        m2WorldHashParts changedParts = m2World_GetHashParts(changed.world);
        if (m2World_Hash(changed.world) == hash ||
            PartOf(changedParts, cases[i].part) == PartOf(parts, cases[i].part))
        {
            printf("hash misses: %s\n", cases[i].name);
            CHECK(false, "a changed setting moves the hash and its part");
        }
        m2DestroyWorld(changed.world);
    }
    m2DestroyWorld(base.world);
}

// The same objects in other slots, or the same pool reached in another
// order, are different worlds: the next object lands elsewhere.
static void TestHashKeysSlotsAndPools(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 8;
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;

    // One body, in slot 1 behind a freed slot 0, or in slot 0.
    m2World* behind = NewWorld(&def);
    m2BodyId spare = NewBody(behind, &bodyDef);
    NewBody(behind, &bodyDef);
    DestroyBody(behind, spare);
    m2World* front = NewWorld(&def);
    NewBody(front, &bodyDef);
    spare = NewBody(front, &bodyDef);
    DestroyBody(front, spare);
    CHECK(m2World_Hash(behind) != m2World_Hash(front) &&
              m2World_GetHashParts(behind).bodies != m2World_GetHashParts(front).bodies,
          "the same body in another slot hashes differently");

    // The same bodies created and destroyed in a different order.
    m2World* first = NewWorld(&def);
    m2World* second = NewWorld(&def);
    m2BodyId a1 = NewBody(first, &bodyDef);
    m2BodyId b1 = NewBody(first, &bodyDef);
    m2BodyId a2 = NewBody(second, &bodyDef);
    m2BodyId b2 = NewBody(second, &bodyDef);
    DestroyBody(first, a1);
    DestroyBody(first, b1);
    DestroyBody(second, b2);
    DestroyBody(second, a2);
    CHECK(m2World_Hash(first) != m2World_Hash(second),
          "a body pool freed in another order hashes differently");

    // The same for particles.
    m2ParticleId p1 = EmitParticle(first, (m2Pos2){0.0, 0.0}, (m2Vec2){0.0f, 0.0f}, 0);
    m2ParticleId q1 = EmitParticle(first, (m2Pos2){1.0, 0.0}, (m2Vec2){0.0f, 0.0f}, 0);
    m2ParticleId p2 = EmitParticle(second, (m2Pos2){0.0, 0.0}, (m2Vec2){0.0f, 0.0f}, 0);
    m2ParticleId q2 = EmitParticle(second, (m2Pos2){1.0, 0.0}, (m2Vec2){0.0f, 0.0f}, 0);
    CHECK(m2DestroyParticle(first, p1) == m2_success &&
              m2DestroyParticle(first, q1) == m2_success &&
              m2DestroyParticle(second, q2) == m2_success &&
              m2DestroyParticle(second, p2) == m2_success,
          "the particles go");
    CHECK(m2World_GetHashParts(first).particles != m2World_GetHashParts(second).particles,
          "a particle pool freed in another order hashes differently");
    m2DestroyWorld(behind);
    m2DestroyWorld(front);
    m2DestroyWorld(first);
    m2DestroyWorld(second);
}

// Pairs are found by querying the moved shapes' fat boxes, so the moved
// flags and the fat boxes are hashed: two worlds that differ in either can
// find different pairs on a later step.
static void TestHashSeesTheBroadphase(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2BodyDef bodyDef = m2DefaultBodyDef(); // static: a teleport wakes nothing
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f); // turned, its box contains the level one
    const m2Pos2 home = {0.0, 2.0};
    const m2Rot level = {1.0f, 0.0f};
    m2World* worlds[3];
    m2BodyId bodies[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        worlds[i] = NewWorld(&def);
        bodyDef.position = home;
        bodies[i] = NewBody(worlds[i], &bodyDef);
        NewPolygonShape(worlds[i], bodies[i], &shapeDef, &box);
        m2World_SetGravity(worlds[i], (m2Vec2){0.0f, 0.0f});
        Step(worlds[i], 1.0f / 60.0f, 4); // clears the moved flags of creation
    }
    CHECK(m2World_Hash(worlds[0]) == m2World_Hash(worlds[1]), "the worlds start alike");
    // Teleporting in place marks the shape moved and leaves its box.
    m2Body_SetTransform(worlds[1], bodies[1], home, level);
    CHECK(m2World_Hash(worlds[0]) != m2World_Hash(worlds[1]),
          "a shape marked moved hashes differently");
    // Turned a quarter of a half turn and back, the box grew and stays.
    m2Body_SetTransform(worlds[2], bodies[2], home, m2MakeRot(0.25f * M2_PI));
    m2Body_SetTransform(worlds[2], bodies[2], home, level);
    CHECK(m2World_Hash(worlds[1]) != m2World_Hash(worlds[2]) &&
              m2World_GetHashParts(worlds[1]).bodies != m2World_GetHashParts(worlds[2]).bodies,
          "a shape whose fat box grew hashes differently");
    for (int32_t i = 0; i < 3; ++i)
    {
        m2DestroyWorld(worlds[i]);
    }
}

// Counts the allocations a world asks for and refuses any past a small
// bound, so a test sees how far a create gets without the machine giving
// up gigabytes.
typedef struct CountingAllocator
{
    int32_t calls;
    int32_t refused;
} CountingAllocator;

static void* CountingAlloc(size_t size, size_t alignment, void* context)
{
    (void)alignment;
    CountingAllocator* c = (CountingAllocator*)context;
    c->calls += 1;
    if (size > ((size_t)1 << 20))
    {
        c->refused += 1;
        return NULL;
    }
    return malloc(size);
}

static void CountingFree(void* memory, size_t size, size_t alignment, void* context)
{
    (void)size;
    (void)alignment;
    (void)context;
    free(memory);
}

// A joint takes two adjacency edges, so a joint capacity past
// 1,073,741,823 has an edge count that wraps 32 bits. The def is refused
// with m2_errorCapacity, as a wrapping shape or particle capacity is,
// before anything is allocated.
static void TestJointEdgesThatWrapAreRefused(void)
{
    CountingAllocator counter = {0, 0};
    m2WorldDef def = m2DefaultWorldDef();
    def.allocator.alloc = CountingAlloc;
    def.allocator.free = CountingFree;
    def.allocator.context = &counter;
    def.jointCapacity = (int32_t)(((uint32_t)1 << 30));
    m2World* world = NULL;
    CHECK(m2CreateWorld(&def, &world) == m2_errorCapacity && world == NULL,
          "a joint capacity whose edges wrap is refused");
    CHECK(counter.calls == 0, "before anything is allocated");

    // One joint fewer passes the edge check. A 64-bit build then asks for
    // the state, which the counting allocator refuses; a 32-bit build
    // cannot address that world's snapshot and refuses the def before.
    def.jointCapacity = (int32_t)(((uint32_t)1 << 30) - 1u);
    bool wide = sizeof(size_t) > 4;
    CHECK(m2CreateWorld(&def, &world) == m2_errorCapacity &&
              (wide ? counter.refused > 0 : counter.calls == 0),
          "one joint fewer passes the edge check");
}

int main(void)
{
    TestBlastInsideAShape();
    TestNullWorldReadsZero();
    TestClosestPointFromInside();
    TestReplayScratchRefusedIsCapacity();
    TestJointEdgesThatWrapAreRefused();
    TestHashSeesTheBroadphase();
    TestHashCoversEverySetting();
    TestHashKeysSlotsAndPools();
    TestCentersAtTheBoundRestore();
    TestSetMassDataChecksEveryField();
    TestSmallCentralInertiaIsKept();
    TestCreateWorldOutOfMemory();
    TestInfiniteInputIsRefused();
    TestDefsMatchWhatARestoreAccepts();
    TestSubstepCap();
    TestRotationsAreTakenAtUnitLength();
    TestRestoreRefusesANonUnitRotation();
    TestEveryRefusalHasAReason();
    TestHostCodeCannotWrite();
    TestEveryWriterRefusesInHostCode();
    TestAllocatorCannotWrite();
    TestCorruptInputIsNotMisuse();
    TestHostCodeMistakesCountMidReplay();
    TestStaleIdsInStatusCalls();
    TestStaleIdsCountInEveryCall();
    TestStaleIdsCountInEveryOtherCall();
    TestCreatesRefuseTheirArguments();
    TestSeparationOfEveryJoint();
    TestStaticBodiesHaveNoVelocity();
    TestRuntimeGravity();
    TestDominance();
    TestDominantBarSpinsOn();
    TestShatterBody();
    TestWaterVolume();
    TestFloatingDraft();
    TestFloatingRoundedOctagon();
    TestFloatingFarOut();
    TestHashParts();
    TestValidateAndCounters();
    TestLeftoverBasket();
    TestSegmentShapePointQueries();
    TestSmallBasket();
    TestDormancyMassAndExplosions();
    TestBodyDynamicsPack();
    TestMirrorRebuild();
    TestEnumerationWalk();
    TestDestroyWakesSleepers();
    TestSetType();
    TestTeleport();
    TestKineticEnergy();
    TestCountersAndProfile();
    TestAwakeCountIsDynamicOnly();
    TestRollbackIdentity();
    TestIdSemantics();
    TestDestroyNullWorld();
    TestMotionLocks();
    TestWind();

    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
