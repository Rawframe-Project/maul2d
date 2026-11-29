// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The harness's backend on Maul2D, through the public headers only.

#include "diff.h"
#include "task_pool.h"

#include "maul2d/maul2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static m2World* s_world;
static m2BodyId s_bodies[DIFF_MAX_BODIES];
static int s_bodyCount;

static void Require(m2Result result, const char* what)
{
    if (result != m2_success)
    {
        (void)fprintf(stderr, "maul2d: %s failed with status %d\n", what, (int)result);
        exit(1);
    }
}

static void RunMaulRange(const DiffPoolTask* task, int start, int end, uint32_t worker)
{
    (void)worker;
    ((m2TaskFunction*)task->function)(start, end, task->context);
}

static void* EnqueueMaul(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                         void* taskContext, void* userContext)
{
    (void)userContext;
    return DiffPoolEnqueue(RunMaulRange, (void*)task, taskContext, itemCount, minRange);
}

static void FinishMaul(void* userTask, void* userContext)
{
    (void)userContext;
    DiffPoolFinish((DiffPoolTask*)userTask);
}

static void CreateWorld(const DiffWorldConfig* config)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = DIFF_MAX_BODIES;
    def.shapeCapacity = DIFF_MAX_BODIES;
    def.jointCapacity = DIFF_MAX_BODIES;
    def.enableSleep = config->enableSleep;
    if (config->workers > 1)
    {
        def.enqueueTask = EnqueueMaul;
        def.finishTask = FinishMaul;
    }
    Require(m2CreateWorld(&def, &s_world), "m2CreateWorld");
    s_bodyCount = 0;
}

static void DestroyWorld(void)
{
    m2DestroyWorld(s_world);
    s_world = NULL;
}

static int AddBody(const DiffBodyDef* d)
{
    if (s_bodyCount == DIFF_MAX_BODIES)
    {
        (void)fprintf(stderr, "maul2d: more than %d bodies\n", DIFF_MAX_BODIES);
        exit(1);
    }
    m2BodyDef def = m2DefaultBodyDef();
    def.type = d->type == DIFF_DYNAMIC ? m2_dynamicBody : m2_staticBody;
    def.position = (m2Pos2){(double)d->x, (double)d->y};
    def.linearVelocity = (m2Vec2){d->vx, d->vy};
    def.gravityScale = d->gravityScale;
    def.enableBullet = d->bullet;
    Require(m2CreateBody(s_world, &def, &s_bodies[s_bodyCount]), "m2CreateBody");
    return s_bodyCount++;
}

static m2ShapeDef ShapeDef(const DiffMaterial* m)
{
    m2ShapeDef def = m2DefaultShapeDef();
    def.friction = m->friction;
    def.restitution = m->restitution;
    def.isSensor = m->sensor;
    return def;
}

static void AddBox(int body, float halfWidth, float halfHeight, const DiffMaterial* m)
{
    m2ShapeDef def = ShapeDef(m);
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    m2ShapeId id;
    Require(m2CreatePolygonShape(s_world, s_bodies[body], &def, &box, &id), "m2CreatePolygonShape");
}

static void AddCircle(int body, float radius, const DiffMaterial* m)
{
    m2ShapeDef def = ShapeDef(m);
    m2Circle circle = {{0.0f, 0.0f}, radius};
    m2ShapeId id;
    Require(m2CreateCircleShape(s_world, s_bodies[body], &def, &circle, &id),
            "m2CreateCircleShape");
}

// The offset of a world point from a body's origin, which is its local
// point while the body is unrotated.
static m2Vec2 LocalPoint(int body, double x, double y)
{
    m2Pos2 p = m2Body_GetPosition(s_world, s_bodies[body]);
    return (m2Vec2){(float)(x - p.x), (float)(y - p.y)};
}

static void AddDistanceSpring(int a, int b, float hertz, float dampingRatio)
{
    m2DistanceJointDef def = m2DefaultDistanceJointDef();
    def.bodyIdA = s_bodies[a];
    def.bodyIdB = s_bodies[b];
    def.length = 0.0f; // the distance at creation
    def.enableSpring = true;
    def.springHertz = hertz;
    def.springDampingRatio = dampingRatio;
    m2JointId id;
    Require(m2CreateDistanceJoint(s_world, &def, &id), "m2CreateDistanceJoint");
}

static void AddRevolute(int a, int b, float pivotX, float pivotY, float motorSpeed, float maxTorque)
{
    m2RevoluteJointDef def = m2DefaultRevoluteJointDef();
    def.bodyIdA = s_bodies[a];
    def.bodyIdB = s_bodies[b];
    def.localAnchorA = LocalPoint(a, (double)pivotX, (double)pivotY);
    def.localAnchorB = LocalPoint(b, (double)pivotX, (double)pivotY);
    def.enableMotor = maxTorque > 0.0f;
    def.motorSpeed = motorSpeed;
    def.maxMotorEffort = maxTorque;
    m2JointId id;
    Require(m2CreateRevoluteJoint(s_world, &def, &id), "m2CreateRevoluteJoint");
}

static void AddPrismaticSpring(int a, int b, float axisX, float axisY, float hertz,
                               float dampingRatio)
{
    m2Pos2 pb = m2Body_GetPosition(s_world, s_bodies[b]);
    m2PrismaticJointDef def = m2DefaultPrismaticJointDef();
    def.bodyIdA = s_bodies[a];
    def.bodyIdB = s_bodies[b];
    def.localAnchorA = LocalPoint(a, pb.x, pb.y);
    def.localAnchorB = (m2Vec2){0.0f, 0.0f};
    def.localAxisA = (m2Vec2){axisX, axisY};
    def.enableSpring = true;
    def.springHertz = hertz;
    def.springDampingRatio = dampingRatio;
    m2JointId id;
    Require(m2CreatePrismaticJoint(s_world, &def, &id), "m2CreatePrismaticJoint");
}

static void Step(void)
{
    Require(m2World_Step(s_world, DIFF_DT, DIFF_SUBSTEPS), "m2World_Step");
}

static DiffBodyState GetState(int body)
{
    m2BodyId id = s_bodies[body];
    m2Pos2 p = m2Body_GetPosition(s_world, id);
    m2Rot q = m2Body_GetRotation(s_world, id);
    m2Vec2 v = m2Body_GetLinearVelocity(s_world, id);
    DiffBodyState s;
    s.x = p.x;
    s.y = p.y;
    s.angle = atan2((double)q.s, (double)q.c);
    s.vx = (double)v.x;
    s.vy = (double)v.y;
    s.w = (double)m2Body_GetAngularVelocity(s_world, id);
    s.awake = m2Body_IsAwake(s_world, id);
    return s;
}

static void SensorEvents(int* beginCount, int* endCount)
{
    m2SensorEvents events = m2World_GetSensorEvents(s_world);
    *beginCount = events.beginCount;
    *endCount = events.endCount;
}

const DiffBackend g_diffMaul = {
    "maul2d",          CreateWorld, DestroyWorld,       AddBody, AddBox,   AddCircle,
    AddDistanceSpring, AddRevolute, AddPrismaticSpring, Step,    GetState, SensorEvents,
};
