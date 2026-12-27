// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The harness's backend on Box2D v3, the commit test/differential's
// CMakeLists.txt pins.

#include "diff.h"
#include "task_pool.h"

#include "box2d/box2d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static b2WorldId s_world;
static b2BodyId s_bodies[DIFF_MAX_BODIES];
static int s_bodyCount;

// Box2D splits its own loops: a task runs once, on any worker.
static void RunBox2DTask(const DiffPoolTask* task, int start, int end, uint32_t worker)
{
    (void)start;
    (void)end;
    (void)worker;
    ((b2TaskCallbackFcn*)task->function)(task->context);
}

static void* EnqueueBox2D(b2TaskCallbackFcn* task, void* taskContext, void* userContext)
{
    (void)userContext;
    return DiffPoolEnqueue(RunBox2DTask, (void*)task, taskContext, 1, 1);
}

static void FinishBox2D(void* userTask, void* userContext)
{
    (void)userContext;
    DiffPoolFinish((DiffPoolTask*)userTask);
}

static void CreateWorld(const DiffWorldConfig* config)
{
    b2WorldDef def = b2DefaultWorldDef();
    def.enableSleep = config->enableSleep;
    if (config->workers > 1)
    {
        def.workerCount = config->workers;
        def.enqueueTask = EnqueueBox2D;
        def.finishTask = FinishBox2D;
    }
    s_world = b2CreateWorld(&def);
    s_bodyCount = 0;
}

static void DestroyWorld(void)
{
    b2DestroyWorld(s_world);
    s_world = b2_nullWorldId;
}

static int AddBody(const DiffBodyDef* d)
{
    if (s_bodyCount == DIFF_MAX_BODIES)
    {
        (void)fprintf(stderr, "box2d: more than %d bodies\n", DIFF_MAX_BODIES);
        exit(1);
    }
    b2BodyDef def = b2DefaultBodyDef();
    def.type = d->type == DIFF_DYNAMIC ? b2_dynamicBody : b2_staticBody;
    def.position = (b2Pos){d->x, d->y};
    def.linearVelocity = (b2Vec2){d->vx, d->vy};
    def.gravityScale = d->gravityScale;
    def.isBullet = d->bullet;
    s_bodies[s_bodyCount] = b2CreateBody(s_world, &def);
    return s_bodyCount++;
}

// Contact and sensor events are off by default in Box2D v3.2, on sensors
// and visitors both; Maul2D reports every one, so every shape turns them on.
static b2ShapeDef ShapeDef(const DiffMaterial* m)
{
    b2ShapeDef def = b2DefaultShapeDef();
    def.material.friction = m->friction;
    def.material.restitution = m->restitution;
    def.isSensor = m->sensor;
    def.enableSensorEvents = true;
    def.enableContactEvents = true;
    return def;
}

static void AddBox(int body, float halfWidth, float halfHeight, const DiffMaterial* m)
{
    b2ShapeDef def = ShapeDef(m);
    b2Polygon box = b2MakeBox(halfWidth, halfHeight);
    (void)b2CreatePolygonShape(s_bodies[body], &def, &box);
}

static void AddCircle(int body, float radius, const DiffMaterial* m)
{
    b2ShapeDef def = ShapeDef(m);
    b2Circle circle = {{0.0f, 0.0f}, radius};
    (void)b2CreateCircleShape(s_bodies[body], &def, &circle);
}

static b2Vec2 Position(int body)
{
    return b2ToVec2(b2Body_GetPosition(s_bodies[body]));
}

// A joint's frame at a world point. Every body still has its first
// rotation, which is none.
static b2Transform LocalFrame(int body, float x, float y, b2Rot rotation)
{
    b2Vec2 p = Position(body);
    return (b2Transform){{x - p.x, y - p.y}, rotation};
}

static void SetJointBase(b2JointDef* base, int a, int b, b2Vec2 pivot, b2Rot rotation)
{
    base->bodyIdA = s_bodies[a];
    base->bodyIdB = s_bodies[b];
    base->localFrameA = LocalFrame(a, pivot.x, pivot.y, rotation);
    base->localFrameB = LocalFrame(b, pivot.x, pivot.y, rotation);
}

static void AddDistanceSpring(int a, int b, float hertz, float dampingRatio)
{
    b2DistanceJointDef def = b2DefaultDistanceJointDef();
    def.base.bodyIdA = s_bodies[a];
    def.base.bodyIdB = s_bodies[b];
    def.length = b2Distance(Position(a), Position(b));
    def.enableSpring = true;
    def.hertz = hertz;
    def.dampingRatio = dampingRatio;
    (void)b2CreateDistanceJoint(s_world, &def);
}

static void AddRevolute(int a, int b, float pivotX, float pivotY, float motorSpeed, float maxTorque)
{
    b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
    SetJointBase(&def.base, a, b, (b2Vec2){pivotX, pivotY}, b2Rot_identity);
    def.enableMotor = maxTorque > 0.0f;
    def.motorSpeed = motorSpeed;
    def.maxMotorTorque = maxTorque;
    (void)b2CreateRevoluteJoint(s_world, &def);
}

static void AddPrismaticSpring(int a, int b, float axisX, float axisY, float hertz,
                               float dampingRatio)
{
    b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
    // The joint slides along its frames' x axis, a unit axis here.
    SetJointBase(&def.base, a, b, Position(b), (b2Rot){axisX, axisY});
    def.enableSpring = true;
    def.hertz = hertz;
    def.dampingRatio = dampingRatio;
    def.targetTranslation = 0.0f; // the separation at creation, as Maul2D's spring
    (void)b2CreatePrismaticJoint(s_world, &def);
}

static void Step(void)
{
    b2World_Step(s_world, DIFF_DT, DIFF_SUBSTEPS);
}

static DiffBodyState GetState(int body)
{
    b2BodyId id = s_bodies[body];
    b2Pos p = b2Body_GetPosition(id);
    b2Rot q = b2Body_GetRotation(id);
    b2Vec2 v = b2Body_GetLinearVelocity(id);
    DiffBodyState s;
    s.x = (double)p.x;
    s.y = (double)p.y;
    s.angle = atan2((double)q.s, (double)q.c);
    s.vx = (double)v.x;
    s.vy = (double)v.y;
    s.w = (double)b2Body_GetAngularVelocity(id);
    s.awake = b2Body_IsAwake(id);
    return s;
}

static void SensorEvents(int* beginCount, int* endCount)
{
    b2SensorEvents events = b2World_GetSensorEvents(s_world);
    *beginCount = events.beginCount;
    *endCount = events.endCount;
}

const DiffBackend g_diffBox2D = {
    "box2d",           CreateWorld, DestroyWorld,       AddBody, AddBox,   AddCircle,
    AddDistanceSpring, AddRevolute, AddPrismaticSpring, Step,    GetState, SensorEvents,
};
