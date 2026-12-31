// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The benchmark scenes, shared by the benchmark, which times them, and the
// golden test, which checks their final world hashes.

#include "scenes.h"

#include <math.h>

// The scenes are fixed and sized to fit, so no create here can fail; the
// shorthands hand back what each call made.
static m2World* NewWorld(const m2WorldDef* def)
{
    m2World* world = NULL;
    m2Result result = m2CreateWorld(def, &world);
    (void)result;
    return world;
}

static m2BodyId NewBody(m2World* world, const m2BodyDef* def)
{
    m2BodyId body = m2_nullBodyId;
    m2Result result = m2CreateBody(world, def, &body);
    (void)result;
    return body;
}

static void NewPolygonShape(m2World* world, m2BodyId body, const m2ShapeDef* def,
                            const m2Polygon* polygon)
{
    m2ShapeId shape = m2_nullShapeId;
    m2Result result = m2CreatePolygonShape(world, body, def, polygon, &shape);
    (void)result;
}

static void NewCircleShape(m2World* world, m2BodyId body, const m2ShapeDef* def,
                           const m2Circle* circle)
{
    m2ShapeId shape = m2_nullShapeId;
    m2Result result = m2CreateCircleShape(world, body, def, circle, &shape);
    (void)result;
}

static void NewDistanceJoint(m2World* world, const m2DistanceJointDef* def)
{
    m2JointId joint = m2_nullJointId;
    m2Result result = m2CreateDistanceJoint(world, def, &joint);
    (void)result;
}

static void NewRevoluteJoint(m2World* world, const m2RevoluteJointDef* def)
{
    m2JointId joint = m2_nullJointId;
    m2Result result = m2CreateRevoluteJoint(world, def, &joint);
    (void)result;
}

static void EmitParticle(m2World* world, m2Pos2 position, m2Vec2 velocity, uint32_t flags)
{
    m2ParticleDef def = m2DefaultParticleDef();
    def.position = position;
    def.velocity = velocity;
    def.flags = flags;
    m2ParticleId particle = m2_nullParticleId;
    m2Result result = m2CreateParticle(world, &def, &particle);
    (void)result;
}

static m2World* MakeWorld(int32_t bodies, int32_t joints, int32_t particles)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = bodies;
    def.shapeCapacity = bodies;
    def.jointCapacity = joints > 0 ? joints : 1;
    def.particleCapacity = particles;
    return NewWorld(&def);
}

static void AddGround(m2World* world, float halfWidth)
{
    m2BodyDef gd = m2DefaultBodyDef();
    gd.position = (m2Pos2){0.0, -1.0};
    m2BodyId ground = NewBody(world, &gd);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(halfWidth, 1.0f);
    NewPolygonShape(world, ground, &sd, &slab);
}

static m2World* BuildPyramid(int32_t rows)
{
    m2World* world = MakeWorld(rows * (rows + 1) / 2 + 1, 0, 0);
    AddGround(world, 2.0f * (float)rows + 10.0f);
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.friction = 0.6f;
    for (int32_t i = 0; i < rows; ++i)
    {
        for (int32_t j = i; j < rows; ++j)
        {
            m2BodyDef bd = m2DefaultBodyDef();
            bd.type = m2_dynamicBody;
            bd.position = (m2Pos2){(double)j - 0.5 * (double)(rows + i), 0.55 + 1.05 * (double)i};
            NewPolygonShape(world, NewBody(world, &bd), &sd, &box);
        }
    }
    return world;
}

static m2World* ScenePyramid15(void)
{
    return BuildPyramid(15);
}

static m2World* ScenePyramid30(void)
{
    return BuildPyramid(30);
}

// A revolute chain hanging from a static anchor.
static m2World* BuildChain(int32_t links, float halfLength, float density)
{
    m2World* world = MakeWorld(links + 1, links, 0);
    m2BodyDef ad = m2DefaultBodyDef();
    ad.position = (m2Pos2){0.0, 20.0};
    m2BodyId prev = NewBody(world, &ad);
    m2Polygon link = m2MakeBox(halfLength, 0.125f);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.density = density;
    sd.friction = 0.2f;
    for (int32_t i = 0; i < links; ++i)
    {
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = m2_dynamicBody;
        bd.position = (m2Pos2){(double)halfLength * (double)(2 * i + 1), 20.0};
        m2BodyId body = NewBody(world, &bd);
        NewPolygonShape(world, body, &sd, &link);
        m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
        jd.bodyIdA = prev;
        jd.bodyIdB = body;
        jd.localAnchorA = i == 0 ? (m2Vec2){0.0f, 0.0f} : (m2Vec2){halfLength, 0.0f};
        jd.localAnchorB = (m2Vec2){-halfLength, 0.0f};
        NewRevoluteJoint(world, &jd);
        prev = body;
    }
    return world;
}

static m2World* SceneChain30(void)
{
    return BuildChain(30, 0.5f, 20.0f);
}

static m2World* SceneChain2000(void)
{
    return BuildChain(2000, 0.25f, 1.0f);
}

// Forty motorized windmills and forty limited swing arms.
static m2World* SceneJointFarm(void)
{
    m2World* world = MakeWorld(160, 80, 0);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t i = 0; i < 40; ++i)
    {
        double x = 4.0 * (double)i;
        m2BodyDef td = m2DefaultBodyDef();
        td.position = (m2Pos2){x, 5.0};
        m2BodyId tower = NewBody(world, &td);
        m2BodyDef wd = m2DefaultBodyDef();
        wd.type = m2_dynamicBody;
        wd.position = (m2Pos2){x, 5.0};
        m2BodyId blade = NewBody(world, &wd);
        m2Polygon bar = m2MakeBox(1.0f, 0.08f);
        NewPolygonShape(world, blade, &sd, &bar);
        m2RevoluteJointDef mill = m2DefaultRevoluteJointDef();
        mill.bodyIdA = tower;
        mill.bodyIdB = blade;
        mill.enableMotor = true;
        mill.motorSpeed = 2.5f;
        mill.maxMotorEffort = 30.0f;
        NewRevoluteJoint(world, &mill);

        m2BodyDef pd = m2DefaultBodyDef();
        pd.position = (m2Pos2){x + 2.0, 8.0};
        m2BodyId pivot = NewBody(world, &pd);
        m2BodyDef rd = m2DefaultBodyDef();
        rd.type = m2_dynamicBody;
        rd.position = (m2Pos2){x + 2.6, 8.0};
        m2BodyId rod = NewBody(world, &rd);
        m2Polygon rodBox = m2MakeBox(0.6f, 0.05f);
        NewPolygonShape(world, rod, &sd, &rodBox);
        m2RevoluteJointDef swing = m2DefaultRevoluteJointDef();
        swing.bodyIdA = pivot;
        swing.bodyIdB = rod;
        swing.localAnchorB = (m2Vec2){-0.6f, 0.0f};
        swing.enableLimit = true;
        swing.lowerAngle = -0.6f;
        swing.upperAngle = 0.6f;
        NewRevoluteJoint(world, &swing);
    }
    return world;
}

// One part of a doll: a box that meets the ground but none of its own doll.
static m2BodyId AddPart(m2World* world, int32_t doll, m2Pos2 at, float halfWidth, float halfHeight)
{
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    bd.position = at;
    bd.enableSleep = false;
    m2BodyId body = NewBody(world, &bd);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.groupIndex = -1 - doll;
    m2Polygon box = m2MakeBox(halfWidth, halfHeight);
    NewPolygonShape(world, body, &sd, &box);
    return body;
}

// A joint of a doll: b hangs at a's anchor, within angle of its pose, which a soft spring
// draws it to.
static void AddHinge(m2World* world, m2BodyId a, m2BodyId b, m2Vec2 anchorA, m2Vec2 anchorB,
                     float angle)
{
    m2RevoluteJointDef jd = m2DefaultRevoluteJointDef();
    jd.bodyIdA = a;
    jd.bodyIdB = b;
    jd.localAnchorA = anchorA;
    jd.localAnchorB = anchorB;
    jd.enableLimit = true;
    jd.lowerAngle = -angle;
    jd.upperAngle = angle;
    jd.enableSpring = true;
    jd.springHertz = 2.0f;
    jd.springDampingRatio = 0.5f;
    NewRevoluteJoint(world, &jd);
}

// A hundred ragdolls of ten parts that fall on the ground and on each other.
static m2World* SceneRagdolls(void)
{
    m2World* world = MakeWorld(1001, 900, 0);
    AddGround(world, 60.0f);
    for (int32_t k = 0; k < 100; ++k)
    {
        double x = 3.0 * (double)(k % 25) - 36.0;
        double y = 2.5 + 3.0 * (double)(k / 25);
        m2BodyId torso = AddPart(world, k, (m2Pos2){x, y}, 0.2f, 0.35f);
        m2BodyId head = AddPart(world, k, (m2Pos2){x, y + 0.55}, 0.15f, 0.15f);
        AddHinge(world, torso, head, (m2Vec2){0.0f, 0.38f}, (m2Vec2){0.0f, -0.17f}, 0.5f);
        for (int32_t s = -1; s <= 1; s += 2)
        {
            double side = (double)s;
            float to = (float)s;
            m2BodyId arm = AddPart(world, k, (m2Pos2){x + 0.45 * side, y + 0.25}, 0.2f, 0.06f);
            m2BodyId hand = AddPart(world, k, (m2Pos2){x + 0.85 * side, y + 0.25}, 0.2f, 0.05f);
            m2BodyId thigh = AddPart(world, k, (m2Pos2){x + 0.12 * side, y - 0.6}, 0.08f, 0.23f);
            m2BodyId shin = AddPart(world, k, (m2Pos2){x + 0.12 * side, y - 1.08}, 0.07f, 0.23f);
            m2Vec2 in = {-0.2f * to, 0.0f};
            m2Vec2 out = {0.2f * to, 0.0f};
            m2Vec2 above = {0.0f, 0.24f};
            AddHinge(world, torso, arm, (m2Vec2){0.25f * to, 0.25f}, in, 1.2f);
            AddHinge(world, arm, hand, out, in, 1.5f);
            AddHinge(world, torso, thigh, (m2Vec2){0.12f * to, -0.36f}, above, 0.8f);
            AddHinge(world, thigh, shin, (m2Vec2){0.0f, -0.24f}, above, 1.2f);
        }
    }
    return world;
}

// Nets of balls 30 cm apart, hung from every eighth ball of the top row by rods, or by
// springs that give up to a fifth.
static m2World* BuildNets(int32_t nets, int32_t wide, int32_t high, bool springs)
{
    int32_t each = wide * high;
    m2World* world = MakeWorld(nets * each, nets * 2 * each, 0);
    m2ShapeDef sd = m2DefaultShapeDef();
    sd.groupIndex = -1;
    m2Circle ball = {{0.0f, 0.0f}, 0.1f};
    m2BodyId bodies[1000];
    for (int32_t i = 0; i < nets * each; ++i)
    {
        int32_t x = i % wide;
        int32_t y = i % each / wide;
        // A rope of one ball a row starts level, and swings down.
        double level = wide == 1 ? 0.3 * (double)y : 0.0;
        m2BodyDef bd = m2DefaultBodyDef();
        bd.type = y == 0 && x % 8 == 0 ? m2_staticBody : m2_dynamicBody;
        bd.position = (m2Pos2){4.0 * (double)(i / each) + 0.3 * (double)x + level,
                               wide == 1 ? 40.0 : 40.0 - 0.3 * (double)y};
        bd.enableSleep = false;
        bodies[i] = NewBody(world, &bd);
        NewCircleShape(world, bodies[i], &sd, &ball);
        m2DistanceJointDef jd = m2DefaultDistanceJointDef();
        jd.bodyIdB = bodies[i];
        jd.length = 0.3f;
        jd.enableSpring = springs;
        jd.springHertz = 8.0f;
        jd.springDampingRatio = 0.3f;
        jd.maxLength = springs ? 0.36f : 0.0f;
        if (x > 0)
        {
            jd.bodyIdA = bodies[i - 1];
            NewDistanceJoint(world, &jd);
        }
        if (y > 0)
        {
            jd.bodyIdA = bodies[i - wide];
            NewDistanceJoint(world, &jd);
        }
    }
    return world;
}

// Ten ropes of a hundred rods.
static m2World* SceneRopes(void)
{
    return BuildNets(10, 1, 100, false);
}

// A cloth of a thousand balls on springs.
static m2World* SceneCloth(void)
{
    return BuildNets(1, 40, 25, true);
}

// A block of water particles poured into a box.
static m2World* SceneWater(void)
{
    m2World* world = MakeWorld(4, 0, 2048);
    AddGround(world, 12.0f);
    m2ShapeDef sd = m2DefaultShapeDef();
    for (int32_t side = -1; side <= 1; side += 2)
    {
        m2BodyDef wd = m2DefaultBodyDef();
        wd.position = (m2Pos2){6.0 * (double)side, 4.0};
        m2Polygon wall = m2MakeBox(0.25f, 5.0f);
        NewPolygonShape(world, NewBody(world, &wd), &sd, &wall);
    }
    for (int32_t i = 0; i < 2000; ++i)
    {
        m2Pos2 p = {-4.0 + 0.2 * (double)(i % 40), 1.0 + 0.2 * (double)(i / 40)};
        EmitParticle(world, p, (m2Vec2){0.0f, 0.0f}, 0);
    }
    return world;
}

static const BenchScene kScenes[] = {
    {"pyramid15", ScenePyramid15, 600, 1.0f},  {"pyramid30", ScenePyramid30, 600, 1.0f},
    {"chain30", SceneChain30, 1200, 50.0f},    {"chain2000", SceneChain2000, 120, 50.0f},
    {"jointfarm", SceneJointFarm, 300, 20.0f}, {"water", SceneWater, 300, 50.0f},
    {"ragdolls", SceneRagdolls, 60, 50.0f},    {"ropes", SceneRopes, 60, 50.0f},
    {"cloth", SceneCloth, 60, 50.0f},
};

float BenchMaxBodySpeed(m2World* world)
{
    m2BodyId bodies[4096];
    int32_t count = m2World_GetBodies(world, bodies, 4096);
    float best = 0.0f;
    for (int32_t i = 0; i < count && i < 4096; ++i)
    {
        m2Vec2 v = m2Body_GetLinearVelocity(world, bodies[i]);
        float speed = sqrtf(v.x * v.x + v.y * v.y);
        best = speed > best ? speed : best;
    }
    return best;
}

const BenchScene* BenchScenes(int32_t* count)
{
    *count = (int32_t)(sizeof(kScenes) / sizeof(kScenes[0]));
    return kScenes;
}
