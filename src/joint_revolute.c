// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2022 Erin Catto (Box2D)
//
// The revolute joint: a pinned point with optional angular spring,
// motor and angle limits.
//
// Follows Box2D v3's revolute_joint.c.
// Theirs: the rows and their order: spring, motor, limits, point.
// Ours: rows as data that one solver takes, the bounds on every impulse
// and speed, soft limits, and the create call.
// Their license is in LICENSES/MIT-box2d.txt.

#include "body.h"
#include "broadphase.h"
#include "fpenv.h"
#include "joint.h"
#include "joint_solver.h"
#include "journal.h"
#include "object_ids.h"
#include "solver_base.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

m2RevoluteJointDef m2DefaultRevoluteJointDef(void)
{
    m2RevoluteJointDef def;
    memset(&def, 0, sizeof(def));
    def.internalValue = M2_RJOINT_COOKIE;
    return def;
}

// The def contract: finite values, non-negative gains and budgets,
// ordered ranges.
static m2Result DefCheck(const m2RevoluteJointDef* def)
{
    m2Result result =
        m2BothChecks(m2CheckLocalVec2(def->localAnchorA), m2CheckLocalVec2(def->localAnchorB));
    result = m2BothChecks(result, m2CheckRate(def->constraintHertz));
    result = m2BothChecks(result, m2CheckCoefficient(def->constraintDampingRatio));
    result = m2BothChecks(result, m2CheckRate(def->springHertz));
    result = m2BothChecks(result, m2CheckCoefficient(def->springDampingRatio));
    result = m2BothChecks(result, m2CheckSpeed(def->motorSpeed));
    result = m2BothChecks(result, m2CheckMaxForce(def->maxMotorEffort));
    result = m2BothChecks(result, m2CheckAngle(def->lowerAngle));
    result = m2BothChecks(result, m2CheckAngle(def->upperAngle));
    result = m2BothChecks(result, m2CheckRate(def->limitHertz));
    result = m2BothChecks(result, m2CheckCoefficient(def->limitDampingRatio));
    return m2BothChecks(result, m2CheckValid(!(def->lowerAngle > def->upperAngle)));
}

// The create record holds the def's fields and zero bytes between them:
// copied field by field into the zeroed record, so no padding of the
// caller's struct reaches the tape.
static void RecordRevoluteJointDef(m2RevoluteJointDef* out, const m2RevoluteJointDef* def)
{
    out->bodyIdA = def->bodyIdA;
    out->bodyIdB = def->bodyIdB;
    out->localAnchorA = def->localAnchorA;
    out->localAnchorB = def->localAnchorB;
    out->constraintHertz = def->constraintHertz;
    out->constraintDampingRatio = def->constraintDampingRatio;
    out->springHertz = def->springHertz;
    out->springDampingRatio = def->springDampingRatio;
    out->enableSpring = def->enableSpring;
    out->enableMotor = def->enableMotor;
    out->motorSpeed = def->motorSpeed;
    out->maxMotorEffort = def->maxMotorEffort;
    out->enableLimit = def->enableLimit;
    out->lowerAngle = def->lowerAngle;
    out->upperAngle = def->upperAngle;
    out->userData = def->userData;
    out->enableConnectedCollision = def->enableConnectedCollision;
    out->internalValue = def->internalValue;
    out->limitHertz = def->limitHertz;
    out->limitDampingRatio = def->limitDampingRatio;
}

static M2_NOINLINE m2Result CreateRevoluteJointWorker(m2World* world, const m2RevoluteJointDef* def,
                                                      m2JointId* jointOut)
{
    if (jointOut == NULL)
    {
        return m2Refuse(world, m2_errorInvalid);
    }
    *jointOut = m2_nullJointId;
    m2Result writer = m2CheckWriter(world);
    if (writer != m2_success)
    {
        return writer;
    }
    if (def == NULL || def->internalValue != M2_RJOINT_COOKIE)
    {
        return m2Refuse(world, m2_errorInvalid);
    }
    m2Result checked = DefCheck(def);
    if (checked != m2_success)
    {
        return m2Refuse(world, checked);
    }
    int32_t bodyA = m2BodySlot(world, def->bodyIdA);
    int32_t bodyB = m2BodySlot(world, def->bodyIdB);
    if (bodyA < 0 || bodyB < 0)
    {
        return m2Refuse(world, m2_errorStale);
    }
    if (bodyA == bodyB)
    {
        return m2Refuse(world, m2_errorInvalid);
    }
    int32_t index = m2AllocateJoint(world);
    if (index < 0)
    {
        return m2Refuse(world, m2_errorCapacity);
    }
    m2JointId jointId =
        m2FinishJoint(world, index, (uint8_t)m2_revoluteJoint, bodyA, bodyB, def->localAnchorA,
                      def->localAnchorB, 0.0f, def->constraintHertz, def->constraintDampingRatio);
    world->joints.jointUserData[index] = def->userData;
    world->joints.jointCollide[index] = def->enableConnectedCollision ? 1 : 0;
    if (def->enableConnectedCollision == false)
    {
        m2RefilterJointedBodies(world, bodyA, bodyB);
    }
    world->joints.jointFlags[index] = (def->enableMotor ? M2_JOINT_MOTOR : 0u) |
                                      (def->enableLimit ? M2_JOINT_LIMIT : 0u) |
                                      (def->enableSpring ? M2_JOINT_SPRING : 0u);
    world->joints.jointMotorSpeed[index] = def->motorSpeed;
    world->joints.jointMaxMotor[index] = def->maxMotorEffort;
    world->joints.jointLower[index] = def->lowerAngle;
    world->joints.jointUpper[index] = def->upperAngle;
    world->joints.jointLimitHertz[index] = def->limitHertz;
    world->joints.jointLimitDamping[index] = def->limitDampingRatio;
    world->joints.jointRefAngle[index] =
        m2RelativeJointAngle(world->bodies.transforms[bodyA].q, world->bodies.transforms[bodyB].q);
    world->joints.jointHertz2[index] = def->springHertz;
    world->joints.jointDamping2[index] = def->springDampingRatio;
    if (world->recorder.journalActive != 0)
    {
        m2OpCreateRevoluteJoint record;
        memset(&record, 0, sizeof(record));
        RecordRevoluteJointDef(&record.def, def);
        record.expected = jointId;
        m2JournalRecord(world, m2_opCreateRevoluteJoint, &record, (int32_t)sizeof(record));
    }
    *jointOut = jointId;
    return m2_success;
}

m2Result m2CreateRevoluteJoint(m2World* world, const m2RevoluteJointDef* def, m2JointId* jointOut)
{
    uint64_t env = m2FloatEnvEnter();
    m2Result result = CreateRevoluteJointWorker(world, def, jointOut);
    m2FloatEnvLeave(env);
    return result;
}

// --- Solver ---------------------------------------------------------------
//
// The angle row carries the spring (springImpulse), the motor
// (motorImpulse) and both limits; two point rows pin the anchors
// (impulse).

static void PrepareRevolute(m2World* world, m2JointConstraint* c, const m2JointFrame* f)
{
    int32_t j = f->joint;
    c->angularSpring = (c->flags & M2_JOINT_SPRING) != 0 && world->joints.jointHertz2[j] > 0.0f;
    if (c->angularSpring)
    {
        c->spring = m2MakeSoft(world->joints.jointHertz2[j], world->joints.jointDamping2[j], f->h);
    }
}

static void WarmStartRevolute(const m2JointConstraint* c, const m2JointPose* pose, m2JointBodies* b)
{
    m2JointRow turn = m2TurnRow();
    m2PushRow(&turn, b, c->springImpulse + c->motorImpulse);
    m2WarmStartLimits(c, &turn, b);
    m2PushPointPair(pose->armA, pose->armB, b, c->impulse);
}

static void SolveRevolute(m2JointConstraint* c, const m2JointPose* pose, m2JointBodies* b,
                          const m2JointPass* pass)
{
    m2JointRow turn = m2TurnRow();
    bool limited = (c->flags & M2_JOINT_LIMIT) != 0;
    float angle = c->angularSpring || limited ? m2PoseAngle(c, pose) : 0.0f;
    if (c->angularSpring)
    {
        m2SolveRow(&turn, b, m2SpringDrive(c->spring, angle), &c->springImpulse, -M2_ROW_FREE,
                   M2_ROW_FREE);
    }
    if ((c->flags & M2_JOINT_MOTOR) != 0)
    {
        m2SolveRow(&turn, b, m2RigidDrive(-c->motorSpeed), &c->motorImpulse, -c->maxMotorImpulse,
                   c->maxMotorImpulse);
    }
    if (limited)
    {
        m2SolveLimits(c, &turn, angle, c->soft, b, pass);
    }
    m2Vec2 gap = pass->biased ? m2PoseGap(c, pose) : (m2Vec2){0.0f, 0.0f};
    m2RowDrive x = m2HeldDrive(c->soft, gap.x, pass->biased);
    m2RowDrive y = m2HeldDrive(c->soft, gap.y, pass->biased);
    m2SolvePointPair(pose->armA, pose->armB, b, (m2Vec2){x.bias, y.bias}, x, &c->impulse,
                     M2_ROW_FREE);
}

static void RevoluteReaction(const m2World* world, int32_t j, float invH, float* force,
                             float* torque)
{
    // The point rows are the linear load; spring, motor and limits the torque.
    m2Vec2 impulse = world->joints.jointImpulse[j];
    float axial = world->joints.jointSpringImpulse[j] + world->joints.jointMotorImpulse[j] +
                  world->joints.jointLowerImpulse[j] - world->joints.jointUpperImpulse[j];
    *force = sqrtf(impulse.x * impulse.x + impulse.y * impulse.y) * invH;
    *torque = m2AbsF(axial) * invH;
}

const m2JointKind m2_revoluteJointKind = {PrepareRevolute, WarmStartRevolute, SolveRevolute,
                                          RevoluteReaction};
