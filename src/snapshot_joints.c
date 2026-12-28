// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joints of an incoming snapshot: what each kind keeps in the fields it
// uses, and that the others hold what a create leaves there. The hash covers
// every field, so a value nobody reads would still tell two worlds apart.

#include "snapshot_joints.h"

#include "joint.h"
#include "snapshot_read.h"

#include "maul2d/base.h"

// The fields a joint's kind gives its own meaning, as one joint holds
// them. The state table has already put every one of them in the float
// range.
typedef struct JointFields
{
    uint8_t type;
    float length;
    float lower;
    float upper;
    float reference;
    float correction; // jointDamping
} JointFields;

// The motor and limit kinds keep angle limits (revolute) or translation
// limits (prismatic, wheel) in lower and upper.
M2_NODISCARD static bool LimitsValid(const JointFields* f)
{
    if (f->type == (uint8_t)m2_revoluteJoint)
    {
        return m2ValidAngle(f->lower) && m2ValidAngle(f->upper);
    }
    return m2ValidReach(f->lower) && m2ValidReach(f->upper);
}

// What each kind keeps in the fields it overloads, by the validators its
// def and setters use, or by what the step itself writes there. Ranges
// only, not the order of a pair: a range out of order stays bounded.
// Accumulated state the step grows without a bound (a gear's phase in
// reference, a ratchet's angle and tooth in upper and lower) stays any
// finite value, so every snapshot a world writes restores.
M2_NODISCARD static bool JointKindValid(const JointFields* f)
{
    switch ((m2JointType)f->type)
    {
    case m2_distanceJoint:
        // A rest length set or taken from the anchors; a range from 0, open
        // above when it has no maximum.
        return m2ValidSpan(f->length) && m2ValidReach(f->lower) && f->lower >= 0.0f &&
               ((m2ValidReach(f->upper) && f->upper >= 0.0f) || f->upper == M2_OPEN_LENGTH);
    case m2_revoluteJoint:
    case m2_prismaticJoint:
        return LimitsValid(f) && m2ValidAngle(f->reference);
    case m2_wheelJoint:
        return LimitsValid(f);
    case m2_weldJoint:
        return m2ValidAngle(f->reference);
    case m2_motorJoint:
        // The force budget in length, the angular offset in reference.
        return m2ValidMaxForce(f->length) && m2ValidAngle(f->reference) &&
               m2ValidFraction(f->correction);
    case m2_mouseJoint:
        return m2ValidMaxForce(f->length);
    case m2_gearJoint:
        return m2ValidRatio(f->length);
    case m2_pulleyJoint:
        // The ratio in length, the rope total (one side plus ratio times
        // the other) in reference.
        return m2ValidRatio(f->length) && f->length > 0.0f &&
               m2WithinF(f->reference, 0.0f, (1.0f + f->length) * 2.0f * (float)M2_REACH_LIMIT);
    case m2_ratchetJoint:
        // The tooth pitch in length, its phase in reference.
        return m2ValidRatchetTooth(f->length) && m2ValidAngle(f->reference);
    case m2_filterJoint:
        return true;
    }
    return false;
}

// Kinds, one bit each.
#define KIND(type) (1u << m2_##type##Joint)
#define ALL_KINDS  ((1u << (m2_ratchetJoint + 1)) - 1u) // the last one's
// Those with rows for a point or an offset across two axes, for an angle or
// a motor, and for two ends of a range.
#define POINT_KINDS                                                                                \
    (KIND(revolute) | KIND(prismatic) | KIND(wheel) | KIND(weld) | KIND(motor) | KIND(mouse))
#define RANGE_KINDS (M2_MOTOR_LIMIT_KINDS | KIND(distance))

#define MOST_WORDS 4
#define ONE_BITS   0x3F800000u // 1.0f

// Words of a joint's fields that only some kinds use.
typedef struct SharedField
{
    m2StateColumn column; // of up to MOST_WORDS words a joint
    int32_t first;        // of them, the first this entry is about
    int32_t count;
    uint32_t users;  // kinds
    uint32_t unused; // each word's bits in a joint of any other kind
} SharedField;

M2_NODISCARD static bool UnusedAsCreated(const SharedField* field, int32_t joint, uint32_t kind)
{
    if ((field->users & kind) != 0)
    {
        return true;
    }
    uint32_t words[MOST_WORDS] = {0};
    M2_ASSERT(field->column.elementSize <= sizeof(words));
    ReadCell(field->column, joint, words, field->column.elementSize);
    uint32_t off = 0;
    for (int32_t k = field->first; k < field->first + field->count; ++k)
    {
        off |= words[k] ^ field->unused;
    }
    return off == 0;
}

// The switches a kind stores. What a prepare adds lives for its step only.
static uint8_t StoredFlags(uint32_t kind)
{
    uint32_t flags = (M2_MOTOR_LIMIT_KINDS & kind) != 0 ? M2_JOINT_MOTOR | M2_JOINT_LIMIT : 0u;
    if ((M2_SPRING_KINDS & kind) != 0)
    {
        flags |= kind == KIND(distance) ? M2_JOINT_ROPE : M2_JOINT_SPRING;
    }
    return (uint8_t)flags;
}

// A field no kind leaves alone has no entry: the slots, the break limits and
// the user data. A new use of a field must add its kind here, or the kind's
// own snapshots are refused.
M2_NODISCARD static bool CheckUnusedFields(const m2World* world, const m2StateBlock* in)
{
    const SharedField fields[] = {
        {M2_IN(joints.jointLocalAnchorA), 0, 2,
         ALL_KINDS & ~(KIND(motor) | KIND(mouse) | KIND(filter)), 0},
        {M2_IN(joints.jointLocalAnchorB), 0, 2, ALL_KINDS & ~(KIND(motor) | KIND(filter)), 0},
        {M2_IN(joints.jointLength), 0, 1,
         KIND(distance) | KIND(motor) | KIND(mouse) | KIND(gear) | KIND(pulley) | KIND(ratchet), 0},
        {M2_IN(joints.jointHertz), 0, 1, M2_FIRST_PAIR_KINDS, 0},
        {M2_IN(joints.jointDamping), 0, 1, M2_FIRST_PAIR_KINDS | KIND(motor), 0},
        {M2_IN(joints.jointHertz2), 0, 1, M2_SECOND_PAIR_KINDS, 0},
        {M2_IN(joints.jointDamping2), 0, 1, M2_SECOND_PAIR_KINDS, 0},
        {M2_IN(joints.jointLimitHertz), 0, 1, M2_MOTOR_LIMIT_KINDS, 0},
        {M2_IN(joints.jointLimitDamping), 0, 1, M2_MOTOR_LIMIT_KINDS, 0},
        {M2_IN(joints.jointMotorSpeed), 0, 1, M2_MOTOR_LIMIT_KINDS, 0},
        {M2_IN(joints.jointMaxMotor), 0, 1, M2_MAX_MOTOR_KINDS, 0},
        {M2_IN(joints.jointLower), 0, 1, RANGE_KINDS | KIND(ratchet), 0},
        {M2_IN(joints.jointUpper), 0, 1, RANGE_KINDS | KIND(ratchet), 0},
        {M2_IN(joints.jointLocalAxisA), 0, 1, KIND(prismatic) | KIND(wheel) | KIND(motor),
         ONE_BITS},
        {M2_IN(joints.jointLocalAxisA), 1, 1, KIND(prismatic) | KIND(wheel) | KIND(motor), 0},
        {M2_IN(joints.jointRefAngle), 0, 1,
         ALL_KINDS & ~(KIND(distance) | KIND(wheel) | KIND(mouse) | KIND(filter)), 0},
        {M2_IN(joints.jointTargets), 0, 4, KIND(mouse) | KIND(pulley), 0},
        {M2_IN(joints.jointTargetsB), 0, 4, KIND(pulley), 0},
        {M2_IN(joints.jointImpulse), 0, 1, ALL_KINDS & ~KIND(filter), 0},
        {M2_IN(joints.jointImpulse), 1, 1, POINT_KINDS, 0},
        {M2_IN(joints.jointMotorImpulse), 0, 1, POINT_KINDS, 0},
        {M2_IN(joints.jointLowerImpulse), 0, 1, RANGE_KINDS, 0},
        {M2_IN(joints.jointUpperImpulse), 0, 1, RANGE_KINDS, 0},
        {M2_IN(joints.jointSpringImpulse), 0, 1, KIND(revolute) | KIND(prismatic), 0},
    };
    m2StateColumn alive = M2_IN(joints.jointAlive);
    m2StateColumn types = M2_IN(joints.jointType);
    m2StateColumn flags = M2_IN(joints.jointFlags);
    m2StateColumn collide = M2_IN(joints.jointCollide);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if (ReadU8(alive, j) == 0)
        {
            continue;
        }
        uint32_t kind = 1u << ReadU8(types, j); // a kind there is: JointKindValid
        if ((ReadU8(flags, j) & ~StoredFlags(kind)) != 0 ||
            (kind == KIND(filter) && ReadU8(collide, j) != 0))
        {
            return false;
        }
        for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f)
        {
            if (!UnusedAsCreated(&fields[f], j, kind))
            {
                return false;
            }
        }
    }
    return true;
}

// A live joint joins two live bodies and keeps in its fields what its kind
// can.
bool m2SnapshotCheckJoints(const m2World* world, const m2StateBlock* in)
{
    m2StateColumn bodyAlive = M2_IN(bodies.alive);
    m2StateColumn jointAlive = M2_IN(joints.jointAlive);
    m2StateColumn bodyA = M2_IN(joints.jointBodyA);
    m2StateColumn bodyB = M2_IN(joints.jointBodyB);
    m2StateColumn types = M2_IN(joints.jointType);
    m2StateColumn lengths = M2_IN(joints.jointLength);
    m2StateColumn lowers = M2_IN(joints.jointLower);
    m2StateColumn uppers = M2_IN(joints.jointUpper);
    m2StateColumn references = M2_IN(joints.jointRefAngle);
    m2StateColumn dampings = M2_IN(joints.jointDamping);
    for (int32_t j = 0; j < Held(in, m2_extent_joint); ++j)
    {
        if (ReadU8(jointAlive, j) == 0)
        {
            continue;
        }
        int32_t a = ReadI32(bodyA, j);
        int32_t b = ReadI32(bodyB, j);
        int32_t bodies = Held(in, m2_extent_body);
        if (!InPool(a, bodies) || !InPool(b, bodies) || ReadU8(bodyAlive, a) == 0 ||
            ReadU8(bodyAlive, b) == 0)
        {
            return false;
        }
        JointFields fields = {ReadU8(types, j),   ReadF32(lengths, j),    ReadF32(lowers, j),
                              ReadF32(uppers, j), ReadF32(references, j), ReadF32(dampings, j)};
        if (!JointKindValid(&fields))
        {
            return false;
        }
    }
    return CheckUnusedFields(world, in);
}
