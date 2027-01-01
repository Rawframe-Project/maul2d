// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's state table and the walks that allocate, free and hash it.
// The table order is the snapshot byte order; state_block.c writes and
// reads the snapshot itself.

#include "world_state.h"

#include "contact_solver.h"
#include "joint_solver.h"
#include "state_checks.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <stdckdint.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define M2_STATE_ARRAY(field, type, ext, extraElements, stateFlags)                                \
    {(uint32_t)offsetof(m2World, field),                                                           \
     (uint32_t)sizeof(type),                                                                       \
     m2_extent_##ext,                                                                              \
     extraElements,                                                                                \
     (uint8_t)((stateFlags) | M2_STATE_POINTER),                                                   \
     m2_check_none,                                                                                \
     m2_extent_one}
#define M2_STATE_CHECKED(field, type, ext, extraElements, stateFlags, checkKind, rangeExtent)      \
    {(uint32_t)offsetof(m2World, field),                                                           \
     (uint32_t)sizeof(type),                                                                       \
     m2_extent_##ext,                                                                              \
     extraElements,                                                                                \
     (uint8_t)((stateFlags) | M2_STATE_POINTER),                                                   \
     m2_check_##checkKind,                                                                         \
     m2_extent_##rangeExtent}
#define M2_STATE_BYTES(field, bytes, ext, stateFlags)                                              \
    {(uint32_t)offsetof(m2World, field),         (uint32_t)(bytes), m2_extent_##ext, 0,            \
     (uint8_t)((stateFlags) | M2_STATE_POINTER), m2_check_none,     m2_extent_one}
#define M2_STATE_INLINE(field, stateFlags)                                                         \
    {(uint32_t)offsetof(m2World, field),                                                           \
     (uint32_t)sizeof(((m2World*)0)->field),                                                       \
     m2_extent_one,                                                                                \
     0,                                                                                            \
     (uint8_t)(stateFlags),                                                                        \
     m2_check_none,                                                                                \
     m2_extent_one}
#define M2_STATE_INLINE_CHECKED(field, stateFlags, checkKind, rangeExtent)                         \
    {(uint32_t)offsetof(m2World, field),                                                           \
     (uint32_t)sizeof(((m2World*)0)->field),                                                       \
     m2_extent_one,                                                                                \
     0,                                                                                            \
     (uint8_t)(stateFlags),                                                                        \
     m2_check_##checkKind,                                                                         \
     m2_extent_##rangeExtent}

static const m2StateArray s_state[] = {
    // Snapshot state, in snapshot byte order: the world scalars and the
    // pool cursors first, each checked before any byte lands.
    M2_STATE_INLINE(stepCount, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_INLINE_CHECKED(gravity, M2_STATE_SNAPSHOT | M2_STATE_HASH, acceleration, one),
    M2_STATE_INLINE_CHECKED(windVelocity, M2_STATE_SNAPSHOT | M2_STATE_HASH, speed, one),
    M2_STATE_INLINE_CHECKED(windLinearDrag, M2_STATE_SNAPSHOT | M2_STATE_HASH, rate, one),
    M2_STATE_INLINE_CHECKED(bodies.maxBodyIndex, M2_STATE_SNAPSHOT, count, body),
    M2_STATE_INLINE_CHECKED(bodies.freeHead, M2_STATE_SNAPSHOT, cursor, body),
    M2_STATE_INLINE_CHECKED(bodies.freeTail, M2_STATE_SNAPSHOT, cursor, body),
    M2_STATE_INLINE_CHECKED(bodies.freeCount, M2_STATE_SNAPSHOT, count, body),
    M2_STATE_INLINE_CHECKED(bodies.retiredCount, M2_STATE_SNAPSHOT, count, body),
    M2_STATE_INLINE_CHECKED(shapes.maxShapeIndex, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(shapes.shapeFreeHead, M2_STATE_SNAPSHOT, cursor, shape),
    M2_STATE_INLINE_CHECKED(shapes.shapeFreeTail, M2_STATE_SNAPSHOT, cursor, shape),
    M2_STATE_INLINE_CHECKED(shapes.shapeFreeCount, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(shapes.shapeRetiredCount, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(broadphase.movedCount, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(contacts.pairCount, M2_STATE_SNAPSHOT, count, pair),
    // The end events of touching pairs a destroy or a disable ended
    // between steps, which the next step delivers: a snapshot taken in
    // between carries them, so the steps after its restore deliver them too.
    M2_STATE_INLINE_CHECKED(events.pendingEndCount, M2_STATE_SNAPSHOT, count, pair),
    M2_STATE_INLINE_CHECKED(events.pendingSensorEndCount, M2_STATE_SNAPSHOT, count, pair),
    M2_STATE_CHECKED(bodies.transforms, m2Transform, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     transform, one),
    M2_STATE_CHECKED(bodies.linearVelocities, m2Vec2, body, 1, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     speed, one),
    M2_STATE_CHECKED(bodies.angularVelocities, float, body, 1, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     speed, one),
    M2_STATE_CHECKED(bodies.gravityScales, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     gravityScale, one),
    M2_STATE_CHECKED(bodies.invMass, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, finite32,
                     one),
    M2_STATE_CHECKED(bodies.invInertia, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, finite32,
                     one),
    M2_STATE_CHECKED(bodies.localCenters, m2Vec2, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, local,
                     one),
    M2_STATE_CHECKED(bodies.asleep, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool, one),
    M2_STATE_CHECKED(bodies.sleepTimes, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, finite32,
                     one),
    M2_STATE_ARRAY(bodies.sleepStreak, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(bodies.bullets, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool,
                     one),
    M2_STATE_ARRAY(bodies.userData, uint64_t, body, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(bodies.types, uint8_t, body, 1, M2_STATE_SNAPSHOT | M2_STATE_HASH, bodyType,
                     one),
    M2_STATE_CHECKED(bodies.alive, uint8_t, bodySlot, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_CHECKED(bodies.bodyShapeHead, int32_t, body, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_NONE | M2_STATE_HASH, indexOrNone, shape),
    M2_STATE_ARRAY(bodies.generations, uint32_t, bodySlot, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(bodies.freeQueue, int32_t, bodyRing, 0, M2_STATE_SNAPSHOT, index, body),
    M2_STATE_CHECKED(shapes.shapeGeometry, m2ShapeGeometry, shape, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH, geometry, one),
    M2_STATE_CHECKED(shapes.shapeDensity, float, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     density, one),
    M2_STATE_CHECKED(shapes.shapeFriction, float, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     coefficient, one),
    M2_STATE_CHECKED(shapes.shapeRestitution, float, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     restitution, one),
    M2_STATE_CHECKED(shapes.shapeTangentSpeed, float, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     speed, one),
    M2_STATE_CHECKED(shapes.shapeRollingResistance, float, shape, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH, coefficient, one),
    M2_STATE_CHECKED(shapes.shapeOneWay, m2OneWay, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     oneWay, one),
    M2_STATE_ARRAY(shapes.shapeUserData, uint64_t, shape, 0, M2_STATE_SNAPSHOT),
    M2_STATE_ARRAY(shapes.shapeMaterialId, uint64_t, shape, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(shapes.shapeBody, int32_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     indexOrNone, body),
    M2_STATE_CHECKED(shapes.shapeNext, int32_t, shape, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_NONE | M2_STATE_HASH, indexOrNone, shape),
    M2_STATE_CHECKED(shapes.shapeAlive, uint8_t, shapeSlot, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_ARRAY(shapes.shapeGenerations, uint32_t, shapeSlot, 0, M2_STATE_SNAPSHOT),
    M2_STATE_ARRAY(shapes.shapeCategory, uint64_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_ARRAY(shapes.shapeMask, uint64_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_ARRAY(shapes.shapeGroup, int32_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(shapes.shapeSensor, uint8_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool,
                     one),
    M2_STATE_CHECKED(shapes.shapeFreeQueue, int32_t, shapeRing, 0, M2_STATE_SNAPSHOT, index, shape),
    M2_STATE_CHECKED(broadphase.proxyIds, int32_t, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_NONE,
                     indexOrNone, treeNode),
    M2_STATE_CHECKED(broadphase.inMoved, uint8_t, shapeSlot, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     bool, one),
    M2_STATE_CHECKED(broadphase.moved, int32_t, moved, 0, M2_STATE_SNAPSHOT, index, shape),
    M2_STATE_CHECKED(contacts.rests, float, shape, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, local,
                     one),
    M2_STATE_INLINE_CHECKED(joints.maxJointIndex, M2_STATE_SNAPSHOT, count, joint),
    M2_STATE_INLINE_CHECKED(joints.jointFreeHead, M2_STATE_SNAPSHOT, cursor, joint),
    M2_STATE_INLINE_CHECKED(joints.jointFreeTail, M2_STATE_SNAPSHOT, cursor, joint),
    M2_STATE_INLINE_CHECKED(joints.jointFreeCount, M2_STATE_SNAPSHOT, count, joint),
    M2_STATE_INLINE_CHECKED(joints.jointRetiredCount, M2_STATE_SNAPSHOT, count, joint),
    M2_STATE_CHECKED(joints.jointType, uint8_t, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     jointType, one),
    M2_STATE_CHECKED(joints.jointAlive, uint8_t, jointSlot, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_CHECKED(joints.jointBodyA, int32_t, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     indexOrNone, body),
    M2_STATE_CHECKED(joints.jointBodyB, int32_t, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     indexOrNone, body),
    M2_STATE_CHECKED(joints.jointLocalAnchorA, m2Vec2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     local, one),
    M2_STATE_CHECKED(joints.jointLocalAnchorB, m2Vec2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     local, one),
    M2_STATE_CHECKED(joints.jointLength, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite32, one),
    M2_STATE_CHECKED(joints.jointHertz, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, rate,
                     one),
    M2_STATE_CHECKED(joints.jointDamping, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     coefficient, one),
    M2_STATE_CHECKED(joints.jointHertz2, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, rate,
                     one),
    M2_STATE_CHECKED(joints.jointDamping2, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     coefficient, one),
    M2_STATE_CHECKED(joints.jointLimitHertz, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     rate, one),
    M2_STATE_CHECKED(joints.jointLimitDamping, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     coefficient, one),
    M2_STATE_CHECKED(joints.jointImpulse, m2Vec2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     impulse, one),
    M2_STATE_ARRAY(joints.jointFlags, uint8_t, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(joints.jointMotorSpeed, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     speed, one),
    M2_STATE_CHECKED(joints.jointMaxMotor, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     maxForce, one),
    M2_STATE_CHECKED(joints.jointLower, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite32, one),
    M2_STATE_CHECKED(joints.jointUpper, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite32, one),
    M2_STATE_CHECKED(joints.jointLocalAxisA, m2Vec2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     local, one),
    M2_STATE_CHECKED(joints.jointRefAngle, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite32, one),
    M2_STATE_CHECKED(joints.jointMotorImpulse, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     impulse, one),
    M2_STATE_CHECKED(joints.jointLowerImpulse, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     impulse, one),
    M2_STATE_CHECKED(joints.jointUpperImpulse, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     impulse, one),
    M2_STATE_CHECKED(joints.jointSpringImpulse, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     impulse, one),
    M2_STATE_CHECKED(joints.jointBreakForce, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     breakLimit, one),
    M2_STATE_CHECKED(joints.jointCollide, uint8_t, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     bool, one),
    M2_STATE_CHECKED(joints.jointTargets, m2Pos2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite64, one),
    M2_STATE_CHECKED(joints.jointTargetsB, m2Pos2, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     finite64, one),
    M2_STATE_ARRAY(joints.jointUserData, uint64_t, joint, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(joints.jointBreakTorque, float, joint, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     breakLimit, one),
    M2_STATE_ARRAY(joints.jointGenerations, uint32_t, jointSlot, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(joints.jointFreeQueue, int32_t, jointRing, 0, M2_STATE_SNAPSHOT, index, joint),
    M2_STATE_INLINE_CHECKED(chains.maxChainIndex, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(chains.chainFreeHead, M2_STATE_SNAPSHOT, cursor, shape),
    M2_STATE_INLINE_CHECKED(chains.chainFreeTail, M2_STATE_SNAPSHOT, cursor, shape),
    M2_STATE_INLINE_CHECKED(chains.chainFreeCount, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(chains.chainRetiredCount, M2_STATE_SNAPSHOT, count, shape),
    M2_STATE_INLINE_CHECKED(lastInvH, M2_STATE_SNAPSHOT | M2_STATE_HASH, inverseStep, one),
    M2_STATE_INLINE_CHECKED(sleepEnabled, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool, one),
    M2_STATE_CHECKED(bodies.linearDampings, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, rate,
                     one),
    M2_STATE_CHECKED(bodies.angularDampings, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     rate, one),
    M2_STATE_CHECKED(bodies.fixedRotations, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     bool, one),
    M2_STATE_ARRAY(bodies.motionLocks, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(bodies.sleepEnables, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool,
                     one),
    M2_STATE_CHECKED(bodies.sleepThresholds, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     sleepThreshold, one),
    M2_STATE_CHECKED(bodies.forces, m2Vec2, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, force, one),
    M2_STATE_CHECKED(bodies.torques, float, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, force, one),
    M2_STATE_CHECKED(bodies.disabled, uint8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH, bool,
                     one),
    M2_STATE_ARRAY(bodies.dominances, int8_t, body, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(bodies.massOverrides, uint8_t, body, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_CHECKED(shapes.shapeChain, int32_t, shape, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_NONE | M2_STATE_HASH, indexOrNone, chain),
    M2_STATE_CHECKED(chains.chainAlive, uint8_t, chainSlot, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_CHECKED(chains.chainBody, int32_t, chain, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     indexOrNone, body),
    M2_STATE_CHECKED(chains.chainLoop, uint8_t, chain, 0, M2_STATE_SNAPSHOT, bool, one),
    M2_STATE_CHECKED(chains.chainFriction, float, chain, 0, M2_STATE_SNAPSHOT, coefficient, one),
    M2_STATE_CHECKED(chains.chainRestitution, float, chain, 0, M2_STATE_SNAPSHOT, restitution, one),
    M2_STATE_ARRAY(chains.chainGenerations, uint32_t, chainSlot, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(chains.chainFreeQueue, int32_t, chainRing, 0, M2_STATE_SNAPSHOT, index, chain),
    M2_STATE_INLINE_CHECKED(broadphase.trees, M2_STATE_SNAPSHOT, tree, treeNode),
    M2_STATE_CHECKED(broadphase.treeNodes[0], m2TreeNode, treeNode0, 0, M2_STATE_SNAPSHOT, treeNode,
                     treeNode),
    M2_STATE_CHECKED(broadphase.treeNodes[1], m2TreeNode, treeNode1, 0, M2_STATE_SNAPSHOT, treeNode,
                     treeNode),
    M2_STATE_CHECKED(broadphase.treeNodes[2], m2TreeNode, treeNode2, 0, M2_STATE_SNAPSHOT, treeNode,
                     treeNode),
    M2_STATE_CHECKED(contacts.pairKeys, uint64_t, pair, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     pairKey, shape),
    M2_STATE_ARRAY(contacts.pairTouching, uint8_t, pair, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH),
    M2_STATE_CHECKED(contacts.manifolds, m2Manifold, pair, 0, M2_STATE_SNAPSHOT | M2_STATE_HASH,
                     manifold, one),
    M2_STATE_CHECKED(contacts.keptContacts, m2KeptContact, pair, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH, keptContact, one),
    M2_STATE_ARRAY(events.pendingEndEvents, m2ContactEndEvent, contactEnd, 0, M2_STATE_SNAPSHOT),
    M2_STATE_ARRAY(events.pendingSensorEnd, m2SensorEndEvent, sensorEnd, 0, M2_STATE_SNAPSHOT),
    M2_STATE_CHECKED(particles.particlePositions, m2Pos2, particle, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite64, one),
    M2_STATE_CHECKED(particles.particleVelocities, m2Vec2, particle, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, speed, one),
    M2_STATE_CHECKED(particles.particleAlive, uint8_t, particleSlot, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_PARTICLES, bool, one),
    M2_STATE_ARRAY(particles.particleGenerations, uint32_t, particleSlot, 0,
                   M2_STATE_SNAPSHOT | M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleFlags, uint32_t, particle, 0,
                   M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES),
    M2_STATE_CHECKED(particles.particleLifetime, float, particle, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite32, one),
    M2_STATE_ARRAY(particles.particleUserData, uint64_t, particle, 0,
                   M2_STATE_SNAPSHOT | M2_STATE_PARTICLES),
    M2_STATE_CHECKED(particles.particleFreeQueue, int32_t, particleRing, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_PARTICLES, index, particle),
    M2_STATE_INLINE_CHECKED(particles.particleFreeHead, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            cursor, particle),
    M2_STATE_INLINE_CHECKED(particles.particleFreeCount, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            count, particle),
    M2_STATE_INLINE_CHECKED(particles.particleRetiredCount, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            count, particle),
    M2_STATE_INLINE_CHECKED(particles.particleCount, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES, count,
                            particle),
    M2_STATE_INLINE_CHECKED(particles.maxParticleIndex, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            count, particle),
    M2_STATE_CHECKED(particles.particleSpringA, int32_t, particleSpring, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, index, particle),
    M2_STATE_CHECKED(particles.particleSpringB, int32_t, particleSpring, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, index, particle),
    M2_STATE_CHECKED(particles.particleSpringRest, float, particleSpring, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite32, one),
    M2_STATE_INLINE_CHECKED(particles.particleSpringCount, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            count, particleSpring),
    M2_STATE_CHECKED(particles.particleTriadA, int32_t, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, index, particle),
    M2_STATE_CHECKED(particles.particleTriadB, int32_t, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, index, particle),
    M2_STATE_CHECKED(particles.particleTriadC, int32_t, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, index, particle),
    M2_STATE_CHECKED(particles.particleTriadPA, m2Vec2, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite32, one),
    M2_STATE_CHECKED(particles.particleTriadPB, m2Vec2, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite32, one),
    M2_STATE_CHECKED(particles.particleTriadPC, m2Vec2, particleTriad, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_PARTICLES, finite32, one),
    M2_STATE_INLINE_CHECKED(particles.particleTriadCount, M2_STATE_SNAPSHOT | M2_STATE_PARTICLES,
                            count, particleTriad),
    M2_STATE_CHECKED(volumes.wvLower, m2Pos2, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, finite64, one),
    M2_STATE_CHECKED(volumes.wvUpper, m2Pos2, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, finite64, one),
    M2_STATE_CHECKED(volumes.wvSurface, double, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, finite64, one),
    M2_STATE_CHECKED(volumes.wvDensity, float, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, density, one),
    M2_STATE_CHECKED(volumes.wvLinearDrag, float, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, rate, one),
    M2_STATE_CHECKED(volumes.wvAngularDrag, float, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, rate, one),
    M2_STATE_CHECKED(volumes.wvFlow, m2Vec2, waterVolume, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_HASH | M2_STATE_FLUIDS, speed, one),
    M2_STATE_ARRAY(volumes.wvUserData, uint64_t, waterVolume, 0,
                   M2_STATE_SNAPSHOT | M2_STATE_FLUIDS),
    M2_STATE_CHECKED(volumes.wvAlive, uint8_t, waterVolumeSlot, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, bool, one),
    M2_STATE_ARRAY(volumes.wvGenerations, uint32_t, waterVolumeSlot, 0,
                   M2_STATE_SNAPSHOT | M2_STATE_FLUIDS),
    M2_STATE_CHECKED(volumes.wvFreeQueue, int32_t, waterVolumeRing, 0,
                     M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, index, waterVolume),
    M2_STATE_INLINE_CHECKED(volumes.wvFreeHead, M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, cursor,
                            waterVolume),
    M2_STATE_INLINE_CHECKED(volumes.wvFreeCount, M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, count,
                            waterVolume),
    M2_STATE_INLINE_CHECKED(volumes.wvRetiredCount, M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, count,
                            waterVolume),
    M2_STATE_INLINE_CHECKED(volumes.maxWvIndex, M2_STATE_SNAPSHOT | M2_STATE_FLUIDS, count,
                            waterVolume),

    // Scratch and derived arrays: allocated with the world, never walked.
    M2_STATE_ARRAY(solver.ccdPrevPositions, m2Pos2, body, 0, 0),
    M2_STATE_ARRAY(solver.heldBack, m2Vec2, body, 0, 0),
    M2_STATE_ARRAY(solver.startVelocities, m2Vec2, body, 0, 0),
    M2_STATE_ARRAY(solver.meetings, m2BulletHit, body, 0, 0),
    M2_STATE_ARRAY(solver.crossers, m2Crosser, shape, 0, 0),
    M2_STATE_ARRAY(solver.islandParent, int32_t, body, 0, 0),
    M2_STATE_ARRAY(solver.islandDisturbed, uint8_t, body, 0, 0),
    M2_STATE_ARRAY(solver.leftBoxes, uint8_t, body, 0, 0),
    M2_STATE_ARRAY(broadphase.reachBoxes, m2Aabb, shape, 0, 0),
    M2_STATE_ARRAY(broadphase.movedNodes[0], uint8_t, treeNode0, 0, 0),
    M2_STATE_ARRAY(broadphase.movedNodes[1], uint8_t, treeNode1, 0, 0),
    M2_STATE_ARRAY(broadphase.movedNodes[2], uint8_t, treeNode2, 0, 0),
    M2_STATE_ARRAY(shapes.sweepSizes, m2SweepSize, shape, 0, 0),
    M2_STATE_ARRAY(joints.bodyJointHead, int32_t, body, 0, M2_STATE_NONE),
    M2_STATE_ARRAY(joints.jointEdgeNext, int32_t, jointEdge, 0, M2_STATE_NONE),
    M2_STATE_ARRAY(particles.particlePairA, int32_t, particlePair, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particlePairB, int32_t, particlePair, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particlePairWeight, float, particlePair, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particlePairFlags, uint32_t, particlePair, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particlePairNormal, m2Vec2, particlePair, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleWeights, float, particle, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleAccumulation, float, particle, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleAccumulation2, m2Vec2, particle, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyParticle, int32_t, particleBody, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyBody, int32_t, particleBody, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyWeight, float, particleBody, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyNormal, m2Vec2, particleBody, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyMass, float, particleBody, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyStageBody, int32_t, particleStage, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyStageWeight, float, particleStage, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyStageNormal, m2Vec2, particleStage, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyStageMass, float, particleStage, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particlePairWorkCount, int32_t, particle, 1, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(particles.particleBodyStageDrops, int32_t, particle, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(solver.touchingScratch, uint8_t, pair, 0, 0),
    M2_STATE_ARRAY(solver.colorMasks, uint32_t, body, 1, 0),
    M2_STATE_ARRAY(solver.colorOrder, int32_t, pair, 0, 0),
    M2_STATE_ARRAY(solver.jointColors, uint8_t, joint, 0, 0),
    M2_STATE_ARRAY(events.beginEvents, m2ContactBeginEvent, pair, 0, 0),
    M2_STATE_ARRAY(events.endEvents, m2ContactEndEvent, pair, 0, 0),
    M2_STATE_ARRAY(events.sensorBeginEvents, m2SensorBeginEvent, pair, 0, 0),
    M2_STATE_ARRAY(events.sensorEndEvents, m2SensorEndEvent, pair, 0, 0),
    M2_STATE_ARRAY(events.jointBreakEvents, m2JointBreakEvent, joint, 0, 0),
    M2_STATE_ARRAY(contacts.pairScratch, uint64_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.touchChanges, uint8_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.busyPairs, int32_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.pairRanks, uint32_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.lookedFor, uint8_t, shapeSlot, 0, 0),
    M2_STATE_ARRAY(contacts.oldPairScratch, uint64_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.pairMergeScratch, uint64_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.manifoldScratch, m2Manifold, pair, 0, 0),
    M2_STATE_ARRAY(contacts.keptScratch, m2KeptContact, pair, 0, 0),
    M2_STATE_ARRAY(contacts.unchangedPairs, uint8_t, pair, 0, 0),
    M2_STATE_ARRAY(contacts.changedBodies, uint8_t, body, 0, 0),
    M2_STATE_ARRAY(solver.bodyStates, m2BodyState, body, 1, 0),
    M2_STATE_ARRAY(solver.movingBodies, int32_t, body, 0, 0),
    M2_STATE_ARRAY(solver.bodyKicks, m2BodyKick, body, 0, 0),
    M2_STATE_BYTES(particles.particleProxies, 16, particle, M2_STATE_PARTICLES),
    M2_STATE_BYTES(particles.particleProxiesTmp, 16, particle, M2_STATE_PARTICLES),
    M2_STATE_BYTES(solver.constraintScratch, 1, constraintBytes, 0),
    M2_STATE_BYTES(solver.contactBlocks, 1, contactBlockBytes, 0),
    M2_STATE_BYTES(solver.jointBlocks, 1, jointBlockBytes, 0),
    M2_STATE_BYTES(restoreMarks, 1, markBytes, 0),
    M2_STATE_ARRAY(restoreRows[0], int32_t, body, 0, 0),
    M2_STATE_ARRAY(restoreRows[1], int32_t, shape, 0, 0),
    M2_STATE_ARRAY(restoreRows[2], int32_t, chain, 0, 0),
    M2_STATE_ARRAY(restoreRows[3], int32_t, joint, 0, 0),
    M2_STATE_ARRAY(restoreRows[4], int32_t, particle, 0, M2_STATE_PARTICLES),
    M2_STATE_ARRAY(restoreRows[5], int32_t, waterVolume, 0, M2_STATE_FLUIDS),
};

size_t m2StateExtent(const m2World* world, uint8_t extent)
{
    switch ((m2Extent)extent)
    {
    case m2_extent_one:
        return 1;
    case m2_extent_body:
    case m2_extent_bodySlot:
    case m2_extent_bodyRing:
        return (size_t)world->bodies.bodyCapacity;
    case m2_extent_shape:
    case m2_extent_shapeSlot:
    case m2_extent_shapeRing:
    case m2_extent_chain:
    case m2_extent_chainSlot:
    case m2_extent_chainRing:
    case m2_extent_moved:
        return (size_t)world->shapes.shapeCapacity;
    case m2_extent_joint:
    case m2_extent_jointSlot:
    case m2_extent_jointRing:
        return (size_t)world->joints.jointCapacity;
    case m2_extent_jointEdge:
        return 2 * (size_t)world->joints.jointCapacity;
    case m2_extent_pair:
    case m2_extent_contactEnd:
    case m2_extent_sensorEnd:
        return (size_t)world->contacts.pairCapacity;
    case m2_extent_treeNode0:
    case m2_extent_treeNode1:
    case m2_extent_treeNode2:
    case m2_extent_treeNode:
        return (size_t)world->broadphase.treeNodeCapacity;
    case m2_extent_particle:
    case m2_extent_particleSlot:
    case m2_extent_particleRing:
        return (size_t)world->particles.particleCapacity;
    case m2_extent_particleStage:
        return 4 * (size_t)world->particles.particleCapacity;
    case m2_extent_particlePair:
        return (size_t)world->particles.particlePairCapacity;
    case m2_extent_particleSpring:
        return (size_t)world->particles.particleSpringCapacity;
    case m2_extent_particleTriad:
        return (size_t)world->particles.particleTriadCapacity;
    case m2_extent_particleBody:
        return (size_t)world->particles.particleBodyCapacity;
    case m2_extent_waterVolume:
    case m2_extent_waterVolumeSlot:
    case m2_extent_waterVolumeRing:
        return (size_t)world->volumes.wvCapacity;
    case m2_extent_constraintBytes:
        return m2ConstraintScratchBytes(world->contacts.pairCapacity, world->joints.jointCapacity);
    case m2_extent_contactBlockBytes:
        return m2ContactBlockScratchBytes(world->contacts.pairCapacity);
    case m2_extent_jointBlockBytes:
        return m2JointBlockScratchBytes(world->joints.jointCapacity);
    case m2_extent_markBytes:
    {
        int32_t most = world->bodies.bodyCapacity;
        const int32_t others[] = {world->shapes.shapeCapacity, world->joints.jointCapacity,
                                  world->particles.particleCapacity, world->volumes.wvCapacity};
        for (size_t i = 0; i < sizeof(others) / sizeof(others[0]); ++i)
        {
            most = others[i] > most ? others[i] : most;
        }
        return (size_t)most;
    }
    }
    M2_ASSERT(false);
    return 0;
}

bool m2StatePresent(const m2World* world, uint8_t flags)
{
    if ((flags & M2_STATE_PARTICLES) != 0 && world->particles.particleCapacity == 0)
    {
        return false;
    }
    if ((flags & M2_STATE_FLUIDS) != 0 && world->volumes.wvCapacity == 0)
    {
        return false;
    }
    return true;
}

static void** FieldPointer(m2World* world, const m2StateArray* array)
{
    return (void**)((uint8_t*)world + array->offset);
}

// The bytes an allocated array takes, or false when the size does not
// fit a size_t.
M2_NODISCARD static bool ArrayBytes(const m2World* world, const m2StateArray* array, size_t* bytes)
{
    size_t count = 0;
    return !ckd_add(&count, m2StateExtent(world, array->extent), (size_t)array->extra) &&
           !ckd_mul(bytes, count, array->elementSize);
}

const m2StateArray* m2StateTable(size_t* countOut)
{
    *countOut = sizeof(s_state) / sizeof(s_state[0]);
    return s_state;
}

bool m2StateAllocate(m2World* world)
{
    bool ok = true;
    for (size_t i = 0; i < sizeof(s_state) / sizeof(s_state[0]); ++i)
    {
        const m2StateArray* array = &s_state[i];
        if ((array->flags & M2_STATE_POINTER) == 0 || !m2StatePresent(world, array->flags))
        {
            continue;
        }
        size_t bytes = 0;
        if (!ArrayBytes(world, array, &bytes))
        {
            return false;
        }
        if (bytes == 0)
        {
            continue;
        }
        void* memory = m2WorldAlloc(world, bytes);
        *FieldPointer(world, array) = memory;
        world->memoryBytes += (int64_t)bytes;
        ok = ok && memory != NULL;
        if (!ok)
        {
            return false;
        }
    }
    return ok;
}

void m2StateFree(m2World* world)
{
    for (size_t i = 0; i < sizeof(s_state) / sizeof(s_state[0]); ++i)
    {
        const m2StateArray* array = &s_state[i];
        void** field = FieldPointer(world, array);
        if ((array->flags & M2_STATE_POINTER) != 0 && *field != NULL)
        {
            size_t bytes = 0;
            bool sized = ArrayBytes(world, array, &bytes);
            M2_ASSERT(sized); // it was allocated with this size
            (void)sized;
            m2WorldFree(world, *field, bytes);
            *field = NULL;
        }
    }
}

bool m2StateBodyValid(const m2World* world, int32_t index)
{
    for (size_t i = 0; i < sizeof(s_state) / sizeof(s_state[0]); ++i)
    {
        const m2StateArray* array = &s_state[i];
        if ((array->flags & M2_STATE_SNAPSHOT) == 0 || (array->flags & M2_STATE_POINTER) == 0 ||
            array->extent != (uint8_t)m2_extent_body)
        {
            continue;
        }
        const uint8_t* data = *(const uint8_t* const*)((const uint8_t*)world + array->offset);
        m2StateBounds bounds = {(int64_t)m2StateExtent(world, array->range),
                                world->shapes.shapeCapacity};
        if (!m2StateCheckElements(data + (size_t)index * array->elementSize, 1, array->elementSize,
                                  (m2Check)array->check, bounds))
        {
            return false;
        }
    }
    return true;
}

// Which slots of an extent are hashed: the live ones below bound when
// alive is set, else the first bound elements, keyed by the count.
typedef struct m2HashSlots
{
    const uint8_t* alive;
    int32_t bound;
    m2HashPart part;
} m2HashSlots;

static m2HashSlots HashSlots(const m2World* world, uint8_t extent)
{
    switch ((m2Extent)extent)
    {
    case m2_extent_body:
    case m2_extent_bodySlot:
        return (m2HashSlots){world->bodies.alive, world->bodies.maxBodyIndex, m2_hashBodies};
    case m2_extent_shape:
    case m2_extent_shapeSlot: // whether a shape moved
        return (m2HashSlots){world->shapes.shapeAlive, world->shapes.maxShapeIndex, m2_hashBodies};
    case m2_extent_chain:
    case m2_extent_chainSlot:
        return (m2HashSlots){world->chains.chainAlive, world->chains.maxChainIndex, m2_hashBodies};
    case m2_extent_joint:
    case m2_extent_jointSlot:
        return (m2HashSlots){world->joints.jointAlive, world->joints.maxJointIndex, m2_hashJoints};
    case m2_extent_particle:
    case m2_extent_particleSlot:
        return (m2HashSlots){world->particles.particleAlive, world->particles.maxParticleIndex,
                             m2_hashParticles};
    case m2_extent_waterVolume:
    case m2_extent_waterVolumeSlot:
        return (m2HashSlots){world->volumes.wvAlive, world->volumes.maxWvIndex, m2_hashVolumes};
    case m2_extent_pair:
        return (m2HashSlots){NULL, world->contacts.pairCount, m2_hashContacts};
    case m2_extent_particleSpring:
        return (m2HashSlots){NULL, world->particles.particleSpringCount, m2_hashParticles};
    case m2_extent_particleTriad:
        return (m2HashSlots){NULL, world->particles.particleTriadCount, m2_hashParticles};
    default:
        return (m2HashSlots){NULL, 1, m2_hashWorld}; // inline scalars
    }
}

static uint64_t HashArray(const m2World* world, const m2StateArray* array, m2HashPart part,
                          uint64_t h)
{
    m2HashSlots slots = HashSlots(world, array->extent);
    if (part != m2_hashAll && part != slots.part)
    {
        return h;
    }
    const uint8_t* data = (const uint8_t*)world + array->offset;
    if ((array->flags & M2_STATE_POINTER) != 0)
    {
        data = *(const uint8_t* const*)data;
    }
    int32_t size = (int32_t)array->elementSize;
    if (slots.alive == NULL)
    {
        h = m2Hash64(h, &slots.bound, (int32_t)sizeof(slots.bound));
    }
    for (int32_t i = 0; i < slots.bound; ++i)
    {
        if (slots.alive != NULL)
        {
            if (slots.alive[i] == 0)
            {
                continue;
            }
            h = m2Hash64(h, &i, (int32_t)sizeof(i));
        }
        h = m2Hash64(h, data + (size_t)i * (size_t)size, size);
    }
    return h;
}

uint64_t m2StateHash(const m2World* world, m2HashPart part)
{
    uint64_t h = M2_HASH_INIT;
    for (size_t i = 0; i < sizeof(s_state) / sizeof(s_state[0]); ++i)
    {
        const m2StateArray* array = &s_state[i];
        if ((array->flags & M2_STATE_HASH) != 0 && m2StatePresent(world, array->flags))
        {
            h = HashArray(world, array, part, h);
        }
    }
    return m2HashPools(world, part, m2HashFatBoxes(world, part, h));
}
