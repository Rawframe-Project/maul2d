// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's memory layout and nothing else: the global state and one
// block per subsystem. Declarations live with their modules (body.h,
// joint.h, solver.h, ...). Tests include this for white-box oracles; it
// is never installed.

#ifndef MAUL2D_SRC_WORLD_INTERNAL_H
#define MAUL2D_SRC_WORLD_INTERNAL_H

#include "core.h"
#include "dynamic_tree.h"
#include "geometry.h"

#include "maul2d/base.h"
#include "maul2d/body.h"
#include "maul2d/events.h"
#include "maul2d/joint.h"
#include "maul2d/particle.h"
#include "maul2d/world.h"

#define M2_TREE_COUNT 3 // one broadphase tree per body type

// Per-body motion lock bits; the angular lock is fixedRotations.
#define M2_LOCK_LINEAR_X 1u
#define M2_LOCK_LINEAR_Y 2u
#define M2_LOCKS         (M2_LOCK_LINEAR_X | M2_LOCK_LINEAR_Y)

// Every m2_*Particle flag; a def or a restore with any other bit is refused.
#define M2_PARTICLE_FLAGS                                                                          \
    ((uint32_t)(m2_tensileParticle | m2_viscousParticle | m2_powderParticle | m2_springParticle |  \
                m2_elasticParticle))

// A slot names objects under generations 0 to M2_LAST_GENERATION, then
// retires, so a stale id never names a later object in it.
#define M2_LAST_GENERATION UINT32_MAX

// Bodies: parallel POD arrays at fixed capacity, and the id pool
// (FIFO free queue plus generations; saturated slots retire).
typedef struct m2Bodies
{
    int32_t bodyCapacity;
    int32_t maxBodyIndex; // high-water mark of used slots
    m2Transform* transforms;
    m2Vec2* linearVelocities;
    float* angularVelocities;
    float* gravityScales;
    float* linearDampings;   // Pade-damped in integrate (snapshot state)
    float* angularDampings;  // (snapshot state)
    uint8_t* fixedRotations; // invInertia forced 0 (snapshot state)
    uint8_t* massOverrides;  // mass data from m2Body_SetMassData, not the shapes
    uint8_t* motionLocks;    // M2_LOCK_LINEAR_X | M2_LOCK_LINEAR_Y (snapshot state)
    uint8_t* sleepEnables;   // 0 = this body never sleeps (snapshot state)
    float* sleepThresholds;  // resting speed, m/s; never 0 for a live body
    m2Vec2* forces;          // accumulated, cleared at step end (snapshot state)
    uint8_t* disabled;       // 1 = outside simulation, shapes proxy-less (snapshot state)
    int8_t* dominances;      // contact priority (snapshot state)
    float* torques;          // (snapshot state)
    uint64_t* userData;
    uint8_t* types;
    uint8_t* alive;
    int32_t* bodyShapeHead; // head of the body's shape list (-1 = none)
    float* invMass;         // dynamic bodies: derived from shapes, floored
    float* invInertia;      // about the center of mass; 0 = no rotation response
    m2Vec2* localCenters;   // body-frame center of mass (snapshot state)
    uint8_t* asleep;        // sleep flag (snapshot + hashed: the sleep law)
    float* sleepTimes;      // seconds under tolerance (snapshot + hashed)
    uint8_t* sleepStreak;   // step-ends asleep, saturating at 2 (snapshot state)
    uint8_t* bullets;       // enableBullet flag (snapshot + hashed)
    uint32_t* generations;
    int32_t* freeQueue;
    int32_t freeHead;
    int32_t freeTail;
    int32_t freeCount;
    int32_t retiredCount;
} m2Bodies;

// Shapes: the same id discipline as bodies.
// What a one-way shape holds from (one_way.h): a direction of unit length in the
// body's frame, zero for a solid shape, and how deep it may be entered.
typedef struct m2OneWay
{
    m2Vec2 direction;
    float margin;
} m2OneWay;

typedef struct m2Shapes
{
    int32_t shapeCapacity;
    int32_t maxShapeIndex;
    m2ShapeGeometry* shapeGeometry;
    float* shapeDensity;
    float* shapeFriction;
    float* shapeRestitution;
    uint64_t* shapeUserData;
    int32_t* shapeBody; // owning body index
    int32_t* shapeNext; // body's shape list linkage (-1 = end)
    uint8_t* shapeAlive;
    // What the fast-body pass measured of a shape, all zeros until it does
    // and again when the geometry changes. Not state: the geometry says it.
    m2SweepSize* sweepSizes;
    uint64_t* shapeCategory; // collision filter (snapshot state)
    uint64_t* shapeMask;
    int32_t* shapeGroup;
    uint8_t* shapeSensor;          // overlap-only shapes (snapshot state)
    float* shapeTangentSpeed;      // conveyor surface speed (snapshot state)
    float* shapeRollingResistance; // (snapshot state)
    uint64_t* shapeMaterialId;     // the game's surface type, never read (snapshot state)
    m2OneWay* shapeOneWay;         // (snapshot state)
    bool mayBeOneWay;              // false while no shape ever was one-way: not state, only speed
    int32_t* shapeChain;           // owning chain slot, -1 = free-standing (snapshot state)
    uint32_t* shapeGenerations;
    int32_t* shapeFreeQueue;
    int32_t shapeFreeHead;
    int32_t shapeFreeTail;
    int32_t shapeFreeCount;
    int32_t shapeRetiredCount;
} m2Shapes;

// The first bits of jointFlags, which mirror public switches. The others are set by
// prepare for one step only and mean different things to different kinds (joint.h).
#define M2_JOINT_MOTOR  1u  // motor enabled
#define M2_JOINT_LIMIT  2u  // limit (or wheel travel stops) enabled
#define M2_JOINT_SPRING 4u  // wheel suspension or revolute angular spring enabled
#define M2_JOINT_ROPE   16u // distance: spring enabled

// A distance joint's maximum length when it has none.
#define M2_OPEN_LENGTH 3.4e38f

// Joints: the same id discipline; impulses are warm-start snapshot
// state. The per-body adjacency lists every live joint once under each
// of its bodies as edge 2 * joint + side (side 0 = body A), each list in
// ascending joint order; it is derived state, rebuilt after a restore.
typedef struct m2Joints
{
    int32_t jointCapacity;
    int32_t maxJointIndex;
    uint8_t* jointType;
    uint8_t* jointAlive;
    int32_t* jointBodyA;
    int32_t* jointBodyB;
    m2Vec2* jointLocalAnchorA;
    m2Vec2* jointLocalAnchorB;
    float* jointLength;
    float* jointHertz;
    float* jointDamping;
    float* jointHertz2; // weld: angular row (linear rides jointHertz)
    float* jointDamping2;
    float* jointLimitHertz; // revolute, prismatic, wheel: 0 = rigid limits
    float* jointLimitDamping;
    m2Vec2* jointImpulse; // distance uses .x only
    uint8_t* jointFlags;  // bit0 enableMotor, bit1 enableLimit, bit2 enableSpring
    float* jointMotorSpeed;
    float* jointMaxMotor; // torque (revolute) or force (prismatic)
    float* jointLower;
    float* jointUpper;
    m2Vec2* jointLocalAxisA; // prismatic
    float* jointRefAngle;    // relative angle captured at create
    float* jointMotorImpulse;
    float* jointLowerImpulse;
    float* jointUpperImpulse;
    float* jointSpringImpulse; // revolute angular spring accumulator
    float* jointBreakForce;    // 0 = unbreakable (snapshot state)
    float* jointBreakTorque;
    uint8_t* jointCollide;   // 0 = connected bodies never pair (snapshot state)
    m2Pos2* jointTargets;    // mouse joints: world target (snapshot state)
    m2Pos2* jointTargetsB;   // pulley: second ground anchor (snapshot state)
    uint64_t* jointUserData; // opaque (snapshot state)
    uint32_t* jointGenerations;
    int32_t* jointFreeQueue;
    int32_t jointFreeHead;
    int32_t jointFreeTail;
    int32_t jointFreeCount;
    int32_t jointRetiredCount;
    int32_t* bodyJointHead; // first edge per body, -1 = none
    int32_t* jointEdgeNext; // next edge in the same body's list, -1 = end
} m2Joints;

// Chains: a chain is a named group of segment shapes on one body, so a
// whole ground run can be destroyed by id. Slots are bounded by shape
// capacity (every live chain owns a shape); same id discipline.
typedef struct m2Chains
{
    int32_t maxChainIndex;
    uint8_t* chainAlive;
    int32_t* chainBody;
    uint8_t* chainLoop; // 1 for a closed loop; read back only, never by the step
    // The material the def or the chain setters last gave every link; read
    // back only, never by the step, which reads each link's own.
    float* chainFriction;
    float* chainRestitution;
    uint32_t* chainGenerations;
    int32_t* chainFreeQueue;
    int32_t chainFreeHead;
    int32_t chainFreeTail;
    int32_t chainFreeCount;
    int32_t chainRetiredCount;
} m2Chains;

// Particles: slot-stable SoA with FIFO recycling, never compacted; all
// snapshot state, walked only when capacity > 0. The pair, weight and
// particle-body arrays are step-transient scratch rebuilt from positions
// every step; the jelly springs and triads are persistent. The staging
// slabs give the parallel contact build 4 candidate slots per particle,
// compacted serially in index order, so any worker count agrees.
typedef struct m2Particles
{
    int32_t particleCapacity;
    int32_t particleCount;
    int32_t maxParticleIndex;
    m2Pos2* particlePositions;
    m2Vec2* particleVelocities;
    uint8_t* particleAlive;
    uint32_t* particleGenerations;
    uint32_t* particleFlags;    // behavior bits (snapshot state)
    float* particleLifetime;    // seconds left, 0 = immortal (snapshot state)
    uint64_t* particleUserData; // opaque game data (snapshot state)
    int32_t* particleFreeQueue;
    int32_t particleFreeHead;
    int32_t particleFreeCount;
    int32_t particleRetiredCount;
    float particleRadius;
    float particleDensity;
    float particleGravityScale;
    float particlePressureStrength;
    float particleDampingStrength;
    float particleViscousStrength;
    float particleCohesion;
    float particleNearPressure;
    float particlePowderStrength;
    float particleSpringStrength;
    float particleElasticStrength;
    void* particleProxies;    // capacity * 16 bytes (key, index, pad)
    void* particleProxiesTmp; // radix ping-pong buffer, same size
    int32_t* particlePairA;
    int32_t* particlePairB;
    float* particlePairWeight;
    uint32_t* particlePairFlags; // OR of both ends (transient)
    m2Vec2* particlePairNormal;
    int32_t particlePairCapacity; // 12 per particle of capacity
    int32_t particlePairCount;
    int32_t particlePairsDropped;  // deterministic truncation counter
    float* particleWeights;        // step-transient dimensionless density
    float* particleAccumulation;   // step-transient pressure accumulator
    m2Vec2* particleAccumulation2; // step-transient tensile normals
    uint32_t particleFlagsUnion;   // OR over live pairs (transient)
    int32_t* particleSpringA;
    int32_t* particleSpringB;
    float* particleSpringRest;
    int32_t particleSpringCapacity; // 4 per particle of capacity
    int32_t particleSpringCount;
    int32_t* particleTriadA;
    int32_t* particleTriadB;
    int32_t* particleTriadC;
    m2Vec2* particleTriadPA; // rest offsets about the triad centroid
    m2Vec2* particleTriadPB;
    m2Vec2* particleTriadPC;
    int32_t particleTriadCapacity; // 2 per particle of capacity
    int32_t particleTriadCount;
    int32_t* particleBodyParticle;
    int32_t* particleBodyBody;
    float* particleBodyWeight;
    m2Vec2* particleBodyNormal;      // outward, shape toward particle, world frame
    float* particleBodyMass;         // the mass particle and body show each other
    int32_t* particleBodyStageBody;  // 4 * capacity, -1 ends a list
    float* particleBodyStageWeight;  // 4 * capacity
    m2Vec2* particleBodyStageNormal; // 4 * capacity
    float* particleBodyStageMass;    // 4 * capacity
    int32_t* particlePairWorkCount;  // per-proxy pair counts (two-pass build)
    int32_t* particleBodyStageDrops; // per-particle candidates beyond 4
    int32_t particleBodyCapacity;    // 4 per particle of capacity
    int32_t particleBodyCount;
    int32_t particleBodyContactsDropped;
    uint64_t particleCreatesRefused; // cumulative quiet-full refusals
} m2Particles;

// Water volumes: particle-free water regions (snapshot state).
typedef struct m2WaterVolumes
{
    int32_t wvCapacity;
    int32_t maxWvIndex;
    m2Pos2* wvLower;
    m2Pos2* wvUpper;
    double* wvSurface;
    float* wvDensity;
    float* wvLinearDrag;
    float* wvAngularDrag;
    m2Vec2* wvFlow;
    uint64_t* wvUserData;
    uint8_t* wvAlive;
    uint32_t* wvGenerations;
    int32_t* wvFreeQueue;
    int32_t wvFreeHead;
    int32_t wvFreeCount;
    int32_t wvRetiredCount;
} m2WaterVolumes;

// Broadphase: one tree per body type whose leaves are shape proxies,
// and the move buffer the next pair update consumes.
typedef struct m2Broadphase
{
    m2DynamicTree trees[M2_TREE_COUNT];
    m2TreeNode* treeNodes[M2_TREE_COUNT];
    // Per node of each tree: 1 on a moved leaf and above it while pairs are
    // looked for, else 0 (scratch).
    uint8_t* movedNodes[M2_TREE_COUNT];
    // Per tree: two per shape slot, which no tree exhausts (ApplyWorldDef).
    int32_t treeNodeCapacity;
    double boxMargin;  // M2_BOX_MARGIN; not state
    int32_t* proxyIds; // per shape slot; M2_NULL_NODE when absent
    // Per shape slot with a proxy: its tight box at its body's pose, grown so
    // that two shapes whose reach boxes are apart have no contact. Not state:
    // it follows from the pose, and a restore leaves it to the next step.
    m2Aabb* reachBoxes;
    uint8_t* inMoved; // per shape slot dedup flag
    int32_t* moved;   // shape indices, consumed and cleared by step
    int32_t movedCount;
    // Set by a restore, whose snapshot may leave a moving body outside its
    // boxes: the next step looks. Not state, since every step leaves each
    // body inside its boxes and every call that moves one refits it.
    uint8_t boxesUnchecked;
} m2Broadphase;

// Contacts: the sorted pair list and its manifolds (manifolds[i]
// belongs to pairKeys[i]); warm-start impulses live here, so the block
// is snapshot state. The scratch arrays are step-transient.
typedef struct m2Contacts
{
    uint64_t* pairKeys;    // sorted, deduplicated (minShape << 32 | maxShape)
    uint8_t* pairTouching; // manifold had points last step (snapshot state)
    int32_t pairCount;
    int32_t pairCapacity;
    // Step-transient: the pair search's candidates, then the coloring's edges.
    uint64_t* pairScratch;
    m2Manifold* manifolds;
    m2KeptContact* keptContacts; // what a contact goes on by over steps
    // The pairs whose contacts a step brings up to date, in pair order: all but
    // the frozen ones. -1 when a call moved the pairs or a restore set them.
    // Derived, never saved.
    int32_t* busyPairs;
    int32_t busyCount;
    uint8_t* touchChanges;      // per busy pair: 1 when its touch begins or ends; step-transient
    int32_t firstChanged;       // the first pair the last search put elsewhere; step-transient
    int32_t oldPairCount;       // step-transient
    uint64_t* oldPairScratch;   // step-transient
    uint64_t* pairMergeScratch; // step-transient: room to sort the found pairs
    int32_t pairsDropped;       // candidate pairs dropped by the last update (table full)
    uint64_t allPairsDropped;   // the same over all updates
    uint64_t touchingDropped;   // those of updates whose table was full of what touches
    uint32_t* pairRanks;        // step-transient: see pair_rank.h
    // Per shape, for the pairs of it that had no room: above 0 the way it may go before one of
    // them can touch, below 0 when the next step has to look for them.
    float* rests;
    uint8_t* lookedFor; // per shape: whether this step looks for its dropped pairs; step-transient
    int32_t lookedCount;
    // Where m2StashContacts sets manifolds and kept contacts aside;
    // step-transient.
    m2Manifold* manifoldScratch;
    m2KeptContact* keptScratch;
    // What a contact's rows are made from, over steps: derived, never saved.
    uint8_t* unchangedPairs; // the last update left the pair's contact whole
    uint8_t* changedBodies;  // per body: see m2MarkContactsChanged
} m2Contacts;

// A dynamic body's velocity change for each substep, the same in every
// substep of a step: forces and gravity, and the damping factors. It also
// carries what else the integrator's lanes read, in two rows of four
// floats.
typedef struct m2BodyKick
{
    m2Vec2 linear;        // h (F / m + s g)
    float angular;        // h T / I
    float linearDamping;  // 1 / (1 + h d)
    float angularDamping; // 1 / (1 + h d)
    m2Vec2 center;        // the local center of mass
    float plain;          // 1 for a dynamic body with no locked axis, else 0
} m2BodyKick;

_Static_assert(sizeof(m2BodyKick) == 32, "m2BodyKick must be two rows of four floats");

// A body's motion while the solver runs, packed so a lane block loads
// a body's velocity, or its motion since the step began, as one row of
// four floats. The solver works on these and writes the velocities back
// to the bodies when it is done.
typedef struct m2BodyState
{
    m2Vec2 v; // linear velocity
    float w;  // angular velocity
    float pad;
    m2Vec2 dp; // f32 translation since the step began
    m2Rot dq;  // rotation since the step began
} m2BodyState;

_Static_assert(sizeof(m2BodyState) == 32, "m2BodyState must be two rows of four floats");

// A bullet that flies free, and what it meets in the step: which shape, -1 for
// none, and at which part of the step.
typedef struct m2BulletHit
{
    int32_t bullet;
    int32_t shape;
    float t;
} m2BulletHit;

// A shape near a bullet's way that left its broadphase box in the step, and the
// box around its own way.
typedef struct m2Crosser
{
    m2Aabb box;
    int32_t shape;
    int32_t pad;
} m2Crosser;

// Solver scratch: step-transient, zeroed at prepare, plus the last
// step's coloring diagnostics.
typedef struct m2SolverScratch
{
    // Per body slot, and the padding lanes' dummy after them.
    m2BodyState* bodyStates;
    int32_t* movingBodies;    // the bodies the integrator moves, ascending (step-transient)
    int32_t movingCount;      // how many, once the step has solved (step-transient)
    m2BodyKick* bodyKicks;    // per moving body, by its place in movingBodies (step-transient)
    void* constraintScratch;  // a contact constraint per pair, then a joint one per joint
    void* contactBlocks;      // wide SoA blocks, then what each was made from
    int32_t preparedBlocks;   // how many of them the last step left (0: none to reuse)
    float preparedStep;       // the substep they were made for
    void* jointBlocks;        // wide SoA blocks, then the rows of each (step-transient)
    int32_t* islandParent;    // union-find scratch (step-transient)
    uint8_t* islandDisturbed; // island flags scratch (step-transient)
    uint8_t* leftBoxes;       // per body: outside a fat box (step-transient)
    m2Pos2* ccdPrevPositions; // bullet substep origins (step-transient)
    m2Vec2* heldBack;         // per bullet: the way that its sweeps cut off (step-transient)
    m2Vec2* startVelocities;  // per moving body: as the step began (step-transient)
    m2BulletHit* meetings;    // the bullets that fly free (step-transient)
    m2Crosser* crossers;      // up to one a shape, by their left edge (step-transient)
    uint8_t* touchingScratch; // pair-touching carry scratch (step-transient)
    uint32_t* colorMasks;     // per body and the padding: colors used (step-transient)
    int32_t* colorOrder;      // constraints sorted by color (step-transient)
    uint8_t* jointColors;     // per joint slot: its color and marks (step-transient)
    bool jointsOneByOne;      // no joint goes into a block's lanes: for the tests alone
    int32_t substeps;         // of the step that runs (step-transient)
    int32_t lastConstraintCount;
    int32_t lastGraphColors;
    int32_t lastOverflow;
} m2SolverScratch;

// Event buffers: the world-owned observer stream, cleared at step start
// and by restore; never snapshot state.
typedef struct m2Events
{
    m2ContactBeginEvent* beginEvents;
    int32_t beginEventCount;
    m2ContactEndEvent* endEvents;
    int32_t endEventCount;
    m2ContactEndEvent* pendingEndEvents; // between-step destroys, flushed at Step
    int32_t pendingEndCount;
    m2SensorBeginEvent* sensorBeginEvents;
    int32_t sensorBeginCount;
    m2SensorEndEvent* sensorEndEvents;
    int32_t sensorEndCount;
    m2SensorEndEvent* pendingSensorEnd;
    int32_t pendingSensorEndCount;
    m2JointBreakEvent* jointBreakEvents;
    int32_t jointBreakEventCount;
} m2Events;

// The journal recorder: observer state, never snapshot state.
typedef struct m2Recorder
{
    uint8_t* journal;
    int64_t journalCapacity;
    int64_t journalCursor;
    uint8_t journalActive;
    uint8_t journalOverflow;
} m2Recorder;

// The world: global state, then one block per subsystem. Every array
// is described once in the state table (world_state.c), which drives
// allocation, snapshots, hashing and memory accounting.
typedef struct m2World
{
    // Global mutable state (snapshot state).
    m2Vec2 gravity;
    m2Vec2 windVelocity;  // ambient wind; snapshot state
    float windLinearDrag; // 0 = wind off (opt-in); snapshot state
    uint64_t stepCount;
    uint8_t sleepEnabled; // world-wide sleep master switch (snapshot state)
    float lastInvH;       // inverse substep dt of the last solve (snapshot state)

    m2Bodies bodies;
    m2Shapes shapes;
    m2Joints joints;
    m2Chains chains;
    m2Particles particles;
    m2WaterVolumes volumes;
    m2Broadphase broadphase;
    m2Contacts contacts;
    m2SolverScratch solver;
    m2Events events;
    m2Recorder recorder;

    // One byte per slot of the largest pool: the marks the snapshot check
    // (snapshot_check.c) uses to prove a free queue holds each dead slot
    // once. Scratch, cleared by every check, never walked.
    uint8_t* restoreMarks;
    // Restore scratch: which row of an incoming snapshot holds a slot, by
    // the id pools in the order of m2Extent; -1 for a dead slot.
    int32_t* restoreRows[6];

    // Host hooks and diagnostics (never snapshot state).
    m2Allocator allocator;              // the def's, or the C library's; kept for the world's life
    m2EnqueueTaskFunction* enqueueTask; // host executor; both NULL =
    m2FinishTaskFunction* finishTask;   // serial; never snapshot state
    void* userTaskContext;
    m2Profile profile; // diagnostics only (never walked/hashed)
    // Cumulative misuse, accessed only atomically (m2Refuse, m2MisuseCount);
    // 8-aligned on 32-bit x86 too, where a 64-bit atomic needs it.
    M2_ALIGN8 volatile long long misuseCount;
    int64_t memoryBytes; // persistent footprint, from create
    volatile long busy;  // host code running: a step's tasks, debug draws; atomic access only
    uint8_t replaying;   // applying a journal tape: refusals outside host code count no misuse
    uint8_t tapeRefused; // a tape operation was refused while replaying: the tape fails
} m2World;

// Refuses a caller's call against a world and returns the reason, so a
// status function can return it directly. Misuse (an invalid argument, a
// stale id, a call while the world is busy) counts one in
// m2Counters.misuseCount; a full pool is a runtime fact and counts nothing.
// Untrusted bytes refused by a restore or a replay are not misuse either:
// those paths return their status without calling this, and a value a
// tape's op refuses while the world replays counts nothing. world may be
// NULL, which counts nothing.
m2Result m2Refuse(const m2World* world, m2Result reason);

// A refusal that is never misuse, as a dead particle's id is not: it
// counts nothing, but on a replay's own path it fails the tape as
// m2Refuse's refusals do.
m2Result m2RefuseUncounted(const m2World* world, m2Result reason);
uint64_t m2MisuseCount(const m2World* world);

// Adds drops to one of m2Counters' dropped pair or contact counts, which
// stops at INT32_MAX instead of wrapping: one step may drop more pairs than
// 32 bits count, since every candidate may meet every other.
static inline void m2CountDrops(int32_t* counter, int64_t drops)
{
    int64_t total = (int64_t)*counter + drops;
    *counter = total < INT32_MAX ? (int32_t)total : INT32_MAX;
}

// Whether a list call's array and capacity make sense: a capacity of 0
// or more, and an array unless the capacity is 0, which measures.
M2_NODISCARD static inline bool m2ListOutputValid(const void* items, int32_t capacity)
{
    return capacity >= 0 && (items != NULL || capacity == 0);
}

// Refuses a list call: zeroes the caller's list over its whole capacity,
// since a failed call defines none of its items, counts one misuse on a
// live world as m2Refuse does, and returns the count of 0 the call
// answers. Zeroed items are null ids. A null list or a capacity of 0 or
// less has nothing to clear.
int32_t m2RefuseList(const m2World* world, void* items, int32_t capacity, size_t itemSize);

// Brackets host code the world runs (a step's tasks, a debug draw's
// callbacks); in between, the world's writers refuse. Readers may draw on
// several threads at once, so the count is atomic.
void m2EnterHostCode(const m2World* world);
void m2LeaveHostCode(const m2World* world);

// The world's allocator, called as host code: an allocator that calls
// back into the world it serves is refused like a task hook. Every
// allocation and free a live world makes goes through these.
void* m2WorldAlloc(const m2World* world, size_t bytes);
void m2WorldFree(const m2World* world, void* memory, size_t bytes);

// The check every mutating call makes before anything else: a null world
// is invalid, and a world running host code (a step's tasks, a debug draw
// callback) refuses with m2_errorBusy. Returns m2_success otherwise.
m2Result m2CheckWriter(const m2World* world);

// The 16 bytes every state format starts with, the snapshot's and the
// journal tape's alike, in the layout maul3d shares: the format's magic,
// the M2_ABI_VERSION of the minor version that wrote it, the format's own
// number and the size of the whole header. Little-endian like the rest.
typedef struct m2StatePrefix
{
    uint32_t magic;
    uint32_t abiVersion;
    uint32_t formatVersion;
    uint32_t headerBytes;
} m2StatePrefix;

// A format's magic: the uint32_t whose little-endian bytes are the four
// characters in order, so the bytes as stored spell the name.
#define M2_STATE_MAGIC(a, b, c, d)                                                                 \
    ((uint32_t)(uint8_t)(a) | (uint32_t)(uint8_t)(b) << 8 | (uint32_t)(uint8_t)(c) << 16 |         \
     (uint32_t)(uint8_t)(d) << 24)

// The prefix this release writes for a format.
m2StatePrefix m2MakeStatePrefix(uint32_t magic, uint32_t formatVersion, int32_t headerBytes);

// Whether a body sweeps as a bullet, and lets other bullets pass: a dynamic one with
// the flag. A static or kinematic body may have the flag too, from a copied def, and
// is a wall all the same.
M2_NODISCARD static inline bool m2IsBullet(const m2World* world, int32_t body)
{
    return world->bodies.bullets[body] != 0 && world->bodies.types[body] == (uint8_t)m2_dynamicBody;
}

// Every write to what a contact is prepared from goes by here: a body's
// mass, inertia, center of mass, type and dominance, and the materials of its
// shapes. The body's contacts are then prepared anew at the next step
// (m2PrepareContactBlocks).
static inline void m2MarkContactsChanged(m2World* world, int32_t body)
{
    world->contacts.changedBodies[body] = 1;
}

// Whether a caller's byte count of 0 or more can describe memory on this
// target, that is, whether a size_t holds it. Only a 32-bit target says no.
M2_NODISCARD static inline bool m2SizeFitsMemory(int64_t bytes)
{
#if SIZE_MAX < INT64_MAX
    return bytes <= (int64_t)SIZE_MAX;
#else
    (void)bytes;
    return true;
#endif
}

// Checks the prefix of untrusted bytes, in the order every state format
// shares: too short or another magic is m2_errorFormat, since the bytes
// are not this format; another ABI version or format number is
// m2_errorVersion, since only the minor version that wrote them reads
// them; a header size that is not this format's, or bytes too short to
// hold it, is m2_errorFormat. Counts nothing: the bytes are untrusted.
m2Result m2CheckStatePrefix(const void* bytes, int64_t size, uint32_t magic, uint32_t formatVersion,
                            int32_t headerBytes);

#endif // MAUL2D_SRC_WORLD_INTERNAL_H
