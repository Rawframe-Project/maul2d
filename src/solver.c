// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The step: the solver stages in order, and the joint break pass. Like
// Box2D v3's solver, the step is a list of stages over blocks: preparing
// the joints and the contacts, integrating the bodies, and each graph
// color's joints and contacts, and the bullets' sweeps. One host task
// runs the whole solve, and the calling thread publishes each stage in
// turn; the overflow runs on the calling thread between stages. A block
// writes only its own items, so the split never changes a bit.

#include "solver.h"

#include "ccd.h"
#include "contact_solver.h"
#include "graph_color.h"
#include "joint.h"
#include "joint_solver.h"
#include "parallel.h"
#include "rotation.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <math.h>
#include <string.h>

// A body the integrator moves this substep.
M2_NODISCARD static bool Moving(const m2World* world, int32_t i)
{
    return world->bodies.alive[i] != 0 && world->bodies.types[i] != (uint8_t)m2_staticBody &&
           world->bodies.asleep[i] == 0 && world->bodies.disabled[i] == 0;
}

// A body's locked axes hold still: their velocity is zeroed where the
// solve begins and again where the position consumes it. A locked
// rotation's inverse inertia is zero, so no contact, joint or torque spins
// it, but m2Body_SetAngularVelocity can, and the zero holds it then too.
static void HoldLockedAxes(m2World* world, int32_t i)
{
    m2BodyState* state = &world->solver.bodyStates[i];
    uint8_t locks = world->bodies.motionLocks[i];
    if (locks & M2_LOCK_LINEAR_X)
    {
        state->v.x = 0.0f;
    }
    if (locks & M2_LOCK_LINEAR_Y)
    {
        state->v.y = 0.0f;
    }
    if (world->bodies.fixedRotations[i] != 0)
    {
        state->w = 0.0f;
    }
}

// Forces, gravity and damping for one substep. Damping is implicit,
// v' = v / (1 + h d), so it can never reverse a velocity however large
// h d grows; the forces add on top: v' = h (F / m + s g) + v / (1 + h d),
// held within M2_SPEED_LIMIT. Neither part changes within a step, so the
// first substep works them out for the rest. The bodies are the moving
// ones, in places [begin, end) of the list.
static m2BodyKick BodyKick(const m2World* world, int32_t i, float h)
{
    m2BodyKick k;
    k.linearDamping = 1.0f / (1.0f + h * world->bodies.linearDampings[i]);
    k.angularDamping = 1.0f / (1.0f + h * world->bodies.angularDampings[i]);
    k.linear.x = h * world->bodies.invMass[i] * world->bodies.forces[i].x +
                 h * world->bodies.gravityScales[i] * world->gravity.x;
    k.linear.y = h * world->bodies.invMass[i] * world->bodies.forces[i].y +
                 h * world->bodies.gravityScales[i] * world->gravity.y;
    k.angular = h * world->bodies.invInertia[i] * world->bodies.torques[i];
    return k;
}

static void IntegrateVelocities(m2World* world, int32_t begin, int32_t end, float h, bool first)
{
    const int32_t* moving = world->solver.movingBodies;
    for (int32_t place = begin; place < end; ++place)
    {
        int32_t i = moving[place];
        if (world->bodies.types[i] != (uint8_t)m2_dynamicBody)
        {
            continue;
        }
        if (first)
        {
            world->solver.bodyKicks[place] = BodyKick(world, i, h);
        }
        m2BodyKick k = world->solver.bodyKicks[place];
        m2BodyState* state = &world->solver.bodyStates[i];
        state->v.x = m2SaturateF(k.linear.x + k.linearDamping * state->v.x, M2_SPEED_LIMIT);
        state->v.y = m2SaturateF(k.linear.y + k.linearDamping * state->v.y, M2_SPEED_LIMIT);
        state->w = m2SaturateF(k.angular + k.angularDamping * state->w, M2_SPEED_LIMIT);
        HoldLockedAxes(world, i);
    }
}

// Safety caps on a dynamic body's velocity: M2_MAX_LINEAR_SPEED, and a
// quarter turn per substep. They bound what the position update sees,
// after every solver stage has had its say, so an over-constrained
// setup that pumps velocity each substep is stopped at the source
// before it can reach infinity. Ordinary scenes never reach either cap.
static void CapVelocity(m2BodyState* state, float invH)
{
    float vx = state->v.x;
    float vy = state->v.y;
    float v2 = vx * vx + vy * vy;
    if (v2 > M2_MAX_LINEAR_SPEED * M2_MAX_LINEAR_SPEED)
    {
        float ratio = M2_MAX_LINEAR_SPEED / sqrtf(v2);
        state->v.x = vx * ratio;
        state->v.y = vy * ratio;
    }
    float maxW = 0.25f * M2_PI * invH;
    float w = state->w;
    if (w * w > maxW * maxW)
    {
        state->w = w * (maxW / m2AbsF(w));
    }
}

// Moves the center of mass by the velocity and turns the body about it;
// the origin follows the turn. The f64 position advances and the f32
// deltas track the motion since the step began.
static void AdvancePose(m2World* world, int32_t i, float h)
{
    m2BodyState* state = &world->solver.bodyStates[i];
    m2Vec2 lc = world->bodies.localCenters[i];
    m2Vec2 v = state->v;
    m2Vec2 centerBefore = m2RotateVec2(world->bodies.transforms[i].q, lc);
    world->bodies.transforms[i].p.x += (double)v.x * (double)h;
    world->bodies.transforms[i].p.y += (double)v.y * (double)h;
    state->dp.x += v.x * h;
    state->dp.y += v.y * h;
    m2Rot turn = m2RotOfAngle(state->w * h);
    world->bodies.transforms[i].q = m2RotCompose(world->bodies.transforms[i].q, turn);
    state->dq = m2RotCompose(state->dq, turn);
    m2Vec2 centerAfter = m2RotateVec2(world->bodies.transforms[i].q, lc);
    world->bodies.transforms[i].p.x += (double)(centerBefore.x - centerAfter.x);
    world->bodies.transforms[i].p.y += (double)(centerBefore.y - centerAfter.y);
}

// Moves the bodies in places [begin, end) of the moving list; a
// bullet's substep origin is captured first, for continuous collision.
static void IntegratePositions(m2World* world, int32_t begin, int32_t end, float h, float invH)
{
    const int32_t* moving = world->solver.movingBodies;
    for (int32_t place = begin; place < end; ++place)
    {
        int32_t i = moving[place];
        if (world->bodies.bullets[i] != 0)
        {
            world->solver.ccdPrevPositions[i] = world->bodies.transforms[i].p;
        }
        if (world->bodies.types[i] == (uint8_t)m2_dynamicBody)
        {
            CapVelocity(&world->solver.bodyStates[i], invH);
        }
        HoldLockedAxes(world, i);
        AdvancePose(world, i, h);
    }
}

// A body's solver state at the start of the step: its velocity, and no
// motion yet.
static m2BodyState StartState(const m2World* world, int32_t i)
{
    m2BodyState state;
    state.v = world->bodies.linearVelocities[i];
    state.w = world->bodies.angularVelocities[i];
    state.pad = 0.0f;
    state.dp = (m2Vec2){0.0f, 0.0f};
    state.dq = (m2Rot){1.0f, 0.0f};
    return state;
}

// Lists the bodies the integrator moves, in slot order, and starts every
// body's solver state, and the padding lanes' dummy after them: the
// contacts read a still body's too.
static int32_t ListMovingBodies(m2World* world)
{
    int32_t count = 0;
    int32_t dummy = world->bodies.bodyCapacity;
    world->solver.bodyStates[dummy] = StartState(world, dummy);
    for (int32_t i = 0; i < world->bodies.maxBodyIndex; ++i)
    {
        world->solver.bodyStates[i] = StartState(world, i);
        if (Moving(world, i))
        {
            world->solver.movingBodies[count] = i;
            count += 1;
        }
    }
    return count;
}

// Breaks overloaded joints. Reaction magnitudes come straight from the
// stored impulses, so breaking is a pure function of state: twins snap on
// the same step and replays never disagree. Canonical joint order; the
// destroyed id is reported with the generation it had.
static void BreakJoints(m2World* world, float invH)
{
    for (int32_t j = 0; j < world->joints.maxJointIndex; ++j)
    {
        if (world->joints.jointAlive[j] == 0)
        {
            continue;
        }
        float breakForce = world->joints.jointBreakForce[j];
        float breakTorque = world->joints.jointBreakTorque[j];
        if (breakForce == 0.0f && breakTorque == 0.0f)
        {
            continue;
        }

        float force = 0.0f;
        float torque = 0.0f;
        m2JointReactionMagnitudes(world, j, invH, &force, &torque);

        bool snapped = (breakForce > 0.0f && force > breakForce) ||
                       (breakTorque > 0.0f && torque > breakTorque);
        if (!snapped)
        {
            continue;
        }

        if (world->events.jointBreakEventCount < world->joints.jointCapacity)
        {
            m2JointBreakEvent* e =
                &world->events.jointBreakEvents[world->events.jointBreakEventCount++];
            memset(e, 0, sizeof(*e));
            e->jointId.index1 = j + 1;
            e->jointId.generation = world->joints.jointGenerations[j];
            e->step = world->stepCount;
            e->force = force;
            e->torque = torque;
        }
        m2DestroyJointInternal(world, j);
    }
}

/// The stages. The colors' stages run warm start, solve, relax and
// restitution in turn, as the step sets them.
enum
{
    STAGE_PREPARE_JOINTS,
    STAGE_PREPARE_CONTACTS,
    STAGE_INTEGRATE_VELOCITIES,
    STAGE_INTEGRATE_POSITIONS,
    STAGE_STORE,
    STAGE_FINISH,
    STAGE_CONTINUOUS,
    STAGE_FAST,
    STAGE_COLOR,
};

// The least items in a block: enough work to pay for a claim.
#define BODY_BLOCK   64
#define BULLET_BLOCK 16 // bodies, of which the bullets sweep
#define JOINT_BLOCK  2  // joint blocks, or groups of eight joints
#define LANE_BLOCK   4  // contact lane blocks, or groups of eight constraints
#define GROUP        8  // constraints in a group, about a lane block's work

// The step's work: the constraints, their colors and blocks, and the
// runner that runs the stages.
typedef struct StepWork
{
    m2StageRunner runner;
    m2World* world;
    m2ContactPlan plan;
    m2JointConstraint* joints;
    m2JointColors jointColors;
    float h;
    float invH;
    bool firstSubstep;
    int32_t movingCount; // bodies the integrator moves
    m2ContactStage op;   // what the color stages run
} StepWork;

static int32_t Groups(int32_t count)
{
    return (count + GROUP - 1) / GROUP;
}

static int32_t MinI(int32_t a, int32_t b)
{
    return a < b ? a : b;
}

// Items [begin, end) of a stage made of lanes lane blocks, then groups of
// count constraints: the lane blocks, and the constraints of the groups.
typedef struct Parts
{
    int32_t laneBegin;
    int32_t laneEnd;
    int32_t begin;
    int32_t end;
} Parts;

static Parts SplitParts(int32_t begin, int32_t end, int32_t lanes, int32_t count)
{
    Parts p;
    p.laneBegin = MinI(begin, lanes);
    p.laneEnd = MinI(end, lanes);
    p.begin = MinI((begin > lanes ? begin - lanes : 0) * GROUP, count);
    p.end = MinI((end > lanes ? end - lanes : 0) * GROUP, count);
    return p;
}

// The last step's coloring, for the counters.
static void RecordColoring(m2World* world, const StepWork* w)
{
    const int32_t* colorStart = w->plan.colorStart;
    const int32_t* jointStart = w->jointColors.slotStart;
    const int32_t* jointBlocks = w->jointColors.blockStart;
    world->solver.lastConstraintCount = w->plan.count;
    world->solver.lastOverflow = colorStart[M2_GRAPH_COLORS + 1] - colorStart[M2_GRAPH_COLORS] +
                                 jointStart[M2_GRAPH_COLORS + 1] - jointStart[M2_GRAPH_COLORS];
    world->solver.lastGraphColors = 0;
    for (int32_t c = 0; c < M2_GRAPH_COLORS; ++c)
    {
        bool used = colorStart[c + 1] > colorStart[c] || jointStart[c + 1] > jointStart[c] ||
                    jointBlocks[c + 1] > jointBlocks[c];
        world->solver.lastGraphColors += used ? 1 : 0;
    }
}

// Selects and colors the constraints, joints first, and lays out the
// blocks; the stages prepare them.
static void PlanStep(m2World* world, StepWork* w, float h, float invH)
{
    w->world = world;
    w->h = h;
    w->invH = invH;
    w->plan.constraints = (m2ContactConstraint*)world->solver.constraintScratch;
    w->plan.invH = invH;
    w->plan.reversed = false;
    w->movingCount = ListMovingBodies(world);
    w->joints =
        (m2JointConstraint*)((uint8_t*)world->solver.constraintScratch +
                             (size_t)world->contacts.pairCapacity * sizeof(m2ContactConstraint));
    m2ClearColors(world);
    int32_t joints = m2SelectJoints(world);
    m2ColorJoints(world, joints, w->joints, &w->jointColors);
    w->plan.count = m2SelectContacts(world, w->plan.constraints);
    m2PlanContacts(world, &w->plan, h);
    RecordColoring(world, w);
}

static int32_t LaneBlocks(const StepWork* w)
{
    return w->plan.blockStart[M2_GRAPH_COLORS];
}

static int32_t JointBlocks(const StepWork* w)
{
    return w->jointColors.blockStart[M2_GRAPH_COLORS];
}

// The joints that have a slot: all but the plain ones in blocks.
static int32_t JointSlots(const StepWork* w)
{
    return w->jointColors.slotStart[M2_GRAPH_COLORS + 1];
}

static int32_t OverflowCount(const StepWork* w)
{
    return w->plan.colorStart[M2_GRAPH_COLORS + 1] - w->plan.colorStart[M2_GRAPH_COLORS];
}

// Every lane block, then the overflow's constraints.
static void PrepareContacts(StepWork* w, int32_t begin, int32_t end)
{
    Parts p = SplitParts(begin, end, LaneBlocks(w), OverflowCount(w));
    m2PrepareContactBlocks(w->world, &w->plan, p.laneBegin, p.laneEnd);
    m2PrepareContactOverflow(w->world, &w->plan, p.begin, p.end);
}

// Every joint block, then the joints in slots.
static void PrepareJoints(StepWork* w, int32_t begin, int32_t end)
{
    Parts p = SplitParts(begin, end, JointBlocks(w), JointSlots(w));
    m2PrepareJointBlocks(w->world, p.laneBegin, p.laneEnd, w->h);
    m2PrepareJointSlots(w->world, w->joints, p.begin, p.end, w->h);
}

// Writes the solved velocities of the bodies in places [begin, end) of
// the moving list back to the bodies; only a moving body's can change.
static void FinishBodies(m2World* world, int32_t begin, int32_t end)
{
    const int32_t* moving = world->solver.movingBodies;
    for (int32_t place = begin; place < end; ++place)
    {
        int32_t i = moving[place];
        world->bodies.linearVelocities[i] = world->solver.bodyStates[i].v;
        world->bodies.angularVelocities[i] = world->solver.bodyStates[i].w;
    }
}

// The contact blocks and the joint blocks among a stage's blocks
// [begin, end), when contacts contact blocks come first.
typedef struct BlockParts
{
    int32_t contactBegin;
    int32_t contactEnd;
    int32_t jointBegin;
    int32_t jointEnd;
} BlockParts;

static BlockParts SplitBlocks(int32_t begin, int32_t end, int32_t contacts)
{
    BlockParts p;
    p.contactBegin = MinI(begin, contacts);
    p.contactEnd = MinI(end, contacts);
    p.jointBegin = begin - p.contactBegin;
    p.jointEnd = end - p.contactEnd;
    return p;
}

// Every contact block, every joint block, then the joints in slots.
static void Store(StepWork* w, int32_t begin, int32_t end)
{
    Parts p = SplitParts(begin, end, LaneBlocks(w) + JointBlocks(w), JointSlots(w));
    BlockParts b = SplitBlocks(p.laneBegin, p.laneEnd, LaneBlocks(w));
    m2RunContactBlocks(w->world, &w->plan, m2_stageStore, b.contactBegin, b.contactEnd);
    m2StoreJointBlocks(w->world, b.jointBegin, b.jointEnd);
    m2StoreJointImpulses(w->world, w->joints + p.begin, p.end - p.begin);
}

// Runs the stage's pass on joint blocks [begin, end).
static void RunJointBlocks(StepWork* w, int32_t begin, int32_t end)
{
    if (w->op == m2_stageWarmStart)
    {
        m2WarmStartJointBlocks(w->world, begin, end);
    }
    else if (w->op == m2_stageSolve || w->op == m2_stageRelax)
    {
        m2SolveJointBlocks(w->world, begin, end, w->op == m2_stageSolve);
    }
}

// Runs the stage's pass on joint slots [begin, end).
static void RunJoints(StepWork* w, int32_t begin, int32_t end)
{
    if (w->op == m2_stageWarmStart)
    {
        m2WarmStartJoints(w->world, w->joints + begin, end - begin);
    }
    else if (w->op == m2_stageSolve || w->op == m2_stageRelax)
    {
        m2SolveJoints(w->world, w->joints + begin, end - begin, w->op == m2_stageSolve, w->invH);
    }
}

// A color's contact blocks, its joint blocks, then its joints in slots.
static void RunColor(StepWork* w, int32_t color, int32_t begin, int32_t end)
{
    int32_t laneStart = w->plan.blockStart[color];
    int32_t lanes = w->plan.blockStart[color + 1] - laneStart;
    int32_t blockStart = w->jointColors.blockStart[color];
    int32_t blocks = w->jointColors.blockStart[color + 1] - blockStart;
    int32_t jointStart = w->jointColors.slotStart[color];
    Parts p =
        SplitParts(begin, end, lanes + blocks, w->jointColors.slotStart[color + 1] - jointStart);
    BlockParts b = SplitBlocks(p.laneBegin, p.laneEnd, lanes);
    m2RunContactBlocks(w->world, &w->plan, w->op, laneStart + b.contactBegin,
                       laneStart + b.contactEnd);
    RunJointBlocks(w, blockStart + b.jointBegin, blockStart + b.jointEnd);
    if (p.end > p.begin)
    {
        RunJoints(w, jointStart + p.begin, jointStart + p.end);
    }
}

static void RunStage(void* context, int32_t stage, int32_t begin, int32_t end)
{
    StepWork* w = (StepWork*)context;
    switch (stage)
    {
    case STAGE_PREPARE_JOINTS:
        PrepareJoints(w, begin, end);
        break;
    case STAGE_PREPARE_CONTACTS:
        PrepareContacts(w, begin, end);
        break;
    case STAGE_INTEGRATE_VELOCITIES:
        IntegrateVelocities(w->world, begin, end, w->h, w->firstSubstep);
        break;
    case STAGE_INTEGRATE_POSITIONS:
        IntegratePositions(w->world, begin, end, w->h, w->invH);
        break;
    case STAGE_STORE:
        Store(w, begin, end);
        break;
    case STAGE_FINISH:
        FinishBodies(w->world, begin, end);
        break;
    case STAGE_CONTINUOUS:
        m2SolveContinuous(w->world, begin, end);
        break;
    case STAGE_FAST:
        m2SweepFastBodies(w->world, begin, end);
        break;
    default:
        RunColor(w, stage - STAGE_COLOR, begin, end);
        break;
    }
}

// One pass over every color, then the overflow on the calling thread:
// its joints, then its contacts.
static void RunColors(StepWork* w, m2ContactStage op)
{
    w->op = op;
    for (int32_t c = 0; c < M2_GRAPH_COLORS; ++c)
    {
        int32_t lanes = w->plan.blockStart[c + 1] - w->plan.blockStart[c];
        int32_t blocks = w->jointColors.blockStart[c + 1] - w->jointColors.blockStart[c];
        int32_t slots = w->jointColors.slotStart[c + 1] - w->jointColors.slotStart[c];
        int32_t joints = op == m2_stageRestitution ? 0 : blocks + Groups(slots);
        m2StagesRun(&w->runner, STAGE_COLOR + c, lanes + joints, LANE_BLOCK);
    }
    RunJoints(w, w->jointColors.slotStart[M2_GRAPH_COLORS],
              w->jointColors.slotStart[M2_GRAPH_COLORS + 1]);
    m2RunContactOverflow(w->world, &w->plan, op);
}

// One substep: forces in; warm start, then the biased solve pushing
// overlap and joint error out; positions move; continuous collision
// clamps the fast bodies; then the relax pass, unbiased, removes the
// velocity the push added.
static void Substep(StepWork* w, int32_t index)
{
    int32_t bodies = w->world->bodies.maxBodyIndex;
    w->firstSubstep = index == 0;
    w->plan.reversed = (index & 1) != 0;
    m2StagesRun(&w->runner, STAGE_INTEGRATE_VELOCITIES, w->movingCount, BODY_BLOCK);
    RunColors(w, m2_stageWarmStart);
    RunColors(w, m2_stageSolve);
    m2StagesRun(&w->runner, STAGE_INTEGRATE_POSITIONS, w->movingCount, BODY_BLOCK);
    m2StagesRun(&w->runner, STAGE_CONTINUOUS, bodies, BULLET_BLOCK); // the last to move bodies
    RunColors(w, m2_stageRelax);
}

void m2SolveStep(m2World* world, float dt, int32_t substepCount)
{
    float h = dt / (float)substepCount;
    float invH = h > 0.0f ? 1.0f / h : 0.0f;
    world->lastInvH = invH;
    StepWork w;
    m2StagesBegin(&w.runner, world, RunStage, &w);
    PlanStep(world, &w, h, invH);
    m2StagesRun(&w.runner, STAGE_PREPARE_JOINTS, JointBlocks(&w) + Groups(JointSlots(&w)),
                JOINT_BLOCK);
    m2StagesRun(&w.runner, STAGE_PREPARE_CONTACTS, LaneBlocks(&w) + Groups(OverflowCount(&w)),
                LANE_BLOCK);
    for (int32_t sub = 0; sub < substepCount; ++sub)
    {
        Substep(&w, sub);
    }
    // Once per step: the bounce, then the impulses kept for the next
    // step's warm start, then the joints that could not hold.
    RunColors(&w, m2_stageRestitution);
    m2StagesRun(&w.runner, STAGE_STORE, LaneBlocks(&w) + JointBlocks(&w) + Groups(JointSlots(&w)),
                LANE_BLOCK);
    m2RunContactOverflow(world, &w.plan, m2_stageStore);
    m2StagesRun(&w.runner, STAGE_FINISH, w.movingCount, BODY_BLOCK);
    // Then the fast bodies sweep from where the step began.
    m2StagesRun(&w.runner, STAGE_FAST, world->bodies.maxBodyIndex, BULLET_BLOCK);
    m2StagesEnd(&w.runner);
    BreakJoints(world, invH);
}
