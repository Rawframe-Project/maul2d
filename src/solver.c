// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2023 Erin Catto (Box2D)
//
// The step: the solver stages in order, and the joint break pass. Like
// Box2D v3's solver, the step is a list of stages over blocks: preparing
// the joints and the contacts, integrating the bodies, and each graph
// color's joints and contacts, and the bullets' sweeps. One host task
// runs the whole solve, and the calling thread publishes each stage in
// turn; the overflow runs on the calling thread between stages. A block
// writes only its own items, so the split never changes a bit.
//
// Follows Box2D v3's solver.c.
// Theirs: the order of a step's stages and of a substep's passes.
// Ours: the stages for choosing and storing, the breaking of joints, the
// fixed order of everything.
// Their license is in LICENSES/MIT-box2d.txt.

#include "solver.h"

#include "ccd.h"
#include "contact_solver.h"
#include "crossing.h"
#include "graph_color.h"
#include "integrate.h"
#include "joint.h"
#include "joint_solver.h"
#include "pair_rank.h"
#include "parallel.h"
#include "proxies.h"
#include "world_internal.h"

#include "maul2d/base.h"

#include <string.h>

// A body the integrator moves this substep.
M2_NODISCARD static bool Moving(const m2World* world, int32_t i)
{
    return world->bodies.alive[i] != 0 && world->bodies.types[i] != (uint8_t)m2_staticBody &&
           world->bodies.asleep[i] == 0 && world->bodies.disabled[i] == 0;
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

// Whether the bodies [begin, end) all sleep; eight are looked at at once.
M2_NODISCARD static bool AllSleep(const m2World* world, int32_t begin, int32_t end)
{
    uint64_t eight = 0;
    if (end - begin == 8)
    {
        memcpy(&eight, world->bodies.asleep + begin, sizeof(eight));
    }
    return eight == 0x0101010101010101u;
}

// Lists the bodies the integrator moves, in slot order, and starts the solver
// state of every body but the sleepers, and the padding lanes' dummy after them:
// the contacts read a still body's too, but nothing a sleeper's.
static int32_t ListMovingBodies(m2World* world)
{
    int32_t slots = world->bodies.maxBodyIndex;
    int32_t count = 0;
    int32_t dummy = world->bodies.bodyCapacity;
    world->solver.bodyStates[dummy] = StartState(world, dummy);
#ifndef NDEBUG
    memset(world->solver.bodyStates, 0xFF, (size_t)slots * sizeof(m2BodyState)); // no numbers
#endif
    for (int32_t begin = 0; begin < slots; begin += 8)
    {
        int32_t end = slots - begin < 8 ? slots : begin + 8;
        if (AllSleep(world, begin, end))
        {
            continue;
        }
        for (int32_t i = begin; i < end; ++i)
        {
            if (world->bodies.asleep[i] != 0)
            {
                continue;
            }
            world->solver.bodyStates[i] = StartState(world, i);
            if (Moving(world, i))
            {
                world->solver.movingBodies[count] = i;
                count += 1;
            }
        }
    }
    return count;
}

// Breaks overloaded joints. Reaction magnitudes come straight from the
// stored impulses, so breaking is a pure function of state: twins snap on
// the same step and replays never disagree. Canonical joint order; the
// destroyed id is reported with the generation it had. Returns whether any
// broke.
M2_NODISCARD static bool BreakJoints(m2World* world, float invH)
{
    bool any = false;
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
        any = true;
    }
    return any;
}

/// The stages. The colors' stages run warm start, solve, relax and
// restitution in turn, as the step sets them.
enum
{
    STAGE_SELECT_JOINTS,
    STAGE_SELECT_CONTACTS,
    STAGE_PREPARE_JOINTS,
    STAGE_PREPARE_CONTACTS,
    STAGE_INTEGRATE_VELOCITIES,
    STAGE_INTEGRATE_POSITIONS,
    STAGE_STORE,
    STAGE_FINISH,
    STAGE_CONTINUOUS,
    STAGE_FAST,
    STAGE_LET_GO,
    STAGE_MEET,
    STAGE_COLOR,
};

// The least items in a block: enough work to pay for a claim.
#define PAIR_BLOCK   128 // pairs, or joints, to select from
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
    int32_t bullets;     // that move
    int32_t freeBullets; // the ones of them that crossing.c looks at
    m2Crossers crossers;
    m2ContactStage op; // what the color stages run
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
    w->movingCount = ListMovingBodies(world);
    w->joints =
        (m2JointConstraint*)((uint8_t*)world->solver.constraintScratch +
                             (size_t)world->contacts.pairCapacity * sizeof(m2ContactConstraint));
    m2ClearColors(world);
    m2StagesRun(&w->runner, STAGE_SELECT_JOINTS, world->joints.maxJointIndex, PAIR_BLOCK);
    m2ColorJoints(world, w->joints, &w->jointColors);
    m2StagesRun(&w->runner, STAGE_SELECT_CONTACTS, world->contacts.busyCount, PAIR_BLOCK);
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

// The joints that have a slot: all but those in blocks.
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
// the moving list back to the bodies, and sets aside the ones they began the
// step with; only a moving body's can change.
static void FinishBodies(m2World* world, int32_t begin, int32_t end)
{
    const int32_t* moving = world->solver.movingBodies;
    for (int32_t place = begin; place < end; ++place)
    {
        int32_t i = moving[place];
        const m2BodyState* state = &world->solver.bodyStates[i];
        world->solver.startVelocities[i] = world->bodies.linearVelocities[i];
        world->bodies.linearVelocities[i] = state->v;
        world->bodies.angularVelocities[i] = state->w;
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
        m2SolveJointBlocks(w->world, begin, end, w->op == m2_stageSolve, w->invH);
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

// The next slots in a row among the moving bodies [*place, end), as a range of
// slots; false when none is left.
M2_NODISCARD static bool NextRun(const int32_t* moving, int32_t* place, int32_t end, int32_t* first,
                                 int32_t* last)
{
    int32_t k = *place;
    if (k >= end)
    {
        return false;
    }
    *first = moving[k];
    // The list ascends: where nobody between them rests, the rest is one run.
    k = moving[end - 1] - moving[k] == end - 1 - k ? end : k + 1;
    while (k < end && moving[k] == moving[k - 1] + 1)
    {
        k += 1;
    }
    *last = moving[k - 1] + 1;
    *place = k;
    return true;
}

// Runs the sweeps of the bullets, or of the other fast bodies, or lets the bullets that
// hang go, for the moving bodies [begin, end).
static void Sweep(StepWork* w, int32_t stage, int32_t begin, int32_t end)
{
    m2World* world = w->world;
    int32_t first = 0;
    int32_t last = 0;
    while (NextRun(world->solver.movingBodies, &begin, end, &first, &last))
    {
        if (stage == STAGE_CONTINUOUS)
        {
            m2SolveContinuous(world, first, last);
            continue;
        }
        if (stage == STAGE_LET_GO)
        {
            m2LetBulletsGo(world, first, last);
            continue;
        }
        m2SweepFastBodies(world, first, last);
        // Every body of the range is where the step leaves it, but for the
        // bullets that meet something.
        m2MarkLeavers(world, first, last);
        if (w->freeBullets > 0)
        {
            m2MarkTurned(world, first, last);
        }
    }
}

static void RunStage(void* context, int32_t stage, int32_t begin, int32_t end)
{
    StepWork* w = (StepWork*)context;
    switch (stage)
    {
    case STAGE_SELECT_JOINTS:
        m2SelectJoints(w->world, begin, end);
        break;
    case STAGE_SELECT_CONTACTS:
        m2SelectContacts(w->world, begin, end);
        break;
    case STAGE_PREPARE_JOINTS:
        PrepareJoints(w, begin, end);
        break;
    case STAGE_PREPARE_CONTACTS:
        PrepareContacts(w, begin, end);
        break;
    case STAGE_INTEGRATE_VELOCITIES:
        m2IntegrateVelocities(w->world, begin, end, w->h, w->firstSubstep);
        break;
    case STAGE_INTEGRATE_POSITIONS:
        m2IntegratePositions(w->world, begin, end, w->h, w->invH);
        break;
    case STAGE_STORE:
        Store(w, begin, end);
        break;
    case STAGE_FINISH:
        FinishBodies(w->world, begin, end);
        break;
    case STAGE_CONTINUOUS:
    case STAGE_FAST:
    case STAGE_LET_GO:
        Sweep(w, stage, begin, end);
        break;
    case STAGE_MEET:
        m2MeetCrossers(w->world, begin, end, w->crossers);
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
    w->firstSubstep = index == 0;
    m2StagesRun(&w->runner, STAGE_INTEGRATE_VELOCITIES, w->movingCount, BODY_BLOCK);
    RunColors(w, m2_stageWarmStart);
    RunColors(w, m2_stageSolve);
    m2StagesRun(&w->runner, STAGE_INTEGRATE_POSITIONS, w->movingCount, BODY_BLOCK);
    m2StagesRun(&w->runner, STAGE_CONTINUOUS, w->movingCount,
                BULLET_BLOCK); // the last to move bodies
    RunColors(w, m2_stageRelax);
}

void m2SolveStep(m2World* world, float dt, int32_t substepCount)
{
    float h = dt / (float)substepCount;
    float invH = h > 0.0f ? 1.0f / h : 0.0f;
    world->lastInvH = invH;
    world->solver.substeps = substepCount;
    StepWork w;
    m2StagesBegin(&w.runner, world, RunStage, &w);
    PlanStep(world, &w, h, invH);
    m2StagesRun(&w.runner, STAGE_PREPARE_JOINTS, JointBlocks(&w) + Groups(JointSlots(&w)),
                JOINT_BLOCK);
    m2StagesRun(&w.runner, STAGE_PREPARE_CONTACTS, LaneBlocks(&w) + Groups(OverflowCount(&w)),
                LANE_BLOCK);
    w.freeBullets = m2ListFreeBullets(world, w.movingCount, &w.bullets);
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
    memset(world->solver.leftBoxes, 0, (size_t)world->bodies.maxBodyIndex);
    m2StagesRun(&w.runner, STAGE_FAST, w.movingCount, BULLET_BLOCK);
    if (w.bullets > 0)
    {
        m2StagesRun(&w.runner, STAGE_LET_GO, w.movingCount, BULLET_BLOCK);
    }
    // And then the bullets meet the bodies that moved.
    if (w.freeBullets > 0)
    {
        w.crossers = m2FindCrossers(world, w.freeBullets);
        m2StagesRun(&w.runner, STAGE_MEET, w.freeBullets, BULLET_BLOCK);
        m2SettleMeetings(world, w.freeBullets);
    }
    m2StagesEnd(&w.runner);
    world->solver.movingCount = w.movingCount;
    m2SpendRests(world); // before a break, which starts the states anew
    if (BreakJoints(world, invH))
    {
        world->solver.movingCount = ListMovingBodies(world); // a break wakes
    }
}
