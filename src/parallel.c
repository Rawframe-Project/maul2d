// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2022 Erin Catto (Box2D)
//
// The task dispatch: the host's task hooks when it installed them, serial
// in the caller otherwise. The staged runner keeps one host task open for
// a whole solve, so a stage costs a few atomic operations instead of a
// trip through the host's scheduler.
//
// Follows Box2D v3's solver.c.
// Theirs: how the workers share a stage's blocks: from each one's own
// place on, then back from it.
// Ours: the host's tasks, joining and leaving a run, and the generations
// that keep a late worker out.
// Their license is in LICENSES/MIT-box2d.txt.

#include "parallel.h"

#include "fpenv.h"

#if defined(_MSC_VER)
#include <intrin.h> // interlocked operations, __yield
#endif
#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#include <immintrin.h> // _mm_pause
#define M2_PAUSE() _mm_pause()
#elif defined(_MSC_VER) && defined(_M_ARM64)
#define M2_PAUSE() __yield()
#elif defined(__aarch64__) || defined(__arm__)
#define M2_PAUSE() __asm__ __volatile__("yield")
#else
#define M2_PAUSE() ((void)0)
#endif

// How many participants the runner asks the host for: the host splits
// them into as many ranges as it has threads, and a range is one
// participant.
#define M2_STAGE_PARTICIPANTS 64

// How many pauses a participant waits for the next stage before it gives
// its thread back. Short until the host's enqueue has returned: a host
// that runs a range inside its enqueue runs it on the calling thread,
// which publishes nothing until the range returns.
#define M2_SPIN_SHORT 4096u
#define M2_SPIN_LONG  4194304u

// Where the hooks' enqueue is: still running, returned, or still running
// after a participant inside it waited the short while for nothing.
#define M2_ENQUEUING 0
#define M2_LAUNCHED  1
#define M2_STALLED   2

// The generation that tells participants the run is over.
#define M2_STAGES_OVER (-1L)

typedef struct TaskRange
{
    const m2TaskCall* call;
    int32_t start;
    int32_t end;
} TaskRange;

static M2_NOINLINE void RunRange(void* context)
{
    const TaskRange* range = (const TaskRange*)context;
    range->call->fn(range->start, range->end, range->call->context);
}

// What the host's hooks run, on a thread in any floating-point mode: the
// range inside the library's environment.
static void RunInEnvironment(int32_t start, int32_t end, void* context)
{
    TaskRange range = {(const m2TaskCall*)context, start, end};
    m2FloatEnvRun(RunRange, &range);
}

// The hooks are host code: they run in the host's environment, each
// through a helper whose body is only that call.
static M2_NOINLINE void* Enqueue(const m2World* world, m2TaskCall* call, int32_t itemCount,
                                 int32_t minRange)
{
    m2FloatHost host = m2FloatHostEnter();
    void* task =
        world->enqueueTask(RunInEnvironment, itemCount, minRange, call, world->userTaskContext);
    m2FloatHostLeave(host);
    return task;
}

static M2_NOINLINE void Finish(const m2World* world, void* task)
{
    m2FloatHost host = m2FloatHostEnter();
    world->finishTask(task, world->userTaskContext);
    m2FloatHostLeave(host);
}

void m2RunParallel(m2World* world, m2TaskFunction* fn, void* ctx, int32_t itemCount,
                   int32_t minRange)
{
    if (itemCount <= 0)
    {
        return;
    }
    if (world->enqueueTask != NULL)
    {
        m2TaskCall call = {fn, ctx};
        Finish(world, Enqueue(world, &call, itemCount, minRange));
        return;
    }
    fn(0, itemCount, ctx);
}

// The runner's atomics. Stores release and loads acquire, so a stage's
// inputs travel with its publication and its results with its count.
static long LoadLong(const volatile long* p)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange((volatile long*)p, 0, 0);
#else
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
#endif
}

static void StoreLong(volatile long* p, long value)
{
#if defined(_MSC_VER)
    (void)_InterlockedExchange(p, value);
#else
    __atomic_store_n(p, value, __ATOMIC_RELEASE);
#endif
}

// Adds value and returns what was there before.
static long AddLong(volatile long* p, long value)
{
#if defined(_MSC_VER)
    return _InterlockedExchangeAdd(p, value);
#else
    return __atomic_fetch_add(p, value, __ATOMIC_ACQ_REL);
#endif
}

// Replaces *p with desired when it holds expected; returns whether it did.
M2_NODISCARD static bool SwapLong(volatile long* p, long expected, long desired)
{
#if defined(_MSC_VER)
    return _InterlockedCompareExchange(p, desired, expected) == expected;
#else
    return __atomic_compare_exchange_n(p, &expected, desired, false, __ATOMIC_ACQ_REL,
                                       __ATOMIC_ACQUIRE);
#endif
}

int32_t m2ClaimSlots(volatile long* cursor, int32_t count, int32_t capacity)
{
    for (;;)
    {
        long start = LoadLong(cursor);
        if (start > (long)capacity)
        {
            return -1;
        }
        bool fits = (long)count <= (long)capacity - start;
        long next = fits ? start + (long)count : (long)capacity + 1;
        if (SwapLong(cursor, start, next))
        {
            return fits ? (int32_t)start : -1;
        }
    }
}

// Takes block k of the publication with the given generation, when no one
// has; a participant that read an older publication takes nothing.
M2_NODISCARD static bool Take(m2StageRunner* runner, int32_t k, long generation)
{
    return SwapLong(&runner->blocks[k], 2 * generation, 2 * generation + 1);
}

static void RunBlock(m2StageRunner* runner, int32_t k)
{
    int32_t begin = k * runner->blockSize;
    int32_t end = begin + runner->blockSize;
    end = end < runner->items ? end : runner->items;
    runner->run(runner->context, runner->stage, begin, end);
}

// Runs blocks from the participant's share on, then back from it, until
// a block is taken; returns how many it ran. Shares follow the order the
// participants joined, so a participant tends to run the same items in
// every stage, as in Box2D.
static long RunShare(m2StageRunner* runner, int32_t participant, long generation)
{
    int32_t count = (int32_t)LoadLong(&runner->blockCount);
    int32_t workers = (int32_t)LoadLong(&runner->workers);
    int32_t start = participant < workers ? (int32_t)(((int64_t)participant * count) / workers)
                                          : participant % count;
    long ran = 0;
    for (int32_t k = start; Take(runner, k, generation); k = k + 1 < count ? k + 1 : 0)
    {
        RunBlock(runner, k);
        ran += 1;
    }
    for (int32_t k = start > 0 ? start - 1 : count - 1; Take(runner, k, generation);
         k = k > 0 ? k - 1 : count - 1)
    {
        RunBlock(runner, k);
        ran += 1;
    }
    return ran;
}

// A participant: runs the blocks of each stage published, until the run
// is over or no stage comes for a while.
static void Participate(int32_t start, int32_t end, void* context)
{
    (void)start;
    (void)end;
    m2StageRunner* runner = (m2StageRunner*)context;
    int32_t participant = (int32_t)AddLong(&runner->joined, 1) + 1; // the caller is 0
    long seen = 0;
    uint32_t idle = 0;
    for (;;)
    {
        long sync = LoadLong(&runner->sync);
        if (sync == M2_STAGES_OVER)
        {
            return;
        }
        if (sync != seen)
        {
            seen = sync;
            idle = 0;
            long ran = RunShare(runner, participant, sync);
            if (ran > 0)
            {
                (void)AddLong(&runner->done, ran);
            }
            continue;
        }
        idle += 1;
        long launched = LoadLong(&runner->launched);
        bool waited = idle > (launched == M2_LAUNCHED ? M2_SPIN_LONG : M2_SPIN_SHORT);
        if (launched == M2_STALLED || waited)
        {
            // Inside a stalled enqueue the next range is surely on the
            // calling thread too: it leaves at once.
            (void)SwapLong(&runner->launched, M2_ENQUEUING, M2_STALLED);
            (void)AddLong(&runner->joined, -1);
            return;
        }
        M2_PAUSE();
    }
}

void m2StagesBegin(m2StageRunner* runner, m2World* world, m2StageFunction* run, void* context)
{
    runner->world = world;
    runner->run = run;
    runner->context = context;
    runner->generation = 0;
    runner->parallel = world->enqueueTask != NULL;
    runner->task = NULL;
    runner->call = (m2TaskCall){Participate, runner};
    StoreLong(&runner->launched, M2_ENQUEUING);
    StoreLong(&runner->joined, 0);
    StoreLong(&runner->sync, 0);
    if (runner->parallel)
    {
        runner->task = Enqueue(world, &runner->call, M2_STAGE_PARTICIPANTS, 1);
        StoreLong(&runner->launched, M2_LAUNCHED);
    }
}

// Splits the items into at most four blocks per thread so far, as Box2D
// does, and frees each block for this generation.
static void Publish(m2StageRunner* runner, int32_t stage, int32_t itemCount, int32_t minBlock)
{
    int32_t workers = (int32_t)LoadLong(&runner->joined) + 1;
    int32_t most = 4 * workers < M2_STAGE_BLOCKS ? 4 * workers : M2_STAGE_BLOCKS;
    int32_t count = (itemCount + minBlock - 1) / minBlock;
    count = count < most ? count : most;
    runner->generation += 1;
    long generation = (long)runner->generation;
    runner->stage = stage;
    runner->items = itemCount;
    runner->blockSize = (itemCount + count - 1) / count;
    count = (itemCount + runner->blockSize - 1) / runner->blockSize;
    StoreLong(&runner->blockCount, count);
    StoreLong(&runner->workers, workers);
    for (int32_t k = 0; k < count; ++k)
    {
        StoreLong(&runner->blocks[k], 2 * generation);
    }
    StoreLong(&runner->done, 0);
    StoreLong(&runner->sync, generation);
}

void m2StagesRun(m2StageRunner* runner, int32_t stage, int32_t itemCount, int32_t minBlock)
{
    if (itemCount <= 0)
    {
        return;
    }
    if (!runner->parallel || itemCount <= minBlock)
    {
        runner->run(runner->context, stage, 0, itemCount);
        return;
    }
    Publish(runner, stage, itemCount, minBlock);
    long generation = (long)runner->generation;
    long ran = RunShare(runner, 0, generation);
    // A share stops at the first block taken, so the caller sweeps every
    // block once more: no block is left behind whoever has joined.
    long count = runner->blockCount;
    for (int32_t k = 0; k < count; ++k)
    {
        if (Take(runner, k, generation))
        {
            RunBlock(runner, k);
            ran += 1;
        }
    }
    (void)AddLong(&runner->done, ran);
    while (LoadLong(&runner->done) != count)
    {
        M2_PAUSE();
    }
}

void m2StagesEnd(m2StageRunner* runner)
{
    if (!runner->parallel)
    {
        return;
    }
    StoreLong(&runner->sync, M2_STAGES_OVER);
    Finish(runner->world, runner->task);
}
