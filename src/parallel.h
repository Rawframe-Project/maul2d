// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The task dispatch every parallel phase goes through, and the staged
// runner the solver uses: one task for the whole solve, whose
// participants run the blocks of each stage the calling thread
// publishes.

#ifndef MAUL2D_SRC_PARALLEL_H
#define MAUL2D_SRC_PARALLEL_H

#include "world_internal.h"

// Runs fn over [0, itemCount) in ranges of at least minRange: through the
// host's task hooks when it installed them, serial in the caller
// otherwise. Results never depend on the split.
void m2RunParallel(m2World* world, m2TaskFunction* fn, void* ctx, int32_t itemCount,
                   int32_t minRange);

// Claims count slots of a shared array of capacity slots, whose cursor
// starts at 0: returns the first slot claimed, or -1 when they do not
// fit. A failed claim leaves the cursor past capacity, so every later
// claim fails too and the cursor never wraps; the cursor then says the
// array overflowed.
M2_NODISCARD int32_t m2ClaimSlots(volatile long* cursor, int32_t count, int32_t capacity);

// The most blocks a stage is split into.
#define M2_STAGE_BLOCKS 256

// Runs items [begin, end) of a stage.
typedef void m2StageFunction(void* context, int32_t stage, int32_t begin, int32_t end);

// The dispatch body and context a host task runs.
typedef struct m2TaskCall
{
    m2TaskFunction* fn;
    void* context;
} m2TaskCall;

// A staged run, after Box2D v3's solver. The calling thread publishes
// each stage in turn, split into blocks, and waits until all are done;
// participants, run by the host's task hooks, take blocks as they come,
// each starting at its own share so that the same thread tends to run
// the same items stage after stage. A block writes only its own items
// and reads what earlier stages finished, so which thread runs it never
// changes a bit.
typedef struct m2StageRunner
{
    alignas(64) volatile long sync;                    // the publication's generation
    volatile long launched;                            // where the hooks' enqueue is
    volatile long joined;                              // participants so far
    alignas(64) volatile long done;                    // the publication's blocks finished
    alignas(64) volatile long blocks[M2_STAGE_BLOCKS]; // 2 g free, 2 g + 1 taken
    // The publication, written before its generation and read after it.
    volatile long blockCount; // also read by participants still on the last one
    volatile long workers;
    int32_t stage;
    int32_t items;
    int32_t blockSize;
    uint32_t generation;
    m2World* world;
    m2StageFunction* run;
    void* context;
    bool parallel;
    void* task;
    m2TaskCall call;
} m2StageRunner;

// Starts the participants through the host's hooks, when installed.
void m2StagesBegin(m2StageRunner* runner, m2World* world, m2StageFunction* run, void* context);

// Runs items [0, itemCount) of a stage, in blocks of at least minBlock
// items, and returns when all are done. What the calling thread wrote
// before is visible to every block, and what the blocks wrote is visible
// after.
void m2StagesRun(m2StageRunner* runner, int32_t stage, int32_t itemCount, int32_t minBlock);

// Releases the participants and waits for the host's task.
void m2StagesEnd(m2StageRunner* runner);

#endif // MAUL2D_SRC_PARALLEL_H
