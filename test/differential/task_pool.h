// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// One persistent thread pool that both libraries' task hooks run on, so a
// speed comparison with workers measures the libraries and not two
// different schedulers. With N workers it runs N - 1 threads, and the
// thread that waits for a task runs its ranges too; each of the N has its
// own worker index.

#ifndef MAUL2D_TEST_TASK_POOL_H_DIFF
#define MAUL2D_TEST_TASK_POOL_H_DIFF

#include <stdatomic.h>
#include <stdint.h>

typedef struct DiffPoolTask DiffPoolTask;

// Runs [start, end) of a task on worker `worker`, below the pool's count.
typedef void DiffPoolRun(const DiffPoolTask* task, int start, int end, uint32_t worker);

struct DiffPoolTask
{
    DiffPoolRun* run;
    void* function; // the library's task function, which run casts back
    void* context;  // the library's task context
    int itemCount;
    int grain;
    int nextStart;      // the first item no worker has taken yet
    atomic_int pending; // ranges taken or not that have not finished
    uint64_t order;
    int used;
};

// Starts the pool's threads; 0 or 1 starts none. Aborts on failure.
void DiffPoolStart(int workers);
void DiffPoolStop(void);
int DiffPoolWorkers(void);

// Splits [0, itemCount) into ranges of at least minRange, one per worker
// or fewer, and queues them behind every earlier task's.
DiffPoolTask* DiffPoolEnqueue(DiffPoolRun* run, void* function, void* context, int itemCount,
                              int minRange);
// Returns once every range of the task has run, and frees its slot.
void DiffPoolFinish(DiffPoolTask* task);

#endif // MAUL2D_TEST_TASK_POOL_H_DIFF
