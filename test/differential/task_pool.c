// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The shared task pool: a mutex-guarded table of tasks, taken range by
// range in the order they were queued. Box2D keeps several tasks in
// flight at once (its solver queues one per worker, which run together),
// so the table holds many; Maul2D keeps one. As in enkiTS, which Box2D's
// samples use, an idle thread spins a while before it sleeps, and the
// thread that waits for a task runs its ranges too, so a parallel loop
// costs a wake-up only after a long quiet spell.

#define _POSIX_C_SOURCE 200809L // pthreads under strict C23

#include "task_pool.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>
#define POOL_PAUSE() _mm_pause()
#else
#define POOL_PAUSE() ((void)0)
#endif

enum
{
    POOL_MAX_THREADS = 32,
    POOL_MAX_TASKS = 128,
    POOL_SPINS = 20000 // about 50 microseconds of pauses before a thread sleeps
};

static pthread_mutex_t s_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_work = PTHREAD_COND_INITIALIZER;
static pthread_t s_threads[POOL_MAX_THREADS];
static int s_workers;     // the pool's threads and the waiting thread
static int s_threadCount; // the pool's threads alone: s_workers - 1
static int s_stopping;
static uint64_t s_order;
static DiffPoolTask s_tasks[POOL_MAX_TASKS];
static atomic_int s_open; // ranges queued and not taken, read without the mutex

static void Fail(const char* what)
{
    (void)fprintf(stderr, "task pool: %s\n", what);
    exit(1);
}

// The earliest queued task with a range left, or NULL. Under the mutex.
static DiffPoolTask* NextTask(void)
{
    DiffPoolTask* best = NULL;
    for (int i = 0; i < POOL_MAX_TASKS; ++i)
    {
        DiffPoolTask* t = &s_tasks[i];
        if (t->used && t->nextStart < t->itemCount && (best == NULL || t->order < best->order))
        {
            best = t;
        }
    }
    return best;
}

// Takes and runs one range of the earliest task, if any is open; returns
// whether it ran one. Called and returns without the mutex.
static int RunOne(uint32_t worker)
{
    if (atomic_load_explicit(&s_open, memory_order_acquire) == 0)
    {
        return 0;
    }
    (void)pthread_mutex_lock(&s_mutex);
    DiffPoolTask* t = NextTask();
    if (t == NULL)
    {
        (void)pthread_mutex_unlock(&s_mutex);
        return 0;
    }
    int start = t->nextStart;
    int end = start + t->grain < t->itemCount ? start + t->grain : t->itemCount;
    t->nextStart = end;
    atomic_fetch_sub_explicit(&s_open, 1, memory_order_relaxed);
    (void)pthread_mutex_unlock(&s_mutex);
    t->run(t, start, end, worker);
    // The waiting thread reads pending without the mutex; release orders
    // the range's writes before it.
    atomic_fetch_sub_explicit(&t->pending, 1, memory_order_release);
    return 1;
}

static void* WorkerMain(void* arg)
{
    uint32_t worker = (uint32_t)(uintptr_t)arg;
    int idle = 0;
    for (;;)
    {
        if (RunOne(worker))
        {
            idle = 0;
            continue;
        }
        if (++idle < POOL_SPINS)
        {
            POOL_PAUSE();
            continue;
        }
        (void)pthread_mutex_lock(&s_mutex);
        while (!s_stopping && atomic_load_explicit(&s_open, memory_order_relaxed) == 0)
        {
            (void)pthread_cond_wait(&s_work, &s_mutex);
        }
        int stop = s_stopping;
        (void)pthread_mutex_unlock(&s_mutex);
        if (stop)
        {
            return NULL;
        }
        idle = 0;
    }
}

void DiffPoolStart(int workers)
{
    if (workers > POOL_MAX_THREADS)
    {
        Fail("too many workers");
    }
    s_stopping = 0;
    s_workers = workers > 1 ? workers : 1;
    s_threadCount = 0;
    atomic_store(&s_open, 0);
    for (int i = 0; i + 1 < s_workers; ++i)
    {
        if (pthread_create(&s_threads[i], NULL, WorkerMain, (void*)(uintptr_t)i) != 0)
        {
            Fail("pthread_create failed");
        }
        s_threadCount += 1;
    }
}

void DiffPoolStop(void)
{
    (void)pthread_mutex_lock(&s_mutex);
    s_stopping = 1;
    (void)pthread_cond_broadcast(&s_work);
    (void)pthread_mutex_unlock(&s_mutex);
    for (int i = 0; i < s_threadCount; ++i)
    {
        (void)pthread_join(s_threads[i], NULL);
    }
    s_threadCount = 0;
}

int DiffPoolWorkers(void)
{
    return s_workers;
}

DiffPoolTask* DiffPoolEnqueue(DiffPoolRun* run, void* function, void* context, int itemCount,
                              int minRange)
{
    (void)pthread_mutex_lock(&s_mutex);
    DiffPoolTask* t = NULL;
    for (int i = 0; i < POOL_MAX_TASKS && t == NULL; ++i)
    {
        t = s_tasks[i].used ? NULL : &s_tasks[i];
    }
    if (t == NULL)
    {
        Fail("too many tasks in flight");
    }
    int grain = (itemCount + s_workers - 1) / s_workers;
    grain = grain < minRange ? minRange : grain;
    grain = grain < 1 ? 1 : grain;
    int ranges = (itemCount + grain - 1) / grain;
    t->run = run;
    t->function = function;
    t->context = context;
    t->itemCount = itemCount;
    t->grain = grain;
    t->nextStart = 0;
    atomic_store_explicit(&t->pending, ranges, memory_order_relaxed);
    t->order = s_order++;
    t->used = 1;
    atomic_fetch_add_explicit(&s_open, ranges, memory_order_release);
    (void)pthread_cond_broadcast(&s_work);
    (void)pthread_mutex_unlock(&s_mutex);
    return t;
}

void DiffPoolFinish(DiffPoolTask* task)
{
    // The waiting thread is the last worker index, which no pool thread
    // has.
    uint32_t worker = (uint32_t)(s_workers - 1);
    while (atomic_load_explicit(&task->pending, memory_order_acquire) > 0)
    {
        if (!RunOne(worker))
        {
            POOL_PAUSE();
        }
    }
    (void)pthread_mutex_lock(&s_mutex);
    task->used = 0;
    (void)pthread_mutex_unlock(&s_mutex);
}
