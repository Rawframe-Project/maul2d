// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Times Maul2D and Box2D v3 on the same large scenes, through the same
// backend as the differential and on the same task pool. Timings are
// reported, never gated: docs/internals/performance.md keeps the targets
// and how to read them. Sleep is off, so every step does the full work.
//
//   differential_speed                          every scene, both libraries,
//                                               1, 2, 4 and 8 workers
//   differential_speed <scene> <library> <workers> [steps]
//                                               one run, for callgrind
//
// Each run also prints a check of the scene's state (a height, a count),
// so the two libraries can be seen to have done the same work.

#define _POSIX_C_SOURCE 200809L // clock_gettime under strict C23

#include "diff.h"
#include "task_pool.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct SpeedScene
{
    const char* name;
    int steps;
    void (*build)(const DiffBackend* b);
    double (*check)(const DiffBackend* b);
    const char* checkName;
} SpeedScene;

// The bodies a scene's check reads: [s_first, s_last].
static int s_first;
static int s_last;

static const DiffMaterial kMaterial = {0.6f, 0.0f, false};

static int AddStatic(const DiffBackend* b, float x, float y)
{
    return b->addBody(&(DiffBodyDef){DIFF_STATIC, x, y, 0.0f, 0.0f, 1.0f, false});
}

static int AddDynamic(const DiffBackend* b, float x, float y)
{
    return b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, x, y, 0.0f, 0.0f, 1.0f, false});
}

// 100 rows of 0.5 m boxes, 5050 in all, on a static floor.
static void BuildPyramid(const DiffBackend* b)
{
    enum
    {
        ROWS = 100
    };
    int floor = AddStatic(b, 0.0f, -0.5f);
    b->addBox(floor, 60.0f, 0.5f, &kMaterial);
    s_first = -1;
    for (int row = 0; row < ROWS; ++row)
    {
        int count = ROWS - row;
        for (int i = 0; i < count; ++i)
        {
            float x = 0.5f * ((float)i - 0.5f * (float)(count - 1));
            int box = AddDynamic(b, x, 0.25f + 0.5f * (float)row);
            b->addBox(box, 0.25f, 0.25f, &kMaterial);
            s_first = s_first < 0 ? box : s_first;
            s_last = box;
        }
    }
}

// The top box's height: 49.75 m while the pyramid stands.
static double CheckTop(const DiffBackend* b)
{
    return b->getState(s_last).y;
}

// 2400 circles and boxes in a 60 by 40 grid, dropped into a static bin
// 40 m wide, where they fall and pile up.
static void BuildScatter(const DiffBackend* b)
{
    enum
    {
        COLUMNS = 60,
        ROWS = 40
    };
    int floor = AddStatic(b, 0.0f, -0.5f);
    b->addBox(floor, 21.0f, 0.5f, &kMaterial);
    int left = AddStatic(b, -20.5f, 30.0f);
    b->addBox(left, 0.5f, 30.0f, &kMaterial);
    int right = AddStatic(b, 20.5f, 30.0f);
    b->addBox(right, 0.5f, 30.0f, &kMaterial);
    s_first = -1;
    for (int row = 0; row < ROWS; ++row)
    {
        for (int column = 0; column < COLUMNS; ++column)
        {
            int body = AddDynamic(b, -17.7f + 0.6f * (float)column, 1.0f + 0.6f * (float)row);
            if ((row + column) % 2 == 0)
            {
                b->addCircle(body, 0.25f, &kMaterial);
            }
            else
            {
                b->addBox(body, 0.22f, 0.22f, &kMaterial);
            }
            s_first = s_first < 0 ? body : s_first;
            s_last = body;
        }
    }
}

// The bodies' mean height.
static double CheckMeanHeight(const DiffBackend* b)
{
    double sum = 0.0;
    for (int i = s_first; i <= s_last; ++i)
    {
        sum += b->getState(i).y;
    }
    return sum / (double)(s_last - s_first + 1);
}

// A 60 by 60 net of 0.25 m balls 1 m apart, each pinned to its right and
// lower neighbors halfway between them (7080 revolute joints), hung from
// its two top corners.
static void BuildJointGrid(const DiffBackend* b)
{
    enum
    {
        N = 60
    };
    int ground = AddStatic(b, 0.0f, 0.0f);
    s_first = -1;
    for (int row = 0; row < N; ++row)
    {
        for (int column = 0; column < N; ++column)
        {
            int body = AddDynamic(b, (float)column, -(float)row);
            b->addCircle(body, 0.25f, &kMaterial);
            s_first = s_first < 0 ? body : s_first;
            s_last = body;
            if (column > 0)
            {
                b->addRevolute(body - 1, body, (float)column - 0.5f, -(float)row, 0.0f, 0.0f);
            }
            if (row > 0)
            {
                b->addRevolute(body - N, body, (float)column, 0.5f - (float)row, 0.0f, 0.0f);
            }
        }
    }
    b->addRevolute(ground, s_first, 0.0f, 0.0f, 0.0f, 0.0f);
    b->addRevolute(ground, s_first + N - 1, (float)(N - 1), 0.0f, 0.0f, 0.0f);
}

// The lowest ball's height.
static double CheckLowest(const DiffBackend* b)
{
    double lowest = 0.0;
    for (int i = s_first; i <= s_last; ++i)
    {
        lowest = fmin(lowest, b->getState(i).y);
    }
    return lowest;
}

// 1000 bullets of 0.1 m at 100 m/s in seeded directions, gravity off, in
// a closed 30 m square of 0.5 m static walls: 1.7 m a step, so only the
// sweep keeps them in. (A 0.1 m wall is thinner than Maul2D takes.)
static void BuildBullets(const DiffBackend* b)
{
    enum
    {
        COLUMNS = 40,
        ROWS = 25
    };
    const float half = 15.0f;
    const float wall = 0.25f;
    int bottom = AddStatic(b, 0.0f, -half);
    b->addBox(bottom, half + wall, wall, &kMaterial);
    int top = AddStatic(b, 0.0f, half);
    b->addBox(top, half + wall, wall, &kMaterial);
    int left = AddStatic(b, -half, 0.0f);
    b->addBox(left, wall, half + wall, &kMaterial);
    int right = AddStatic(b, half, 0.0f);
    b->addBox(right, wall, half + wall, &kMaterial);
    DiffMaterial bouncy = kMaterial;
    bouncy.restitution = 0.8f;
    uint32_t seed = 12345u;
    s_first = -1;
    for (int row = 0; row < ROWS; ++row)
    {
        for (int column = 0; column < COLUMNS; ++column)
        {
            seed = seed * 1664525u + 1013904223u;
            double angle = 6.283185307179586 * (double)(seed >> 8) / 16777216.0;
            DiffBodyDef def = {DIFF_DYNAMIC,
                               -11.7f + 0.6f * (float)column,
                               -7.2f + 0.6f * (float)row,
                               (float)(100.0 * cos(angle)),
                               (float)(100.0 * sin(angle)),
                               0.0f,
                               true};
            int body = b->addBody(&def);
            b->addCircle(body, 0.1f, &bouncy);
            s_first = s_first < 0 ? body : s_first;
            s_last = body;
        }
    }
}

// How many bullets are still inside the walls: 1000 when none tunneled.
static double CheckInside(const DiffBackend* b)
{
    int inside = 0;
    for (int i = s_first; i <= s_last; ++i)
    {
        DiffBodyState s = b->getState(i);
        inside += fabs(s.x) < 15.0 && fabs(s.y) < 15.0 ? 1 : 0;
    }
    return inside;
}

static const SpeedScene s_scenes[] = {
    {"large_pyramid", 300, BuildPyramid, CheckTop, "top box height"},
    {"scatter", 300, BuildScatter, CheckMeanHeight, "mean height"},
    {"joint_grid", 300, BuildJointGrid, CheckLowest, "lowest ball"},
    {"bullets", 300, BuildBullets, CheckInside, "bullets inside"},
};

static double NowMs(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1000.0 * (double)ts.tv_sec + 1.0e-6 * (double)ts.tv_nsec;
}

typedef struct RunResult
{
    double msPerStep;
    double check;
} RunResult;

static RunResult RunOnce(const SpeedScene* scene, const DiffBackend* b, int workers, int steps)
{
    DiffPoolStart(workers);
    DiffWorldConfig config = {workers, false};
    b->createWorld(&config);
    scene->build(b);
    double t0 = NowMs();
    for (int i = 0; i < steps; ++i)
    {
        b->step();
    }
    RunResult r = {(NowMs() - t0) / (double)steps, scene->check(b)};
    b->destroyWorld();
    DiffPoolStop();
    return r;
}

// The fastest of three runs, which is the least disturbed by the rest of
// the machine.
static RunResult RunBest(const SpeedScene* scene, const DiffBackend* b, int workers)
{
    RunResult best = RunOnce(scene, b, workers, scene->steps);
    for (int i = 1; i < 3; ++i)
    {
        RunResult r = RunOnce(scene, b, workers, scene->steps);
        best = r.msPerStep < best.msPerStep ? r : best;
    }
    return best;
}

static void RunTable(void)
{
    static const int kWorkers[] = {1, 2, 4, 8};
    (void)printf("%-14s %7s %12s %12s %8s   %s\n", "scene", "workers", "maul2d ms", "box2d ms",
                 "ratio", "check (maul2d / box2d)");
    for (size_t k = 0; k < sizeof s_scenes / sizeof s_scenes[0]; ++k)
    {
        const SpeedScene* scene = &s_scenes[k];
        for (size_t w = 0; w < sizeof kWorkers / sizeof kWorkers[0]; ++w)
        {
            RunResult maul = RunBest(scene, &g_diffMaul, kWorkers[w]);
            RunResult box2d = RunBest(scene, &g_diffBox2D, kWorkers[w]);
            (void)printf("%-14s %7d %12.3f %12.3f %8.2f   %s %.4f / %.4f\n", scene->name,
                         kWorkers[w], maul.msPerStep, box2d.msPerStep,
                         maul.msPerStep / box2d.msPerStep, scene->checkName, maul.check,
                         box2d.check);
            (void)fflush(stdout);
        }
    }
}

static const SpeedScene* FindScene(const char* name)
{
    for (size_t k = 0; k < sizeof s_scenes / sizeof s_scenes[0]; ++k)
    {
        if (strcmp(s_scenes[k].name, name) == 0)
        {
            return &s_scenes[k];
        }
    }
    return NULL;
}

int main(int argc, char** argv)
{
    if (argc == 1)
    {
        RunTable();
        return 0;
    }
    const SpeedScene* scene = argc >= 4 ? FindScene(argv[1]) : NULL;
    const DiffBackend* b = NULL;
    if (argc >= 4 && strcmp(argv[2], "maul2d") == 0)
    {
        b = &g_diffMaul;
    }
    else if (argc >= 4 && strcmp(argv[2], "box2d") == 0)
    {
        b = &g_diffBox2D;
    }
    if (scene == NULL || b == NULL)
    {
        (void)fprintf(stderr,
                      "usage: differential_speed [<scene> <maul2d|box2d> <workers> [steps]]\n");
        return 2;
    }
    int workers = atoi(argv[3]);
    int steps = argc >= 5 ? atoi(argv[4]) : scene->steps;
    RunResult r = RunOnce(scene, b, workers, steps);
    (void)printf("%s %s workers=%d steps=%d msPerStep=%.4f %s=%.4f\n", scene->name, b->name,
                 workers, steps, r.msPerStep, scene->checkName, r.check);
    return 0;
}
