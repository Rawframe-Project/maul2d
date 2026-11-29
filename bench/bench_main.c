// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Benchmarks. Timings are not repeatable, so they are reported,
// never gated. Each scene also prints its final world hash, so two runs
// can be compared for the same physics, not just the clock.
// Pass a step count to run every scene longer than its default.

#include "bench_clock.h"
#include "scenes.h"

#include "maul2d/maul2d.h"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv)
{
    int32_t override = argc > 1 ? atoi(argv[1]) : 0;
    int32_t failures = 0;
    int32_t sceneCount = 0;
    const BenchScene* scenes = BenchScenes(&sceneCount);
    for (int32_t k = 0; k < sceneCount; ++k)
    {
        const BenchScene* scene = &scenes[k];
        int32_t steps = override > 0 ? override : scene->steps;
        m2World* world = scene->build();
        double t0 = BenchSeconds();
        m2Result stepped = m2_success;
        for (int32_t i = 0; i < steps && stepped == m2_success; ++i)
        {
            stepped = m2World_Step(world, BENCH_DT, BENCH_SUBSTEPS);
        }
        double totalMs = 1000.0 * (BenchSeconds() - t0);
        if (stepped != m2_success)
        {
            printf("M2_BENCH %s FAILED: a step returns %s\n", scene->name,
                   m2GetResultName(stepped));
            failures += 1;
        }
        uint64_t hash = m2World_Hash(world);
        float speed = BenchMaxBodySpeed(world);
        printf("M2_BENCH %-10s steps=%d totalMs=%9.2f perStepMs=%7.4f hash=%016llx\n", scene->name,
               steps, totalMs, totalMs / (double)steps, (unsigned long long)hash);
        if (!(speed <= scene->speedLimit))
        {
            printf("M2_BENCH %s FAILED: a body moves at %.2f m/s\n", scene->name, (double)speed);
            failures += 1;
        }
        m2DestroyWorld(world);
    }
    return failures == 0 ? 0 : 1;
}
