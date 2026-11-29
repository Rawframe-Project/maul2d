// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A benchmark: only the wall clock is rejected here. Runs repeated for the
// best time, and a sleep while a device settles, are a benchmark's own.

#include <time.h>

double Wall(void);
double Steady(void);
int BestOfRuns(int attempts);

double Wall(void)
{
    struct timespec now;
    timespec_get(&now, TIME_UTC);        // expect: wall-clock
    clock_gettime(CLOCK_REALTIME, &now); // expect: wall-clock
    return (double)now.tv_sec;
}

double Steady(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (double)now.tv_sec;
}

int BestOfRuns(int attempts)
{
    int retries = 0;
    for (int attempt = 0; attempt < attempts; ++attempt)
    {
        retries += attempt;
    }
    struct timespec pause = {0, 1000};
    nanosleep(&pause, NULL);
    return retries;
}
