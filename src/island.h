// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Islands and sleep: union-find over touching contacts and joints.

#ifndef MAUL2D_SRC_ISLAND_H
#define MAUL2D_SRC_ISLAND_H

#include "world_internal.h"

#define M2_SLEEP_LINEAR_TOLERANCE  0.05f // m/s: the default sleep threshold
#define M2_SLEEP_ANGULAR_TOLERANCE 0.12f // rad/s at the default threshold

// The threshold a body keeps for one a caller gives: 0 is the default.
static inline float m2ResolveSleepThreshold(float threshold)
{
    return threshold > 0.0f ? threshold : M2_SLEEP_LINEAR_TOLERANCE;
}

// Wakes whole islands touched by an awake body, then puts islands to
// sleep once every body in them has rested long enough.
void m2UpdateIslandsAndWake(m2World* world);
void m2UpdateSleep(m2World* world, float dt);

// How many bodies sleep. Within a step the number only falls until
// m2UpdateSleep: while it is the same, nobody woke.
int32_t m2CountSleepers(const m2World* world);

M2_NODISCARD static inline bool m2IsAwakeDynamic(const m2World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m2_dynamicBody && world->bodies.asleep[body] == 0;
}

// Wakes a dynamic body; static and kinematic bodies never sleep.
static inline void m2WakeIfDynamic(m2World* world, int32_t body)
{
    if (world->bodies.types[body] == (uint8_t)m2_dynamicBody)
    {
        world->bodies.asleep[body] = 0;
        world->bodies.sleepTimes[body] = 0.0f;
    }
}

#endif // MAUL2D_SRC_ISLAND_H
