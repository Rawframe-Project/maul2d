// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The differential harness against Box2D v3. differential.c builds each
// scene once through the backend below, which maul_side.c implements on
// Maul2D and box2d_side.c on Box2D, so both libraries get the same calls.

#ifndef MAUL2D_TEST_DIFF_H
#define MAUL2D_TEST_DIFF_H

#include <stdbool.h>

// Both sides step at 60 Hz with 4 substeps, from each library's default
// world, body and shape defs, which agree on gravity (0, -10), friction
// 0.6, density 1, contact hertz 30, damping ratio 10, a push of 3 m/s,
// joint hertz 60, damping ratio 2, a restitution threshold of 1 m/s and
// half a second under 0.05 m/s to sleep.
#define DIFF_DT       (1.0f / 60.0f)
#define DIFF_SUBSTEPS 4

// The most bodies, shapes and joints a scene makes.
#define DIFF_MAX_BODIES 8192

// How a scene's world steps.
typedef struct DiffWorldConfig
{
    int workers;      // 0 or 1: serial; more: on the shared task pool, started with as many
    bool enableSleep; // true for the differential's scenes
} DiffWorldConfig;

typedef enum DiffBodyType
{
    DIFF_STATIC,
    DIFF_DYNAMIC
} DiffBodyType;

typedef struct DiffBodyDef
{
    DiffBodyType type;
    float x, y;
    float vx, vy;
    float gravityScale; // 1 unless set
    bool bullet;
} DiffBodyDef;

// A shape's material; a sensor never pushes back and reports overlaps.
typedef struct DiffMaterial
{
    float friction; // 0.6 unless set
    float restitution;
    bool sensor;
} DiffMaterial;

// What a scene reads back from a body.
typedef struct DiffBodyState
{
    double x, y, angle;
    double vx, vy, w;
    bool awake;
} DiffBodyState;

// One library behind the calls the scenes make. A world is created per
// scene; bodies are numbered from 0 in creation order. Joint anchors are
// given in world space at creation, where every body is unrotated.
typedef struct DiffBackend
{
    const char* name;
    void (*createWorld)(const DiffWorldConfig* config);
    void (*destroyWorld)(void);
    int (*addBody)(const DiffBodyDef* def);
    void (*addBox)(int body, float halfWidth, float halfHeight, const DiffMaterial* material);
    void (*addCircle)(int body, float radius, const DiffMaterial* material);
    // A spring between the two bodies' origins, its rest length the
    // distance at creation.
    void (*addDistanceSpring)(int a, int b, float hertz, float dampingRatio);
    // A pin at a world point, with a motor when maxTorque is above zero.
    void (*addRevolute)(int a, int b, float pivotX, float pivotY, float motorSpeed,
                        float maxTorque);
    // A slide along a world axis through b's origin, with a spring toward
    // the separation at creation.
    void (*addPrismaticSpring)(int a, int b, float axisX, float axisY, float hertz,
                               float dampingRatio);
    void (*step)(void);
    DiffBodyState (*getState)(int body);
    // The sensor begin and end events of the last step.
    void (*sensorEvents)(int* beginCount, int* endCount);
} DiffBackend;

extern const DiffBackend g_diffMaul;
extern const DiffBackend g_diffBox2D;

#endif // MAUL2D_TEST_DIFF_H
