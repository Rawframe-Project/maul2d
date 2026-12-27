// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Moves eight bodies' solver states in and out of lane vectors, for the
// contact and the joint kernels.

#ifndef MAUL2D_SRC_BODY_ROWS_H
#define MAUL2D_SRC_BODY_ROWS_H

#include "simd.h"
#include "world_internal.h"

// The rows of m2BodyState, by the float each starts at.
#define M2_ROW_VELOCITY 0 // vx, vy, w, pad
#define M2_ROW_MOTION   4 // dpx, dpy, dq.c, dq.s

// Loads one row of each lane's body: out[k] holds its float k.
static inline void m2LoadBodyRows(const m2BodyState* states, const int32_t* bodies, int32_t row,
                                  m2f8 out[4])
{
    const float* rows[8];
    for (int32_t lane = 0; lane < 8; ++lane)
    {
        rows[lane] = (const float*)(states + bodies[lane]) + row;
    }
    m2F8LoadRows4(rows, out);
}

// Stores the velocities of the lanes whose write flag is set. Only dynamic
// bodies are written: a static or kinematic body appears in many blocks of
// one color, and even an unchanged write would race. The other lanes store
// into a sink.
static inline void m2StoreBodyVelocities(m2BodyState* states, const int32_t* bodies,
                                         const uint8_t* write, m2f8 vx, m2f8 vy, m2f8 w)
{
    float sink[8][4];
    float* rows[8];
    for (int32_t lane = 0; lane < 8; ++lane)
    {
        rows[lane] = write[lane] != 0 ? &states[bodies[lane]].v.x : sink[lane];
    }
    m2f8 columns[4] = {vx, vy, w, m2F8Zero()};
    m2F8StoreRows4(rows, columns);
}

// The same for lanes that all write.
static inline void m2StoreEveryVelocity(m2BodyState* states, const int32_t* bodies, m2f8 vx,
                                        m2f8 vy, m2f8 w)
{
    float* rows[8];
    for (int32_t lane = 0; lane < 8; ++lane)
    {
        rows[lane] = &states[bodies[lane]].v.x;
    }
    m2f8 columns[4] = {vx, vy, w, m2F8Zero()};
    m2F8StoreRows4(rows, columns);
}

#endif // MAUL2D_SRC_BODY_ROWS_H
