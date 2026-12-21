// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Row loads and stores for the eight-lane vectors of simd.h: eight rows
// of four floats, one row per lane, read into four vectors that each hold
// one column, and written back the same way. They move bits without
// arithmetic, so every backend gives the same bits. AVX2 and NEON
// transpose in registers; the scalar fallback goes through memory.
//
// A candidate for simd.h, kept here until it is measured on every
// backend.

#ifndef MAUL2D_SRC_SIMD_ROWS_H
#define MAUL2D_SRC_SIMD_ROWS_H

#include "simd.h"

#if defined(M2_SIMD_AVX2)

// Lane i of the 256-bit vector holds row i % 4 in its half i / 4: rows 0
// to 3 in the low half, 4 to 7 in the high half.
static inline __m256 m2RowPair(const float* low, const float* high)
{
    return _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(low)), _mm_loadu_ps(high), 1);
}

// out[k] = float k of rows[0..7].
static inline void m2F8LoadRows4(const float* const rows[8], m2f8 out[4])
{
    __m256 r0 = m2RowPair(rows[0], rows[4]);
    __m256 r1 = m2RowPair(rows[1], rows[5]);
    __m256 r2 = m2RowPair(rows[2], rows[6]);
    __m256 r3 = m2RowPair(rows[3], rows[7]);
    __m256 t0 = _mm256_unpacklo_ps(r0, r1);
    __m256 t1 = _mm256_unpackhi_ps(r0, r1);
    __m256 t2 = _mm256_unpacklo_ps(r2, r3);
    __m256 t3 = _mm256_unpackhi_ps(r2, r3);
    out[0] = _mm256_shuffle_ps(t0, t2, 0x44);
    out[1] = _mm256_shuffle_ps(t0, t2, 0xEE);
    out[2] = _mm256_shuffle_ps(t1, t3, 0x44);
    out[3] = _mm256_shuffle_ps(t1, t3, 0xEE);
}

// Writes float k of rows[0..7] from in[k].
static inline void m2F8StoreRows4(float* const rows[8], const m2f8 in[4])
{
    __m256 t0 = _mm256_unpacklo_ps(in[0], in[1]);
    __m256 t1 = _mm256_unpackhi_ps(in[0], in[1]);
    __m256 t2 = _mm256_unpacklo_ps(in[2], in[3]);
    __m256 t3 = _mm256_unpackhi_ps(in[2], in[3]);
    __m256 r0 = _mm256_shuffle_ps(t0, t2, 0x44);
    __m256 r1 = _mm256_shuffle_ps(t0, t2, 0xEE);
    __m256 r2 = _mm256_shuffle_ps(t1, t3, 0x44);
    __m256 r3 = _mm256_shuffle_ps(t1, t3, 0xEE);
    _mm_storeu_ps(rows[0], _mm256_castps256_ps128(r0));
    _mm_storeu_ps(rows[1], _mm256_castps256_ps128(r1));
    _mm_storeu_ps(rows[2], _mm256_castps256_ps128(r2));
    _mm_storeu_ps(rows[3], _mm256_castps256_ps128(r3));
    _mm_storeu_ps(rows[4], _mm256_extractf128_ps(r0, 1));
    _mm_storeu_ps(rows[5], _mm256_extractf128_ps(r1, 1));
    _mm_storeu_ps(rows[6], _mm256_extractf128_ps(r2, 1));
    _mm_storeu_ps(rows[7], _mm256_extractf128_ps(r3, 1));
}

#elif defined(M2_SIMD_NEON)

// Transposes four rows of four floats in place.
static inline void m2Transpose4(float32x4_t* a, float32x4_t* b, float32x4_t* c, float32x4_t* d)
{
    float32x4x2_t ab = vtrnq_f32(*a, *b);
    float32x4x2_t cd = vtrnq_f32(*c, *d);
    *a = vcombine_f32(vget_low_f32(ab.val[0]), vget_low_f32(cd.val[0]));
    *b = vcombine_f32(vget_low_f32(ab.val[1]), vget_low_f32(cd.val[1]));
    *c = vcombine_f32(vget_high_f32(ab.val[0]), vget_high_f32(cd.val[0]));
    *d = vcombine_f32(vget_high_f32(ab.val[1]), vget_high_f32(cd.val[1]));
}

static inline void m2F8LoadRows4(const float* const rows[8], m2f8 out[4])
{
    float32x4_t a = vld1q_f32(rows[0]);
    float32x4_t b = vld1q_f32(rows[1]);
    float32x4_t c = vld1q_f32(rows[2]);
    float32x4_t d = vld1q_f32(rows[3]);
    float32x4_t e = vld1q_f32(rows[4]);
    float32x4_t f = vld1q_f32(rows[5]);
    float32x4_t g = vld1q_f32(rows[6]);
    float32x4_t h = vld1q_f32(rows[7]);
    m2Transpose4(&a, &b, &c, &d);
    m2Transpose4(&e, &f, &g, &h);
    out[0] = (m2f8){a, e};
    out[1] = (m2f8){b, f};
    out[2] = (m2f8){c, g};
    out[3] = (m2f8){d, h};
}

static inline void m2F8StoreRows4(float* const rows[8], const m2f8 in[4])
{
    float32x4_t a = in[0].lo;
    float32x4_t b = in[1].lo;
    float32x4_t c = in[2].lo;
    float32x4_t d = in[3].lo;
    float32x4_t e = in[0].hi;
    float32x4_t f = in[1].hi;
    float32x4_t g = in[2].hi;
    float32x4_t h = in[3].hi;
    m2Transpose4(&a, &b, &c, &d);
    m2Transpose4(&e, &f, &g, &h);
    vst1q_f32(rows[0], a);
    vst1q_f32(rows[1], b);
    vst1q_f32(rows[2], c);
    vst1q_f32(rows[3], d);
    vst1q_f32(rows[4], e);
    vst1q_f32(rows[5], f);
    vst1q_f32(rows[6], g);
    vst1q_f32(rows[7], h);
}

#else // M2_SIMD_SCALAR

static inline void m2F8LoadRows4(const float* const rows[8], m2f8 out[4])
{
    float columns[4][8];
    for (int32_t lane = 0; lane < 8; ++lane)
    {
        for (int32_t k = 0; k < 4; ++k)
        {
            columns[k][lane] = rows[lane][k];
        }
    }
    for (int32_t k = 0; k < 4; ++k)
    {
        out[k] = m2F8Load(columns[k]);
    }
}

static inline void m2F8StoreRows4(float* const rows[8], const m2f8 in[4])
{
    float columns[4][8];
    for (int32_t k = 0; k < 4; ++k)
    {
        m2F8Store(columns[k], in[k]);
    }
    for (int32_t lane = 0; lane < 8; ++lane)
    {
        for (int32_t k = 0; k < 4; ++k)
        {
            rows[lane][k] = columns[k][lane];
        }
    }
}

#endif

#endif // MAUL2D_SRC_SIMD_ROWS_H
