// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Eight f64 lanes beside the eight f32 lanes of simd.h, for the kernels
// that form a small difference of large products. The bit law of simd.h
// holds: every operation is one IEEE operation in each lane, with one
// rounding, so every backend gives the bits of the scalar code. A mask is
// all ones or all zeros in each lane.

#ifndef MAUL2D_SRC_SIMD_F64_H
#define MAUL2D_SRC_SIMD_F64_H

#include "simd.h"

#include <stdint.h>
#include <string.h>

#if defined(M2_SIMD_AVX2)

typedef struct m2d8
{
    __m256d lo;
    __m256d hi;
} m2d8;

#define M2_D8_BINARY(NAME, OP)                                                                     \
    static inline m2d8 NAME(m2d8 a, m2d8 b)                                                        \
    {                                                                                              \
        return (m2d8){OP(a.lo, b.lo), OP(a.hi, b.hi)};                                             \
    }

M2_D8_BINARY(m2D8Add, _mm256_add_pd)
M2_D8_BINARY(m2D8Sub, _mm256_sub_pd)
M2_D8_BINARY(m2D8Mul, _mm256_mul_pd)
M2_D8_BINARY(m2D8Div, _mm256_div_pd)
M2_D8_BINARY(m2D8And, _mm256_and_pd)

static inline m2d8 m2D8Set1(double x)
{
    return (m2d8){_mm256_set1_pd(x), _mm256_set1_pd(x)};
}
static inline m2d8 m2D8Neg(m2d8 a)
{
    __m256d sign = _mm256_set1_pd(-0.0);
    return (m2d8){_mm256_xor_pd(a.lo, sign), _mm256_xor_pd(a.hi, sign)};
}
static inline m2d8 m2D8GT(m2d8 a, m2d8 b)
{
    return (m2d8){_mm256_cmp_pd(a.lo, b.lo, _CMP_GT_OQ), _mm256_cmp_pd(a.hi, b.hi, _CMP_GT_OQ)};
}
static inline m2d8 m2D8LE(m2d8 a, m2d8 b)
{
    return (m2d8){_mm256_cmp_pd(a.lo, b.lo, _CMP_LE_OQ), _mm256_cmp_pd(a.hi, b.hi, _CMP_LE_OQ)};
}
static inline m2d8 m2D8Select(m2d8 mask, m2d8 a, m2d8 b)
{
    return (m2d8){_mm256_blendv_pd(b.lo, a.lo, mask.lo), _mm256_blendv_pd(b.hi, a.hi, mask.hi)};
}
// Widens each lane exactly.
static inline m2d8 m2D8FromF8(m2f8 a)
{
    return (m2d8){_mm256_cvtps_pd(_mm256_castps256_ps128(a)),
                  _mm256_cvtps_pd(_mm256_extractf128_ps(a, 1))};
}
// Rounds each lane to f32 once.
static inline m2f8 m2F8FromD8(m2d8 a)
{
    return _mm256_insertf128_ps(_mm256_castps128_ps256(_mm256_cvtpd_ps(a.lo)),
                                _mm256_cvtpd_ps(a.hi), 1);
}
// An f64 mask as an f32 one.
static inline m2f8 m2F8MaskFromD8(m2d8 mask)
{
    __m256 even = _mm256_shuffle_ps(_mm256_castpd_ps(mask.lo), _mm256_castpd_ps(mask.hi), 0x88);
    return _mm256_castpd_ps(_mm256_permute4x64_pd(_mm256_castps_pd(even), 0xD8));
}

#elif defined(M2_SIMD_NEON)

typedef struct m2d8
{
    float64x2_t v[4];
} m2d8;

#define M2_D8_BINARY(NAME, OP)                                                                     \
    static inline m2d8 NAME(m2d8 a, m2d8 b)                                                        \
    {                                                                                              \
        return (m2d8){                                                                             \
            {OP(a.v[0], b.v[0]), OP(a.v[1], b.v[1]), OP(a.v[2], b.v[2]), OP(a.v[3], b.v[3])}};     \
    }

static inline float64x2_t m2AndPair(float64x2_t a, float64x2_t b)
{
    return vreinterpretq_f64_u64(vandq_u64(vreinterpretq_u64_f64(a), vreinterpretq_u64_f64(b)));
}
static inline float64x2_t m2GTPair(float64x2_t a, float64x2_t b)
{
    return vreinterpretq_f64_u64(vcgtq_f64(a, b));
}
static inline float64x2_t m2LEPair(float64x2_t a, float64x2_t b)
{
    return vreinterpretq_f64_u64(vcleq_f64(a, b));
}

M2_D8_BINARY(m2D8Add, vaddq_f64)
M2_D8_BINARY(m2D8Sub, vsubq_f64)
M2_D8_BINARY(m2D8Mul, vmulq_f64)
M2_D8_BINARY(m2D8Div, vdivq_f64)
M2_D8_BINARY(m2D8And, m2AndPair)
M2_D8_BINARY(m2D8GT, m2GTPair)
M2_D8_BINARY(m2D8LE, m2LEPair)

static inline m2d8 m2D8Set1(double x)
{
    float64x2_t v = vdupq_n_f64(x);
    return (m2d8){{v, v, v, v}};
}
static inline m2d8 m2D8Neg(m2d8 a)
{
    return (m2d8){{vnegq_f64(a.v[0]), vnegq_f64(a.v[1]), vnegq_f64(a.v[2]), vnegq_f64(a.v[3])}};
}
static inline float64x2_t m2SelectPair(float64x2_t mask, float64x2_t a, float64x2_t b)
{
    return vbslq_f64(vreinterpretq_u64_f64(mask), a, b);
}
static inline m2d8 m2D8Select(m2d8 mask, m2d8 a, m2d8 b)
{
    return (m2d8){{m2SelectPair(mask.v[0], a.v[0], b.v[0]), m2SelectPair(mask.v[1], a.v[1], b.v[1]),
                   m2SelectPair(mask.v[2], a.v[2], b.v[2]),
                   m2SelectPair(mask.v[3], a.v[3], b.v[3])}};
}
static inline m2d8 m2D8FromF8(m2f8 a)
{
    return (m2d8){{vcvt_f64_f32(vget_low_f32(a.lo)), vcvt_high_f64_f32(a.lo),
                   vcvt_f64_f32(vget_low_f32(a.hi)), vcvt_high_f64_f32(a.hi)}};
}
static inline m2f8 m2F8FromD8(m2d8 a)
{
    return (m2f8){vcvt_high_f32_f64(vcvt_f32_f64(a.v[0]), a.v[1]),
                  vcvt_high_f32_f64(vcvt_f32_f64(a.v[2]), a.v[3])};
}
static inline float32x4_t m2MaskQuad(float64x2_t a, float64x2_t b)
{
    return vuzp1q_f32(vreinterpretq_f32_f64(a), vreinterpretq_f32_f64(b));
}
static inline m2f8 m2F8MaskFromD8(m2d8 mask)
{
    return (m2f8){m2MaskQuad(mask.v[0], mask.v[1]), m2MaskQuad(mask.v[2], mask.v[3])};
}

#else // M2_SIMD_SCALAR

typedef struct m2d8
{
    double v[8];
} m2d8;

static inline double m2MaskD(bool on)
{
    uint64_t bits = on ? UINT64_MAX : 0u;
    double mask;
    memcpy(&mask, &bits, sizeof(mask));
    return mask;
}
static inline uint64_t m2BitsD(double x)
{
    uint64_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return bits;
}
static inline double m2AndD(double a, double b)
{
    uint64_t bits = m2BitsD(a) & m2BitsD(b);
    double both;
    memcpy(&both, &bits, sizeof(both));
    return both;
}

#define M2_D8_BINARY(NAME, EXPRESSION)                                                             \
    static inline m2d8 NAME(m2d8 a, m2d8 b)                                                        \
    {                                                                                              \
        m2d8 r;                                                                                    \
        for (int32_t i = 0; i < 8; ++i)                                                            \
        {                                                                                          \
            double x = a.v[i];                                                                     \
            double y = b.v[i];                                                                     \
            r.v[i] = EXPRESSION;                                                                   \
        }                                                                                          \
        return r;                                                                                  \
    }

M2_D8_BINARY(m2D8Add, x + y)
M2_D8_BINARY(m2D8Sub, x - y)
M2_D8_BINARY(m2D8Mul, x* y)
M2_D8_BINARY(m2D8Div, x / y)
M2_D8_BINARY(m2D8And, m2AndD(x, y))
M2_D8_BINARY(m2D8GT, m2MaskD(x > y))
M2_D8_BINARY(m2D8LE, m2MaskD(x <= y))

static inline m2d8 m2D8Set1(double x)
{
    return (m2d8){{x, x, x, x, x, x, x, x}};
}
static inline m2d8 m2D8Neg(m2d8 a)
{
    for (int32_t i = 0; i < 8; ++i)
    {
        a.v[i] = -a.v[i];
    }
    return a;
}
static inline m2d8 m2D8Select(m2d8 mask, m2d8 a, m2d8 b)
{
    for (int32_t i = 0; i < 8; ++i)
    {
        a.v[i] = m2BitsD(mask.v[i]) != 0 ? a.v[i] : b.v[i];
    }
    return a;
}
static inline m2d8 m2D8FromF8(m2f8 a)
{
    float lanes[8];
    m2F8Store(lanes, a);
    m2d8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = (double)lanes[i];
    }
    return r;
}
static inline m2f8 m2F8FromD8(m2d8 a)
{
    float lanes[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        lanes[i] = (float)a.v[i];
    }
    return m2F8Load(lanes);
}
static inline m2f8 m2F8MaskFromD8(m2d8 mask)
{
    uint32_t bits[8];
    float lanes[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        bits[i] = m2BitsD(mask.v[i]) != 0 ? UINT32_MAX : 0u;
    }
    memcpy(lanes, bits, sizeof(lanes));
    return m2F8Load(lanes);
}

#endif

#undef M2_D8_BINARY

#endif // MAUL2D_SRC_SIMD_F64_H
