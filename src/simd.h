// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Eight-lane f32 vectors (and four-lane ones, at the end) under a bit
// law: every operation is a single-rounding IEEE op with IDENTICAL
// semantics on every backend.
// The solver kernels are written once against this API; AVX2, NEON
// and the scalar fallback must be indistinguishable in their bits,
// and CI holds that as a hard gate (the sanitize cell runs the scalar
// backend and its hashes join the cross-platform comparison).
//
// Rules that keep the law:
// - min/max follow the ternary law a>b?a:b and a<b?a:b. NEON and the
//   scalar fallback spell it as compare + select, since NEON's native
//   min/max propagate NaN and order signed zeros, and MSVC on arm64
//   lowers the ternary differently. AVX2 uses MAXPS and MINPS, which
//   Intel defines as exactly that law (see F8Max below).
// - fused multiply-add is EXPLICIT and used identically everywhere:
//   _mm256_fmadd_ps, vfmaq_f32 and fmaf are all correctly rounded, so
//   they agree bit for bit. Implicit contraction stays forbidden by
//   the compiler flags; only this header spells fma.
// - negation is a sign flip (exact), so composed forms like
//   a*b - c == fma(a, b, -c) hold exactly on all three backends.

#ifndef MAUL2D_SRC_SIMD_H
#define MAUL2D_SRC_SIMD_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(MAUL2D_SIMD_FORCE_SCALAR)
#define M2_SIMD_SCALAR 1
#elif defined(__AVX2__) && (defined(__FMA__) || defined(_MSC_VER))
// MSVC defines __AVX2__ under /arch:AVX2 but never __FMA__; the AVX2
// baseline (Haswell+) always ships FMA3.
#define M2_SIMD_AVX2 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define M2_SIMD_NEON 1
#else
#define M2_SIMD_SCALAR 1
#endif

#if defined(M2_SIMD_AVX2)

#include <immintrin.h>

typedef __m256 m2f8;

static inline m2f8 m2F8Load(const float* p)
{
    return _mm256_loadu_ps(p);
}
static inline void m2F8Store(float* p, m2f8 v)
{
    _mm256_storeu_ps(p, v);
}
static inline m2f8 m2F8Set1(float x)
{
    return _mm256_set1_ps(x);
}
static inline m2f8 m2F8Zero(void)
{
    return _mm256_setzero_ps();
}
static inline m2f8 m2F8Add(m2f8 a, m2f8 b)
{
    return _mm256_add_ps(a, b);
}
static inline m2f8 m2F8Sub(m2f8 a, m2f8 b)
{
    return _mm256_sub_ps(a, b);
}
static inline m2f8 m2F8Mul(m2f8 a, m2f8 b)
{
    return _mm256_mul_ps(a, b);
}
static inline m2f8 m2F8Neg(m2f8 a)
{
    return _mm256_xor_ps(a, _mm256_set1_ps(-0.0f));
}
// a * b + c, one rounding.
static inline m2f8 m2F8MulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    return _mm256_fmadd_ps(a, b, c);
}
// c - a * b, one rounding.
static inline m2f8 m2F8NegMulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    return _mm256_fnmadd_ps(a, b, c);
}
// mask lanes are all-ones or all-zeros; mask ? a : b.
static inline m2f8 m2F8Select(m2f8 mask, m2f8 a, m2f8 b)
{
    return _mm256_blendv_ps(b, a, mask);
}
static inline m2f8 m2F8GT(m2f8 a, m2f8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_GT_OQ);
}
static inline m2f8 m2F8LT(m2f8 a, m2f8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_LT_OQ);
}
static inline m2f8 m2F8EQ(m2f8 a, m2f8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_EQ_OQ);
}
static inline m2f8 m2F8Div(m2f8 a, m2f8 b)
{
    return _mm256_div_ps(a, b);
}
static inline m2f8 m2F8Sqrt(m2f8 a)
{
    return _mm256_sqrt_ps(a);
}
static inline m2f8 m2F8And(m2f8 a, m2f8 b)
{
    return _mm256_and_ps(a, b);
}

#elif defined(M2_SIMD_NEON)

#include <arm_neon.h>

typedef struct m2f8
{
    float32x4_t lo;
    float32x4_t hi;
} m2f8;

static inline m2f8 m2F8Load(const float* p)
{
    m2f8 r = {vld1q_f32(p), vld1q_f32(p + 4)};
    return r;
}
static inline void m2F8Store(float* p, m2f8 v)
{
    vst1q_f32(p, v.lo);
    vst1q_f32(p + 4, v.hi);
}
static inline m2f8 m2F8Set1(float x)
{
    m2f8 r = {vdupq_n_f32(x), vdupq_n_f32(x)};
    return r;
}
static inline m2f8 m2F8Zero(void)
{
    return m2F8Set1(0.0f);
}
static inline m2f8 m2F8Add(m2f8 a, m2f8 b)
{
    m2f8 r = {vaddq_f32(a.lo, b.lo), vaddq_f32(a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8Sub(m2f8 a, m2f8 b)
{
    m2f8 r = {vsubq_f32(a.lo, b.lo), vsubq_f32(a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8Mul(m2f8 a, m2f8 b)
{
    m2f8 r = {vmulq_f32(a.lo, b.lo), vmulq_f32(a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8Neg(m2f8 a)
{
    m2f8 r = {vnegq_f32(a.lo), vnegq_f32(a.hi)};
    return r;
}
static inline m2f8 m2F8MulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    // vfmaq(c, a, b) = c + a * b, one rounding.
    m2f8 r = {vfmaq_f32(c.lo, a.lo, b.lo), vfmaq_f32(c.hi, a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8NegMulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    // vfmsq(c, a, b) = c - a * b, one rounding.
    m2f8 r = {vfmsq_f32(c.lo, a.lo, b.lo), vfmsq_f32(c.hi, a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8Select(m2f8 mask, m2f8 a, m2f8 b)
{
    m2f8 r;
    r.lo = vbslq_f32(vreinterpretq_u32_f32(mask.lo), a.lo, b.lo);
    r.hi = vbslq_f32(vreinterpretq_u32_f32(mask.hi), a.hi, b.hi);
    return r;
}
static inline m2f8 m2F8GT(m2f8 a, m2f8 b)
{
    m2f8 r;
    r.lo = vreinterpretq_f32_u32(vcgtq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vcgtq_f32(a.hi, b.hi));
    return r;
}
static inline m2f8 m2F8LT(m2f8 a, m2f8 b)
{
    m2f8 r;
    r.lo = vreinterpretq_f32_u32(vcltq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vcltq_f32(a.hi, b.hi));
    return r;
}
static inline m2f8 m2F8EQ(m2f8 a, m2f8 b)
{
    m2f8 r;
    r.lo = vreinterpretq_f32_u32(vceqq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vceqq_f32(a.hi, b.hi));
    return r;
}
static inline m2f8 m2F8Div(m2f8 a, m2f8 b)
{
    m2f8 r = {vdivq_f32(a.lo, b.lo), vdivq_f32(a.hi, b.hi)};
    return r;
}
static inline m2f8 m2F8Sqrt(m2f8 a)
{
    m2f8 r = {vsqrtq_f32(a.lo), vsqrtq_f32(a.hi)};
    return r;
}
static inline m2f8 m2F8And(m2f8 a, m2f8 b)
{
    m2f8 r = {
        vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a.lo), vreinterpretq_u32_f32(b.lo))),
        vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a.hi), vreinterpretq_u32_f32(b.hi)))};
    return r;
}

#else // M2_SIMD_SCALAR

typedef struct m2f8
{
    float v[8];
} m2f8;

static inline m2f8 m2F8Load(const float* p)
{
    m2f8 r;
    memcpy(r.v, p, sizeof(r.v));
    return r;
}
static inline void m2F8Store(float* p, m2f8 v)
{
    memcpy(p, v.v, sizeof(v.v));
}
static inline m2f8 m2F8Set1(float x)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = x;
    }
    return r;
}
static inline m2f8 m2F8Zero(void)
{
    return m2F8Set1(0.0f);
}
static inline m2f8 m2F8Add(m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] + b.v[i];
    }
    return r;
}
static inline m2f8 m2F8Sub(m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] - b.v[i];
    }
    return r;
}
static inline m2f8 m2F8Mul(m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] * b.v[i];
    }
    return r;
}
static inline m2f8 m2F8Neg(m2f8 a)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = -a.v[i];
    }
    return r;
}
static inline m2f8 m2F8MulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = fmaf(a.v[i], b.v[i], c.v[i]);
    }
    return r;
}
static inline m2f8 m2F8NegMulAdd(m2f8 a, m2f8 b, m2f8 c)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = fmaf(-a.v[i], b.v[i], c.v[i]);
    }
    return r;
}
static inline m2f8 m2F8Select(m2f8 mask, m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        uint32_t m;
        uint32_t ua;
        uint32_t ub;
        memcpy(&m, &mask.v[i], 4);
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = (ua & m) | (ub & ~m);
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}
// kind: 1 greater, 0 less, 2 equal.
static inline m2f8 m2F8Cmp(int kind, m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        bool hit = kind == 1 ? a.v[i] > b.v[i] : (kind == 0 ? a.v[i] < b.v[i] : a.v[i] == b.v[i]);
        uint32_t m = hit ? 0xFFFFFFFFu : 0u;
        memcpy(&r.v[i], &m, 4);
    }
    return r;
}
static inline m2f8 m2F8GT(m2f8 a, m2f8 b)
{
    return m2F8Cmp(1, a, b);
}
static inline m2f8 m2F8LT(m2f8 a, m2f8 b)
{
    return m2F8Cmp(0, a, b);
}
static inline m2f8 m2F8EQ(m2f8 a, m2f8 b)
{
    return m2F8Cmp(2, a, b);
}
static inline m2f8 m2F8Div(m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] / b.v[i];
    }
    return r;
}
static inline m2f8 m2F8Sqrt(m2f8 a)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = sqrtf(a.v[i]);
    }
    return r;
}
static inline m2f8 m2F8And(m2f8 a, m2f8 b)
{
    m2f8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        uint32_t ua;
        uint32_t ub;
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = ua & ub;
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}

#endif

// Ternary-law min/max: a>b?a:b and a<b?a:b, identical on every
// backend. AVX2's MAXPS and MINPS are defined as exactly that law
// (the second operand when either is NaN or both are zero), so they
// stand in for compare + select. NEON's vmaxq/vminq propagate NaN and
// order signed zeros, so NEON and scalar keep compare + select.
#if defined(M2_SIMD_AVX2)
static inline m2f8 m2F8Max(m2f8 a, m2f8 b)
{
    return _mm256_max_ps(a, b);
}
static inline m2f8 m2F8Min(m2f8 a, m2f8 b)
{
    return _mm256_min_ps(a, b);
}
#else
static inline m2f8 m2F8Max(m2f8 a, m2f8 b)
{
    return m2F8Select(m2F8GT(a, b), a, b);
}
static inline m2f8 m2F8Min(m2f8 a, m2f8 b)
{
    return m2F8Select(m2F8LT(a, b), a, b);
}
#endif

// Row loads and stores: eight rows of four floats, one row per lane
// (a body's velocity and spin, say), read into four vectors that each
// hold one column, and written back the same way. They move bits
// without arithmetic, so every backend gives the same bits. AVX2 and
// NEON transpose in registers; the scalar fallback goes through memory.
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

// Four-lane f32 vectors under the same bit law, for kernels on one
// small value a register (a quaternion, a vector and its w), such as
// the IK frame maths. Every operation is the single-rounding IEEE op of
// its scalar form, lane by lane, so a kernel that applies the scalar
// code's operations in the scalar code's order gives the scalar code's
// bits: shuffles and sign flips (exact) only move values. A kernel
// never reassociates and uses MulAdd only where its scalar code spells
// fmaf. Backends, chosen apart from the eight-lane one: SSE2 (every
// x86-64), NEON (arm64), wasm simd128, and the scalar fallback, which
// the forced-scalar build uses and the tests take as the oracle.
//
// - SSE2 has no fused multiply-add and wasm simd128 only a relaxed one,
//   whose rounding is not fixed, so both take fmaf lane by lane.
// - min/max keep the ternary law: SSE2's MAXPS and MINPS are that law,
//   as AVX2's; NEON, wasm (whose min and max propagate NaN) and the
//   scalar fallback spell it as compare + select.
// - Lane i of a shuffle comes from lane ii of its input; the indices
//   are constants (M2_F4_SHUFFLE).
// - As for the scalar code on WebAssembly, the bits of a NaN result
//   are not part of the law there: wasm leaves NaN payloads open.

#if defined(MAUL2D_SIMD_FORCE_SCALAR)
#define M2_SIMD4_SCALAR 1
#elif defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define M2_SIMD4_SSE2 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define M2_SIMD4_NEON 1
#elif defined(__wasm_simd128__)
#define M2_SIMD4_WASM 1
#else
#define M2_SIMD4_SCALAR 1
#endif

#if defined(M2_SIMD4_SSE2)

#include <emmintrin.h>

typedef __m128 m2f4;

static inline m2f4 m2F4Load(const float* p)
{
    return _mm_loadu_ps(p);
}
static inline void m2F4Store(float* p, m2f4 v)
{
    _mm_storeu_ps(p, v);
}
static inline m2f4 m2F4Set(float x, float y, float z, float w)
{
    return _mm_setr_ps(x, y, z, w);
}
static inline m2f4 m2F4Add(m2f4 a, m2f4 b)
{
    return _mm_add_ps(a, b);
}
static inline m2f4 m2F4Sub(m2f4 a, m2f4 b)
{
    return _mm_sub_ps(a, b);
}
static inline m2f4 m2F4Mul(m2f4 a, m2f4 b)
{
    return _mm_mul_ps(a, b);
}
static inline m2f4 m2F4Div(m2f4 a, m2f4 b)
{
    return _mm_div_ps(a, b);
}
static inline m2f4 m2F4Sqrt(m2f4 a)
{
    return _mm_sqrt_ps(a);
}
static inline m2f4 m2F4GT(m2f4 a, m2f4 b)
{
    return _mm_cmpgt_ps(a, b);
}
static inline m2f4 m2F4LT(m2f4 a, m2f4 b)
{
    return _mm_cmplt_ps(a, b);
}
static inline m2f4 m2F4EQ(m2f4 a, m2f4 b)
{
    return _mm_cmpeq_ps(a, b);
}
static inline m2f4 m2F4And(m2f4 a, m2f4 b)
{
    return _mm_and_ps(a, b);
}
static inline m2f4 m2F4Xor(m2f4 a, m2f4 b)
{
    return _mm_xor_ps(a, b);
}
static inline m2f4 m2F4Select(m2f4 mask, m2f4 a, m2f4 b)
{
    return _mm_or_ps(_mm_and_ps(mask, a), _mm_andnot_ps(mask, b));
}
static inline m2f4 m2F4Max(m2f4 a, m2f4 b)
{
    return _mm_max_ps(a, b);
}
static inline m2f4 m2F4Min(m2f4 a, m2f4 b)
{
    return _mm_min_ps(a, b);
}
#define M2_F4_SHUFFLE(v, i0, i1, i2, i3) _mm_shuffle_ps((v), (v), _MM_SHUFFLE(i3, i2, i1, i0))

#elif defined(M2_SIMD4_NEON)

#include <arm_neon.h>

typedef float32x4_t m2f4;

static inline m2f4 m2F4Load(const float* p)
{
    return vld1q_f32(p);
}
static inline void m2F4Store(float* p, m2f4 v)
{
    vst1q_f32(p, v);
}
static inline m2f4 m2F4Set(float x, float y, float z, float w)
{
    const float lanes[4] = {x, y, z, w};
    return vld1q_f32(lanes);
}
static inline m2f4 m2F4Add(m2f4 a, m2f4 b)
{
    return vaddq_f32(a, b);
}
static inline m2f4 m2F4Sub(m2f4 a, m2f4 b)
{
    return vsubq_f32(a, b);
}
static inline m2f4 m2F4Mul(m2f4 a, m2f4 b)
{
    return vmulq_f32(a, b);
}
static inline m2f4 m2F4Div(m2f4 a, m2f4 b)
{
    return vdivq_f32(a, b);
}
static inline m2f4 m2F4Sqrt(m2f4 a)
{
    return vsqrtq_f32(a);
}
static inline m2f4 m2F4MulAdd(m2f4 a, m2f4 b, m2f4 c)
{
    return vfmaq_f32(c, a, b);
}
static inline m2f4 m2F4GT(m2f4 a, m2f4 b)
{
    return vreinterpretq_f32_u32(vcgtq_f32(a, b));
}
static inline m2f4 m2F4LT(m2f4 a, m2f4 b)
{
    return vreinterpretq_f32_u32(vcltq_f32(a, b));
}
static inline m2f4 m2F4EQ(m2f4 a, m2f4 b)
{
    return vreinterpretq_f32_u32(vceqq_f32(a, b));
}
static inline m2f4 m2F4And(m2f4 a, m2f4 b)
{
    return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a), vreinterpretq_u32_f32(b)));
}
static inline m2f4 m2F4Xor(m2f4 a, m2f4 b)
{
    return vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(a), vreinterpretq_u32_f32(b)));
}
static inline m2f4 m2F4Select(m2f4 mask, m2f4 a, m2f4 b)
{
    return vbslq_f32(vreinterpretq_u32_f32(mask), a, b);
}
// A shuffle by a byte table: lane i takes the four bytes of lane ii.
static inline m2f4 m2F4ShuffleNeon(m2f4 v, int i0, int i1, int i2, int i3)
{
    const int lanes[4] = {i0, i1, i2, i3};
    uint8_t bytes[16];
    for (int k = 0; k < 16; ++k)
    {
        bytes[k] = (uint8_t)(4 * lanes[k / 4] + k % 4);
    }
    return vreinterpretq_f32_u8(vqtbl1q_u8(vreinterpretq_u8_f32(v), vld1q_u8(bytes)));
}
#define M2_F4_SHUFFLE(v, i0, i1, i2, i3) m2F4ShuffleNeon((v), (i0), (i1), (i2), (i3))

#elif defined(M2_SIMD4_WASM)

#include <wasm_simd128.h>

typedef v128_t m2f4;

static inline m2f4 m2F4Load(const float* p)
{
    return wasm_v128_load(p);
}
static inline void m2F4Store(float* p, m2f4 v)
{
    wasm_v128_store(p, v);
}
static inline m2f4 m2F4Set(float x, float y, float z, float w)
{
    return wasm_f32x4_make(x, y, z, w);
}
static inline m2f4 m2F4Add(m2f4 a, m2f4 b)
{
    return wasm_f32x4_add(a, b);
}
static inline m2f4 m2F4Sub(m2f4 a, m2f4 b)
{
    return wasm_f32x4_sub(a, b);
}
static inline m2f4 m2F4Mul(m2f4 a, m2f4 b)
{
    return wasm_f32x4_mul(a, b);
}
static inline m2f4 m2F4Div(m2f4 a, m2f4 b)
{
    return wasm_f32x4_div(a, b);
}
static inline m2f4 m2F4Sqrt(m2f4 a)
{
    return wasm_f32x4_sqrt(a);
}
static inline m2f4 m2F4GT(m2f4 a, m2f4 b)
{
    return wasm_f32x4_gt(a, b);
}
static inline m2f4 m2F4LT(m2f4 a, m2f4 b)
{
    return wasm_f32x4_lt(a, b);
}
static inline m2f4 m2F4EQ(m2f4 a, m2f4 b)
{
    return wasm_f32x4_eq(a, b);
}
static inline m2f4 m2F4And(m2f4 a, m2f4 b)
{
    return wasm_v128_and(a, b);
}
static inline m2f4 m2F4Xor(m2f4 a, m2f4 b)
{
    return wasm_v128_xor(a, b);
}
static inline m2f4 m2F4Select(m2f4 mask, m2f4 a, m2f4 b)
{
    return wasm_v128_bitselect(a, b, mask);
}
#define M2_F4_SHUFFLE(v, i0, i1, i2, i3) wasm_i32x4_shuffle((v), (v), i0, i1, i2, i3)

#else // M2_SIMD4_SCALAR

typedef struct m2f4
{
    float v[4];
} m2f4;

static inline m2f4 m2F4Load(const float* p)
{
    m2f4 r;
    memcpy(r.v, p, sizeof(r.v));
    return r;
}
static inline void m2F4Store(float* p, m2f4 v)
{
    memcpy(p, v.v, sizeof(v.v));
}
static inline m2f4 m2F4Set(float x, float y, float z, float w)
{
    m2f4 r = {{x, y, z, w}};
    return r;
}
static inline m2f4 m2F4Add(m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] + b.v[i];
    }
    return r;
}
static inline m2f4 m2F4Sub(m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] - b.v[i];
    }
    return r;
}
static inline m2f4 m2F4Mul(m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] * b.v[i];
    }
    return r;
}
static inline m2f4 m2F4Div(m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] / b.v[i];
    }
    return r;
}
static inline m2f4 m2F4Sqrt(m2f4 a)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = sqrtf(a.v[i]);
    }
    return r;
}
// The bits of each lane, combined: op 0 and, 1 xor, 2 a where mask
// else b.
static inline m2f4 m2F4Bits(int op, m2f4 mask, m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        uint32_t m;
        uint32_t ua;
        uint32_t ub;
        memcpy(&m, &mask.v[i], 4);
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = op == 0 ? (m & ua) : op == 1 ? (m ^ ua) : (ua & m) | (ub & ~m);
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}
static inline m2f4 m2F4And(m2f4 a, m2f4 b)
{
    return m2F4Bits(0, a, b, b);
}
static inline m2f4 m2F4Xor(m2f4 a, m2f4 b)
{
    return m2F4Bits(1, a, b, b);
}
static inline m2f4 m2F4Select(m2f4 mask, m2f4 a, m2f4 b)
{
    return m2F4Bits(2, mask, a, b);
}
// kind: 1 greater, 0 less, 2 equal.
static inline m2f4 m2F4Cmp(int kind, m2f4 a, m2f4 b)
{
    m2f4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        bool hit = kind == 1 ? a.v[i] > b.v[i] : (kind == 0 ? a.v[i] < b.v[i] : a.v[i] == b.v[i]);
        uint32_t m = hit ? 0xFFFFFFFFu : 0u;
        memcpy(&r.v[i], &m, 4);
    }
    return r;
}
static inline m2f4 m2F4GT(m2f4 a, m2f4 b)
{
    return m2F4Cmp(1, a, b);
}
static inline m2f4 m2F4LT(m2f4 a, m2f4 b)
{
    return m2F4Cmp(0, a, b);
}
static inline m2f4 m2F4EQ(m2f4 a, m2f4 b)
{
    return m2F4Cmp(2, a, b);
}
static inline m2f4 m2F4ShuffleScalar(m2f4 v, int i0, int i1, int i2, int i3)
{
    m2f4 r = {{v.v[i0], v.v[i1], v.v[i2], v.v[i3]}};
    return r;
}
#define M2_F4_SHUFFLE(v, i0, i1, i2, i3) m2F4ShuffleScalar((v), (i0), (i1), (i2), (i3))

#endif

// The lanes of a comparison's result that hold, bit i for lane i. Each lane
// is all ones or all zeros: for others, such as the signs to flip, NEON
// gives another answer than the rest.
static inline int32_t m2F4LaneMask(m2f4 mask)
{
#if defined(M2_SIMD4_SSE2)
    return _mm_movemask_ps(mask);
#elif defined(M2_SIMD4_NEON)
    static const uint32_t bits[4] = {1, 2, 4, 8};
    return (int32_t)vaddvq_u32(vandq_u32(vreinterpretq_u32_f32(mask), vld1q_u32(bits)));
#elif defined(M2_SIMD4_WASM)
    return (int32_t)wasm_i32x4_bitmask(mask);
#else
    uint32_t lanes[4];
    memcpy(lanes, mask.v, sizeof(lanes));
    return (int32_t)(lanes[0] >> 31 | (lanes[1] >> 31) << 1 | (lanes[2] >> 31) << 2 |
                     (lanes[3] >> 31) << 3);
#endif
}

// What every backend spells the same way.
static inline m2f4 m2F4Set1(float x)
{
    return m2F4Set(x, x, x, x);
}
static inline m2f4 m2F4Zero(void)
{
    return m2F4Set1(0.0f);
}
// Lane i of a vector.
static inline float m2F4Lane(m2f4 v, int i)
{
    float lanes[4];
    m2F4Store(lanes, v);
    return lanes[i];
}
// A sign flip of every lane (exact), or of the lanes whose mask lane is
// -0.0f (the others +0.0f).
static inline m2f4 m2F4Neg(m2f4 a)
{
    return m2F4Xor(a, m2F4Set1(-0.0f));
}
static inline m2f4 m2F4FlipSigns(m2f4 a, m2f4 signs)
{
    return m2F4Xor(a, signs);
}
#if !defined(M2_SIMD4_SSE2)
static inline m2f4 m2F4Max(m2f4 a, m2f4 b)
{
    return m2F4Select(m2F4GT(a, b), a, b);
}
static inline m2f4 m2F4Min(m2f4 a, m2f4 b)
{
    return m2F4Select(m2F4LT(a, b), a, b);
}
#endif
#if !defined(M2_SIMD4_NEON)
// fmaf lane by lane: correctly rounded, so it agrees with NEON's
// vfmaq_f32 bit for bit.
static inline m2f4 m2F4MulAdd(m2f4 a, m2f4 b, m2f4 c)
{
    float x[4];
    float y[4];
    float z[4];
    m2F4Store(x, a);
    m2F4Store(y, b);
    m2F4Store(z, c);
    float r[4];
    for (int32_t i = 0; i < 4; ++i)
    {
        r[i] = fmaf(x[i], y[i], z[i]);
    }
    return m2F4Load(r);
}
#endif

#endif // MAUL2D_SRC_SIMD_H
