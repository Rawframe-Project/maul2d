// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "ray_seam.h"

void m2KeepPass(m2RaySeams* seams, m2NearPass pass)
{
    int32_t side = pass.isLeft ? 0 : 1;
    m2NearPass* kept = seams->passes[side];
    int32_t at = seams->counts[side];
    while (at > 0 && (kept[at - 1].from > pass.from ||
                      (kept[at - 1].from == pass.from && kept[at - 1].shape > pass.shape)))
    {
        at -= 1;
    }
    if (at == M2_NEAR_PASSES)
    {
        return;
    }
    int32_t count = seams->counts[side];
    int32_t last = count < M2_NEAR_PASSES ? count : M2_NEAR_PASSES - 1;
    for (int32_t i = last; i > at; --i)
    {
        kept[i] = kept[i - 1];
    }
    kept[at] = pass;
    seams->counts[side] = last + 1;
}

// Whether a ray between two shapes is stopped by this one: it is beside both at once, and
// comes to this one last, or the other one cannot stop it.
M2_NODISCARD static bool StopsBetween(const m2NearPass* pass, const m2NearPass* other)
{
    bool isLast = pass->from > other->from ||
                  (pass->from == other->from && (!other->stops || pass->shape < other->shape));
    bool isFromBehind = other->isBehind;
    return pass->stops && (isLast || isFromBehind) && pass->isSensor == other->isSensor &&
           pass->from <= other->to && other->from <= pass->to;
}

bool m2NextSeam(const m2RaySeams* seams, int32_t* place, m2NearPass* hit)
{
    while (*place < seams->counts[0] + seams->counts[1])
    {
        int32_t side = *place < seams->counts[0] ? 0 : 1;
        const m2NearPass* pass = &seams->passes[side][*place - side * seams->counts[0]];
        *place += 1;
        float at = 2.0f;
        for (int32_t i = 0; i < seams->counts[1 - side]; ++i)
        {
            const m2NearPass* other = &seams->passes[1 - side][i];
            at = StopsBetween(pass, other) ? m2MinF(at, m2MaxF(pass->from, other->from)) : at;
        }
        if (at <= 1.0f)
        {
            *hit = *pass;
            hit->from = m2MaxF(at, 0.0f);
            return true;
        }
    }
    return false;
}
