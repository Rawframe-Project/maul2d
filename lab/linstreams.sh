O=$(mktemp -d); cat > $O/s.c <<"EOFC"
#include "maul2d/maul2d.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
static uint64_t s_rng;
static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static m2World* W(float g) { m2WorldDef d = m2DefaultWorldDef(); d.gravity = (m2Vec2){0, g}; m2World* w = NULL; if (m2CreateWorld(&d, &w) != m2_success) exit(1); return w; }
static m2BodyId B(m2World* w, m2BodyType t, double x, double y, float vx, float vy, float spin, bool bullet)
{ m2BodyDef d = m2DefaultBodyDef(); d.type = t; d.position = (m2Pos2){x, y}; d.linearVelocity = (m2Vec2){vx, vy}; d.angularVelocity = spin; d.enableBullet = bullet; m2BodyId b; if (m2CreateBody(w, &d, &b) != m2_success) exit(2); return b; }
static void Ball(m2World* w, m2BodyId b, float r, float den) { m2ShapeDef s = m2DefaultShapeDef(); s.density = den; m2Circle c = {{0, 0}, r}; m2ShapeId i; if (m2CreateCircleShape(w, b, &s, &c, &i) != m2_success) exit(3); }
static void Box(m2World* w, m2BodyId b, float hx, float hy, float den) { m2ShapeDef s = m2DefaultShapeDef(); s.density = den; m2Polygon p = m2MakeBox(hx, hy); m2ShapeId i; if (m2CreatePolygonShape(w, b, &s, &p, &i) != m2_success) exit(4); }

typedef struct { double jump, share, gain, dp; int past, under; } R;
static double E(m2World* w, m2BodyId b) { m2Vec2 v = m2Body_GetLinearVelocity(w, b); m2MassData m = m2Body_GetMassData(w, b); float o = m2Body_GetAngularVelocity(w, b); return 0.5 * m.mass * (v.x * v.x + v.y * v.y) + 0.5 * m.centralInertia * o * o; }
// A bullet of radius rb (box if neg) at rest or at vb, a target of radius rt at vt from the left; floor under the bullet or not.
static void Pair(const char* name, double rb, double vb, double rt, double vt, m2BodyType type, int bulletFlag)
{
    double worstJump = 0, worstPlace = 0, worstP = 0, worstE = -1; int past = 0; s_rng = 88172645463325252ull;
    for (int i = 0; i < 100; ++i) {
        m2World* w = W(0); double t = (3 + Draw()) / 60.0;
        m2BodyId b = B(w, m2_dynamicBody, vb * -t, 0, vb, 0, 0, bulletFlag); if (rb < 0) Box(w, b, (float)-rb, (float)-rb, 1); else Ball(w, b, (float)rb, 1);
        double gap = fabs(rb) + rt; m2BodyId k = B(w, type, -gap - vt * t, 0, vt, 0, 0, false); Ball(w, k, (float)rt, 1);
        double mb = m2Body_GetMass(w, b), mk = type == m2_dynamicBody ? m2Body_GetMass(w, k) : 0, p0 = mb * vb + mk * vt, e0 = E(w, b) + (mk > 0 ? E(w, k) : 0);
        double share = mk > 0 ? mk / (mk + mb) : 1, jump = 0; m2Pos2 last = m2Body_GetPosition(w, b); m2Vec2 lv = m2Body_GetLinearVelocity(w, b);
        for (int n = 0; n < 14; ++n) { m2World_Step(w, 1.0f / 60, 4); m2Pos2 p = m2Body_GetPosition(w, b); m2Vec2 v = m2Body_GetLinearVelocity(w, b);
            double extra = (p.x - last.x) - v.x / 60.0; if (extra > jump) jump = extra; last = p; }
        double pv = mb * m2Body_GetLinearVelocity(w, b).x + mk * m2Body_GetLinearVelocity(w, k).x, e1 = E(w, b) + (mk > 0 ? E(w, k) : 0);
        if (mk > 0) { double e = fabs(pv - p0) / p0; worstP = e > worstP ? e : worstP; double g = (e1 - e0) / e0; worstE = g > worstE ? g : worstE; }
        double limit = share * vt / 60.0; worstPlace = jump - limit > worstPlace ? jump - limit : worstPlace; worstJump = jump > worstJump ? jump : worstJump;
        past += m2Body_GetPosition(w, k).x > m2Body_GetPosition(w, b).x; m2DestroyWorld(w); }
    printf("%-34s jump up to %.3f m (share gives %.3f), momentum off %.0e, energy gain %+.4f, passed %d\n", name, worstJump, 0.0 + (type == m2_dynamicBody ? 1 : 1) * worstJump - worstPlace, worstP, worstE, past);
}
int main(void)
{
    double all[2] = {0, 0}; int through[2] = {0, 0}, around[2] = {0, 0}, still[2] = {0, 0};
    for (int f = 0; f < 2; ++f) for (int c = 0; c < 60; ++c) { m2World* w = W(0); m2BodyId b = B(w, m2_dynamicBody, 0, 0, 0, 0, 0, f); Box(w, b, 1, 1, 1); m2BodyId k[100]; double p0 = 0, ph = 0.37 * c, sp = 0.1 * (c % 9), gap = 0.23 + 0.013 * (c % 20);
        for (int i = 0; i < 100; ++i) { k[i] = B(w, m2_dynamicBody, -1.2 - gap * i, sp * sin(i * 1.7 + ph), 30, 0, 0, false); Ball(w, k[i], 0.05f, 1); p0 += 30 * m2Body_GetMass(w, k[i]); }
        int run = 0; for (int n = 0; n < 120; ++n) { m2Pos2 bp[100], l = m2Body_GetPosition(w, b); for (int i = 0; i < 100; ++i) bp[i] = m2Body_GetPosition(w, k[i]); m2World_Step(w, 1.0f / 60, 4); m2Pos2 q = m2Body_GetPosition(w, b); run = m2Body_GetLinearVelocity(w, b).x > 1 && q.x < l.x + 1e-6 ? run + 1 : 0; if (run > still[f]) still[f] = run;
            for (int i = 0; i < 100; ++i) { m2Pos2 p = m2Body_GetPosition(w, k[i]); if (bp[i].x < q.x && p.x > q.x) { if (fabs(p.y - q.y) < 1.0 && fabs(bp[i].y - q.y) < 1.0) ++through[f]; else ++around[f]; } } }
        all[f] += 100 * m2Body_GetMass(w, b) * m2Body_GetLinearVelocity(w, b).x / p0 / 60; m2DestroyWorld(w); }
    for (int f = 0; f < 2; ++f) printf("flag %d, 60 streams of 100: box gets %.1f %%, through %d, around %d, longest stand %d steps\n", f, all[f], through[f], around[f], still[f]);
    return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
