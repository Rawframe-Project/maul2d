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
    for (int f = 0; f < 2; ++f) { printf("-- bullet flag %d\n", f);
    Pair("box 2 m at rest, ball 5 cm 30", -1, 0, 0.05, 30, m2_dynamicBody, f); Pair("ball 2 m at rest, ball 5 cm 200", 2, 0, 0.05, 200, m2_dynamicBody, f);
    Pair("ball 5 cm at rest, ball 1 m 30", 0.05, 0, 1, 30, m2_dynamicBody, f); Pair("equal balls 0.3, 30", 0.3, 0, 0.3, 30, m2_dynamicBody, f);
    Pair("ball 0.3 at 5, equal at 60", 0.3, 5, 0.3, 60, m2_dynamicBody, f); Pair("ball 5 cm at rest, kinematic 30", 0.05, 0, 0.5, 30, m2_kinematicBody, f); }
    for (int kind = 0; kind < 3; ++kind) for (int f = 0; f < 2; ++f) { // a heavy ball falls on a bullet on a floor
        int under = 0, bu = 0; double deep = 0; s_rng = 5; for (int i = 0; i < 100; ++i) { m2World* w = W(-10); m2BodyId fl = B(w, m2_staticBody, 0, -0.5, 0, 0, 0, false); Box(w, fl, 50, 0.5f, 0);
            m2BodyId b = B(w, m2_dynamicBody, 0, 0.05, 0, 0, 0, f); if (kind == 2) Box(w, b, 0.3f, 0.05f, 1); else Ball(w, b, 0.05f, 1); double t = (8 + Draw()) / 60.0;
            m2BodyId k = B(w, kind == 1 ? m2_kinematicBody : m2_dynamicBody, 0.02, 0.6 + 30 * t, 0, -30, 0, false); Ball(w, k, 0.5f, 1);
            for (int n = 0; n < 14; ++n) { m2World_Step(w, 1.0f / 60, 4); double y = m2Body_GetPosition(w, b).y; if (0.05 - y > deep) deep = 0.05 - y; } under += m2Body_GetPosition(w, k).y < 0.3 && kind != 1; bu += m2Body_GetPosition(w, b).y < 0; m2DestroyWorld(w); }
        printf("%s falls on a %s on the floor, flag %d: ball sunk %d, bullet under %d, at most %.4f m deep\n", kind == 1 ? "kinematic ball" : "heavy ball", kind == 2 ? "flat box" : "ball", f, under, bu, deep); }
    { int moved = 0; double by = 0; for (int i = 0; i < 100; ++i) { m2World* w = W(0); m2BodyId b = B(w, m2_dynamicBody, 0, 0, 0, 0, 0, true); Box(w, b, 1, 0.02f, 1); m2BodyId k = B(w, m2_kinematicBody, -3 - i * 0.01, 0.55, 40, 0, 0, false); Ball(w, k, 0.05f, 0);
        for (int n = 0; n < 14; ++n) m2World_Step(w, 1.0f / 60, 4); m2Pos2 p = m2Body_GetPosition(w, b); moved += p.x != 0 || p.y != 0; m2DestroyWorld(w); } printf("rod passed at half a meter: moved %d of 100\n", moved); }
    { int moved = 0; for (int i = 0; i < 100; ++i) { m2World* w = W(0); m2BodyId wl = B(w, m2_staticBody, 0, 0, 0, 0, 0, false); Box(w, wl, 0.02f, 3, 0); m2BodyId b = B(w, m2_dynamicBody, 0.3, 0, 0, 0, 0, true); Ball(w, b, 0.05f, 1);
        m2BodyId k = B(w, m2_dynamicBody, -4 - i * 0.02, 0, 80, 0, 0, false); Ball(w, k, 0.1f, 1); for (int n = 0; n < 14; ++n) m2World_Step(w, 1.0f / 60, 4); moved += m2Body_GetPosition(w, b).x != 0.3; m2DestroyWorld(w); } printf("bullet behind a wall: moved %d of 100\n", moved); }
    for (int f = 0; f < 2; ++f) { m2World* w = W(0); m2BodyId b = B(w, m2_dynamicBody, 0, 0, 0, 0, 0, f); Box(w, b, 1, 1, 1); m2BodyId k[100]; double p0 = 0; for (int i = 0; i < 100; ++i) { k[i] = B(w, m2_dynamicBody, -1.2 - 0.37 * i, 0.8 * sin(i * 1.7), 30, 0, 0, false); Ball(w, k[i], 0.05f, 1); p0 += 30 * m2Body_GetMass(w, k[i]); }
        for (int n = 0; n < 120; ++n) m2World_Step(w, 1.0f / 60, 4); int past = 0; double all = 0; for (int i = 0; i < 100; ++i) { past += m2Body_GetPosition(w, k[i]).x > m2Body_GetPosition(w, b).x; all += m2Body_GetMass(w, k[i]) * m2Body_GetLinearVelocity(w, k[i]).x; }
        double pb = m2Body_GetMass(w, b) * m2Body_GetLinearVelocity(w, b).x; printf("stream of 100, flag %d: box has %.1f %% of their momentum, %d past it, sum off %.0e\n", f, 100 * pb / p0, past, fabs(pb + all - p0) / p0); m2DestroyWorld(w); }
    return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
