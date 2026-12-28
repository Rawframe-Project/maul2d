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
int main(void)
{
    // A bullet at rest on a floor, a target that sweeps along the floor.
    for (int kind = 0; kind < 2; ++kind) { static const double tv[] = {5, 20, 40, 80, 150}; for (int s = 0; s < 5; ++s) {
        int hit = 0, below = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 1000; ++i) {
            m2World* w = W(-10); m2BodyId f = B(w, m2_staticBody, 0, -0.5, 0, 0, 0, false); Box(w, f, 100, 0.5f, 0);
            m2BodyId b = B(w, m2_dynamicBody, 0, 0.05, 0, 0, 0, true); if (kind) Box(w, b, 0.05f, 0.05f, 1); else Ball(w, b, 0.05f, 1);
            double t = (8 + Draw()) / 60.0; m2BodyId k = B(w, m2_kinematicBody, -0.6 - tv[s] * t, 0.501, (float)tv[s], 0, 0, false); Box(w, k, 0.02f, 0.5f, 0);
            for (int n = 0; n < 14; ++n) m2World_Step(w, 1.0f / 60, 4);
            hit += m2Body_GetPosition(w, b).x > m2Body_GetPosition(w, k).x; below += m2Body_GetPosition(w, b).y < -0.05; m2DestroyWorld(w); }
        printf("floor %s, wall along it at %3.0f: pushed ahead %d, under the floor %d\n", kind ? "box " : "ball", tv[s], hit, below); } }
    // A thin wall beside the way.
    { int hit = 0, through = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 1000; ++i) {
        m2World* w = W(0); double gap = 0.11 + 0.2 * Draw(), t = (4 + Draw()) / 60.0, off = (2 * Draw() - 1) * 0.4;
        m2BodyId f = B(w, m2_staticBody, 0, gap, 0, 0, 0, false); Box(w, f, 50, 0.02f, 0);
        m2BodyId b = B(w, m2_dynamicBody, -200 * t, 0, 200, 0, 0, true); Ball(w, b, 0.05f, 1);
        m2BodyId k = B(w, m2_kinematicBody, 0, off - 40 * t, 0, 40, 0, false); Ball(w, k, 0.5f, 0);
        for (int n = 0; n < 12; ++n) m2World_Step(w, 1.0f / 60, 4);
        m2Vec2 v = m2Body_GetLinearVelocity(w, b); hit += fabsf(v.x - 200) > 1 || fabsf(v.y) > 1; through += m2Body_GetPosition(w, b).y > gap; m2DestroyWorld(w); }
      printf("wall beside: hit %d, through the wall %d\n", hit, through); }
    // A spinning plate, and a long capsule-like bullet.
    for (int longer = 0; longer < 2; ++longer) { static const double sp[] = {0, 20, 40, 60, 150}; for (int s = 0; s < 5; ++s) { int hit = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 1000; ++i) {
        m2World* w = W(0); double t = (4 + Draw()) / 60.0; float spin = (float)((2 * Draw() - 1) * sp[s]);
        m2BodyId b = B(w, m2_dynamicBody, -200 * t, 0, 200, 0, 0, true); if (longer) Box(w, b, 0.02f, 0.3f, 1); else Ball(w, b, 0.05f, 1);
        m2BodyId k = B(w, m2_kinematicBody, 0, -25 * t, 0, 25, spin, false); Box(w, k, 0.02f, 0.5f, 0);
        for (int n = 0; n < 12; ++n) m2World_Step(w, 1.0f / 60, 4);
        m2Vec2 v = m2Body_GetLinearVelocity(w, b); hit += fabsf(v.x - 200) > 1 || fabsf(v.y) > 1; m2DestroyWorld(w); }
      printf("%s at a plate, 25 m/s, spin up to %3.0f: hit %d\n", longer ? "long box" : "ball    ", sp[s], hit); } }
    // Two balls that cross; momentum with a light and a heavy dynamic one.
    { int hit = 0; double worst = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 1000; ++i) {
        m2World* w = W(0); double t = (4 + Draw()) / 60.0;
        m2BodyId b = B(w, m2_dynamicBody, -200 * t, 0, 200, 0, 0, true); Ball(w, b, 0.05f, 60);
        m2BodyId k = B(w, m2_dynamicBody, 0, -40 * t, 0, 40, 0, false); Ball(w, k, 0.5f, i & 1 ? 0.2f : 60);
        m2BodyId l = B(w, m2_dynamicBody, 1.2, 40 * t, 0, -40, 0, false); Ball(w, l, 0.5f, 5);
        double mb = m2Body_GetMass(w, b), mk = m2Body_GetMass(w, k), ml = m2Body_GetMass(w, l);
        for (int n = 0; n < 12; ++n) m2World_Step(w, 1.0f / 60, 4);
        m2Vec2 v = m2Body_GetLinearVelocity(w, b), u = m2Body_GetLinearVelocity(w, k), q = m2Body_GetLinearVelocity(w, l);
        hit += fabsf(v.x - 200) > 1 || fabsf(v.y) > 1; double e = fabs(v.x * mb + u.x * mk + q.x * ml - 200 * mb) / (200 * mb); worst = e > worst ? e : worst; m2DestroyWorld(w); }
      printf("two dynamic balls: hit %d, worst momentum error %.1e\n", hit, worst); }
    // A wheel that is a bullet, inside a chassis it is jointed to.
    { m2World* w = W(0); m2BodyId c = B(w, m2_dynamicBody, 0, 0, 30, 0, 0, false); Box(w, c, 1, 0.5f, 1); m2BodyId b = B(w, m2_dynamicBody, 0.8, 0, 30, 0, 0, true); Ball(w, b, 0.2f, 1);
      m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = c; d.bodyIdB = b; d.localAnchorA = (m2Vec2){0.8f, 0}; m2JointId j; int r = m2CreateRevoluteJoint(w, &d, &j);
      for (int n = 0; n < 60; ++n) m2World_Step(w, 1.0f / 60, 4); printf("wheel joint %d: chassis at %.3f, wheel at %.3f (30 and 30.8 are right)\n", r, m2Body_GetPosition(w, c).x, m2Body_GetPosition(w, b).x); m2DestroyWorld(w); }
    return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude $O/s.c $O/o/*.o -lm -o $O/x && $O/x; rm -rf "$O"
