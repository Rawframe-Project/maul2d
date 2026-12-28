cat <<"EOFC"
// holders.c: what holds or moves a body, times a bullet that a fast body hits. For each holder, the most it is broken by
// over 100 phases, for a plain body and for a bullet, with a kinematic, an equal and a heavy dynamic target.
#include <maul2d/maul2d.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
static uint64_t s_rng; static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static m2World* W(double g) { m2WorldDef d = m2DefaultWorldDef(); d.gravity = (m2Vec2){0, (float)g}; m2World* w = 0; (void)!m2CreateWorld(&d, &w); return w; }
static m2BodyId B(m2World* w, m2BodyType t, double x, double y, double vx, double vy) { m2BodyDef d = m2DefaultBodyDef(); d.type = t; d.position = (m2Pos2){x, y}; d.linearVelocity = (m2Vec2){(float)vx, (float)vy}; m2BodyId b; (void)!m2CreateBody(w, &d, &b); return b; }
static m2ShapeId Ball(m2World* w, m2BodyId b, double r, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Circle c = {{0, 0}, (float)r}; m2ShapeId i; (void)!m2CreateCircleShape(w, b, &s, &c, &i); return i; }
static m2ShapeId Box(m2World* w, m2BodyId b, double x, double y, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Polygon p = m2MakeBox((float)x, (float)y); m2ShapeId i; (void)!m2CreatePolygonShape(w, b, &s, &p, &i); return i; }
static m2BodyId Slab(m2World* w, m2BodyType t, double x, double y, double nx, double ny, double density) { m2BodyId b = B(w, t, x - 0.25 * nx, y - 0.25 * ny, 0, 0); Box(w, b, t == m2_dynamicBody ? 0.6 : 3, 0.25, density); m2Body_SetTransform(w, b, (m2Pos2){x - 0.25 * nx, y - 0.25 * ny}, (m2Rot){(float)ny, (float)-nx}); return b; }

// What a bullet of 5 cm at 200 m/s meets of a target that crosses its way, by what the target touches. And what a slow bullet that arrives on something goes through.
static double Len(double x, double y) { return sqrt(x * x + y * y); }
int main(void)
{
    static const char* names[] = {"dynamic plate, free", "kinematic plate, free", "kinematic plate, a crate rides on it", "dynamic box that slides on a road", "dynamic plate, jointed to another body", "dynamic plate, second shot, same step", "dynamic plate, second shot, 1 step later", "dynamic plate, second shot, 3 steps later", "kinematic plate, second shot, same step", "kinematic plate, second shot, 1 step later", "kinematic plate, second shot, 3 steps later", "kinematic plate that slides along a static one"};
    static const double tv[] = {10, 20, 40, 80};
    for (int c = 0; c < 12; ++c) { printf("%-46s", names[c]); for (int s = 0; s < 4; ++s) { int hit = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 1000; ++i) { m2World* w = W(c == 3 ? -10 : 0); double V = tv[s], t = (6 + Draw()) / 60, off = 0.8 * (Draw() - 0.5); bool kin = c == 1 || c == 2 || c >= 8; int second = c >= 5 && c <= 10; double late = (double[]){0, 1, 3}[(c - 5) % 3] / 60 * second;
            m2BodyId k = B(w, kin ? m2_kinematicBody : m2_dynamicBody, 0, off - V * t, 0, V); m2ShapeDef sd = m2DefaultShapeDef(); sd.density = 1000; sd.friction = 0; m2Polygon p = m2MakeBox(0.02f, 0.5f); m2ShapeId id; (void)!m2CreatePolygonShape(w, k, &sd, &p, &id); m2Body_EnableSleep(w, k, false);
            if (c == 2) { m2BodyId r = B(w, m2_dynamicBody, 0.07, off - V * t, 0, V); Box(w, r, 0.05, 0.1, 1); }
            if (c == 3 || c == 11) { m2BodyId r = B(w, m2_staticBody, 0.12, 0, 0, 0); m2Polygon q = m2MakeBox(0.1f, 60); (void)!m2CreatePolygonShape(w, r, &sd, &q, &id); if (c == 3) { m2World_SetGravity(w, (m2Vec2){10, 0}); } }
            if (c == 4) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t - 0.7, 0, V); (void)!m2CreatePolygonShape(w, r, &sd, &p, &id); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = k; d.bodyIdB = r; d.localAnchorA = (m2Vec2){0, -0.35f}; d.localAnchorB = (m2Vec2){0, 0.35f}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j); }
            m2BodyId b = {0}; for (int n = 0; n <= second; ++n) { double tt = t + (n == 1 ? late : 0), dy = second ? V * (tt - t) + (n ? 0.12 : -0.12) * (off < 0 ? 1 : -1) * 0 : 0; b = B(w, m2_dynamicBody, -200 * tt, dy, 200, 0); m2ShapeId bs = Ball(w, b, 0.05, 1); (void)bs; m2Body_SetGravityScale(w, b, 0); m2Body_EnableBullet(w, b, true); }
            for (int n = 0; n < 14; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 v = m2Body_GetLinearVelocity(w, b); hit += fabs(v.x - 200) > 1 || fabs(v.y) > 1; m2DestroyWorld(w); }
        printf(" %5d", hit); } printf("  of 1000 at 10, 20, 40, 80 m/s\n"); }
    static const char* on[] = {"static plate", "sleeping plate", "awake dynamic plate", "kinematic plate at rest", "kinematic plate that slides sideways"};
    for (int c = 0; c < 5; ++c) for (int comer = 0; comer < 3; ++comer) { int through = 0; s_rng = 88172645463325252ull; double far = 0;
        for (int i = 0; i < 1000; ++i) { m2World* w = W(0); double V = 0.3 + 10 * Draw() * Draw(), part = Draw(), gap = V * part / 60 + 0.012 * Draw(); m2BodyId b = B(w, m2_dynamicBody, 0, 0, V, 0); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, true); if (gap < 0.0205) gap = 0.0205;
            m2BodyId g = B(w, c == 0 ? m2_staticBody : c >= 3 ? m2_kinematicBody : m2_dynamicBody, 0.05 + gap + 0.02, 0, 0, c == 4 ? 3 : 0); Box(w, g, 0.02, 1, c < 3 ? 100 : 0); if (c == 1) m2Body_SetAwake(w, g, false);
            double U = 80, at = Draw(); if (comer) { m2BodyId k = B(w, comer == 1 ? m2_kinematicBody : m2_dynamicBody, -0.255 - (U - V) * at / 60, 0, U, 0); Ball(w, k, 0.2, 10); }
            (void)!m2World_Step(w, 1.0f / 60, 4); m2Pos2 x = m2Body_GetPosition(w, b), y = m2Body_GetPosition(w, g); if (x.x > y.x) { ++through; if (x.x - y.x > far) far = x.x - y.x; } m2DestroyWorld(w); }
        printf("arrives on %-38s %-22s through after the step: %4d of 1000, by up to %.1f cm\n", on[c], comer == 0 ? "alone" : comer == 1 ? "kinematic from behind" : "dynamic from behind", through, 100 * far); }
    return 0;
}
EOFC
