cat <<"EOFC"
// holders.c: what holds or moves a body, times a bullet that a fast body hits. For each holder, the most it is broken by
// over 100 phases, for a plain body and for a bullet, with a kinematic, an equal and a heavy dynamic target.
#include <maul2d/maul2d.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
static uint64_t s_rng; static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static m2World* W(double g) { m2WorldDef d = m2DefaultWorldDef(); d.gravity = (m2Vec2){0, (float)g}; d.bodyCapacity = 32; d.shapeCapacity = 32; d.jointCapacity = 16; m2World* w = 0; (void)!m2CreateWorld(&d, &w); return w; }
static m2BodyId B(m2World* w, m2BodyType t, double x, double y, double vx, double vy) { m2BodyDef d = m2DefaultBodyDef(); d.type = t; d.position = (m2Pos2){x, y}; d.linearVelocity = (m2Vec2){(float)vx, (float)vy}; m2BodyId b; (void)!m2CreateBody(w, &d, &b); return b; }
static m2ShapeId Ball(m2World* w, m2BodyId b, double r, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Circle c = {{0, 0}, (float)r}; m2ShapeId i; (void)!m2CreateCircleShape(w, b, &s, &c, &i); return i; }
static m2ShapeId Box(m2World* w, m2BodyId b, double x, double y, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Polygon p = m2MakeBox((float)x, (float)y); m2ShapeId i; (void)!m2CreatePolygonShape(w, b, &s, &p, &i); return i; }
static m2BodyId Slab(m2World* w, m2BodyType t, double x, double y, double nx, double ny, double density) { m2BodyId b = B(w, t, x - 0.25 * nx, y - 0.25 * ny, 0, 0); Box(w, b, t == m2_dynamicBody ? 0.6 : 3, 0.25, density); m2Body_SetTransform(w, b, (m2Pos2){x - 0.25 * nx, y - 0.25 * ny}, (m2Rot){(float)ny, (float)-nx}); return b; }

static double Len(double x, double y) { return sqrt(x * x + y * y); }
// A point in the frame of a body.
static m2Vec2 In(m2World* w, m2BodyId k, m2Pos2 p) { m2Transform t = m2Body_GetTransform(w, k); double x = p.x - t.p.x, y = p.y - t.p.y; return (m2Vec2){(float)(t.q.c * x + t.q.s * y), (float)(-t.q.s * x + t.q.c * y)}; }

static double R(void) { return Draw(); }
// Whether a ball of 5 cm at (x, y) in the frame of a plate of half sizes a, b lies in it.
static bool Touches(m2Vec2 p, double a, double b, double r) { double x = fmax(fabs(p.x) - a, 0), y = fmax(fabs(p.y) - b, 0); return x * x + y * y < r * r; }
static m2BodyId Bullet(m2World* w, double t, double y) { m2BodyId b = B(w, m2_dynamicBody, -200 * t, y, 200, 0); Ball(w, b, 0.05, 10); m2Body_SetGravityScale(w, b, 0); m2Body_EnableBullet(w, b, true); return b; }
static bool Untouched(m2World* w, m2BodyId b) { m2Vec2 v = m2Body_GetLinearVelocity(w, b); return fabs(v.x - 200) < 0.001 && fabs(v.y) < 0.001; }
extern int g_ranOut __attribute__((weak));
static int Ran(void) { int n = &g_ranOut ? g_ranOut : 0; if (&g_ranOut) g_ranOut = 0; return n; }
int main(void)
{
    const double bm = 10 * 3.14159265 * 0.0025;
    // A spinning plate that crosses: the overlap that both ways really have, at one time, sampled 2,000 times a step.
    static const double lo[] = {0, 5, 10, 20, 40}, hi[] = {5, 10, 20, 40, 60}, tv[] = {5, 25, 80};
    for (int kin = 0; kin < 2; ++kin) for (int g = 0; g < 5; ++g) { printf("%s plate, spin %2.0f to %2.0f rad/s:", kin ? "kinematic" : "dynamic x100", lo[g], hi[g]); s_rng = 88172645463325252ull;
        for (int s = 0; s < 3; ++s) { int should = 0, missed = 0; for (int i = 0; i < 400; ++i) { double t = (6 + R()) / 60, off = 0.9 * (R() - 0.5), spin = (lo[g] + (hi[g] - lo[g]) * R()) * (R() < 0.5 ? 1 : -1), an = 6.28 * R(), V = tv[s]; bool deep = false;
                for (int n = 0; n < 24000 && !deep; ++n) { double u = n / 2000.0 / 60, a = an + spin * (u - t), x = -200 * t + 200 * u, y = -(off - V * t + V * u); m2Vec2 p = {(float)(cos(a) * x + sin(a) * y), (float)(-sin(a) * x + cos(a) * y)}; deep = Touches(p, 0.02, 0.5, 0.04); }
                if (!deep) continue; ++should; m2World* w = W(0); m2BodyId k = B(w, kin ? m2_kinematicBody : m2_dynamicBody, 0, off - V * t, 0, V); Box(w, k, 0.02, 0.5, 100 * bm / 0.04); m2Body_SetTransform(w, k, (m2Pos2){0, off - V * t}, m2MakeRot((float)(an - spin * t))); m2Body_SetAngularVelocity(w, k, (float)spin);
                m2BodyId b = Bullet(w, t, 0); for (int n = 0; n < 13; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); missed += Untouched(w, b); m2DestroyWorld(w); }
            printf("  %g m/s: %d of %d never touched;", tv[s], missed, should); } printf(" looks ran out %d times\n", Ran()); }
    // Five shots, one a step or all but at once, at a plate that crosses.
    static const double ratio[] = {100, 10, 1.001, 0.1}; static const double gaps[] = {1, 3};
    for (int kind = 0; kind < 5; ++kind) for (int g = 0; g < 2; ++g) { printf("burst, %s, %g steps apart: never touched though the ways cross (of them with the target turning over 20 degrees), shot 1 to 5, of 300:", kind == 4 ? "kinematic" : (const char*[]){"x100", "x10", "x1.001", "x0.1"}[kind], gaps[g]); int no[5] = {0}, spun[5] = {0}, turned = 0, how[5] = {0}; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60, off = 0.6 * (R() - 0.5), V = 40; m2World* w = W(0); m2BodyId k = B(w, kind == 4 ? m2_kinematicBody : m2_dynamicBody, 0, off - V * t, 0, V), b[5]; Box(w, k, 0.1, 0.5, ratio[kind & 3] * bm / 0.2); for (int n = 0; n < 5; ++n) b[n] = Bullet(w, t + n * gaps[g] / 60, V * n * gaps[g] / 60);
            bool real[5] = {false}, fast[5] = {false}; double turn[5] = {0}; float most = 0; for (int n = 0; n < 30; ++n) { m2Transform p0 = m2Body_GetTransform(w, k); m2Pos2 at[5]; for (int e = 0; e < 5; ++e) at[e] = m2Body_GetPosition(w, b[e]); (void)!m2World_Step(w, 1.0f / 60, 4); m2Transform p1 = m2Body_GetTransform(w, k); double a0 = atan2(p0.q.s, p0.q.c), da = atan2(p1.q.s * p0.q.c - p1.q.c * p0.q.s, p1.q.c * p0.q.c + p1.q.s * p0.q.s); for (int e = 0; e < 5; ++e) if (Untouched(w, b[e]) && at[e].x < 2 && at[e].x > -6) for (int z = 0; z <= 300; ++z) { double u = z / 300.0, an = a0 + u * da, x = at[e].x + 200 * u / 60 - (p0.p.x + u * (p1.p.x - p0.p.x)), y = at[e].y - (p0.p.y + u * (p1.p.y - p0.p.y)); m2Vec2 q = {(float)(cos(an) * x + sin(an) * y), (float)(-sin(an) * x + cos(an) * y)}; if (Touches(q, 0.1, 0.5, 0.03)) { real[e] = true; if (fabs(da) > 0.35) fast[e] = true; turn[e] = fabs(da) * 57.3; } } float a = fabsf(m2Body_GetAngularVelocity(w, k)); most = a > most ? a : most; } turned += most > 21; for (int n = 0; n < 5; ++n) if (Untouched(w, b[n]) && real[n]) { ++no[n]; spun[n] += fast[n]; double d = turn[n]; ++how[d < 10 ? 0 : d < 20 ? 1 : d < 40 ? 2 : d < 90 ? 3 : 4]; } m2DestroyWorld(w); }
        for (int n = 0; n < 5; ++n) printf(" %d (%d)", no[n], spun[n]); printf("   missed by the target's turn in that step: under 10 degrees %d, to 20 %d, to 40 %d, to 90 %d, over %d; looks ran out %d\n", how[0], how[1], how[2], how[3], how[4], Ran()); }
    // A ragdoll of a body, a head and four limbs of two parts each, thrown; the shot is aimed at the body.
    for (int m = 0; m < 3; ++m) { printf("ragdoll, body x%g of the bullet:", (double[]){100, 10, 0.5}[m]); for (int s = 0; s < 4; ++s) { double V = (double[]){0, 10, 40, 80}[s]; int no = 0; double wide = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60, off = 0.4 * (R() - 0.5); m2World* w = W(0); double y = off - V * t, mass = (double[]){100, 10, 0.5}[m] * bm, den = mass / 0.18; m2BodyId part[10]; double px[10] = {0, 0, -0.16, -0.16, 0.16, 0.16, -0.1, -0.1, 0.1, 0.1}, py[10] = {0, 0.42, 0.1, -0.2, 0.1, -0.2, -0.47, -0.83, -0.47, -0.83}, hx[10] = {0.15, 0.1, 0.05, 0.05, 0.05, 0.05, 0.06, 0.06, 0.06, 0.06}, hy[10] = {0.3, 0.1, 0.14, 0.14, 0.14, 0.14, 0.17, 0.17, 0.17, 0.17}; int par[10] = {-1, 0, 0, 2, 0, 4, 0, 6, 0, 8};
            for (int n = 0; n < 10; ++n) { part[n] = B(w, m2_dynamicBody, px[n], y + py[n], 0, V); Box(w, part[n], hx[n], hy[n], den); if (par[n] >= 0) { int q = par[n]; double jy = n == 1 ? 0.31 : py[n] + hy[n]; m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = part[q]; d.bodyIdB = part[n]; d.localAnchorA = (m2Vec2){(float)(px[n] - px[q]), (float)(jy - py[q])}; d.localAnchorB = (m2Vec2){0, (float)(jy - py[n])}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j); } }
            m2BodyId b = Bullet(w, t, 0); for (int n = 0; n < 13; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); no += Untouched(w, b); m2DestroyWorld(w); }
        printf("  %g m/s: %d of 300 never touched;", V, no); } printf("\n"); }
    return 0;
}
EOFC
