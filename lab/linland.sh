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
    // A free bullet in the air, a heavy ball from above, and a thin plate 0 to 3 steps of the way below where the two are at the end of the step they meet in.
    static const char* under[] = {"static plate", "awake heavy plate", "kinematic plate", "kinematic plate that rises 5 m/s", "kinematic plate that sinks 5 m/s"};
    for (int g = 0; g < 5; ++g) for (int st = 0; st < 4; ++st) { printf("falls on: %s, %d steps below:", under[g], st); for (int m = 0; m < 4; ++m) for (int mv = 0; mv < 2; ++mv) { int through = 0, landed = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { m2World* w = W(0); double U = 15 + 30 * R(), t = (3 + R()) / 60, v = mv ? 3 * (R() - 0.5) : 0, M = (double[]){1, 10, 100, 1000}[m], r = 0.25, end = -(U * (4 / 60.0 - t)), y = end - 0.05 - 0.02 - (st + 0.9 * R()) * U / 60 - 0.021, side = 0.6 * (R() - 0.5) * r;
            double gv = g == 3 ? 5 : g == 4 ? -5 : 0; m2BodyId gr = B(w, g == 0 ? m2_staticBody : g == 1 ? m2_dynamicBody : m2_kinematicBody, 0, y - gv * 4 / 60, 0, gv); Box(w, gr, 2, 0.02, g == 1 ? 10 * M * bm / 0.16 : 0);
            m2BodyId b = B(w, m2_dynamicBody, 0, -v * t, 0, v); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, true); m2BodyId k = B(w, m2_dynamicBody, side, sqrt((r + 0.05) * (r + 0.05) - side * side) + U * t, 0, -U); Ball(w, k, r, M * bm / (3.14159265 * r * r));
            bool landed_one = false; int went = 0; for (int n = 0; n < 40 && !went; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 q = In(w, gr, m2Body_GetPosition(w, b)); went = q.y < -0.02 && fabs(q.x) < 2; landed_one = landed_one || m2Body_GetLinearVelocity(w, b).y < -2; } through += went; landed += landed_one; m2DestroyWorld(w); }
        printf(" %d/%d", through, landed); } printf("   through / struck of 300, mass x1, x10, x100, x1000, each at rest and moving\n"); }
    // Masses about the line, free, on a road and as a link; and two equal balls head on and crossing.
    static const double rs[] = {0.5, 0.7, 0.74, 0.76, 0.8, 0.9, 1, 1.1, 1.5};
    for (int kind = 0; kind < 3; ++kind) { printf("mass, %s at 40 m/s:", (const char*[]){"free plate", "plate on a road", "link of a chain"}[kind]); for (int m = 0; m < 9; ++m) { int no = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60, off = 0.6 * (R() - 0.5), V = 40; m2World* w = W(0); m2BodyId k = B(w, m2_dynamicBody, 0, off - V * t, 0, V); Box(w, k, 0.1, 0.5, rs[m] * bm / 0.2); if (kind == 1) { m2BodyId r = B(w, m2_staticBody, 0.6, 0, 0, 0); m2ShapeDef sd = m2DefaultShapeDef(); sd.friction = 0; m2Polygon q = m2MakeBox(0.5f, 60); m2ShapeId id; (void)!m2CreatePolygonShape(w, r, &sd, &q, &id); }
            if (kind == 2) for (int f = -1; f < 2; f += 2) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t + f, 0, V); Box(w, r, 0.1, 0.5, rs[m] * bm / 0.2); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = k; d.bodyIdB = r; d.localAnchorA = (m2Vec2){0, 0.5f * f}; d.localAnchorB = (m2Vec2){0, -0.5f * f}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j); }
            m2BodyId b = Bullet(w, t, 0); for (int n = 0; n < 12; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); no += Untouched(w, b); m2DestroyWorld(w); }
        printf("  x%g: %d", rs[m], no); } printf("   never touched of 300\n"); }
    for (int cross = 0; cross < 2; ++cross) { printf("two equal balls of 0.1 m, one a bullet, %s at 20, 60, 200 m/s each:", cross ? "crossing" : "head on"); for (int s = 0; s < 3; ++s) { double V = (double[]){20, 60, 200}[s], worst = 0; int no = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60, off = 0.15 * (R() - 0.5); m2World* w = W(0); m2BodyId b = B(w, m2_dynamicBody, -V * t, off, V, 0), k = cross ? B(w, m2_dynamicBody, 0, -V * t, 0, V) : B(w, m2_dynamicBody, V * t, 0, -V, 0); Ball(w, b, 0.1, 1); Ball(w, k, 0.1, 1); m2Body_EnableBullet(w, b, true); for (int n = 0; n < 14; ++n) (void)!m2World_Step(w, 1.0f / 60, 4);
            m2Vec2 v = m2Body_GetLinearVelocity(w, b), u = m2Body_GetLinearVelocity(w, k); no += fabs(v.x - V) < 0.001 && fabs(v.y) < 0.001; double e = Len(v.x + u.x - (cross ? V : 0), v.y + u.y - (cross ? V : 0)) / V; if (e > worst) worst = e; m2DestroyWorld(w); } printf("  %d of 300 never touched, momentum off by %.1e;", no, worst); } printf("\n"); }
    // A heavy ball that rolls on a road meets a small bullet that crosses above the road.
    for (int how = 0; how < 2; ++how) for (int s = 0; s < 4; ++s) { double V = (double[]){5, 10, 20, 40}[s]; int no = 0, low = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60, h = 0.15 + 0.7 * R(); m2World* w = W(-10); m2BodyId g = B(w, m2_staticBody, 0, -0.5, 0, 0); if (how) Box(w, g, 50, 0.5, 0); else { m2ChainDef cd = m2DefaultChainDef(); m2Vec2 pts[4] = {{40, 0.5f}, {20, 0.5f}, {-20, 0.5f}, {-40, 0.5f}}; cd.points = pts; cd.count = 4; m2ChainId ch; (void)!m2CreateChain(w, g, &cd, &ch); } m2BodyId k = B(w, how ? m2_kinematicBody : m2_dynamicBody, -V * t - 0.3, 0.5, V, 0); Ball(w, k, 0.5, 100); m2Body_SetAngularVelocity(w, k, (float)(-V / 0.5));
            m2BodyId b = B(w, m2_dynamicBody, 0, h, 0, 0); Ball(w, b, 0.05, 10); m2Body_SetGravityScale(w, b, 0); m2Body_EnableBullet(w, b, true); for (int n = 0; n < 12; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 v = m2Body_GetLinearVelocity(w, b); no += v.x == 0 && v.y == 0; low += m2Body_GetPosition(w, b).y < 0; m2DestroyWorld(w); }
        printf("rolling %s at %g m/s: %d of 300 never touched, %d under the road\n", how ? "kinematic ball on a box" : "dynamic ball on a chain", V, no, low); }
    // Two and five bullets at rest, one target that meets all of them in one step.
    for (int nb = 2; nb < 6; nb += 3) { printf("%d bullets on one heavy plate at 20, 40, 80 m/s, all touched:", nb); for (int s = 0; s < 3; ++s) { double V = (double[]){20, 40, 80}[s]; int all = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 300; ++i) { double t = (6 + R()) / 60; m2World* w = W(0); m2BodyId k = B(w, m2_dynamicBody, -V * t - 0.1, 0, V, 0), b[5]; Box(w, k, 0.02, 1, 100 * bm / 0.08); for (int e = 0; e < nb; ++e) { b[e] = B(w, m2_dynamicBody, 0.1 * R() * V / 60, -0.8 + 0.4 * e, 0, 0); Ball(w, b[e], 0.05, 10); m2Body_EnableBullet(w, b[e], true); }
            for (int n = 0; n < 10; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); bool each = true; for (int e = 0; e < nb; ++e) each = each && m2Body_GetLinearVelocity(w, b[e]).x > 1; all += each; m2DestroyWorld(w); } printf(" %d", all); } printf(" of 300\n"); }
    // A bullet that lies on a bed of particles in a trough, a heavy ball from above at 30 m/s.
    for (int m = 0; m < 3; ++m) { double M = (double[]){10, 100, 1000}[m]; int out = 0, bed = 0; unsigned long long hash = 1469598103934665603ull; s_rng = 88172645463325252ull; for (int i = 0; i < 60; ++i) { m2WorldDef d = m2DefaultWorldDef(); d.gravity = (m2Vec2){0, -10}; d.bodyCapacity = 16; d.shapeCapacity = 16; d.jointCapacity = 8; d.particleCapacity = 1024; d.particleRadius = 0.04f; m2World* w = 0; (void)!m2CreateWorld(&d, &w); m2BodyId g = B(w, m2_staticBody, 0, -0.52, 0, 0); Box(w, g, 1.2, 0.02, 0); for (int f = -1; f < 2; f += 2) { m2BodyId v = B(w, m2_staticBody, 1.2 * f, 0, 0, 0); Box(w, v, 0.02, 1, 0); }
            for (int y = 0; y < 7; ++y) for (int x = 0; x < 28; ++x) { m2ParticleDef pd = m2DefaultParticleDef(); pd.position = (m2Pos2){-1.08 + 0.08 * x, -0.45 + 0.08 * y}; m2ParticleId id; (void)!m2CreateParticle(w, &pd, &id); }
            m2BodyId b = B(w, m2_dynamicBody, 0, 0.2, 0, 0); Ball(w, b, 0.1, 1); m2Body_EnableBullet(w, b, true); for (int n = 0; n < 60; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); m2Pos2 at = m2Body_GetPosition(w, b); bed += at.y > -0.4; double t = (3 + R()) / 60; m2BodyId k = B(w, m2_dynamicBody, at.x, at.y + 0.4 + 30 * t, 0, -30); Ball(w, k, 0.3, M * 0.0314 / 0.2827);
            for (int n = 0; n < 40; ++n) (void)!m2World_Step(w, 1.0f / 60, 4); out += m2Body_GetPosition(w, b).y < -0.52; hash = (hash ^ m2World_Hash(w)) * 1099511628211ull; m2DestroyWorld(w); } printf("bullet on particles, x%g from above: %d of 60 through the trough's floor, %d lay on the bed, hash %016llx\n", M, out, bed, hash); }
    // Far too fast: finite, and as before.
    { m2World* w = W(0); m2BodyId k = B(w, m2_kinematicBody, -1e9, 0, 4e5, 0); Ball(w, k, 1, 1); m2BodyId b = B(w, m2_dynamicBody, 0, 0, 0, 0); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, true); bool fine = true; for (int n = 0; n < 60; ++n) { (void)!m2World_Step(w, 5, 4); m2Pos2 q = m2Body_GetPosition(w, b); fine = fine && isfinite(q.x) && isfinite(q.y); } printf("too fast: finite %d, hash %016llx\n", fine, (unsigned long long)m2World_Hash(w)); m2DestroyWorld(w); }
    return 0;
}
EOFC
