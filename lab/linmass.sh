cat <<"EOFC"
// holders.c: what holds or moves a body, times a bullet that a fast body hits. For each holder, the most it is broken by
// over 100 phases, for a plain body and for a bullet, with a kinematic, an equal and a heavy dynamic target.
#include <maul2d/maul2d.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
static uint64_t s_rng; static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static m2World* W(double g) { m2WorldDef d = m2DefaultWorldDef(); d.gravity = (m2Vec2){0, (float)g}; d.bodyCapacity = 16; d.shapeCapacity = 16; d.jointCapacity = 8; m2World* w = 0; (void)!m2CreateWorld(&d, &w); return w; }
static m2BodyId B(m2World* w, m2BodyType t, double x, double y, double vx, double vy) { m2BodyDef d = m2DefaultBodyDef(); d.type = t; d.position = (m2Pos2){x, y}; d.linearVelocity = (m2Vec2){(float)vx, (float)vy}; m2BodyId b; (void)!m2CreateBody(w, &d, &b); return b; }
static m2ShapeId Ball(m2World* w, m2BodyId b, double r, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Circle c = {{0, 0}, (float)r}; m2ShapeId i; (void)!m2CreateCircleShape(w, b, &s, &c, &i); return i; }
static m2ShapeId Box(m2World* w, m2BodyId b, double x, double y, double density) { m2ShapeDef s = m2DefaultShapeDef(); s.density = (float)density; m2Polygon p = m2MakeBox((float)x, (float)y); m2ShapeId i; (void)!m2CreatePolygonShape(w, b, &s, &p, &i); return i; }
static m2BodyId Slab(m2World* w, m2BodyType t, double x, double y, double nx, double ny, double density) { m2BodyId b = B(w, t, x - 0.25 * nx, y - 0.25 * ny, 0, 0); Box(w, b, t == m2_dynamicBody ? 0.6 : 3, 0.25, density); m2Body_SetTransform(w, b, (m2Pos2){x - 0.25 * nx, y - 0.25 * ny}, (m2Rot){(float)ny, (float)-nx}); return b; }

static double Len(double x, double y) { return sqrt(x * x + y * y); }
// A point in the frame of a body.
static m2Vec2 In(m2World* w, m2BodyId k, m2Pos2 p) { m2Transform t = m2Body_GetTransform(w, k); double x = p.x - t.p.x, y = p.y - t.p.y; return (m2Vec2){(float)(t.q.c * x + t.q.s * y), (float)(-t.q.s * x + t.q.c * y)}; }
enum { ROAD, LINK, STRUCK, ROWS };
// One shot at a plate of `ratio` times the bullet's mass. Bit 0: passed. Bit 1: never touched. Bit 2: the plate turned over 20 degrees in that step.
static int Shot(int c, double ratio, double V, int crates, double* wide, double* lag, float* md)
{
    m2World* w = W(0); double t = (6 + Draw()) / 60, off = 0.6 * (Draw() - 0.5); bool kin = c == ROWS; double half = c == ROAD ? 0.1 : 0.02;
    m2BodyId b[2]; int shots = c == STRUCK ? 2 : 1, last = shots - 1;
    for (int n = 0; n < shots; ++n) { double tt = t + n / 60.0; b[n] = B(w, m2_dynamicBody, -200 * tt, V * n / 60, 200, 0); Ball(w, b[n], 0.05, 10); m2Body_SetGravityScale(w, b[n], 0); m2Body_EnableBullet(w, b[n], true); }
    float bm = m2Body_GetMass(w, b[0]);
    m2BodyId k = B(w, kin ? m2_kinematicBody : m2_dynamicBody, 0, off - V * t, 0, V); m2ShapeDef sd = m2DefaultShapeDef(); sd.density = (float)(ratio * (double)bm / (4 * half * 0.5)); m2ShapeId id; m2Polygon p = m2MakeBox((float)half, 0.5f); (void)!m2CreatePolygonShape(w, k, &sd, &p, &id); *md = m2Body_GetMass(w, k) / bm;
    m2BodyId up = {0};
    if (c == ROAD) { sd.friction = 0; m2BodyId r = B(w, m2_staticBody, 0.6, 0, 0, 0); m2Polygon q = m2MakeBox(0.5f, 60); (void)!m2CreatePolygonShape(w, r, &sd, &q, &id); }
    for (int n = 0; n < crates; ++n) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t + 0.6 + 0.2 * n, 0, V); Box(w, r, 0.1, 0.1, 1); m2World_SetGravity(w, (m2Vec2){0, -10}); }
    if (c == LINK) for (int f = -1; f < 2; f += 2) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t + 1.0 * f, 0, V); (void)!m2CreatePolygonShape(w, r, &sd, &p, &id); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = k; d.bodyIdB = r; d.localAnchorA = (m2Vec2){0, 0.5f * f}; d.localAnchorB = (m2Vec2){0, -0.5f * f}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j); if (f > 0) up = r; }
    int out = 0; bool touched = false; (void)up;
    for (int n = 0; n < 14 && !out; ++n) { m2Rot q0 = m2Body_GetRotation(w, k); m2Vec2 q = In(w, k, m2Body_GetPosition(w, b[last])); (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 r = In(w, k, m2Body_GetPosition(w, b[last])); m2Rot q1 = m2Body_GetRotation(w, k); m2Vec2 v = m2Body_GetLinearVelocity(w, b[last]); touched = touched || fabs(v.x - 200) > 0.01 || fabs(v.y) > 0.01;
        if (q.x < 0 && r.x > 0) { double f = q.x / (q.x - r.x), y = q.y + f * (r.y - q.y); if (fabs(y) < 0.5) out = 1 | (touched ? 0 : 2) | (q0.c * q1.c + q0.s * q1.s < 0.94f || fabs(m2Body_GetAngularVelocity(w, k)) > 21 ? 4 : 0); } }
    m2DestroyWorld(w); return out;
}
int main(void)
{
    static const char* names[] = {"slides on a road", "link of a chain", "struck a step before"}; static const double tv[] = {0, 10, 40, 80}, rs[] = {0.5, 0.98, 0.99, 0.999, 1, 1.001, 1.01, 1.02, 2, 10}; double wide = 0, lag = 0; float md = 0;
    printf("never touched of 300, and in brackets those of them where the plate turns over 20 degrees in the step; plate at 0, 10, 40, 80 m/s\n");
    for (int c = 0; c < ROWS; ++c) for (int m = 0; m < 10; ++m) { printf("%-22s mass x%-5g", names[c], rs[m]); for (int s = 0; s < 4; ++s) { int a = 0, turns = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 300; ++i) { int o = Shot(c, rs[m], tv[s], 0, &wide, &lag, &md); a += (o & 2) != 0; turns += (o & 6) == 6; } printf(" %4d (%3d)", a, turns); } printf("   mass as stored / bullet's %.8f\n", md); }
    static const double train[] = {5, 20, 80};
    for (int crates = 0; crates < 4; crates += 1) { printf("train with %d crates  ", crates); for (int s = 0; s < 3; ++s) { int a = 0, all = 0; s_rng = 88172645463325252ull; for (int i = 0; i < 300; ++i) { int o = Shot(ROWS, 1, train[s], crates, &wide, &lag, &md); a += (o & 2) != 0; all += o & 1; } printf("  %g m/s: passed %d, never touched %d;", train[s], all, a); } printf("\n"); }
    return 0;
}
EOFC
