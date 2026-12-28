O=$(mktemp -d); cat > $O/s.c <<"EOFC"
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

// A bullet rests on a kinematic plate or chain that moves; a heavy ball comes down on it. How many get under it.
int main(void)
{
    for (int chain = 0; chain < 2; ++chain) for (int rise = 0; rise < 3; ++rise) for (int side = 0; side < 2; ++side) for (int m = 0; m < 3; ++m) { double V = (double[]){-5, 0, 5}[rise], S = side ? 5 : 0, M = (double[]){10, 100, 1000}[m]; int under = 0; double deep = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 100; ++i) { m2World* w = W(0); double e = (6 + Draw()) / 60.0, sp = 30; m2BodyId b = B(w, m2_dynamicBody, 0, 0.05, S, V); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, 1);
            m2BodyId f = B(w, m2_kinematicBody, 0, 0, S, V); if (chain) { m2Vec2 pts[4] = {{20, -5}, {3, 0}, {-3, 0}, {-20, -5}}; m2ChainDef d = m2DefaultChainDef(); d.points = pts; d.count = 4; m2ChainId id; if (m2CreateChain(w, f, &d, &id) != m2_success) printf("no chain\n"); } else { m2BodyId z = f; m2Polygon p = m2MakeBox(3, 0.02f); for (int z2 = 0; z2 < 4; ++z2) p.vertices[z2].y -= 0.02f; m2ShapeDef sd = m2DefaultShapeDef(); m2ShapeId id; (void)!m2CreatePolygonShape(w, z, &sd, &p, &id); }
            m2BodyId k = B(w, m2_dynamicBody, S * e, 0.1 + 0.3 + (sp - V) * e + V * e + (V < 0 ? 0 : 0), S, -sp + V + (V > 0 ? 0 : 0)); m2Body_SetTransform(w, k, (m2Pos2){0, 0.4 + sp * e}, (m2Rot){1, 0}); Ball(w, k, 0.3, M * 10 / 36.0);
            for (int n = 0; n < 60; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); m2Pos2 p = m2Body_GetPosition(w, b), q = m2Body_GetPosition(w, f); if (fabs(p.x - q.x) > 2.9) break; double d = 0.05 - (p.y - q.y); if (d > deep) deep = d; if (p.y < q.y) { ++under; break; } }
            m2DestroyWorld(w); }
        printf("%s rise %2.0f side %.0f mass x %4.0f: under %3d of 100, deepest %5.1f cm\n", chain ? "chain" : "plate", V, S, M, under, 100 * deep); }
    return 0;
}
EOFC
