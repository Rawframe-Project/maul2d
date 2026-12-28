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

// A small body on ground of several kinds, a heavy ball comes down on it. Who is the bullet: the small one, the ball, or none.
static m2BodyId Plate(m2World* w, m2BodyType t, double x, double y, double hx, double hy, double density, double vx, double vy) { m2BodyId b = B(w, t, x, y, vx, vy); Box(w, b, hx, hy, density); return b; }
int main(void)
{
    static const char* names[] = {"crate lighter than what falls, on a floor", "crate as light as the bullet, on a floor", "stack of three light crates", "heavy crate beside a wall", "seam of two crates on a floor", "light plate of higher dominance, free", "light plate of higher dominance, on a floor", "sensor on a lift's floor", "sensor alone on a lift's floor place, over a floor", "lift that rises fast (15 m/s)", "two lifts, one under the other's edge", "free light crate", "free heavy crate", "free heavy crate that rises", "lift that sinks"};
    for (int c = 0; c < 15; ++c) for (int who = 0; who < 3; ++who) for (int m = 0; m < 3; ++m) { int in = 0, through = 0; double deep = 0; s_rng = 88172645463325252ull; double M = (double[]){10, 100, 1000}[m];
        for (int i = 0; i < 100; ++i) { m2World* w = W(-10); double e = (6 + Draw()) / 60.0, sp = 30, rise = c == 7 || c == 10 || c == 13 ? 5 : c == 9 ? 15 : c == 14 ? -5 : 0, mb = 10 * 3.14159265 * 0.05 * 0.05, top = 0, side = c == 4 ? 0.0 : 0; m2BodyId g = {0}; bool ballFirst = i & 1; m2BodyId k = {0}, b;
            bool freeFall = c == 5 || (c >= 11 && c <= 13); double by = 0.4 + sp * e + 5 * e * e + rise * 0; double vy = -sp;
            if (ballFirst) { k = B(w, m2_dynamicBody, side, by, 0, vy); Ball(w, k, 0.3, M * 10 / 36.0); }
            double hx = 0.5, hy = 0.05, area = 4 * hx * hy;
            if (c == 0) { Plate(w, m2_staticBody, 0, -0.6, 20, 0.5, 0, 0, 0); g = Plate(w, m2_dynamicBody, 0, -hy, hx, hy, 0.5 * M * mb / area, 0, 0); }
            if (c == 1) { Plate(w, m2_staticBody, 0, -0.6, 20, 0.5, 0, 0, 0); g = Plate(w, m2_dynamicBody, 0, -hy, hx, hy, mb / area, 0, 0); }
            if (c == 2) { Plate(w, m2_staticBody, 0, -0.8, 20, 0.5, 0, 0, 0); g = Plate(w, m2_dynamicBody, 0, -hy, hx, hy, mb / area, 0, 0); Plate(w, m2_dynamicBody, 0, -3 * hy, hx, hy, mb / area, 0, 0); Plate(w, m2_dynamicBody, 0, -5 * hy, hx, hy, mb / area, 0, 0); }
            if (c == 3) { Plate(w, m2_staticBody, 0, -0.6, 20, 0.5, 0, 0, 0); Plate(w, m2_staticBody, -0.07, 0.4, 0.02, 0.6, 0, 0, 0); g = Plate(w, m2_dynamicBody, 0.46, -hy, hx, hy, 3 * M * mb / area, 0, 0); }
            if (c == 4) { Plate(w, m2_staticBody, 0, -0.6, 20, 0.5, 0, 0, 0); g = Plate(w, m2_dynamicBody, -hx, -hy, hx, hy, M * mb / area, 0, 0); Plate(w, m2_dynamicBody, hx, -hy, hx, hy, M * mb / area, 0, 0); }
            if (c == 5 || c == 6) { if (c == 6) Plate(w, m2_staticBody, 0, -0.6, 20, 0.5, 0, 0, 0); g = Plate(w, m2_dynamicBody, 0, -hy, hx, hy, mb / area, 0, 0); m2Body_SetDominance(w, g, 5); if (c == 5) m2Body_SetGravityScale(w, g, 0); }
            if (c == 7 || c == 8) { g = Plate(w, c == 7 ? m2_kinematicBody : m2_staticBody, 0, -0.02, 3, 0.02, 0, 0, rise); m2ShapeDef sd = m2DefaultShapeDef(); sd.isSensor = true; m2Polygon p = m2MakeBox(0.3f, 0.3f); m2ShapeId id; m2BodyId s = c == 7 ? g : B(w, m2_kinematicBody, 0, 0.0, 0, 0.5); (void)!m2CreatePolygonShape(w, s, &sd, &p, &id); }
            if (c == 9 || c == 14) g = Plate(w, m2_kinematicBody, 0, -0.02, 3, 0.02, 0, 0, rise);
            if (c == 10) { g = Plate(w, m2_kinematicBody, -1.5, -0.02, 1.5, 0.02, 0, 0, rise); Plate(w, m2_kinematicBody, 1.5, -0.02, 1.5, 0.02, 0, 0, rise); }
            if (c >= 11 && c <= 13) { g = Plate(w, m2_dynamicBody, 0, -hy, hx, hy, (c == 11 ? 0.5 : 5) * M * mb / area, 0, rise); m2Body_SetGravityScale(w, g, 0); }
            b = B(w, m2_dynamicBody, 0, 0.05, 0, rise); Ball(w, b, 0.05, 10); if (freeFall) m2Body_SetGravityScale(w, b, 0);
            if (!ballFirst) { k = B(w, m2_dynamicBody, side, by, 0, vy); Ball(w, k, 0.3, M * 10 / 36.0); }
            if (who == 1) m2Body_EnableBullet(w, b, true); if (who == 2) m2Body_EnableBullet(w, k, true);
            double half = c == 7 || c == 9 || c == 10 || c == 8 || c == 14 ? 0.02 : hy;
            bool inside = false; for (int n = 0; n < 60; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); m2Pos2 p = m2Body_GetPosition(w, b), q = m2Body_GetPosition(w, g); m2Rot r = m2Body_GetRotation(w, g); double x = r.c * (p.x - q.x) + r.s * (p.y - q.y), y = -r.s * (p.x - q.x) + r.c * (p.y - q.y) - half; if (fabs(x) > (c < 7 || (c > 10 && c < 14) ? hx - 0.02 : c == 10 ? 1.5 : 2.9) && !(c == 3 || c == 4)) { inside = false; break; } if (c == 4 && fabs(x) > 2 * hx) { inside = false; break; } double d = 0.05 - y; if (d > deep) deep = d; inside = y < 0; if (y < -2 * half) { ++through; inside = false; break; } } in += inside;
            m2DestroyWorld(w); }
        printf("%-52s %-12s x %4.0f: in %3d through %3d, deepest %5.1f cm\n", names[c], who == 0 ? "no bullet" : who == 1 ? "small bullet" : "ball bullet", M, in, through, 100 * deep); }
    return 0;
}
EOFC
