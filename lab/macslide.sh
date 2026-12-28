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

static double Len(double x, double y) { return sqrt(x * x + y * y); }
int main(void)
{
    for (int kind = 0; kind < 2; ++kind) for (int g = 0; g < 2; ++g) for (int f = 0; f < 2; ++f) for (int far = 0; far < 2; ++far) { double most = 0, x0 = far ? 5000 : 0; int hit = 0; s_rng = 88172645463325252ull; // pushed along a floor
        for (int i = 0; i < 200; ++i) { m2World* w = W(g ? -10 : 0); double t = (8 + Draw()) / 60.0, V = 40; m2BodyId fl = B(w, m2_staticBody, x0, -0.55, 0, 0); Box(w, fl, 60, 0.5, 0);
            m2BodyId b = B(w, m2_dynamicBody, x0, 0, 0, 0); if (kind) Box(w, b, 0.05, 0.05, 10); else Ball(w, b, 0.05, 10);
            m2BodyId k = B(w, m2_dynamicBody, x0 - 0.35 - V * t, 0.3, V, 0); m2Body_SetGravityScale(w, k, 0); Box(w, k, 0.3, 0.3, 10); m2Body_EnableBullet(w, b, f); double last = x0; bool h = false;
            for (int n = 0; n < 14; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); double x = m2Body_GetPosition(w, b).x; if (!h && m2Body_GetLinearVelocity(w, b).x < 2) most = x - last > most ? x - last : most; h = h || m2Body_GetLinearVelocity(w, b).x > 2; last = x; }
            hit += h; m2DestroyWorld(w); }
        printf("%s on a floor, gravity %d, at x %4.0f, bullet %d: hit %d of 200, taken along by up to %.1f cm\n", kind ? "crate" : "ball ", g, x0, f, hit, 100 * most); }
    return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
