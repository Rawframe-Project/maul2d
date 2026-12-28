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
    for (int m = 1; m < 4; ++m) for (int sp = 0; sp < 6; ++sp) for (int f = 0; f < 2; ++f) { double ratio = (double[]){1, 10, 100, 1000}[m], V = (double[]){0.5, 2, 5, 10, 20, 30}[sp]; int under = 0; double deep = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 200; ++i) { m2World* w = W(-10); double t = (6 + Draw()) / 60.0; m2BodyId fl = B(w, m2_staticBody, 0, -0.07, 0, 0); Box(w, fl, 20, 0.02, 0);
            m2BodyId b = B(w, m2_dynamicBody, 0, 0, 0, 0); Ball(w, b, 0.05, 10); m2BodyId k = B(w, m2_dynamicBody, 0, 0.35 + V * t, 0, -V); Ball(w, k, 0.3, ratio * 10 * 0.0025 / 0.09); m2Body_EnableBullet(w, b, f);
            for (int n = 0; n < 200; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); double y = m2Body_GetPosition(w, b).y; deep = -y > deep && y > -1 ? -y : deep; }
            under += m2Body_GetPosition(w, b).y < -0.05; m2DestroyWorld(w); }
        printf("mass x %4.0f, %4.1f m/s, bullet %d: under %3d of 200, deepest %.1f cm\n", ratio, V, f, under, 100 * deep); }
    return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
