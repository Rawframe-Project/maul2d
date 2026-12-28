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
// A bullet on a static pin that swings at a speed, touching a floor at its lowest point or not, met there by a body.
static unsigned long long s_sum = 14695981039346656037ull;
int main(void)
{
    for (int floor = 0; floor < 2; ++floor) for (int sp = 0; sp < 3; ++sp) for (int from = 0; from < 3; ++from) for (int kind = 0; kind < 2; ++kind) for (int f = 0; f < 2; ++f) { double V = (double[]){4, 12, 24}[sp], a0 = (double[]){0, 180, 90}[from] * 0.017453292519943295, joint = 0, into = 0; int hits = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 100; ++i) { m2World* w = W(0); double e = (4 + Draw()) / 60.0, R = 0.6, om = V / R, a = -om * e; // meets at its lowest point after e
            m2BodyId b = B(w, m2_dynamicBody, R * sin(a), R - R * cos(a), V * cos(a), V * sin(a)); m2Body_SetTransform(w, b, (m2Pos2){R * sin(a), R - R * cos(a)}, (m2Rot){(float)cos(a), (float)sin(a)}); m2Body_SetAngularVelocity(w, b, (float)om); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, f);
            m2BodyId h = B(w, m2_staticBody, 0, R, 0, 0); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.localAnchorB = (m2Vec2){0, 0.6f}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j);
            if (floor) { m2BodyId fl = B(w, m2_staticBody, 0, -0.15, 0, 0); Box(w, fl, 1, 0.1, 0); }
            double U = 30, kx = cos(a0) * U + V, ky = sin(a0) * U; if (floor && from == 2) { m2DestroyWorld(w); continue; } m2BodyId k = B(w, kind ? m2_dynamicBody : m2_kinematicBody, -cos(a0) * 0.25 - kx * e, -sin(a0) * 0.25 - ky * e + (floor ? 0.16 : 0), kx, ky); Ball(w, k, 0.2, 5);
            for (int n = 0; n < 8; ++n) { m2Vec2 v0 = m2Body_GetLinearVelocity(w, b); (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 v = m2Body_GetLinearVelocity(w, b), vk = m2Body_GetLinearVelocity(w, k); if (fabs(Len(v.x, v.y) - V) > 0.5 || Len(vk.x - kx, vk.y - ky) > 0.5) { ++hits; break; } (void)v0; m2Pos2 p = m2Body_GetPosition(w, b); m2Rot q = m2Body_GetRotation(w, b); double x = Len(p.x - q.s * R, p.y + q.c * R - R); joint = x > joint ? x : joint; if (floor && -p.y > into) into = -p.y; }
            s_sum = s_sum * 1099511628211ull ^ m2World_Hash(w); m2DestroyWorld(w); }
        printf("%s %2.0f m/s, from %3d, %s, bullet %d: hits %3d, off the pin %7.2f mm, in the floor %5.2f mm\n", floor ? "floor" : "free ", V, (int[]){0, 180, 90}[from], kind ? "dynamic  " : "kinematic", f, hits, 1000 * joint, 1000 * into); }
    printf("hash of all %llx\n", s_sum); return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
