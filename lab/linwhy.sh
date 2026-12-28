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
enum { FREE, KIN, KINLOAD, ROAD, LINK, STRUCK, ROWS };
int main(void)
{
    static const double bm = 10 * 3.14159265 * 0.0025; int shown = 0, why[4] = {0}; s_rng = 88172645463325252ull; double V = 10;
    for (int i = 0; i < 300; ++i) { m2World* w = W(0); double t = (6 + Draw()) / 60, off = 0.7 * (Draw() - 0.5); m2BodyId k = B(w, m2_dynamicBody, 0, off - V * t, 0, V); { m2ShapeDef sd = m2DefaultShapeDef(); sd.density = 100 * bm / 0.04; sd.friction = 0; m2ShapeId id; m2Polygon p = m2MakeBox(0.02f, 0.5f); (void)!m2CreatePolygonShape(w, k, &sd, &p, &id); }
        m2BodyId b = B(w, m2_dynamicBody, -200 * t, 0, 200, 0); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, true); char log[4000]; int l = 0, gone = 0;
        for (int n = 0; n < 14; ++n) { m2Vec2 q = In(w, k, m2Body_GetPosition(w, b)); (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 r = In(w, k, m2Body_GetPosition(w, b)), v = m2Body_GetLinearVelocity(w, b); m2Vec2 u = m2Body_GetLinearVelocity(w, k);
            if (n > 4) l += sprintf(log + l, "  step %2d in the plate's frame %.3f %.3f  bullet v %.1f %.1f  plate v %.2f %.2f spin %.2f\n", n, r.x, r.y, v.x, v.y, u.x, u.y, m2Body_GetAngularVelocity(w, k));
            if (!gone && q.x < 0 && r.x > 0) { double f = q.x / (q.x - r.x), y = q.y + f * (r.y - q.y); if (fabs(y) < 0.5) { gone = 1; l += sprintf(log + l, "  THROUGH at height %.3f\n", y); } } }
        if (gone && shown++ < 5) printf("shot %d, off %.3f\n%s", i, off, log); m2DestroyWorld(w); }
    printf("%d of 300 through\n", shown); return 0;
}
EOFC
