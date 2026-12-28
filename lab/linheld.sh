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
    static int shown[ROWS];
    static const char* names[] = {"dynamic, free", "kinematic, free", "kinematic, a crate rides on it", "dynamic, slides on a road", "dynamic, link of a chain", "dynamic, struck one step before"};
    static const double tv[] = {0, 10, 40, 80}, ratio[] = {100, 1, 0.1}, bm = 10 * 3.14159265 * 0.0025;
    printf("a ball bullet of 5 cm at 200 m/s, a plate of 4 cm by 1 m that crosses: passed THROUGH of 300 (of them never touched), joint gap in mm; plate at 0, 10, 40, 80 m/s\n");
    for (int c = 0; c < ROWS; ++c) for (int m = 0; m < 3; ++m) { if ((c == KIN || c == KINLOAD) && m) continue;
        printf("%-34s mass x%-5g", names[c], ratio[m]); double wide = 0;
        for (int s = 0; s < 4; ++s) { int through = 0, clean = 0; s_rng = 88172645463325252ull; double V = tv[s];
            for (int i = 0; i < 300; ++i) { m2World* w = W(0); double t = (6 + Draw()) / 60, off = 0.7 * (Draw() - 0.5); bool kin = c == KIN || c == KINLOAD, road = c == ROAD;
                m2BodyId k = B(w, kin ? m2_kinematicBody : m2_dynamicBody, 0, off - V * t, 0, V); double area = 0.04 + (road ? 0.058 * 2 : 0); m2ShapeDef sd = m2DefaultShapeDef(); sd.density = (float)(ratio[m] * bm / area); sd.friction = c == ROAD ? 0 : 0.6f; m2ShapeId id; m2Polygon p = m2MakeBox(0.02f, 0.5f); (void)!m2CreatePolygonShape(w, k, &sd, &p, &id);
                m2BodyId up = {0}, down = {0};
                if (road) { for (int f = -1; f < 2; f += 2) { m2Polygon q = m2MakeBox(0.29f, 0.05f); for (int e = 0; e < 4; ++e) { q.vertices[e].x += 0.31f; q.vertices[e].y += 0.45f * f; }; (void)!m2CreatePolygonShape(w, k, &sd, &q, &id); } m2BodyId r = B(w, m2_staticBody, 0.8, 0, 0, 0); m2Polygon q = m2MakeBox(0.2f, 60); (void)!m2CreatePolygonShape(w, r, &sd, &q, &id); m2World_SetGravity(w, (m2Vec2){10, 0}); }
                if (c == KINLOAD) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t + 0.6, 0, V); Box(w, r, 0.1, 0.1, 1); m2World_SetGravity(w, (m2Vec2){0, -10}); }
                if (c == LINK) for (int f = -1; f < 2; f += 2) { m2BodyId r = B(w, m2_dynamicBody, 0, off - V * t + 1.0 * f, 0, V); (void)!m2CreatePolygonShape(w, r, &sd, &p, &id); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = k; d.bodyIdB = r; d.localAnchorA = (m2Vec2){0, 0.5f * f}; d.localAnchorB = (m2Vec2){0, -0.5f * f}; m2JointId j; (void)!m2CreateRevoluteJoint(w, &d, &j); if (f > 0) up = r; else down = r; }
                int shots = c == STRUCK ? 2 : 1; m2BodyId b[2]; for (int n = 0; n < shots; ++n) { double tt = t + n / 60.0; b[n] = B(w, m2_dynamicBody, -200 * tt, V * n / 60, 200, 0); Ball(w, b[n], 0.05, 10); m2Body_SetGravityScale(w, b[n], 0); m2Body_EnableBullet(w, b[n], true); }
                char log[8000]; int l = 0; int last = shots - 1, gone = 0, touched = 0; for (int n = 0; n < 14 && !gone; ++n) { m2Vec2 q = In(w, k, m2Body_GetPosition(w, b[last])); (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 r = In(w, k, m2Body_GetPosition(w, b[last])); if (q.x < 0 && r.x > 0) { double f = q.x / (q.x - r.x), y = q.y + f * (r.y - q.y); gone = fabs(y) < 0.5; } m2Vec2 bv = m2Body_GetLinearVelocity(w, b[last]); touched = touched || fabs(bv.x - 200) > 0.01 || fabs(bv.y) > 0.01; if (gone && !touched) ++clean; if (l < 7000 && n > 4) l += sprintf(log + l, "   step %d frame %.3f %.3f  v %.1f %.1f  target v %.1f %.1f spin %.1f\n", n, r.x, r.y, bv.x, bv.y, m2Body_GetLinearVelocity(w, k).x, m2Body_GetLinearVelocity(w, k).y, m2Body_GetAngularVelocity(w, k));
                    if (c == LINK) for (int f = -1; f < 2; f += 2) { m2Pos2 o = m2Body_GetPosition(w, f > 0 ? up : down); m2Transform tr = m2Body_GetTransform(w, f > 0 ? up : down); m2Vec2 a = In(w, k, (m2Pos2){o.x - tr.q.s * -0.5 * f, o.y + tr.q.c * -0.5 * f}); double e = Len(a.x, a.y - 0.5 * f); if (e > wide) wide = e; } }
                through += gone; if (gone && s == 3 && m == 0 && (c == FREE || c == STRUCK) && ++shown[c] < 5) printf("\n  shot %d off %.3f (last bullet)\n%s", i, off, log); m2DestroyWorld(w); }
            printf(" %4d (%3d)", through, clean); }
        if (c == LINK) printf("   gap %.1f mm", 1000 * wide); printf("\n"); }

    printf("a slow bullet that ARRIVES on something in a step while a ball of 0.2 m comes from behind at 80 m/s: through after 1 step / after 60 steps, of 300\n");
    static const char* on[] = {"static plate", "sleeping plate", "awake plate", "kinematic plate", "kinematic plate, slides sideways"}; static const char* who[] = {"nothing", "kinematic", "free, x100", "free, x1", "free, x0.1", "touching, x100", "touching, x1", "touching, x0.1"};
    for (int c = 0; c < 5; ++c) { printf("%-34s", on[c]); for (int z = 0; z < 8; ++z) { int through = 0, later = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 300; ++i) { m2World* w = W(0); double V = 0.3 + 10 * Draw() * Draw(), part = Draw(), gap = V * part / 60 + 0.012 * Draw(), at = Draw(), U = 80; if (gap < 0.0205) gap = 0.0205; m2BodyId b = B(w, m2_dynamicBody, 0, 0, V, 0); Ball(w, b, 0.05, 10); m2Body_EnableBullet(w, b, true);
            m2BodyId g = B(w, c == 0 ? m2_staticBody : c >= 3 ? m2_kinematicBody : m2_dynamicBody, 0.05 + gap + 0.02, 0, 0, c == 4 ? 3 : 0); Box(w, g, 0.02, 1, c < 3 ? 100 : 0); if (c == 1) m2Body_SetAwake(w, g, false);
            if (z) { double mass = bm * ratio[(z - 2 + 3) % 3], x = -0.255 - (U - V) * at / 60; m2BodyId k = B(w, z == 1 ? m2_kinematicBody : m2_dynamicBody, x, 0, U, 0); Ball(w, k, 0.2, mass / (3.14159265 * 0.04)); if (z >= 5) { m2BodyId r = B(w, m2_dynamicBody, x - 0.299, 0, U, 0); Ball(w, r, 0.1, mass / (3.14159265 * 0.04)); } }
            (void)!m2World_Step(w, 1.0f / 60, 4); through += m2Body_GetPosition(w, b).x > m2Body_GetPosition(w, g).x; int went = 0; for (int n = 0; n < 60 && !went; ++n) { m2Vec2 q = In(w, g, m2Body_GetPosition(w, b)); (void)!m2World_Step(w, 1.0f / 60, 4); m2Vec2 r = In(w, g, m2Body_GetPosition(w, b)); went = r.x > 0 && fabs(r.y) < 1 && fabs(q.y) < 1; } later += went; m2DestroyWorld(w); }
        printf(" %s: %d/%d;", who[z], through, later); } printf("\n"); }
    return 0;
}
EOFC
