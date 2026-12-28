O=$(mktemp -d); cat > $O/s.c <<"EOFC"
// pairs.c, from holders.c: two holders at once; what holds or moves a body, times a bullet that a fast body hits. For each holder, the most it is broken by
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
enum { H_NONE, H_LOCKX, H_LOCKY, H_LOCKR, H_WELD, H_PIN, H_ROPE, H_SPIN_, H_FLOOR, H_SLOPE, H_PLATE, H_LIFT, A_WALL, A_CRATE, A_PLATE, HN };
static const char* s_h[] = {"nothing", "lock x", "lock y", "lock turn", "weld, moving", "pin, moving", "rope, moving", "pin, static", "floor", "slope", "plate it touches", "lift", "wall ahead", "sleeping crate ahead", "awake plate ahead"};
typedef struct { m2BodyId id; double hx, hy; } Obj;
static double s_ux, s_uy;
// Depth of a circle in a box, from the side it came from is not known: past the near face along the box's axis that it lies on.
static double Gap(m2World* w, Obj o, m2Pos2 p, double r) { m2Pos2 c = m2Body_GetPosition(w, o.id); m2Rot q = m2Body_GetRotation(w, o.id); double x = p.x - c.x, y = p.y - c.y, u = fabs(q.c * x + q.s * y) - o.hx, v = fabs(-q.s * x + q.c * y) - o.hy; double d = u > 0 && v > 0 ? Len(u, v) : (u > v ? u : v); return d - r; }
static m2JointId s_joint;
static Obj Add(m2World* w, m2BodyId b, int h)
{
    Obj o = {{0}, 0, 0}; const double r = 0.05, q = 0.70710678118654752;
    if (h == H_WELD || h == H_PIN || h == H_ROPE || h == H_SPIN_) { bool still = h == H_SPIN_; o.id = B(w, still ? m2_staticBody : m2_dynamicBody, 0, 0.6, still ? 0 : s_ux, still ? 0 : s_uy); Ball(w, o.id, 0.05, 40); o.hx = o.hy = 0.05; m2Result e = m2_success; m2JointId j;
        if (h == H_WELD) { m2WeldJointDef d = m2DefaultWeldJointDef(); d.bodyIdA = o.id; d.bodyIdB = b; d.localAnchorA = (m2Vec2){0, -0.6f}; e = m2CreateWeldJoint(w, &d, &j); }
        if (h == H_PIN || still) { m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = o.id; d.bodyIdB = b; d.localAnchorB = (m2Vec2){0, 0.6f}; e = m2CreateRevoluteJoint(w, &d, &j); }
        if (h == H_ROPE) { m2DistanceJointDef d = m2DefaultDistanceJointDef(); d.bodyIdA = o.id; d.bodyIdB = b; d.length = 0.6f; d.enableSpring = true; d.maxLength = 0.6f; e = m2CreateDistanceJoint(w, &d, &j); }
        if (e != m2_success) printf("joint refused\n"); }
    if (h == H_FLOOR || h == H_LIFT) { o.id = B(w, h == H_LIFT ? m2_kinematicBody : m2_staticBody, 0, -r - 0.1, h == H_LIFT ? s_ux : 0, h == H_LIFT ? s_uy : 0); o.hx = 4; o.hy = 0.1; Box(w, o.id, 4, 0.1, 0); }
    if (h == H_SLOPE) { o.id = B(w, m2_staticBody, (r + 0.1) * q, -(r + 0.1) * q, 0, 0); o.hx = 3; o.hy = 0.1; Box(w, o.id, 3, 0.1, 0); m2Body_SetTransform(w, o.id, m2Body_GetPosition(w, o.id), (m2Rot){(float)q, (float)q}); }
    if (h == H_PLATE) { o.id = B(w, m2_dynamicBody, r + 0.03, 0, s_ux, s_uy); o.hx = 0.03; o.hy = 0.4; Box(w, o.id, 0.03, 0.4, 100); }
    if (h == A_WALL || h == A_CRATE) { double x = 0.12 + (s_ux > 0 ? s_ux * 0.12 : 0); o.id = B(w, h == A_WALL ? m2_staticBody : m2_dynamicBody, x + 0.03, 0, 0, 0); o.hx = 0.03; o.hy = 0.4; Box(w, o.id, 0.03, 0.4, h == A_WALL ? 0 : 100); }
    if (h == A_PLATE) { o.id = B(w, m2_dynamicBody, 0.12 + 0.03, 0, s_ux, s_uy); o.hx = 0.03; o.hy = 0.4; Box(w, o.id, 0.03, 0.4, 100); }
    return o;
}
static bool Still(int h) { return h == H_SPIN_ || h == H_FLOOR || h == H_SLOPE || h == A_WALL || h == A_CRATE; }
static double Broken(m2World* w, m2BodyId b, Obj o, int h, double side)
{
    m2Pos2 p = m2Body_GetPosition(w, b); m2Rot q = m2Body_GetRotation(w, b);
    if (h == H_LOCKX) return fabs(p.x); if (h == H_LOCKY) return fabs(p.y); if (h == H_LOCKR) return 0.05 * fabs(q.s); if (h == H_NONE) return 0;
    m2Pos2 c = m2Body_GetPosition(w, o.id); m2Rot qo = m2Body_GetRotation(w, o.id);
    if (h == H_WELD) return Len(c.x + qo.s * 0.6 - p.x, c.y - qo.c * 0.6 - p.y); if (h == H_PIN || h == H_SPIN_) return Len(p.x - q.s * 0.6 - c.x, p.y + q.c * 0.6 - c.y); if (h == H_ROPE) return Len(p.x - c.x, p.y - c.y) - 0.6;
    double x = p.x - c.x, y = p.y - c.y; if (h == H_PLATE || h >= A_WALL) { double u = qo.c * x + qo.s * y, v = -qo.s * x + qo.c * y; return fabs(v) < o.hy ? u + o.hx + 0.05 : 0; } // comes from its left
    double v = -qo.s * x + qo.c * y; return o.hy + 0.05 - v;
}
static double s_m[2][60][12]; static int s_hit[2][60], s_push[2][60];
static void Run(int h1, int h2, int kind, double a, int flag)
{
    s_rng = 88172645463325252ull;
    for (int i = 0; i < 20; ++i) { m2World* w = W(0); double t = (6 + Draw()) / 60.0, V = 30, dx = cos(a), dy = sin(a); m2BodyId b = B(w, m2_dynamicBody, 0, 0, s_ux, s_uy); Ball(w, b, 0.05, 10);
        m2MotionLocks l = {0}; l.linearX = h1 == H_LOCKX || h2 == H_LOCKX; l.linearY = h1 == H_LOCKY || h2 == H_LOCKY; l.angularZ = h1 == H_LOCKR || h2 == H_LOCKR; if (l.linearX || l.linearY || l.angularZ) m2Body_SetMotionLocks(w, b, l);
        Obj o[2] = {Add(w, b, h1), Add(w, b, h2)}; int hh[2] = {h1, h2}; m2BodyId k = B(w, kind ? m2_dynamicBody : m2_kinematicBody, -dx * (0.25 + V * t) + s_ux * t, -dy * (0.25 + V * t) + s_uy * t, V * dx + s_ux, V * dy + s_uy); Ball(w, k, 0.2, kind == 2 ? 100 * 10 / 16.0 : 10 / 16.0); m2Vec2 vk0 = m2Body_GetLinearVelocity(w, k), vb0 = m2Body_GetLinearVelocity(w, b);
        m2Body_EnableBullet(w, b, flag); s_hit[flag][i] = 12; s_push[flag][i] = 0;
        for (int n = 0; n < 12; ++n) { (void)!m2World_Step(w, 1.0f / 60, 4); m2Pos2 p = m2Body_GetPosition(w, b), z = m2Body_GetPosition(w, k); m2Vec2 v = m2Body_GetLinearVelocity(w, b), vk = m2Body_GetLinearVelocity(w, k); bool end = Len(v.x - vb0.x, v.y - vb0.y) > 0.5 || Len(vk.x - vk0.x, vk.y - vk0.y) > 0.5, met = end && Len(z.x - p.x, z.y - p.y) < 1.5;
            double m = 0; for (int e = 0; e < 2; ++e) if (o[e].hx > 0) { if (Gap(w, o[e], z, 0.2) < 0.01) end = true; if (m2Body_GetType(w, o[e].id) == m2_dynamicBody && !Still(hh[e])) { m2Vec2 vo = m2Body_GetLinearVelocity(w, o[e].id); end = end || Len(vo.x - s_ux, vo.y - s_uy) > 0.5; } }
            for (int e = 0; e < 2; ++e) { double x = Broken(w, b, o[e], hh[e], 0); m = x > m ? x : m; } s_m[flag][i][n] = m; if (met) s_push[flag][i] = 1; if (end) { s_hit[flag][i] = n; break; } }
        m2DestroyWorld(w); }
}
int main(void)
{
    static const double drift[][2] = {{0, 0}, {4, 0}, {-4, 0}, {0, 4}, {0, -4}, {12, 0}, {-12, 0}, {0, 12}}; int bad = 0, rows = 0, runs = 0;
    for (int h1 = 1; h1 < HN; ++h1) for (int h2 = h1 + 1; h2 < HN; ++h2) { bool j1 = h1 >= H_WELD && h1 <= H_SPIN_, j2 = h2 >= H_WELD && h2 <= H_SPIN_, f1 = h1 == H_FLOOR || h1 == H_SLOPE || h1 == H_LIFT, f2 = h2 == H_FLOOR || h2 == H_SLOPE || h2 == H_LIFT; if (j1 || j2 || (f1 && f2) || (h1 == H_PLATE && h2 >= A_WALL) || (h1 >= A_WALL && h2 >= A_WALL) || (h1 == H_SLOPE && h2 >= H_PLATE)) continue; ++rows;
        for (int kind = 0; kind < 3; ++kind) { double most = 0; char where[90] = ""; int less = 0; char lw[90] = "";
            for (int u = 0; u < 8; ++u) for (int d = 0; d < 8; ++d) { s_ux = drift[u][0]; s_uy = drift[u][1]; bool moves = s_ux != 0 || s_uy != 0; int hh[2] = {h1, h2}; bool skip = false;
                for (int e = 0; e < 2; ++e) { int h = hh[e]; if (h == H_LOCKX && s_ux != 0) skip = true; if (h == H_LOCKY && s_uy != 0) skip = true; if ((h == H_SPIN_ || h == H_SLOPE) && moves) skip = true; if (h == H_FLOOR && s_uy != 0) skip = true; if ((h == A_WALL || h == A_CRATE) && (s_uy != 0 || s_ux < 0)) skip = true; }
                if (skip) continue; ++runs; double a = d * 0.78539816339744831; Run(h1, h2, kind, a, 0); Run(h1, h2, kind, a, 1); double own = Len(s_ux, s_uy) / 60; int p0 = 0, p1 = 0;
                for (int i = 0; i < 20; ++i) { p0 += s_push[0][i]; p1 += s_push[1][i]; for (int n = 0; n < s_hit[1][i] && n < s_hit[0][i]; ++n) { double x = 1000 * (s_m[1][i][n] - s_m[0][i][n]); bool ahead = s_ux * cos(a) + s_uy * sin(a) < 0; x -= ahead ? 1000 * own : 0; if (x > most) { most = x; snprintf(where, sizeof where, "drift (%g, %g), from %d", s_ux, s_uy, d * 45); } } }
                if (p1 < p0 - 2 && p0 - p1 > less) { less = p0 - p1; snprintf(lw, sizeof lw, "hits %d -> %d, drift (%g, %g), from %d", p0, p1, s_ux, s_uy, d * 45); } }
            if (most > 2 || less) { ++bad; printf("%-13s + %-21s %-10s %7.2f mm%s %-34s %s\n", s_h[h1], s_h[h2], kind == 0 ? "kinematic" : kind == 1 ? "equal" : "x 100", most, most > 2 ? " !" : "  ", most > 2 ? where : "", lw); } } }
    printf("%d of %d lines bad, %d pairs, %d runs of 60 phases\n", bad, rows * 3, rows, runs); return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
