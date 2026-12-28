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
enum { NONE, LOCKX, LOCKY, LOCKR, SLOPE_LOCKY, SLOPE_LOCKX, FLOOR, SLOPE, GROOVE, CORNER, LIFT_UP, LIFT_DOWN, BELT, PLATE_ON, PLATE_NEAR, BULLET_ON, SLEEPER_ON,
  J_REV, J_WELD, J_PRIS, J_WHEEL, J_DIST, J_ROPE, J_PULLEY, M_REV, M_WELD, M_PRIS, M_WHEEL, M_DIST, M_ROPE, T_REV, T_REVMOVE, T_DIST, FOLLOWER, BONCE, DOM_LOW, DOM_HIGH, TELEPORT, TELEPORT_B, TOKIN, FILTERED, SENSOR, SENSOR_B, ASLEEP, CASES };
static const char* s_names[] = {"free (how far it is moved)", "lock x", "lock y, target at a slant", "lock of rotation", "lock y on a 45 degree slope", "lock x on a 45 degree slope", "static floor", "static slope", "static groove of 60 degrees", "static corner", "kinematic lift going up", "kinematic lift going down", "kinematic belt body sideways", "awake plate it touches", "awake plate 10 cm behind", "another bullet it touches", "sleeping plate it touches",
  "revolute to a static body", "weld to a static body", "prismatic to a static body, across", "wheel joint to a static body, across", "distance joint to a static body", "rope to a static body", "pulley with a static partner side", "revolute to a moving body", "weld to a moving body", "prismatic to a moving body, across", "wheel joint to a moving body, across", "distance joint to a moving body", "rope to a moving body", "target: revolute to a static body", "target: revolute to a moving body", "target: distance joint to a moving body", "target: a body that follows it touching", "body that rests against its far side", "bullet of lower dominance", "bullet of higher dominance", "target teleported past it", "bullet teleported past the target", "target made kinematic just before", "target its filter lets pass", "target that is a sensor", "bullet that is a sensor", "bullet asleep"};
typedef struct { double far; int hits; } R; static double s_m[2][100][12]; static int s_hit[2][100];
static double Len(double x, double y) { return sqrt(x * x + y * y); }
static double s_ux, s_uy, s_dx = 1, s_dy; static bool s_turned;
static R Run(int c, int kind, int flag)
{
    R r = {0, 0}; s_rng = 88172645463325252ull;
    for (int i = 0; i < 100; ++i) {
        int down = c == FLOOR || c == SLOPE || c == GROOVE || c == CORNER || c == LIFT_UP || c == LIFT_DOWN || c == BELT || c == SLOPE_LOCKX;
        m2World* w = W(down && c != LIFT_DOWN ? -10 : 0); double phase = 6 + Draw(), t = phase / 60.0; const double V = 30, rb = 0.05, rt = 0.3;
        double lift = c == LIFT_UP ? 5 : c == LIFT_DOWN ? -5 : s_uy, side = c == BELT ? 5 : s_ux;
        m2BodyId b = B(w, m2_dynamicBody, 0, 0, side, lift); m2ShapeId bs; if (c == LOCKR) bs = Box(w, b, 0.05, 0.4, 10); else bs = Ball(w, b, rb, 10);
        double dx = down ? 0.2 : 1, dy = down ? -1 : c == LOCKY ? 0.5 : 0, l = Len(dx, dy); dx /= l; dy /= l; if (s_turned) { dx = s_dx; dy = s_dy; } if (c == SLOPE_LOCKX) { dx = 0; dy = -1; }
        double off = c == LOCKR ? 0.3 : 0, gap = rb + rt;
        double tx = -dx * (gap + V * t) + side * t, ty = -dy * (gap + V * t) + off + lift * t;
        m2BodyId k = B(w, kind == 0 && c != TOKIN ? m2_kinematicBody : m2_dynamicBody, tx, ty, V * dx + s_ux, V * dy + s_uy); double area = 3.14159265 * rt * rt, mass = 10 * 3.14159265 * rb * rb * (c == LOCKR ? 10.2 : 1);
        m2ShapeId ks = Ball(w, k, rt, kind == 2 ? 100 * mass / area : mass / area);
        m2BodyId h = {0}, h2 = {0}; m2JointId j; double px = 0, py = 0;
        m2MotionLocks lock = {0}; lock.linearX = c == LOCKX || c == SLOPE_LOCKX; lock.linearY = c == LOCKY || c == SLOPE_LOCKY; lock.angularZ = c == LOCKR; if (lock.linearX || lock.linearY || lock.angularZ) m2Body_SetMotionLocks(w, b, lock);
        const double q = 0.70710678118654752; double nx = 0, ny = 1, nx2 = 0, ny2 = 1; bool planes = false;
        if (c == FLOOR) { Slab(w, m2_staticBody, 0, -rb, 0, 1, 0); planes = true; }
        if (c == SLOPE) { nx = nx2 = -q; ny = ny2 = q; planes = true; Slab(w, m2_staticBody, -nx * rb, -ny * rb, nx, ny, 0); }
        if (c == SLOPE_LOCKY || c == SLOPE_LOCKX) { nx = nx2 = -q; ny = ny2 = q; Slab(w, m2_staticBody, -nx * rb, -ny * rb, nx, ny, 0); }
        if (c == GROOVE || c == CORNER) { double s = c == CORNER ? 1 : 0.8660254, co = c == CORNER ? 0 : 0.5; nx = -s; ny = co; nx2 = c == CORNER ? 0 : s; ny2 = c == CORNER ? 1 : co; planes = true; Slab(w, m2_staticBody, -nx * rb, -ny * rb, nx, ny, 0); Slab(w, m2_staticBody, -nx2 * rb, -ny2 * rb, nx2, ny2, 0); }
        if (c == LIFT_UP || c == LIFT_DOWN || c == BELT) { h = Slab(w, m2_kinematicBody, 0, -rb, 0, 1, 0); m2Body_SetLinearVelocity(w, h, (m2Vec2){(float)side, (float)lift}); }
        if (c == PLATE_ON || c == SLEEPER_ON) { h = Slab(w, m2_dynamicBody, rb, 0, -1, 0, 10); if (c == SLEEPER_ON) m2Body_SetAwake(w, h, false); }
        if (c == PLATE_NEAR) { h = B(w, m2_dynamicBody, 0.15 + rb, 0, 0, 0); Box(w, h, 0.02, 0.5, 50); }
        if (c == BULLET_ON || c == BONCE) { h = B(w, m2_dynamicBody, 2 * rb, 0, 0, 0); Ball(w, h, rb, 10); m2Body_EnableBullet(w, h, flag && c == BULLET_ON); }
        if (c >= J_REV && c <= M_ROPE) { int m = c >= M_REV; int which = m ? c - M_REV : c - J_REV; px = 0; py = 0.5; double sx = which == 2 || which == 3 ? 0 : 0;
            h = B(w, m ? m2_dynamicBody : m2_staticBody, px, py, 0, 0); Ball(w, h, 0.1, 100);
            m2Vec2 a = {0, -0.5f}; m2Result res = m2_success; (void)sx;
            if (which == 0) { m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.localAnchorB = (m2Vec2){0, 0.5f}; res = m2CreateRevoluteJoint(w, &d, &j); }
            if (which == 1) { m2WeldJointDef d = m2DefaultWeldJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.localAnchorA = a; res = m2CreateWeldJoint(w, &d, &j); }
            if (which == 2) { m2PrismaticJointDef d = m2DefaultPrismaticJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.localAnchorA = a; d.localAxisA = (m2Vec2){0, 1}; res = m2CreatePrismaticJoint(w, &d, &j); }
            if (which == 3) { m2WheelJointDef d = m2DefaultWheelJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.localAnchorA = a; d.localAxisA = (m2Vec2){0, 1}; res = m2CreateWheelJoint(w, &d, &j); }
            if (which == 4 || which == 5) { m2DistanceJointDef d = m2DefaultDistanceJointDef(); d.bodyIdA = h; d.bodyIdB = b; d.length = 0.5f; if (which == 5) { d.enableSpring = true; d.springHertz = 0; d.maxLength = 0.5f; } res = m2CreateDistanceJoint(w, &d, &j); }
            if (c == J_PULLEY) { h2 = B(w, m2_dynamicBody, 2, 0, 0, 0); Ball(w, h2, 0.1, 100); m2PulleyJointDef d = m2DefaultPulleyJointDef(); d.bodyIdA = b; d.bodyIdB = h2; d.groundAnchorA = (m2Pos2){-0.5, 0}; d.groundAnchorB = (m2Pos2){2, 1}; d.ratio = 1; res = m2CreatePulleyJoint(w, &d, &j); }
            if (res != m2_success) { printf("joint refused %d in %s\n", (int)res, s_names[c]); } if (m) m2Body_SetLinearVelocity(w, h, (m2Vec2){(float)s_ux, (float)s_uy}); }
        if (c == T_REV) { px = tx + V * t; py = 5; h = B(w, m2_staticBody, tx, ty + 5, 0, 0); m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = h; d.bodyIdB = k; d.localAnchorB = (m2Vec2){0, 5}; (void)!m2CreateRevoluteJoint(w, &d, &j); }
        if (c == T_REVMOVE || c == T_DIST) { h = B(w, m2_dynamicBody, tx, ty + 0.8, V, 0); Ball(w, h, 0.2, mass / area); if (c == T_REVMOVE) { m2RevoluteJointDef d = m2DefaultRevoluteJointDef(); d.bodyIdA = h; d.bodyIdB = k; d.localAnchorB = (m2Vec2){0, 0.8f}; (void)!m2CreateRevoluteJoint(w, &d, &j); } else { m2DistanceJointDef d = m2DefaultDistanceJointDef(); d.bodyIdA = h; d.bodyIdB = k; d.length = 0.8f; (void)!m2CreateDistanceJoint(w, &d, &j); } }
        if (c == FOLLOWER) { h = B(w, m2_dynamicBody, tx - 2 * rt, ty, V, 0); Ball(w, h, rt, kind == 2 ? 100 * mass / area : mass / area); }
        if (c == DOM_LOW) m2Body_SetDominance(w, k, 1); if (c == DOM_HIGH) m2Body_SetDominance(w, b, 1);
        if (c == FILTERED) { m2Shape_SetFilter(w, ks, 1, 0, 0); }
        if (c == SENSOR || c == SENSOR_B) { m2DestroyShape(w, c == SENSOR ? ks : bs); m2ShapeDef s = m2DefaultShapeDef(); s.isSensor = true; m2Circle o = {{0, 0}, (float)(c == SENSOR ? rt : rb)}; m2ShapeId id; (void)!m2CreateCircleShape(w, c == SENSOR ? k : b, &s, &o, &id); if (c == SENSOR_B) { m2MassData md = {1, {0, 0}, 0.01f}; m2Body_SetMassData(w, b, md); } }
        if (c == ASLEEP) m2Body_SetAwake(w, b, false);
        if (c == PLATE_ON || c == PLATE_NEAR || c == BULLET_ON || c == BONCE) m2Body_SetLinearVelocity(w, h, (m2Vec2){(float)s_ux, (float)s_uy});
        m2Body_EnableBullet(w, b, flag); bool hit = false; s_hit[flag][i] = 12; double far = 0;
        for (int n = 0; n < 12; ++n) {
            if (n == 6 && (c == TELEPORT)) m2Body_SetTransform(w, k, (m2Pos2){3, 0}, (m2Rot){1, 0});
            if (n == 6 && (c == TELEPORT_B)) m2Body_SetTransform(w, b, (m2Pos2){-6, 0}, (m2Rot){1, 0});
            if (n == 5 && c == TOKIN) m2Body_SetType(w, k, m2_kinematicBody);
            m2Pos2 was = m2Body_GetPosition(w, b); (void)!m2World_Step(w, 1.0f / 60, 4);
            m2Pos2 p = m2Body_GetPosition(w, b), z = m2Body_GetPosition(w, k), o = {0, 0}; m2Rot qb = m2Body_GetRotation(w, b), qk = m2Body_GetRotation(w, k), qo = {1, 0}; m2Vec2 v = m2Body_GetLinearVelocity(w, b), vk = m2Body_GetLinearVelocity(w, k);
            if (m2Body_IsValid(w, h)) { o = m2Body_GetPosition(w, h); qo = m2Body_GetRotation(w, h); }
            hit = hit || fabs(v.x - side) > 2 || fabs(v.y - lift) > 2 || (kind != 0 && c != TOKIN && Len(vk.x - V * dx - s_ux, vk.y - V * dy - s_uy) > (c == T_REV ? 6 : 2)) || m2Body_GetAngularVelocity(w, b) != 0; double m = 0; if (m2Body_IsValid(w, h) && c != T_REV && c != T_REVMOVE && c != T_DIST && c != FOLLOWER && m2Body_GetType(w, h) == m2_dynamicBody) { m2Vec2 vh = m2Body_GetLinearVelocity(w, h); double reach = c == PLATE_ON || c == PLATE_NEAR ? 0.6 : 0.1; hit = hit || Len(vh.x - s_ux, vh.y - s_uy) > 0.5 || Len(z.x - o.x, z.y - o.y) < rt + reach; }
            if (c == NONE || c == DOM_LOW || c == DOM_HIGH || c == TELEPORT || c == TOKIN || c == FILTERED || c == SENSOR || c == SENSOR_B || c == ASLEEP) { if (!hit) m = Len(p.x, p.y); }
            else if (c == TELEPORT_B) { if (n >= 6 && !hit) m = Len(p.x + 6, p.y); }
            else if (c == LOCKX || c == SLOPE_LOCKX) m = fabs(p.x); else if (c == LOCKY || c == SLOPE_LOCKY) m = fabs(p.y); else if (c == LOCKR) m = fabs(qb.s);
            else if (planes) { double d1 = -(p.x * nx + p.y * ny), d2 = -(p.x * nx2 + p.y * ny2); m = d1 > d2 ? d1 : d2; }
            else if (c == LIFT_UP || c == LIFT_DOWN || c == BELT) m = (o.y + 0.25) - (p.y - rb);
            else if (c == PLATE_ON || c == SLEEPER_ON) { double ax = p.x - o.x, ay = p.y - o.y, yy = -qo.s * ax + qo.c * ay; m = 0.25 + rb - yy; double xx = qo.c * ax + qo.s * ay; if (fabs(xx) > 0.6) m = 0; }
            else if (c == PLATE_NEAR) { double ax = p.x - o.x, ay = p.y - o.y, xx = qo.c * ax + qo.s * ay, yy = -qo.s * ax + qo.c * ay; m = fabs(yy) < 0.5 ? xx + 0.02 + rb : 0; if (m < 0) m = 0; }
            else if (c == BULLET_ON || c == BONCE) { m = p.x > o.x ? 2 * rb : 2 * rb - Len(p.x - o.x, p.y - o.y); }
            else if (c == FOLLOWER) m = o.x > z.x ? 2 * rt : 2 * rt - Len(z.x - o.x, z.y - o.y);
            else if (c == J_REV || c == M_REV) m = Len(p.x - qb.s * 0.5 - o.x, p.y + qb.c * 0.5 - o.y);
            else if (c == J_WELD || c == M_WELD) m = Len(o.x + qo.s * 0.5 - p.x, o.y - qo.c * 0.5 - p.y);
            else if (c == J_PRIS || c == M_PRIS || c == J_WHEEL || c == M_WHEEL) m = fabs((p.x - o.x) * qo.c + (p.y - o.y) * qo.s);
            else if (c == J_DIST || c == M_DIST) m = fabs(Len(p.x - o.x, p.y - o.y) - 0.5); else if (c == J_ROPE || c == M_ROPE) m = Len(p.x - o.x, p.y - o.y) - 0.5;
            else if (c == J_PULLEY) { m2Pos2 z2 = m2Body_GetPosition(w, h2); m = fabs(Len(p.x + 0.5, p.y) + Len(z2.x - 2, z2.y - 1) - 1.5); }
            else if (c == T_REV) m = Len(z.x - qk.s * 5 - o.x, z.y + qk.c * 5 - o.y); else if (c == T_REVMOVE) m = Len(z.x - qk.s * 0.8 - o.x, z.y + qk.c * 0.8 - o.y); else if (c == T_DIST) m = fabs(Len(z.x - o.x, z.y - o.y) - 0.8);
            (void)was; far = m > far ? m : far; s_m[flag][i][n] = m; if (hit && s_hit[flag][i] > n) s_hit[flag][i] = n; }
        r.far = far > r.far ? far : r.far; r.hits += hit; m2DestroyWorld(w); }
    return r;
}
// The most a holder is broken by beyond the same step of the plain body, until the contact pushes the bullet.
static double Carried(void) { double most = 0; for (int i = 0; i < 100; ++i) for (int n = 0; n < s_hit[1][i]; ++n) { double d = s_m[1][i][n] - s_m[0][i][n]; most = d > most ? d : most; } return most; }
int main(void)
{
    static const int cases[] = {LOCKX, LOCKY, PLATE_ON, PLATE_NEAR, BULLET_ON, BONCE, M_REV, M_WELD, M_PRIS, M_WHEEL, M_DIST, M_ROPE, J_REV, J_WELD, J_DIST, T_REVMOVE, T_DIST};
    static const double drift[][2] = {{0, 0}, {4, 0}, {-4, 0}, {0, 4}, {0, -4}, {12, 0}, {0, 12}, {-12, 0}};
    s_turned = true; int bad = 0;
    for (int q = 0; q < (int)(sizeof(cases) / sizeof(cases[0])); ++q) { int c = cases[q]; for (int kind = 0; kind < 3; ++kind) { double most = 0, past = 0; char where[80] = ""; int fewer = 0; if (kind == 0 && (c == T_REVMOVE || c == T_DIST)) continue;
        for (int u = 0; u < 8; ++u) for (int d = 0; d < 8; ++d) { s_ux = drift[u][0]; s_uy = drift[u][1]; s_dx = cos(d * 0.78539816339744831); s_dy = sin(d * 0.78539816339744831);
            bool still = c == J_REV || c == J_WELD || c == J_DIST; if (still && u) continue; if (c == LOCKX && s_ux != 0) continue; if (c == LOCKY && s_uy != 0) continue; if ((c == T_REVMOVE || c == T_DIST) && (d || s_uy != 0)) continue;
            bool plate = c == PLATE_ON || c == PLATE_NEAR || c == BULLET_ON || c == BONCE; if (plate && s_dx < 0.1) continue; if (!plate && c != LOCKX && c != LOCKY && s_dy < -0.1) continue;
            R a = Run(c, kind, 0), z = Run(c, kind, 1); double m = 1000 * Carried(), own = 1000 * Len(s_ux, s_uy) / 60; if (m - own > past) past = m - own; if (z.hits < a.hits) { ++fewer; if (fewer == 1) printf("  fewer hits: %s, %s, drift (%g, %g), from %d: %d -> %d\n", s_names[c], kind ? "dynamic" : "kinematic", s_ux, s_uy, d * 45, a.hits, z.hits); } if (m > most) { most = m; snprintf(where, sizeof where, "drift (%g, %g), from %d degrees", s_ux, s_uy, d * 45); } }
        printf("%-42s %-10s most %7.2f mm, past its own way %6.2f%s %s%s\n", s_names[c], kind == 0 ? "kinematic" : kind == 1 ? "equal" : "x 100", most, past, past > 2 ? " !" : "  ", where, fewer ? "  FEWER HITS" : ""); bad += past > 2; } }
    printf("%d bad\n", bad); return 0;
}
EOFC
mkdir $O/o; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -w -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); clang -std=gnu2x -O2 -w -Iinclude -Isrc $O/s.c $O/o/*.o -lm -lpthread -o $O/x && $O/x; rm -rf "$O"
