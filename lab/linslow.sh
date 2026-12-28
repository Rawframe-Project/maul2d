cat <<"EOFC"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static uint64_t s_rng;
static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
typedef struct { double vx, vy; } End;
#include "maul2d/maul2d.h"
static double s_gap;
End Shoot(double BV, double bx, double ty, double tv, int plate, int dynamic, int steps)
{
    m2WorldDef wd = m2DefaultWorldDef(); wd.gravity = (m2Vec2){0, 0}; m2World* w = NULL; m2CreateWorld(&wd, &w);
    m2BodyDef bd = m2DefaultBodyDef(); m2ShapeDef sd = m2DefaultShapeDef();
    bd.type = dynamic ? m2_dynamicBody : m2_kinematicBody; bd.position = (m2Pos2){0, ty}; bd.linearVelocity = (m2Vec2){0, (float)tv};
    m2BodyId t, b; m2ShapeId sh; m2CreateBody(w, &bd, &t); sd.density = 1000.0f;
    if (plate) { m2Polygon p = m2MakeBox(0.02f, 0.5f); m2CreatePolygonShape(w, t, &sd, &p, &sh); } else { m2Circle c = {{0, 0}, 0.5f}; m2CreateCircleShape(w, t, &sd, &c, &sh); }
    bd.type = m2_dynamicBody; bd.enableBullet = true; bd.position = (m2Pos2){bx, 0}; bd.linearVelocity = (m2Vec2){(float)BV, 0};
    m2CreateBody(w, &bd, &b); sd.density = 1.0f; m2Circle c = {{0, 0}, 0.05f}; m2CreateCircleShape(w, b, &sd, &c, &sh);
    s_gap = plate ? hypot(fmax(fabs(bx) - 0.02, 0), fmax(fabs(ty) - 0.5, 0)) - 0.05 : hypot(bx, ty) - 0.55;
    for (int i = 0; i < steps; ++i) m2World_Step(w, 1.0f / 60.0f, 4);
    m2Vec2 v = m2Body_GetLinearVelocity(w, b); m2DestroyWorld(w); return (End){v.x, v.y};
}
int main(void)
{
    static const double bv[] = {0, 0.5, 2, 10, 200}; static const double tv[] = {0.2, 0.4, 0.6, 0.8, 1, 2, 5, 10, 20, 40, 80};
    printf("hits of the shots that begin at least 1 mm apart, targets at"); for (int s = 0; s < 11; ++s) printf(" %g", tv[s]); printf(" m/s\n");
    for (int dynamic = 0; dynamic < 2; ++dynamic) for (int plate = 0; plate < 2; ++plate) for (int a = 0; a < 5; ++a) { printf("%s %s bullet %5.1f m/s:", dynamic ? "dynamic  " : "kinematic", plate ? "plate" : "ball ", bv[a]); for (int s = 0; s < 11; ++s)
    {
        int hit = 0, apart = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 200; ++i)
        {
            // Back to a time at which the two are surely apart, then on until they would have crossed.
            double off = (2.0 * Draw() - 1.0) * 0.4, need = 1.2 / hypot(bv[a], tv[s]), t = (ceil(need * 60) + Draw()) / 60.0; int steps = (int)(2 * t * 60) + 4; if (steps > 400) steps = 400;
            End e = Shoot(bv[a], -bv[a] * t, off - tv[s] * t, tv[s], plate, dynamic, steps); if (s_gap < 0.001) continue; ++apart;
            double d = hypot(e.vx - bv[a], e.vy); hit += d > 0.02 * hypot(bv[a], tv[s]);
        }
        printf(" %d/%d", hit, apart);
    } printf("\n"); }
    return 0;
}
EOFC
