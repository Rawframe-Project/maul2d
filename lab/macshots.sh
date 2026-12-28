O=$(mktemp -d); mkdir $O/h; cat > $O/h/shots.h <<"EOFC"
// 1,000 shots per speed, each aimed to hit: a ball of 5 cm at 200 m/s as a
// bullet, and a target that crosses its way. The two overlap at a moment
// drawn within a step, up to 0.8 of the target's half height off its middle.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static uint64_t s_rng;
static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
typedef struct { double vx, vy; } End;
End Shoot(double bulletX, double targetY, double targetV, int plate, int dynamic, int steps);
int main(void)
{
    static const double speeds[] = {5, 10, 20, 30, 40, 80};
    for (int dynamic = 0; dynamic < 2; ++dynamic) for (int plate = 0; plate < 2; ++plate) for (int s = 0; s < 6; ++s)
    {
        int hit = 0, control = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 1000; ++i)
        {
            double t = (4.0 + Draw()) / 60.0, off = (2.0 * Draw() - 1.0) * 0.8 * 0.5;
            End e = Shoot(-200.0 * t, off - speeds[s] * t, speeds[s], plate, dynamic, 12);
            hit += fabs(e.vx - 200.0) > 1.0 || fabs(e.vy) > 1.0;
            e = Shoot(-200.0 * t, 50.0 + off, speeds[s], plate, dynamic, 12);
            control += fabs(e.vx - 200.0) > 1.0 || fabs(e.vy) > 1.0;
        }
        printf("%s %s %3.0f m/s: hit %4d of 1000 (aimed away: %d)\n", dynamic ? "dynamic  " : "kinematic", plate ? "plate" : "ball ", speeds[s], hit, control);
    }
    return 0;
}
EOFC
cat > $O/s.c <<"EOFC"
#include "maul2d/maul2d.h"
#include "shots.h"
End Shoot(double bx, double ty, double tv, int plate, int dynamic, int steps)
{
    m2WorldDef wd = m2DefaultWorldDef(); wd.gravity = (m2Vec2){0, 0}; m2World* w = NULL; m2CreateWorld(&wd, &w);
    m2BodyDef bd = m2DefaultBodyDef(); m2ShapeDef sd = m2DefaultShapeDef();
    bd.type = dynamic ? m2_dynamicBody : m2_kinematicBody; bd.position = (m2Pos2){0, ty}; bd.linearVelocity = (m2Vec2){0, (float)tv};
    m2BodyId t, b; m2ShapeId sh; m2CreateBody(w, &bd, &t); sd.density = 1000.0f;
    if (plate) { m2Polygon p = m2MakeBox(0.02f, 0.5f); m2CreatePolygonShape(w, t, &sd, &p, &sh); } else { m2Circle c = {{0, 0}, 0.5f}; m2CreateCircleShape(w, t, &sd, &c, &sh); }
    bd.type = m2_dynamicBody; bd.enableBullet = true; bd.position = (m2Pos2){bx, 0}; bd.linearVelocity = (m2Vec2){200, 0};
    m2CreateBody(w, &bd, &b); sd.density = 1.0f; m2Circle c = {{0, 0}, 0.05f}; m2CreateCircleShape(w, b, &sd, &c, &sh);
    for (int i = 0; i < steps; ++i) m2World_Step(w, 1.0f / 60.0f, 4);
    m2Vec2 v = m2Body_GetLinearVelocity(w, b); m2DestroyWorld(w); return (End){v.x, v.y};
}
EOFC
cat > $O/w.c <<"EOFC"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static uint64_t s_rng;
static double Draw(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
typedef struct { double vx, vy; } End;
#include "maul2d/maul2d.h"
End Shoot(double BV, double bx, double ty, double tv, int plate, int dynamic, int steps)
{
    m2WorldDef wd = m2DefaultWorldDef(); wd.gravity = (m2Vec2){0, 0}; m2World* w = NULL; m2CreateWorld(&wd, &w);
    m2BodyDef bd = m2DefaultBodyDef(); m2ShapeDef sd = m2DefaultShapeDef();
    bd.type = dynamic ? m2_dynamicBody : m2_kinematicBody; bd.position = (m2Pos2){0, ty}; bd.linearVelocity = (m2Vec2){0, (float)tv};
    m2BodyId t, b; m2ShapeId sh; m2CreateBody(w, &bd, &t); sd.density = 1000.0f;
    if (plate) { m2Polygon p = m2MakeBox(0.02f, 0.5f); m2CreatePolygonShape(w, t, &sd, &p, &sh); } else { m2Circle c = {{0, 0}, 0.5f}; m2CreateCircleShape(w, t, &sd, &c, &sh); }
    bd.type = m2_dynamicBody; bd.enableBullet = true; bd.position = (m2Pos2){bx, 0}; bd.linearVelocity = (m2Vec2){(float)BV, 0};
    m2CreateBody(w, &bd, &b); sd.density = 1.0f; m2Circle c = {{0, 0}, 0.05f}; m2CreateCircleShape(w, b, &sd, &c, &sh);
    for (int i = 0; i < steps; ++i) m2World_Step(w, 1.0f / 60.0f, 4);
    m2Vec2 v = m2Body_GetLinearVelocity(w, b); m2DestroyWorld(w); return (End){v.x, v.y};
}
int main(void)
{
    static const double bv[] = {0, 2, 5, 11, 13, 50}; static const double tv[] = {5, 20, 40, 80};
    for (int plate = 0; plate < 2; ++plate) for (int a = 0; a < 6; ++a) { printf("%s bullet %3.0f m/s:", plate ? "plate" : "ball ", bv[a]); for (int s = 0; s < 4; ++s)
    {
        int hit = 0; s_rng = 88172645463325252ull;
        for (int i = 0; i < 1000; ++i)
        {
            double t = (4.0 + Draw()) / 60.0, off = (2.0 * Draw() - 1.0) * 0.8 * 0.5;
            End e = Shoot(bv[a], -bv[a] * t, off - tv[s] * t, tv[s], plate, 0, 24);
            hit += fabs(e.vx - bv[a]) > 0.5 || fabs(e.vy) > 0.5;
        }
        printf("  %.0f: %4d", tv[s], hit);
    } printf("\n"); }
    return 0;
}
EOFC
mkdir $O/o; C="clang -std=gnu2x -O2 -Wall -Wextra -ffp-contract=off -Iinclude -Isrc -I$O/h"; export C O; (cd $O/o; for f in $OLDPWD/src/*.c; do echo $f; done | xargs -P8 -n4 clang -std=gnu2x -O2 -Wall -Wextra -Werror -ffp-contract=off -I$OLDPWD/include -I$OLDPWD/src -c); for p in s w; do $C -w $O/$p.c $O/o/*.o -lm -o $O/$p.x; done; $O/s.x > $O/s.t & $O/w.x > $O/w.t & wait; grep kinematic $O/s.t; cat $O/w.t; rm -rf "$O"
