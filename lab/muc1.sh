TT="bullets"
MUTS='bullet waits@carry.c@? m2MaxF(impacts[c.m.target].t, c.from)@? c.from
targets not put back@crossing.c@else if (impacts[i].t < 1.0f)@else if (false)
all of the way@carry.c@return both > 0.0f ? bullet / both : 1.0f;@return 1.0f;
share the wrong way@carry.c@return both > 0.0f ? bullet / both : 1.0f;@return both > 0.0f ? 1.0f - bullet / both : 1.0f;
half@carry.c@return both > 0.0f ? bullet / both : 1.0f;@return 0.5f;
higher dominance@carry.c@if (theirs > mine)@if (false)
lower dominance@carry.c@if (theirs < mine || @if (
locked x shares@carry.c@((locks \u0026 M2_LOCK_LINEAR_X) != 0 \u0026\u0026 m->targetWay.moveX != 0.0) ||@
last bullet decides@crossing.c@m2MinF(impacts[target].t, m2PlaceBullet(world, i, false, movers, \u0026unused));@m2PlaceBullet(world, i, false, movers, \u0026unused);
floor not asked@carry.c@if (s.shape >= 0 \u0026\u0026 (slides || s.room < 0.0f))@if (false)
floor does not hold a dynamic one@carry.c@if (s.shape >= 0 \u0026\u0026 !slides)@if (false)
turned on the floor@carry.c@c->turns = c->turns \u0026\u0026 !touches;@
walls not asked@carry.c@return m2MinF(WallStop(world, c, \u0026w), MoverStop(@return m2MinF(goal, MoverStop(
deep@carry.c@#define M2_CARRIED_DEPTH 0.0001f@#define M2_CARRIED_DEPTH 0.001f'
