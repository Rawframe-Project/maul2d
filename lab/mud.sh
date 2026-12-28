TT="bullets"
MUTS='nothing met is a carry@crossing.c@    if (longest < 0.0)@    if (longest <= 0.0)
first thing does not decide@crossing.c@hit.shape >= 0 \u0026\u0026 IsMet(world, bullet, world->shapes.shapeBody[hit.shape])@hit.shape >= 0
way to the impact not asked@crossing.c@ || (!settled \u0026\u0026 !ComesClear(world, \u0026c))@
near one does not block@crossing.c@return t > c->from || overlap || comes + toward > 0.1f * M2_TOI_TARGET;@return t > c->from;
near one always blocks@crossing.c@return t > c->from || overlap || comes + toward > 0.1f * M2_TOI_TARGET;@return true;
overlapping one does not block@crossing.c@t > c->from || overlap ||@t > c->from ||
nothing after the goal@crossing.c@float last = o->moves ? m2MaxF(goal, o->place) : goal;@float last = goal;
free when the looks run out@crossing.c@return t < last;@return false;
speed of an obstacle left out@crossing.c@turns + m2MaxF(comes, 0.0f) + m2MaxF(toward@turns + m2MaxF(toward
speed of the bullet left out@crossing.c@m2MaxF(comes, 0.0f) + m2MaxF(toward, 0.0f)@m2MaxF(comes, 0.0f)
not sorted@crossing.c@    SortCrossers(world->solver.crossers, crossers.count);@
arm left out@crossing.c@(turned.x - c->arm.x)@0.0f'
