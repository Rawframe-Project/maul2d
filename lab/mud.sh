TT="bullets"
MUTS='nothing met is a carry@crossing.c@    if (longest < 0.0)@    if (longest <= 0.0)
first thing does not decide@crossing.c@hit.shape >= 0 \u0026\u0026 IsMet(world, bullet, world->shapes.shapeBody[hit.shape])@hit.shape >= 0
way to the impact not asked@crossing.c@ || (!settled \u0026\u0026 !ComesClear(world, \u0026c))@
near one does not block@crossing.c@return t > c->from || overlap || comes + toward > 0.1f * M2_TOI_TARGET;@return t > c->from;
near one always blocks@crossing.c@return t > c->from || overlap || comes + toward > 0.1f * M2_TOI_TARGET;@return true;
overlapping one does not block@crossing.c@t > c->from || overlap ||@t > c->from ||
nothing after the goal@crossing.c@    float last = m2MaxF(goal, place);@    float last = goal;
free when the looks run out@crossing.c@return t < last;@return false;
speed of an obstacle left out@crossing.c@turns + m2MaxF(comes + toward, 0.0f)@turns + m2MaxF(toward, 0.0f)
speed of the bullet left out@crossing.c@turns + m2MaxF(comes + toward, 0.0f)@turns + m2MaxF(comes, 0.0f)
speeds not together@crossing.c@m2MaxF(comes + toward, 0.0f)@m2MaxF(comes, 0.0f) + m2MaxF(toward, 0.0f)
places passed over@crossing.c@float until = t < goal \u0026\u0026 t < place ? m2MinF(goal, place) : last;@float until = last;
not sorted@crossing.c@    SortCrossers(world->solver.crossers, crossers.count);@
arm left out@crossing.c@(turned.x - c->arm.x)@0.0f'
