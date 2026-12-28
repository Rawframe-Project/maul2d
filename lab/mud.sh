TT="bullets"
MUTS='targets before bullets@crossing.c@                impacts[target].t = m2MinF(impacts[target].t, gets);@                impacts[target].t = m2MinF(impacts[target].t, gets); { m2BodySweep way = m2StepSweep(world, target); world->bodies.transforms[target] = m2SweepPose(\u0026way, gets); }
not sorted@crossing.c@    SortCrossers(world->solver.crossers, crossers.count);@
boxes without the turn@crossing.c@double bulge = (double)(m2AbsF(way.turn) * reach + M2_SPECULATIVE_DISTANCE);@double bulge = 0.0;
way after a fast sweep@ccd.c@state->dp = (m2Vec2){minT * state->dp.x, minT * state->dp.y};@
arm left out@crossing.c@(turned.x - c->arm.x)@0.0f
not over the same part@crossing.c@m2MinF(stop, m2MinF(meets, ends))@m2MinF(stop, ends)
not where it ends@crossing.c@m2MinF(stop, m2MinF(meets, ends))@m2MinF(stop, meets)
near one does not hold@crossing.c@(apart.gap <= 0.0f || comes + toward <= 0.0f)@true
near one always holds@crossing.c@(apart.gap <= 0.0f || comes + toward <= 0.0f)@false
overlapping one holds@crossing.c@(apart.gap <= 0.0f || comes + toward <= 0.0f)@comes + toward <= 0.0f
leaving one holds@crossing.c@(apart.gap <= 0.0f || comes + toward <= 0.0f)@apart.gap <= 0.0f
speed of an obstacle left out@crossing.c@turns + m2MaxF(comes, 0.0f) + toward@turns + toward
nothing there after the last look@crossing.c@return m2MinF(t, goal);@return goal;
kinematic one must be free@crossing.c@world->bodies.types[body] == (uint8_t)m2_kinematicBody || FliesFree(world, body)@FliesFree(world, body)'
