TT="bullets"
MUTS='targets before bullets@crossing.c@                impacts[target].t = m2MinF(impacts[target].t, gets);@                impacts[target].t = m2MinF(impacts[target].t, gets); { m2BodySweep way = m2StepSweep(world, target); world->bodies.transforms[target] = m2SweepPose(\u0026way, gets); }
not over the same part@crossing.c@stop = meets > c->from ? m2MinF(stop, meets) : stop;@
not where it ends@crossing.c@stop = ends > c->from ? m2MinF(stop, ends) : stop;@
overlapping one holds@crossing.c@stop = meets > c->from ? m2MinF(stop, meets) : stop;@stop = m2MinF(stop, meets);
speed of an obstacle left out@crossing.c@turns + comes + CarriedToward@turns + CarriedToward
not sorted@crossing.c@    SortCrossers(world->solver.crossers, crossers.count);@
boxes without the turn@crossing.c@double bulge = (double)(m2AbsF(way.turn) * reach + M2_SPECULATIVE_DISTANCE);@double bulge = 0.0;
way after a fast sweep@ccd.c@state->dp = (m2Vec2){minT * state->dp.x, minT * state->dp.y};@
arm left out@crossing.c@(turned.x - c->arm.x)@0.0f'
