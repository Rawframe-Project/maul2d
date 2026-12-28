TT="bullets ccd"
MUTS='x lock@carry.c@move.x = (locks \u0026 M2_LOCK_LINEAR_X) != 0 ? 0.0f : move.x;@
y lock@carry.c@move.y = (locks \u0026 M2_LOCK_LINEAR_Y) != 0 ? 0.0f : move.y;@
rotation lock@carry.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = true;
never turned@carry.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = false;
arm not turned@carry.c@m2Vec2 turned = m2RotateVec2(m2RotOfAngle(part * c->m.targetWay.turn), c->arm);@m2Vec2 turned = c->arm;
higher slot at a tie@crossing.c@t < 1.0f \u0026\u0026 shape < hit.shape@t < 1.0f \u0026\u0026 shape > hit.shape
order decides a tie@crossing.c@ || (t == hit.t \u0026\u0026 t < 1.0f \u0026\u0026 shape < hit.shape)@
bullet width alone@crossing.c@float thinner = m2MinF(world->shapes.sweepSizes[bulletShape].thinnest,\n                           world->shapes.sweepSizes[shape].thinnest);@float thinner = world->shapes.sweepSizes[bulletShape].thinnest;
contact holds@crossing.c@return ContactInto(world, m, bulletShape, shape, pair) > M2_TOI_TARGET ? 0.0f : 1.0f;@return 0.0f;
contact never holds@crossing.c@return ContactInto(world, m, bulletShape, shape, pair) > M2_TOI_TARGET ? 0.0f : 1.0f;@return 1.0f;
joints not asked@carry.c@ \u0026\u0026 !m2JointsForbidPair(world, bullet, other)@
turns left out@crossing.c@t = m2NextPlace(t, apart.gap, turns - dx@t = m2NextPlace(t, apart.gap, 0.0f - dx
list cut short@crossing.c@box.lowerBound.x - crossers.widest)@box.lowerBound.x)
ways not told@ccd.c@state->dp = (m2Vec2){minT * state->dp.x, minT * state->dp.y};@
substeps meet movers@ccd.c@(!m2BodyStands(world, other) \u0026\u0026 !m2JointsHold(world, body))@false
chain two-sided@carry.c@return g->type != m2_chainSegmentShape ||@return true ||
walls only by place@carry.c@turns + comes + CarriedToward(world, c, apart.normal)@comes + CarriedToward(world, c, apart.normal)
near test too tight@crossing.c@(double)(3.0f * reach + m2AbsF(move.x) + m2AbsF(move.y) + M2_SPECULATIVE_DISTANCE)@(double)reach
sort left out@crossing.c@SortCrossers(world->solver.crossers, crossers.count);@
heap stops short@crossing.c@last > 0; --last@last > 1; --last
corner not asked@carry.c@if (next.in - next.room > M2_CARRIED_DEPTH)@if (false)
only static stands@sweep.c@return world->bodies.asleep[body] != 0;@return false;'
