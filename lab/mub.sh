TT="bullets"
MUTS='tie to the higher slot@crossing.c@t < 1.0f \u0026\u0026 shape < hit.shape@t < 1.0f \u0026\u0026 shape > hit.shape
tie to the first@crossing.c@ || (t == hit.t \u0026\u0026 t < 1.0f \u0026\u0026 shape < hit.shape)@
slow pairs swept@crossing.c@speed < 0.5f * thinner || speed == 0.0f@speed == 0.0f
chain from both sides@crossing.c@return g->type != m2_chainSegmentShape ||@return true ||
filters not asked@crossing.c@m2SidesMayPair(\u0026mine, \u0026theirs) \u0026\u0026 @
filter joint not asked@crossing.c@ \u0026\u0026 !m2JointsForbidPair(world, bullet, other)@
sensors stop@crossing.c@        world->shapes.shapeSensor[shape] != 0 || world->shapes.shapeSensor[bulletShape] != 0)@        false)
turn of the target left out@crossing.c@m2AbsF(m->targetWay.turn) * m2CoreReach(ga, m->targetWay.localCenter) +@0.0f +
turn of the bullet left out@crossing.c@m2AbsF(m->bulletWay.turn) * m2CoreReach(gb, m->bulletWay.localCenter);@0.0f;'
