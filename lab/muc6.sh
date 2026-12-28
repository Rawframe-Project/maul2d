TT="bullets"
MUTS='jointed bullet meets here too@crossing.c@ \u0026\u0026 !m2JointsHold(world, body)@
jointed bullet not swept at movers@ccd.c@(!m2BodyStands(world, other) \u0026\u0026 !m2JointsHold(world, body))@!m2BodyStands(world, other)
not over the same part@carry.c@stop = meets > c->from ? m2MinF(stop, meets) : stop;@
not where it ends@carry.c@stop = ends > c->from ? m2MinF(stop, ends) : stop;@
obstacle does not count its speed@carry.c@turns + comes + CarriedToward@turns + CarriedToward
locks not asked on the way out@carry.c@        m2Vec2 out = {(locks \u0026 M2_LOCK_LINEAR_X) != 0 ? 0.0f : c->into.x,\n                      (locks \u0026 M2_LOCK_LINEAR_Y) != 0 ? 0.0f : c->into.y};@        m2Vec2 out = c->into;'
