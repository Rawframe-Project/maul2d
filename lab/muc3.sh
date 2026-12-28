TT="bullets"
MUTS='target joints not asked@carry.c@!= (uint8_t)m2_dynamicBody || m2JointsHold(world, body);@!= (uint8_t)m2_dynamicBody;
filter joint holds@joint_edges.c@if (world->joints.jointType[e >> 1] != (uint8_t)m2_filterJoint)@if (true)
locks not asked on a support@carry.c@(locks \u0026 M2_LOCK_LINEAR_Y) != 0 ? 0.0f : c->into.y};\n        float square@c->into.y};\n        float square
mover not asked@carry.c@return m2MinF(WallStop(world, c, \u0026w), MoverStop(world, c, \u0026w, movers));@return WallStop(world, c, \u0026w);
near movers of the first list@crossing.c@BulletArea(world, movingCount, true, longest)@BulletArea(world, movingCount, true, 0.0)
support taken as still@carry.c@float gives = m2MaxF(p->separation, 0.0f) + Came(start, end, anchor, s.into);@float gives = m2MaxF(p->separation, 0.0f);
nothing moving is none met@crossing.c@if (longest < 0.0)@if (longest <= 0.0)
jointed heavier carries@carry.c@world->bodies.invMass[m->target] <= world->bodies.invMass[m->bullet] ? 1.0f : 0.0f@world->bodies.invMass[m->target] <= world->bodies.invMass[m->bullet] ? 0.0f : 1.0f
written at once@crossing.c@(void)m2PlaceBullet(world, i, true, movers, \u0026impacts[i].end);@{ (void)m2PlaceBullet(world, i, true, movers, \u0026impacts[i].end); world->bodies.transforms[i] = impacts[i].end; }
overlapping mover holds@carry.c@stop = meets > c->from ? m2MinF(stop, meets) : stop;@stop = m2MinF(stop, meets);
unsettled places read@carry.c@world->bodies.bullets[body] != 0 || c->settled ?@true ?
target is its own support@carry.c@other != c->m.bullet \u0026\u0026 other != c->m.target \u0026\u0026@other != c->m.bullet \u0026\u0026'
