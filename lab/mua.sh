TT="bullets"
MUTS='all fly free@crossing.c@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex);@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex); return;
none flies free@crossing.c@    memset(flies, 1,@    memset(flies, 0,
sensor contacts count@crossing.c@ \u0026\u0026 world->shapes.shapeSensor[a] == 0 \u0026\u0026\n            world->shapes.shapeSensor[b] == 0@
joints not asked@crossing.c@ \u0026\u0026 !m2JointsHold(world, body)@
filter joint holds@joint_edges.c@if (world->joints.jointType[e >> 1] != (uint8_t)m2_filterJoint)@if (true)
locks not asked@crossing.c@LocksLetGo(world, \u0026c) \u0026\u0026 @
particles not asked@crossing.c@        flies[world->particles.particleBodyBody[i]] = 0;@        (void)flies;
a lock holds every axis@crossing.c@ || (way->moveY == 0.0 \u0026\u0026 way->turn == 0.0f)@
lighter ones met@crossing.c@LEAST_MASS * world->bodies.invMass[body] <=@0.0f * world->bodies.invMass[body] <=
held back way left out@crossing.c@way.moveX += (double)world->solver.heldBack[bullet].x;@
own wall not kept apart@ccd.c@        world->solver.heldBack[body].x += rest.x;@
held back way not cleared@crossing.c@    memset(world->solver.heldBack, 0, (size_t)world->bodies.maxBodyIndex * sizeof(m2Vec2));@'
