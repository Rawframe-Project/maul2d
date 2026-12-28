TT="bullets"
MUTS='all fly free@crossing.c@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex);@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex); return;
none flies free@crossing.c@    memset(flies, 1,@    memset(flies, 0,
sensor contacts count@crossing.c@ \u0026\u0026 world->shapes.shapeSensor[a] == 0 \u0026\u0026\n            world->shapes.shapeSensor[b] == 0@
joints not asked@crossing.c@ \u0026\u0026 !m2JointsHold(world, body)@
filter joint holds@joint_edges.c@if (world->joints.jointType[e >> 1] != (uint8_t)m2_filterJoint)@if (true)
locks not asked@crossing.c@(world->bodies.motionLocks[body] \u0026 (M2_LOCK_LINEAR_X | M2_LOCK_LINEAR_Y)) == 0@true
held ones wait@crossing.c@return world->bodies.types[body] == (uint8_t)m2_dynamicBody \u0026\u0026 FliesFree(world, body);@return world->bodies.types[body] == (uint8_t)m2_dynamicBody;
held ones never met@crossing.c@world->bodies.types[body] != (uint8_t)m2_dynamicBody || FliesFree(world, body) ||\n           theirs > mine ||@FliesFree(world, body); return true ||
lighter held ones met@crossing.c@world->bodies.invMass[body] <= world->bodies.invMass[bullet]@true
held back way left out@crossing.c@way.moveX += (double)world->solver.heldBack[bullet].x;@
own wall not kept apart@ccd.c@        world->solver.heldBack[body].x += rest.x;@
held back way not cleared@crossing.c@    memset(world->solver.heldBack, 0, (size_t)world->bodies.maxBodyIndex * sizeof(m2Vec2));@'
