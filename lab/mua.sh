TT="bullets"
MUTS='all fly free@crossing.c@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex);@    memset(flies, 1, (size_t)world->bodies.maxBodyIndex); return;
none flies free@crossing.c@    memset(flies, 1,@    memset(flies, 0,
sensor contacts count@crossing.c@ \u0026\u0026 world->shapes.shapeSensor[a] == 0 \u0026\u0026\n            world->shapes.shapeSensor[b] == 0@
joints not asked@crossing.c@ \u0026\u0026 !m2JointsHold(world, body)@
filter joint holds@joint_edges.c@if (world->joints.jointType[e >> 1] != (uint8_t)m2_filterJoint)@if (true)
locks not asked@crossing.c@(world->bodies.motionLocks[body] \u0026 (M2_LOCK_LINEAR_X | M2_LOCK_LINEAR_Y)) == 0@true
target need not be free@crossing.c@ ||\n            !FliesFree(world, world->shapes.shapeBody[shape]))@)
substeps leave all movers@crossing.c@return MeetsMovers(world, bullet) \u0026\u0026 FliesFree(world, other);@return true;
substeps leave none@crossing.c@return MeetsMovers(world, bullet) \u0026\u0026 FliesFree(world, other);@return false;
substeps leave a not free one@crossing.c@return MeetsMovers(world, bullet) \u0026\u0026 FliesFree(world, other);@return MeetsMovers(world, bullet);'
