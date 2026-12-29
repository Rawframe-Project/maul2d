TT="bullets"
MUTS='locks not asked@crossing.c@LocksLetGo(world, \u0026c) \u0026\u0026 @
a lock holds every axis@crossing.c@ || (way->moveY == 0.0 \u0026\u0026 way->turn == 0.0f)@
lighter ones met@crossing.c@LEAST_MASS * world->bodies.invMass[body] <=@0.0f * world->bodies.invMass[body] <=
held back way left out@crossing.c@way.moveX += (double)world->solver.heldBack[bullet].x;@
own wall not kept apart@ccd.c@        world->solver.heldBack[body].x += rest.x;@
held back way not cleared@crossing.c@            world->solver.heldBack[meeting.bullet] = (m2Vec2){0.0f, 0.0f};@
all fly free@crossing.c@if (!m2IsColored(world, meeting.bullet))@if (true)
particles not asked@crossing.c@|= M2_TOUCHED_MARK;@|= 0u;
overflow not marked@graph_color.c@: M2_TOUCHED_MARK;@: 0u;
last held body not written@graph_color.c@    masks[held] = heldMask;\n    int32_t cursors@    int32_t cursors
filter joint colored@joint_solver.c@s_kinds[world->joints.jointType[j]]->prepare == NULL@false
not held in front@ccd.c@return HeldInFront(world, m, shape) ? minT : @return 
not asked whether it comes@ccd.c@    if (!ComesTo(world, m, shape))@    if (false)
turn of the other left out@ccd.c@m2RotOfAngle(h * moved->w)@m2RotOfAngle(0.0f)
riders in the way@crossing.c@m2BodiesTouch(world, other, c->m.target)@false
resting bullets not in the way@crossing.c@(held \u0026\u0026 !Flies(world, body))@false
overlapped ones in the way@crossing.c@return !both || t > c->from;@return true;'
