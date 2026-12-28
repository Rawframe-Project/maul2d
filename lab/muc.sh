TT="bullets"
MUTS='bullet does not turn along@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = false;
locked rotation turns@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = true;
walls not asked@crossing.c@!WallBlocks(world, c, \u0026w) \u0026\u0026 !MoverBlocks@!MoverBlocks
movers not asked@crossing.c@ \u0026\u0026 !MoverBlocks(world, c, \u0026w, movers)@
share upside down@crossing.c@return both > 0.0f ? bullet / both : 1.0f;@return both > 0.0f ? 1.0f - bullet / both : 1.0f;
dominance left out@crossing.c@    if (theirs > mine || !Waits(world, m->target))@    if (!Waits(world, m->target))
lower dominance left out@crossing.c@    if (theirs < mine)@    if (false)
target never waits@crossing.c@    else if (waits)@    else if (false)
targets place not read@crossing.c@settled \u0026\u0026 waits ?@false ?
near movers of the first list@crossing.c@BulletArea(world, movingCount, true, longest)@BulletArea(world, movingCount, true, 0.0)
cells one short@crossing.c@column <= cells.last; ++column)\n    {\n        entered@column < cells.last; ++column)\n    {\n        entered
rows upside down@crossing.c@(UINT32_MAX << low) \u0026 (UINT32_MAX >> (CELLS - 1 - high))@(UINT32_MAX << high) \u0026 (UINT32_MAX >> (CELLS - 1 - low))
held target shares@crossing.c@    if (theirs > mine || !Waits(world, m->target))@    if (theirs > mine || world->bodies.types[m->target] != (uint8_t)m2_dynamicBody)
place of the others not read@crossing.c@o.place = c->settled ? world->solver.impacts[other].t : 1.0f;@o.place = 1.0f;'
