TT="bullets"
MUTS='bullet does not turn along@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = false;
locked rotation turns@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = true;
walls not asked@crossing.c@m2MinF(WallStop(world, \u0026c, \u0026w), MoverStop(world, \u0026c, \u0026w, movers))@MoverStop(world, \u0026c, \u0026w, movers)
movers not asked@crossing.c@m2MinF(WallStop(world, \u0026c, \u0026w), MoverStop(world, \u0026c, \u0026w, movers))@WallStop(world, \u0026c, \u0026w)
share upside down@crossing.c@return both > 0.0f ? bullet / both : 1.0f;@return both > 0.0f ? 1.0f - bullet / both : 1.0f;
dominance left out@crossing.c@ || theirs > mine)@)
lower dominance left out@crossing.c@    if (theirs < mine)@    if (false)
target never waits@crossing.c@            else if (world->bodies.types[target] == (uint8_t)m2_dynamicBody)@            else if (false)
targets place not read@crossing.c@settled \u0026\u0026 waits ?@false ?
near movers of the first list@crossing.c@BulletArea(world, movingCount, true, longest)@BulletArea(world, movingCount, true, 0.0)'
