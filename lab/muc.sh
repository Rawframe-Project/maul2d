TT="bullets"
MUTS='bullet does not turn along@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = false;
locked rotation turns@crossing.c@c.turns = world->bodies.fixedRotations[bullet] == 0;@c.turns = true;
walls not asked@crossing.c@!WallBlocks(world, c, \u0026w) \u0026\u0026 !MoverBlocks@!MoverBlocks
movers not asked@crossing.c@ \u0026\u0026 !MoverBlocks(world, c, \u0026w, movers)@
line of masses at one@crossing.c@#define LEAST_MASS 0.75f@#define LEAST_MASS 1.0f
dominance left out@crossing.c@return theirs > mine || (theirs == mine \u0026\u0026 @return (theirs <= mine \u0026\u0026 
lower dominance left out@crossing.c@(theirs == mine \u0026\u0026 @(theirs <= mine \u0026\u0026 
a ball takes it round@crossing.c@return g->type == m2_circleShape@return false \u0026\u0026 g->type == m2_circleShape
near movers of the first list@crossing.c@BulletArea(world, movingCount, true, longest)@BulletArea(world, movingCount, true, 0.0)
cells one short@crossing.c@column <= cells.last; ++column)\n    {\n        entered@column < cells.last; ++column)\n    {\n        entered
rows upside down@crossing.c@(UINT32_MAX << low) \u0026 (UINT32_MAX >> (CELLS - 1 - high))@(UINT32_MAX << high) \u0026 (UINT32_MAX >> (CELLS - 1 - low))
no way is too long@crossing.c@ \u0026\u0026 speed <= LONGEST_WAY@'
