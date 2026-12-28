TT="bullets"
MUTS='deep ones hold@crossing.c@> -width \u0026\u0026@> -1.0e9f \u0026\u0026
touching ones never hold@crossing.c@> -width \u0026\u0026@> 1.0e9f \u0026\u0026
a chain never holds@crossing.c@thinner > 0.0f ? thinner : world->shapes.sweepSizes[bulletShape].thinnest;@thinner;
lower slot in every tie@crossing.c@return goesOn == otherGoesOn ? shape < other : otherGoesOn;@return shape < other;
push goes into the target@carry.c@c->from + rest * PushTowardTarget(world, c, pusher, whole)@1.0f
moving floor gives way@carry.c@if (rest < 0.0f \u0026\u0026 m2GoesOn(world, c->m.target) \u0026\u0026@if (false \u0026\u0026
own way when they touch@carry.c@if (goesOn \u0026\u0026 c.from > 0.0f)@if (goesOn)
kinematic ground not swept@ccd.c@        minT = SweepTree(world, s, sweep, (int32_t)m2_kinematicBody, minT);@
sleeping ground not swept@ccd.c@        minT = SweepTree(world, s, sweep, (int32_t)m2_dynamicBody, minT);@
moving ground swept too@ccd.c@if (!m2BodyStands(world, other) || world->bodies.bullets[other] != 0 ||@if (
only static ground marks@ccd.c@manifold->pointCount == 0 || !m2BodyStands(world, other))@manifold->pointCount == 0 || world->bodies.types[other] != (uint8_t)m2_staticBody)
chain lets a pressed one in@ccd.c@(held || ChainSide(world, target, end) < -M2_TOI_TARGET)@ChainSide(world, target, end) < -M2_TOI_TARGET'
