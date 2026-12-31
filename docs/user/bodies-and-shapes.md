# Bodies and shapes

A body has a pose and a velocity; its shapes give it collision and mass. Bodies are static (never move), kinematic (move at the velocity they are given, pushed by nothing) or dynamic (moved by forces, contacts and joints). Positions are 64-bit (`m2Pos2`) and everything else is 32-bit, so a game three hundred kilometers from the origin keeps exact contacts, casts and rendering. Lengths in a body's own frame are bounded instead: every shape coordinate and radius, chain point and joint anchor lies within `M2_LOCAL_LIMIT` (100 km), and a larger one is refused with `m2_errorLimit`, because the solver's 32-bit products would overflow past it.

## Moving bodies

Impulses change the velocity at once (`m2Body_ApplyLinearImpulse`, `m2Body_ApplyLinearImpulseAtPoint`, `m2Body_ApplyAngularImpulse`). Forces (`m2Body_ApplyForce`, `m2Body_ApplyForceAtPoint`, `m2Body_ApplyTorque`) add up across calls, act during the next step and clear when it ends. A disabled body takes a force too, but the step does not move it and drops the force. Forces and impulses apply to dynamic bodies only, and velocities to kinematic and dynamic ones: a static body never moves, so a call that would move it changes nothing and counts one misuse, and a static body def with a velocity is refused.

Linear and angular damping decay velocity as v / (1 + h d) per substep. Gravity scales per body. `m2Body_SetMotionLocks` holds a body still along world x, world y or in rotation, whatever pushes it; the rotation lock also makes the inertia infinite.

`m2Body_SetTransform` teleports a body: it snaps, keeps its velocity, and wakes whatever it touched. A teleport is not a sweep, so nothing stops it from passing through a wall. To move a kinematic body smoothly, `m2Body_SetTargetTransform` sets the velocities that reach a pose in one step; a pose too far from the body to reach within `M2_SPEED_LIMIT` in that step returns `m2_errorLimit` and changes nothing. `m2Body_SetType` changes a body's type in place, ending the contacts that no longer apply.

The frame helpers (`m2Body_GetWorldPoint`, `m2Body_GetLocalPoint`, the vector and point-velocity variants) do the pose math in f64.

## Sleep

Bodies that come to rest sleep in islands: everything connected by contacts or joints sleeps and wakes together. A body rests below 0.05 m/s and 0.12 rad/s; `sleepThreshold` in its def, or `m2Body_SetSleepThreshold`, sets another resting speed, and the spin limit scales with it. A push applied before each step, such as a wind, keeps its body awake for good with `m2Body_ApplyForce`; `m2Body_ApplyForceKeepAsleep` gives an awake body the same push and lets it fall asleep, and does nothing to a sleeping one, so call `m2Body_SetAwake` when the push grows enough to move it. When every dynamic body sleeps and nothing kinematic moves, a step costs almost nothing and changes nothing. Everything that should wake a body does: impulses, forces, teleports, type, filter and mass changes, a gravity change, a destroyed neighbor, a broken joint, water, a conveyor that changes speed.

`m2Body_EnableSleep(world, body, false)` keeps one body awake for good, and `m2World_EnableSleep(world, false)` wakes everyone and keeps them awake.

## Stacks

Contacts are soft: a box sinks a little into the one it rests on, by about 0.6 mm for each box above it, whatever their size. So a column of loose boxes behaves like a column on springs. Up to a certain height it pushes itself back upright. Above that it would buckle under its own weight, and what holds it is that boxes which hardly move against each other keep their contact as it is. It then stands as long as nothing disturbs it. For boxes of one size at 9.81 m/s²:

| Side of a box | Pushes itself upright, up to | Stands for a minute undisturbed, up to about |
|---|---|---|
| 1 m | 14 boxes | 70 |
| 50 cm | 11 | 50 |
| 20 cm | 8 | 40 |
| 10 cm | 7 | 40 |
| 5 cm | 5 | 25 |

The first column follows a rule for other shapes: N boxes of width w and height h right themselves while N³ is below 3300 w² / h, in meters. Stronger gravity lowers it.

Still falling, with sleep off: 100 boxes of 1 m, 30 of 5 cm and 30 of 2 cm; ten of 10 cm on a floor that moves to and fro at 0.3 m/s; and ten of 1 m that each stand 8 % of their side further out than the one below. What helps past the limits:

- Fewer, taller boxes: 50 boxes of 1 by 2 m stand where 100 of 1 by 1 m fall.
- Boxes that cannot turn (`m2Body_SetMotionLocks` with `angularZ`): all three kinds of column above then stand.
- One body with a shape for each box, for a column that need not come apart.

More substeps than the default's 240 a second do not help, since the contacts stay as soft, and neither do weld joints between the boxes.

## Dominance

A body with a higher dominance (`m2Body_SetDominance`) cannot be pushed by a lower one: in a contact, the higher side acts as if it were static, and static bodies outrank everything. Enemies stop shoving the player, and the boss stands firm in an avalanche of crates. Dominance changes contacts only; joints stay symmetric.

## Dormant bodies and mass

`m2Body_Enable(world, body, false)` takes a body out of the simulation without destroying it: its contacts end, whatever rested on it wakes, queries stop seeing it, and its joints wait. `m2Body_Enable(world, body, true)` puts it back where it stood.

A dynamic body's mass comes from its shapes' densities. `m2Body_SetMassData` overrides it until a shape change, a fixed-rotation change or `m2Body_ApplyMassFromShapes` computes it from the shapes again. The override takes a mass from `M2_MIN_MASS` to `M2_MASS_LIMIT` (1e-9 to 1e12 kg), a center within `M2_LOCAL_LIMIT`, and `centralInertia`, the rotational inertia about that center, which is either 0, which makes a body that cannot turn, or from `M2_MIN_INERTIA` to `M2_INERTIA_LIMIT` (1e-12 to 1e24 kg m^2). The inertia is about the center, as most formulas give it (a disc's is m r^2 / 2), so a small one beside a far center is kept as given. Anything else is refused and counts one misuse, a mass of `FLT_MAX` and a central inertia of `FLT_MAX` among them. Mass summed from shapes is clamped into the same ranges, and `m2Body_GetMassData` reads back what the body kept ([Limits](limits.md)).

## Shapes and materials

Circles, capsules, rounded polygons (convex, up to 8 vertices) and segments attach to a body in its own frame. A polygon's edges are at least 0.01 m long, and across every edge it is more than 0.005 m thick, the solver's slop, so a box at least 0.01 m thick is valid at any length: a 30 m wall 0.1 m thick is one box, as in Box2D. A segment has no area, and neither does a chain's segment, so two of them never collide, as in Box2D: two lines have nothing inside to push each other out of. A body that must land on a segment or a chain carries a circle, a capsule or a polygon; a sensor still detects a segment. A shape's friction pairs by geometric mean and its restitution by maximum. Its rolling resistance, 0 by default, pairs by maximum: times the larger radius of the pair and the contact's normal impulse, it bounds a torque against the bodies' relative spin, so a ball or a capsule rolling on flat ground slows to a stop without the angular damping that would also slow it in the air. A circle, a capsule and a rounded polygon have a radius; a box or a segment resists only through a round partner. A shape's `materialId`, 0 by default, names the game's surface type (grass, rock, metal): the engine never reads it, and casts and contact events carry it, so `userData` stays free for the game's own link. `m2Shape_SetMaterialId` changes it; a chain takes one for every link, or a whole surface per link through `materials` (friction, restitution, rolling resistance, tangent speed and material id, each an `m2SurfaceMaterial` from `m2DefaultSurfaceMaterial`), so a terrain of grass and rock is one chain. `m2Shape_SetTangentSpeed` makes a conveyor: the surface slides along the contact, and friction drags riders toward that speed (positive drives a rider toward +x on an upward-facing floor; a pair adds both speeds).

A platform to jump through from below and stand on is a one-way shape: `oneWay` in its def, or `m2Shape_SetOneWay`, names the side it holds from, `{0, 1}` for its top. The direction is in the body's frame, so it turns with the body.

```c
m2ShapeDef plank = m2DefaultShapeDef();
plank.oneWay = (m2Vec2){0.0f, 1.0f};
```

- It holds what it would push within 45 degrees of that direction: contacts, bullets, fast bodies, water, the character mover, and the closest rays and casts all follow the same rule. Its other sides hold nothing. A steep ramp takes its own normal as the direction, not up.
- A contact begins only for what was no deeper inside than `oneWayMargin` (0.05 m) a step ago. So a platform that comes down over a body lets it through, and one that rises keeps what stands on it, at any speed.
- To let one character drop through, take the platform's bit out of that character's filter until it is below: put back halfway, a fast character counts as one that just landed. `m2Shape_SetOneWay` with `{0, -1}` drops everything that stands on it.
- The mover and water know no speed. Raise the margin to what a rising platform moves in one step, and leave the plane out for a character that moves up through it.
- A character's own fall counts the same way: from 4 m/s on, at 60 steps a second, it can step over the default margin and fall through. Sweep it down with `m2World_CastCapsuleClosest` before it moves, as the testbed's platformer does, or raise the margin to its fastest fall in one step.
- Each shape of a body is decided for itself. A character of two balls can hang by the upper one while the lower one is still under the platform; one capsule cannot.
- "A step ago" counts the length of the step that begins, so keep the step fixed: after one twice as long, something fast can fall through.
- A sensor cannot be one-way, and a chain already is.

Shapes can change at run time: materials, filters, density, and the geometry itself (`m2Shape_SetCircle` and its siblings, a change of type included). The mass recomputes and touching partners wake.

## Filters and sensors

Two shapes collide when each one's category bits intersect the other's mask bits. A nonzero group index shared by both overrides that: positive always collides, negative never does. Two bodies joined by a joint do not collide unless the joint's `enableConnectedCollision` is set; the filter joint does nothing else.

A sensor detects overlaps and never pushes back, and never affects sleep. Its overlaps arrive as sensor events, and `m2Shape_GetSensorOverlaps` lists who was inside where the last step left the bodies.

## Chains

A chain is terrain bodies cannot snag on: a run of one-sided segments whose seams are smoothed by ghost points. Wind it so the solid side is on the right walking from one point to the next: for a floor, list the points right to left. An open chain uses its first and last points as ghosts and needs at least four. `m2CreateChain` returns one id for the whole run: `m2DestroyChain` removes every segment at once, and `m2Chain_SetFriction` and `m2Chain_SetRestitution` retune them all. `m2Chain_GetFriction` and `m2Chain_GetRestitution` read the chain's own material, as its def or those setters last set it; retuning one link with `m2Shape_SetFriction` leaves it as it is. A shape pool that runs out partway leaves a shorter chain, which keeps its id, and the create returns `m2_errorCapacity`; `m2Chain_GetSegmentCount` tells how many segments it has. A chain is the way to build one-way platforms: a body from below passes through and lands on top, and casts and the character mover see the links only from their solid side. On a kinematic body the platform can move and turn, and keeps that rule, carrying what rests on it.

## Geometry from points

`m2ComputeHull` turns a loose point cloud into a convex polygon, welding near points and refusing degenerate input. It merges a point into an edge only within 0.01 m of it, so a finely traced curve that needs more than 8 vertices to stay that close is refused with `m2_errorLimit`. `m2DecomposeOutline` goes further: a simple counter-clockwise outline of up to `M2_MAX_OUTLINE_POINTS` (64) points, a sprite's silhouette, becomes convex pieces of at most 8 vertices that keep its area, but for slivers thinner than the 0.005 m slop, which no shape can be: a spike or strip of the outline that thin, or a cap of a densely traced curve that no piece of 8 vertices can take in. A longer outline is refused with `m2_errorLimit`. A clockwise outline, one that is not simple (it crosses itself, a vertex comes within 0.005 m of another edge, a vertex repeats, or an edge folds back), or one so thin that no piece passes validation is refused with `m2_errorInvalid`.

`m2Body_Shatter` breaks a dynamic body into one new body per piece. Each piece carries the parent's velocity at its own center of mass and the material of the parent's first shape, and the whole break is one journaled operation, so it replays and rolls back like anything else. When the pools cannot seat every piece, it returns `m2_errorCapacity` and nothing changes.

```c
m2Vec2 outline[6] = {{-2.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 1.0f},
                     {0.5f, 1.0f},  {0.5f, 2.0f}, {-2.0f, 2.0f}};
m2Polygon pieces[8];
int32_t pieceCount = 0;
bool whole =
    m2DecomposeOutline(outline, 6, pieces, 8, &pieceCount) == m2_success && pieceCount <= 8;
for (int32_t i = 0; whole && i < pieceCount; ++i)
{
    m2ShapeId piece = m2_nullShapeId;
    whole = m2CreatePolygonShape(world, wall, &shapeDef, &pieces[i], &piece) == m2_success;
}

// Later, when the wall breaks:
m2BodyId fragments[8];
int32_t fragmentCount = 0;
m2Result broke = m2Body_Shatter(world, wall, pieces, pieceCount, fragments, 8, &fragmentCount);
```

## Explosions

`m2World_Explode` is one blast: every dynamic shape within reach gets an outward impulse at its closest point, at full strength inside the radius and fading to zero across the falloff band, filtered by category. A shape with the blast inside it, its rounding included, is pushed in the direction from the blast to its body's center of mass; a blast inside it at the center of mass itself pushes nothing. It is one journal operation.
