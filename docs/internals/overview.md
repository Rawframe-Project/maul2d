# Overview

Maul2D simulates rigid bodies, joints and particle fluids in a world that snapshots, restores and replays to the bit on every platform it supports. It follows the family rules in [maul-conventions.md](maul-conventions.md); this page states what the library's domain adds and how the parts fit.

## Library profile

- **Determinism:** bit-exact on every platform, compiler, SIMD backend and worker count. It covers the simulation state, snapshots, journal tapes, `m2World_Hash`, the event streams, the counters and every reader. Only `m2World_GetProfile`'s wall-clock times are exempt. [determinism.md](determinism.md) explains how it holds.
- **Threads:** the library starts none. The step hands its parallel work to the host's task system through the world def's `enqueueTask` and `finishTask`; without them the work runs on the caller's thread. The solve is one task whose ranges busy-wait for each stage the calling thread publishes (`parallel.c`); a range the host runs on the calling thread itself, inside either hook, returns after a short wait, so no host can deadlock it.
- **Owner objects:** the world, `m2World*`, created by `m2CreateWorld` from a root def that carries `M2_ABI_VERSION`. Bodies, shapes, chains, joints, particles and water volumes are objects of a world, named by typed ids.
- **Memory:** a world allocates every byte it keeps at creation, from the allocator in its def; its pools have fixed capacities and never grow, and step scratch lives in them, as does what a restore works with: its marks (one byte per slot of the largest pool) and which row of the snapshot holds a slot (four bytes per slot of each id pool). Afterwards only `m2World_ReplayJournal` allocates (its backup and the scratch of chain and shatter records) and frees before it returns. The functions without a world (`m2MakePolygon`, `m2ComputeHull`, `m2DecomposeOutline`, the mover math) never allocate.
- **Data formats:** two state formats, the snapshot and the journal tape, and no asset format. A snapshot or tape is read within the minor version that wrote it, by its `M2_ABI_VERSION`, and a release of another minor version refuses it with `m2_errorVersion`. A release that changes results is always a minor release ([release.md](../operations/release.md)), so a state that reads replays onto the same bits. A host keeps its own game state, not snapshots or tapes, across an upgrade. [snapshots-and-journal.md](snapshots-and-journal.md) has the layout.
- **Platform dependencies:** none beyond the C standard library; the `<math.h>` functions it may call are the correctly rounded ones in `tools/libm-allowed.txt`. The testbed, which is not part of the library, uses raylib.

## The public API

The API is the nine headers in `include/maul2d/`: `base.h`, `core_math.h`, `body.h`, `shape.h`, `joint.h`, `events.h`, `particle.h`, `world.h`, and `maul2d.h`, which includes the other eight. Nothing else is: not `src/`, and not `test/helpers.h`, the samples, the testbed or the bench, which use the API as any program does. All nine keep the family's promise ([maul-conventions.md](maul-conventions.md)): a program that builds against 1.y builds against any later 1.z and means the same. Every def starts from its `m2DefaultXDef`, so a field a minor release adds to a def takes a default that keeps what the program asked for before.

The structs the library fills for the program to read follow one more rule:

- **Which.** The diagnostics (`m2Profile`, `m2Counters`, `m2MemoryUsage`, `m2WorldHashParts`), the event streams (`m2ContactEvents`, `m2SensorEvents`, `m2JointEvents`) and the events they hold, `m2ContactData`, and the query and mover results (`m2CastHit`, `m2MoverPlane`, `m2MoverMove`).
- **Layout.** Each keeps its layout within a minor version. A minor release may add a field at the end of one, and no 1.x release moves, removes or renames a field. A program reads them by field name, never by a size or an offset of its own. A program built against another minor version's headers is refused at `m2CreateWorld` by `M2_ABI_VERSION`.
- **Values.** A field keeps its meaning across 1.x. The value it holds for a given world may change in a minor release, as any result may (an event's approach speed, a counter, a hash part), and the changelog names the change. A patch release changes none ([release.md](../operations/release.md)). `m2Profile`'s times are wall-clock and differ from run to run.

`m2DebugDraw` goes the other way: the program fills it and the world reads it. A minor release may add a callback or a switch at its end. A program starts from a zeroed one (`m2DebugDraw draw = {0};`), so a field it does not know stays off, as a null callback skips its primitive.

## API names

Every public name follows these rules, so a new one is decided by them rather than by its neighbors.

- **Objects.** An object is made by `m2CreateX(world, def, idOut)` from a def that `m2DefaultXDef` initializes, returns `m2Result`, and goes with `m2DestroyX(world, id)`. A create that makes several (`m2CreateParticlesInPolygon`) reports its count through an out argument.
- **Values.** A value an object keeps is read by `<Obj>_GetX` and changed by `<Obj>_SetX`.
- **Switches.** A def's bool fields come in two kinds. `isX` names a kind fixed at creation (`isSensor`, `isLoop`), which gets only `<Obj>_IsX(obj)`. `enableX` names a part switched on and off (`enableSleep`, `enableBullet`, `enableSpring`, `enableMotor`, `enableLimit`, `enableConnectedCollision`), which gets `<Obj>_EnableX(obj, bool)` and `<Obj>_IsXEnabled(obj)`. A body switched on and off as a whole has the def field `enable` and the pair `m2Body_Enable(obj, bool)` and `m2Body_IsEnabled(obj)`.
- **Joints.** A feature several joint kinds share is `m2Joint_X`, and its doc names the kinds; another kind counts one misuse. A feature one kind has uses that kind's prefix (`m2DistanceJoint_SetLength`).
- **Stiffness.** A spring is `enableSpring` with `springHertz` and `springDampingRatio`, or only the two values where the joint is a spring by nature (motor, mouse); a joint with a linear and an angular spring prefixes both (`linearSpringHertz`). The softness of the rows that hold a joint together is `constraintHertz` and `constraintDampingRatio`.
- **Bounds.** Every fixed bound a call refuses is a constant in a public header: `M2_MAX_*` for a count (`M2_MAX_POLYGON_VERTICES`), `M2_*_LIMIT` for a magnitude (`M2_SPEED_LIMIT`) and `M2_MIN_*` for a floor (`M2_MIN_MASS`), named as maul3d names the same bound. A value past one is `m2_errorLimit`; a NaN, or a value outside a range its parameter's documentation gives with no constant, is `m2_errorInvalid`, and invalid wins when one call finds both (`m2BothChecks` in `src/core.h`).

## Ids and misuse

A correct program never uses an id after destroying its object, so a stale id is misuse: it counts one in `m2Counters.misuseCount`, a getter returns the value its header gives for one (zero, or the identity for a rotation), a setter changes nothing, and a call with a status returns `m2_errorStale`. Joints break on their own, but every break is reported in the joint event stream, so a program that reads its events never holds a broken joint's id unknowingly; joints follow the same rule.

Particles are the exception. A particle with a lifetime dies at the end of a step with no event, so a correct program can hold the id of a particle that is gone. A stale particle id counts nothing in any call: getters return zero, setters change nothing, and `m2DestroyParticle` returns `m2_errorStale`. `m2Particle_IsValid` tells the program.

Untrusted bytes are not misuse either. A snapshot or tape that fails its checks, and a value a tape operation refuses while it replays, return `m2_errorFormat`, or `m2_errorVersion` for bytes another minor version (ABI version) or build wrote, and count nothing; the world marks itself as replaying, and `m2Refuse` skips the count for refusals on the replay's own path. Host code the replay runs (a task hook, the allocator) is the program's, and what it gets wrong counts.

A refusal counts one misuse only for an argument a correct program never passes: a null pointer, a value past a published bound, a call on the wrong kind of object. A refusal a correct program can meet because of the world's state counts nothing, whatever its status: a full pool (`m2_errorCapacity`), a mouse joint's target past `M2_LOCAL_LIMIT` from where its body is, and a target pose too far from where its body is to reach within `M2_SPEED_LIMIT` (both `m2_errorLimit`). A bound an argument passes on its own still counts, the world's fixed settings included: a polygon too wide for the fill lattice at the world's particle radius is the program's own choice of both.

## Host code

The world calls host code in three places: the task hooks during a step, the debug draw callbacks during `m2World_Draw`, and the allocator. While it runs, an atomic count on the world is raised, and every writer checks it first: every writer counts one misuse and changes nothing, and a writer with a status also returns `m2_errorBusy`. Readers stay open, so a draw callback can ask the world about what it draws. `m2DestroyWorld` empties the world before its first free and frees the pools from a copy, so a free hook that reads the world back finds every id stale and every list empty, never a freed pool; `m2DestroyWorld` is a writer like the rest, so host code cannot destroy the world it runs in. The count is atomic because several readers may draw on separate threads at once.

## A step

`m2World_Step` checks its arguments and returns a status when it refuses, records the step when a journal is running, and runs the step with the host-code count raised:

1. **Collide.** Moved shapes update their broadphase trees, the trees are walked against each other for the pairs of those shapes, entering only branches with a moved one, the pair list is rebuilt in key order, and every pair's manifold is computed again from the current positions, but for three: two polygons that hardly moved against each other keep their contact ([Kept contacts](#kept-contacts)), any other pair whose shapes' tight boxes lie too far apart for a contact gets none, and a frozen pair, whose ends are static or long asleep, is left alone ([Sleepers](#sleepers)). Begin and end events are emitted from the difference. A shape counts as moved once its fat box no longer holds it and the reach of a contact around it, so no contact comes without its pair, however wide the fat boxes are. That holds for contacts only: the sweeps of bullets and particles inside a step ask the trees as the step found them, and can miss a shape that has left its box since. A bullet finds what it has a contact with all the same, since it looks where the two met. A bullet that flies free then meets the bodies that moved once more, by a list of those that came near it in the step. Where more pairs are found than the table holds, those that touch stay, then the nearest. A dropped pair rests: `contacts.rests` holds for each of its shapes how far it may go before the two can touch, and the solver takes off what it went. When nothing is left, or where the two may touch already, the next step looks for the pair again, though neither shape counts as moved and the pairs it has stay. Where there are very many, as with thousands of bodies made in one place, a step looks for some of them by turns. A pair found so that begins to touch wakes its bodies.
2. **Fluids and fields.** Particles solve once per step against frozen pairs and age; water volumes and wind add their forces to the same accumulators gravity uses.
3. **Islands.** Bodies joined by touching contacts and joints are unioned into islands; an island with an awake member or a moving kinematic neighbor wakes whole.
4. **Solve.** Contacts are planned into graph-colored blocks and solved with the joints in substeps: forces in, warm start, a biased pass that pushes overlap and joint error out, integration, continuous collision for bullets, then an unbiased relax pass. Restitution, the stored impulses for the next step's warm start, a sweep of the other fast dynamic bodies against static shapes, the meeting of free bullets with bodies that moved, and the break check run once per step after the substeps.
5. **Sleep.** Each island accounts its members' rest time; one that has rested long enough sleeps whole.

When every dynamic body sleeps and nothing kinematic moves, the world hibernates: the step only counts itself and drops the forces a disabled body was given.

### Sleepers

While some bodies sleep and others move, a step passes by the sleepers. It makes two lists, both in ascending order, so a pass that walks one does what a walk over everything would:

- **The busy pairs** (`contacts.busyPairs`) are all pairs but the frozen ones, whose ends are static or have slept for two step ends, and whose shapes did not move. A frozen contact stays where it is: contacts change their places only from the first new or lost pair on. The contacts, the events, the islands and the choice of what to solve walk the busy pairs.
- **The moving bodies** (`solver.movingBodies`) are those the integrator moves. The sweeps, the marking of the boxes that were left and the sleep timers walk them. A sleeper's solver state is not written; debug builds fill it with what is no number.

The islands of sleepers are built only in a step that may wake one: when a contact or joint links it to somebody awake, a kinematic body moves against it, or a joint of it has a break limit. When somebody woke, the pairs of those bodies join the busy ones.

Both lists come from the state in every step. Only the first frozen step of a contact looks back at the last list, to mark its points as persisted; a restore, or a call that takes pairs away, makes that list unknown, and the next step looks at every pair once.

## How the parts fit

`tools/modules.txt` declares which module may include which, and `tools/check_modules.py` keeps the graph one-way.

- **World and state:** `world.c` (creation, the step, settings), `world_state.c` (the pools and the state table, which also drives the hash), `world_hash.c` (the id pools' share of the hash), `world_internal.c` (refusals, host code, the bracketed allocator), `allocator.c` (the one file that reaches `malloc`), `sort.c` (sorts in place, since the C library's may allocate).
- **Objects:** `body*.c`, `shape.c`, `chain.c`, `joint*.c` (one file per joint type), `particle*.c`, `buoyancy.c`, `destruction.c` (shatter and explosions), `object_ids.c`.
- **Collision:** `dynamic_tree.c`, `pair_search.c` (the pairs of the shapes that moved) and `broadphase.c` (the pair list), `pair_rank.c` (which pairs stay when the table is full), `contact.c` (pairs and events), `kept_contact.c` (which contacts go on over steps) and `kept_lanes.c` (those that surely do, eight at once), `one_way.c` (what a one-way shape holds, for contacts, sweeps, water, casts and the mover alike), `manifold.c`, `distance.c`, `geometry.c` (shape math, hulls, mass), `decompose.c` (an outline into convex pieces), `ccd.c` (bullets in the substeps), `fast_sweep.c` (the other fast bodies, once a step), `crossing.c` (free bullets and the bodies that cross their way), `sweep.c` (what both ask).
- **Solver:** `solver.c` (the substep order), `integrate.c` (forces, damping and motion; a body with no locked axis goes through SIMD lanes with the scalar functions' bits; change them together), `contact_solver.c`, `contact_prepare.c` and `contact_kernel.c` (the SIMD lanes), `graph_color.c`, `joint_solver.c`, `joint_row.c`, `joint_kernel.c` (revolute and distance joints in SIMD lanes, bit for bit what `joint_revolute.c`, `joint_distance.c` and `joint_row.c` give; change them together), `island.c`, `parallel.c` (the task hooks).
- **Queries:** `query*.c`, `ray_cast.c`, `mover.c`, `mover_seam.c` (the joints of tiles are no corners).
- **Recording:** `snapshot.c`, `snapshot_check.c`, `snapshot_joints.c` and `snapshot_pairs.c` (how an incoming snapshot's arrays fit together), `journal.c`, `journal_replay.c`. See [snapshots-and-journal.md](snapshots-and-journal.md).
- **Family files:** `cpu.c` and `cpu.h`, `hash.c`, `simd.h`, synced from the organization's `.github` repository and never edited here.

## Kept contacts

A contact is soft, and its points follow the boxes' lean when it is made anew at every step. The weight above then presses further out on the side a column leans to, and past a certain height the contacts are too soft to push it back: the column buckles, as Euler's sum foretells to within a box. So a contact goes on over steps as it does over substeps, with its normal and its arms as they were in the world at its last full test, and only its separations follow the bodies (`src/kept_contact.c`).

| The contact | is made anew when | Without the rule |
|---|---|---|
| Whole | a corner of the smaller shape can have moved 5 mm against the other shape | A box that slides over an edge never tips |
| Whole | a point has left the speculative margin | Touches end some steps late |
| Its normal and separations, at every step | a body has turned by 1° since | A small box clings to a tilting platform far past its friction |
| Its arms too | past that, their ends have turned by 5 mm, or a body by 10° | A large box creeps on a tilting platform |

Only polygons with two points further than 5 mm apart keep a contact: a small box pushed over a floor of separate boxes would stop for good on the side of the next one, which it touches by the little it has sunk in. A sensor's pair keeps none, since nothing solves it. Nor does a pair with a sleeping body, so a frozen manifold is still the one its shapes give, and a new geometry drops what is kept. `test_columns` has a scene for each rule. The bound of 5 mm is a balance: at 50 mm, Box2D's, wheels made of polygons lose a tenth of their way, and at 2 mm the smallest columns lean.

A contact that went on whole has the normal, the arms and the masses it had, so its rows are the same but for the gaps. When every contact of a solver block went on whole, in the same lanes and at the same substep length, the solver therefore keeps the block's rows from the last step and only brings its gaps and impulses up to this one (`m2RefreshContactLanes`), which gives the bits that preparing it anew would. A call that changes a mass, a type, a dominance or a material marks the body (`m2MarkContactsChanged`), and its contacts are prepared anew. The rows are not state: no snapshot holds them, and a restore drops them. An assertion compares every kept block with one prepared anew.

What is kept is state: both bodies' rotations and the two separations at the full test, 24 bytes a pair beside its manifold. The two anchors of a point were one place in the world then, so how far they lie apart is how far the bodies have moved.

## Assertions

`M2_ASSERT` (`src/core.h`) checks internal invariants only: it traps in builds without `NDEBUG` and compiles out of Release. Caller input is validated and refused with a status in every build. `m2World_Validate` walks the invariants a world can state about itself and returns false at the first broken one; the validate build asserts it after every step.

## Where the code comes from

Parts of these files follow other projects' code, rewritten in our own form. Each file opens with both copyright lines, its source, and what is theirs and what is ours.

| Source and license | Files in `src/` |
|---|---|
| Box2D v3, MIT (`LICENSES/MIT-box2d.txt`) | `solver_base.h`, `solver.c`, `contact_solver.c`, `contact_kernel.c` and `contact_prepare.c` (soft rows and the order of a substep), `kept_contact.c` and `kept_lanes.c` (contact recycling), `integrate.c` (the step of a velocity and its caps), `parallel.c` (sharing a stage's blocks), `manifold.c` (clipping), `ray_cast.c` (circles and sharp polygons), `joint_row.h`, `joint_row.c`, `joint_solver.c`, `joint_kernel.c`, `joint_revolute.c`, `joint_prismatic.c`, `joint_wheel.c`, `joint_weld.c`, `joint_distance.c`, `joint_motor.c`, `joint_mouse.c` (a joint's rows and limits) |
| Box2D 2.4, MIT (the same text) | `joint_pulley.c` (the rope row) |
| LiquidFun, zlib license (`LICENSES/Zlib-liquidfun.txt`) | `particle_solver.c` (elastic triads, spring nets, powder), `world.c` (the strengths particles start with) |
| Chipmunk2D, MIT (`LICENSES/MIT-chipmunk2d.txt`) | `joint_ratchet.c` (the choice of a tooth) |

A header that only declares what these files share is not listed. The rest is this library's own code, some of it written from the published methods in [references.md](references.md). The differential harness fetches Box2D when it is built; nothing of it is linked into the library or shipped with it.

Whoever passes the library on, as source or inside a program, passes on `LICENSE` and the three texts with it. `cmake --install` puts all four in `share/licenses/maul2d/`, and the package test checks that they are there. A change that takes code from outside adds the notice and the text in the same pull request.
