# Determinism

maul2d promises that the same world, given the same calls, reaches the same bits on every supported platform, compiler, SIMD backend and worker count. This page explains how the code keeps that promise and how the tests hold it.

## Arithmetic

- **IEEE operations only.** `cmake/CompilerFlags.cmake` turns off floating-point contraction (`-ffp-contract=off`) and refuses fast math, so the compiler never fuses or reorders an operation on one target and not another. Fused multiply-add appears only where the code spells it through `src/simd.h`, which maps it to `_mm256_fmadd_ps`, `vfmaq_f32` or `fmaf`; all three are correctly rounded, so they agree.
- **No platform math.** The sources call only the correctly rounded functions in `tools/libm-allowed.txt` (square roots, floors, ceilings, absolute values), and `tools/check_source.py` refuses any other. Angles go through the engine's own `m2MakeRot` and `m2Atan2`, polynomials written from the references in [references.md](references.md).
- **Pinned min, max and abs.** `m2MinF` and `m2MaxF` are exactly `a < b ? a : b` and `a > b ? a : b`, signed zeros and NaNs included, and `m2AbsF` clears the sign bit. Compilers fold the plain forms differently (MSVC treated +0 and -0 as equal), so `src/core.h` implements them with instructions whose semantics match on each target.
- **One float crossing per stage.** Positions are f64 and everything local is f32, except the joint point pair and the blocks built on it (`m2SolvePointPair`, `m2SolveSpringPair` and `m2SolveWeldBlock` in `src/joint_row.c`, and the point pair's lanes in `src/joint_kernel.c`), which build their 2x2 or 3x3 mass, invert it and form their impulse in f64 from f32 inputs and round the impulse back to f32: a long arm against a small inertia leaves the mass's smallest part below f32's rounding. Double arithmetic is IEEE and correctly rounded under the same flags, and on 32-bit x86 the build uses SSE2 (`-msse2 -mfpmath=sse`), never the x87 stack, so it gives the same bits everywhere. Each stage moves a body-local value to world space in one place (a body's pose added in double), so precision does not depend on distance from the origin and the rounding is the same everywhere.
- **Geometry predicates in f64.** The builders that take caller points decide orientation in f64: the turn in `m2ComputeHull`'s monotone chain (`Turn` in `src/geometry.c`), the polygon thickness test (`ConvexAndThickAcross`) and `m2DecomposeOutline`'s predicates (`DecompCross` in `src/decompose.c`). Their differences and products of float coordinates stay far above f64's smallest normal value, so a turn near zero keeps its sign. In f32, the subnormals the library keeps (below) make products that round alike, and three points that turn would read as collinear.
- **Renormalized rotations.** Every composition of rotations renormalizes at once, so drift is bounded and identical. A caller's rotation near unit length is taken at unit length where it comes in (`m2TakeRot`), and one that is off by a rounding alone keeps its bits.

## The host's floating-point setting

The same operations round differently when a thread runs with another rounding mode, and flush-to-zero or denormals-are-zero turns subnormal values into zero. A game engine, an audio library or a driver may leave its threads in such a setting. So every public call that computes enters the library's own setting, the family's `src/fpenv.c`: round to nearest, subnormals kept, every exception masked. It then gives the thread back the setting it found, sticky exception flags included on x86. The host's setting never changes a result, and the library never changes the host's.

- **Every entry.** A public function that computes is a wrapper: it enters, calls a worker marked `M2_NOINLINE`, and leaves. Compilers treat float arithmetic as free of side effects and may move it across a write to the control register, so the wrapper does no arithmetic of its own. Entries nest: only the outermost one switches the register. The functions that compute no float (defaults, ids, flags, stored values read back as they are) are listed by name in `tools/float-env-allowed.txt`. `tools/check_float_env.py` checks that every other public function has the wrapper's shape, and that each listed name is a public function without it.
- **Host code.** The task hooks, the debug draw callbacks and the allocator run in the host's own setting (`m2FloatHostEnter` and `m2FloatHostLeave` around each call). A range job enters the library's setting itself (`m2FloatEnvRun`), on whatever thread the host runs it in.
- **Tests.** `test_fpenv` drives the module's entries under every rounding mode, each with flush-to-zero and denormals-are-zero off and on. `test_golden` then plays a hostile host. It runs every scene again with flush-to-zero and denormals-are-zero on. It replays the walk's recorded tapes, serially and on three workers, under every rounding mode with and without them, and must reach `JOURNAL`. A replay is used for the rounding modes because the test's own arithmetic, which builds the scenes, rounds in the host's mode too, so only the recorded calls keep the same arguments. A replay runs its steps inside one entry, so each replayed world then steps 30 more times through the public `m2World_Step`, and must land where it lands on the default setting. Every run must also leave the host's setting as it was.

## Order

Every result that depends on an order has a canonical one:

- Pairs live in a list sorted by key (the two shape indices), rebuilt each step by a merge, and `m2World_Validate` checks the order. Where more pairs are found than the table holds, `pair_rank.c` chooses by what touched, the gap and the key, all of it state, so every search order and worker count keeps the same ones. Manifolds, events and contact data follow it.
- Islands union toward the lowest body index, and every pass over bodies, shapes, joints and particles walks slots in ascending order.
- Ties break to the lower index: the closest hit of a query, the deepest face of a manifold, the first ear of a decomposition.
- A query that keeps only some of its hits keeps the lowest shape slots (`m2TreeKeepLowest`): a particle's crossing candidates. A particle's body contacts test every shape in its box and keep the four touching shapes with the lowest slots, and a bullet advances against every shape in its sweep and takes the earliest impact, of two moving shapes at the same time the lower slot. A broadphase tree yields its leaves in an order that follows its history, which is not hashed, so what a capped query keeps must depend only on which leaves overlap.
- A slot freed by a destroy is reused in FIFO order under a new generation, so the same calls hand out the same ids. A slot at its last generation (`M2_LAST_GENERATION`, the largest 32-bit value) retires instead, in every pool, so no id is handed out twice.

## Threads

The task hooks never change results. Parallel work is split into ranges where each item writes only its own output slot (a pair's manifold, a body's velocity in an integration block, a constraint block of one graph color, a particle's staging cell), so any split and any worker order produce the same bytes. Joints and contacts share one coloring, joints first in slot order and then contacts in pair order, so no two constraints of one color touch the same dynamic body; the solve runs color after color, each color's joints and contacts together. The solver's stages run in one task for the whole solve, after Box2D v3: the calling thread publishes each stage, the task's ranges take its blocks, and the overflow runs on the calling thread between stages. Bullets sweep in a stage of their own: a bullet writes only its own pose and never stops another, so they sweep in any order. The pair search is the one range whose items share an output: when many shapes moved, the walk of the trees is split over the hooks, and its parts claim room in the candidate list as they fill it, so the candidates land in any order. Where all pairs fit the table, the list is sorted before anything reads it, which leaves the same keys in the same order, and where they do not all fit, the calling thread offers each of them to the table, which keeps the best by rank and key, in whatever order they come. The trees give a shape's pairs in an order that no hash tells of, so nothing that depends on it is read while they are offered (`m2StartShape`). Work whose order matters (the force passes of the fluid, which each read the velocities the previous one left; the merge of new pairs) stays serial. The concurrency test runs separate worlds on separate threads, and the golden scenes compare a four-worker run with the serial one.

## State

Everything that affects the future is world state, and every byte of it is in the snapshot: the pools, the warm-start impulses, the sleep timers, the particle lifetimes, the journal recorder excepted. A restore therefore continues exactly as the original would have. `m2World_Hash` folds, with `m2Hash64` and its frozen constants, every piece of that state the step reads: poses, velocities, forces, mass and sleep, every setting of bodies, shapes, joints, particles and volumes, the contacts, each shape's fat box and moved flag (pairs are found by querying them), and each id pool's free order and generations, each keyed by its slot (`snapshots-and-journal.md` has the rules). Two worlds with the same hash step on to the same bits. User data, which the step never reads, and the broadphase tree's shape, which decides only the order the tree yields its leaves in, stay out (so nothing may hang on that order: of several shapes that count alike the lowest decides, and [`test/test_trees.c`](../../test/test_trees.c) steps worlds with one hash and other trees side by side); diagnostics such as `m2World_GetProfile` are in neither the snapshot nor the hash.

## Golden scenes

A golden value pins a promised output, so it is part of the specification. There are few of them: each scene covers several subsystems at once, so a deliberate change of results regenerates a handful of values. The scenes are in [`test/test_golden.c`](../../test/test_golden.c), and their values are in [`test/hashes.txt`](../../test/hashes.txt).

Six scenes pin simulation results and the answers of queries. maul3d uses the same names for the scenes that correspond, so the two engines' golden lists line up.

| Name | What it runs | Extra check |
|---|---|---|
| `STACK` | A settling pyramid, a revolute chain, a sprung two-wheeler on wheel joints, a prismatic elevator that rides into its soft upper limit, and a welded beam, far from the origin. | A four-worker twin must match the serial run. |
| `CONTACTS` | Bullets against a thin wall, a one-way chain floor, a sensor zone, a filtered pair, a bouncy and a sliding body, a conveyor, a ball with rolling resistance, and bullets that meet moving bodies: a ball that crosses, a spinning bar, a light and a heavy one. | The contact and sensor event streams are hashed with the world state. |
| `FLUID` | Water in a basin, a tensile droplet, a spring-and-triad jelly, a buoyancy volume with a floating and a sinking crate, and wind. | A four-worker twin must match the serial run. |
| `QUERIES` | Every query of shapes and particles and the character mover, among shapes of every kind, near the origin and 1,000 km from it. The world never steps, so only a query's answers can move the line. | None. |
| `ROLLBACK` | The stack and the fluid in one world: snapshot, a divergent future, restore. | The hash sequence must repeat, and a re-snapshot must be byte-equal. |
| `JOURNAL` | The seeded API walk's ten canonical seeds, each recorded and replayed. | Each replay must match an unjournaled twin and a threaded twin. |

Two lines pin formats rather than results:

- `ROLLBACK_SNAPSHOT`: the bytes of the `ROLLBACK` scene's snapshot.
- `JOURNAL_TAPE`: the bytes of the walk's journal tape.

They sit on their own lines because the snapshot and the tape record public structs as bytes. A change to those structs, or to which calls a tape records, moves a format line while every result line stays the same.

The nine `BENCH_*` lines pin the benchmark scenes in [`bench/scenes.c`](../../bench/scenes.c), which the benchmark and the golden test share.

## Checking and regenerating

`test/CMakeLists.txt` turns each line `M2_<NAME>_HASH=<hex>` of `test/hashes.txt` into the definition `M2_GOLDEN_<NAME>`, so every CI cell checks the values compiled in, with no file to read at run time. Configuration fails on a malformed or repeated line. The test fails when a value is missing, because a missing value reads as zero, and when the file holds a line that no scene checks.

Each scene prints its line, so a deliberate change of results is one regeneration on any cell:

```sh
out/<preset>/test_golden | grep -E '^M2_[A-Z0-9_]+_HASH=' > test/hashes.txt
```

The pull request that regenerates values says which lines moved and why, and CI shows every cell agreeing on the new values.

## The walk

The seeded API walk (`test/walk.h`) drives random sessions through every public writer, with rollbacks, journal replays and threaded twins on every seed; each seed's world must stay valid and its replays must match. The walk suite runs a set of seeds on every cell, the golden `JOURNAL` scene pins ten of them, and the nightly simulation runs more seeds and a long soak.
