# Performance

Maul2D follows Box2D v3's solver, so Box2D is the measure of its speed. The target: Maul2D is no slower than Box2D v3.1.1 at the same work, single-threaded and with workers. This page records how the two are compared, where they stand, and the issue that tracks each target not met. Timings are never a CI gate (`docs/internals/maul-conventions.md`), so the numbers here are updated by hand, and a change meant to move them gives before and after figures in its pull request.

## How it is measured

`test/differential/` holds the Box2D differential. Its `differential_speed` program steps both libraries through the same backend, so they get the same calls:

- **large_pyramid**: 100 rows of 0.5 m boxes, 5050 bodies, on a static floor.
- **scatter**: 2400 circles and boxes dropped into a 40 m bin, where they fall and pile up.
- **joint_grid**: a 60 by 60 net of 0.25 m balls joined by 7080 revolute joints, hung from its two top corners.
- **bullets**: 1000 bullets of 0.1 m at 100 m/s in seeded directions, gravity off, inside a closed 30 m square of 0.5 m static walls. That is 1.7 m a step, so only continuous collision keeps them in.

Each scene runs 300 steps at 60 Hz with 4 substeps, with sleep off so every step does the full work. Each run prints a check of the scene's state (a height, a count) for both libraries, so they can be seen to do the same work: the pyramid stands, every bullet stays in.

With workers, both libraries run on one persistent thread pool (`task_pool.c`), so the comparison measures the libraries and not two schedulers. Like enkiTS, which Box2D's samples use, an idle thread spins briefly before it sleeps, and the thread that waits on a task runs its ranges too. Box2D is built with AVX2, as Maul2D picks on the same machine.

```sh
cmake --preset linux-differential && cmake --build --preset linux-differential
out/linux-differential/differential_speed
cmake --preset linux-differential-clang && cmake --build --preset linux-differential-clang
test/differential/count_instructions.sh
```

`differential_speed` prints milliseconds per step, the fastest of three runs, for 1, 2, 4 and 8 workers. Run it on an idle machine: on a shared one, two runs can differ by 15%. `count_instructions.sh` counts the instructions each library retires inside its step (`m2World_Step`, `b2World_Step`), single-threaded, under callgrind. That measure is steady. It uses the Clang preset because valgrind 3.22 cannot decode an AVX2 `vmovq` that GCC 14 emits.

## Where it stands

Measured on a Ryzen 9 9950X under WSL2 against the pinned Box2D: times from the `linux-differential` preset (GCC 14), instructions from `linux-differential-clang` (Clang 20). A ratio is Maul2D's figure over Box2D's; above 1 is slower. The machine had other work during this run, so read the times as rough and the instructions as exact. The times are from before the integrator ran in lanes, which the instructions include.

| scene | Maul2D ms, 1 worker | Box2D ms | ratio | Maul2D ms, 4 workers | Box2D ms | ratio | instructions per step, Maul2D / Box2D | ratio |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| large_pyramid | 5.14 | 3.09 | 1.67 | 2.17 | 1.37 | 1.58 | 49.5 M / 37.1 M | 1.33 |
| scatter | 1.93 | 1.07 | 1.81 | 0.99 | 0.71 | 1.39 | 15.7 M / 10.6 M | 1.48 |
| joint_grid | 1.72 | 1.42 | 1.21 | 0.91 | 0.67 | 1.37 | 14.5 M / 19.8 M | 0.74 |
| bullets | 0.68 | 0.59 | 1.16 | 0.47 | 0.38 | 1.24 | 4.7 M / 3.5 M | 1.34 |

## Targets

Every target is a ratio of 1 or less: no slower than Box2D at the same work.

| target | large_pyramid | scatter | joint_grid | bullets |
| --- | --- | --- | --- | --- |
| time, 1 worker | not met, #390 | not met, #391 | not met, #392 | not met, #393 |
| instructions per step | not met, #390 | not met, #391 | met | not met, #393 |
| time, 4 workers | not met, #389 | not met, #389 | not met, #389 | not met, #389 |

## Where the time goes

The issues carry callgrind profiles. In short:

- **Workers (#389).** The solve runs as Box2D's does: one task for the whole solve, whose ranges take blocks of each stage the calling thread publishes, with joints and contacts colored together and preparation, integration and the impulse store split into blocks. The pair search's tree queries run on the hooks too when many shapes moved. What still runs on the calling thread is the proxy refit after the step (each proxy that left its fat box is refitted in place or reinserted into its tree, an order the tree's shape depends on), the merge of the pair list, the solve's planning (selecting and coloring the constraints), islands and sleep. With four workers, the refit is about a sixth of the joint grid's step and a twentieth of the scattered bodies', and the planning about a sixth of the pyramid's solve.
- **Contacts (#390).** The contact solve, preparation and the step's own glue cost 28% to 73% more than Box2D's counterparts. Polygon collision is on par.
- **Pairs (#391).** A proxy that leaves its fat box but stays near, inside the box of its leaf's ancestor four levels up, keeps its leaf and refits the boxes above it; one that jumps is reinserted. Box2D instead enlarges its proxies and rebuilds its trees in bulk, which would leave a tree out of AVL balance, and the snapshot check and the fixed query stack rely on that balance. With one worker, the refit and the pair search together cost about 0.24 ms of the scattered bodies' step against Box2D's 0.20, and 0.37 ms of the joint grid's against 0.34; the rest of the gap in those scenes is the narrowphase and the solve.
- **Joints (#392).** A color's revolute joints with no motor, limit or spring are solved eight at a time in SIMD lanes, as contacts are; Box2D solves its joints one at a time. The point pair keeps its f64 mass (`docs/internals/determinism.md`), in f64 lanes. Every other joint, and the overflow, passes through the generic scalar dispatch.
- **Bullets (#393).** Continuous collision costs four times Box2D's, and the contact solve costs far more than Box2D's for bodies that rarely touch.

Determinism comes first: no change for speed may break the rules in `docs/internals/determinism.md`, and each is measured against them.
