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

Measured on a Ryzen 9 9950X under WSL2 against the pinned Box2D, both built with Clang 20 at `-O3` with AVX2: times on a quiet machine, the best of eight runs in turn, instructions from the processor's own counter, one thread, start-up taken out. Maul2D is 1.11.1. A ratio is Maul2D's figure over Box2D's; above 1 is slower.

| scene | Maul2D ms, 1 worker | Box2D ms | ratio | Maul2D ms, 4 workers | Box2D ms | ratio | instructions per step, Maul2D / Box2D | ratio |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| large_pyramid | 1.82 | 2.31 | 0.79 | 0.73 | 0.84 | 0.87 | 33.5 M / 36.9 M | 0.91 |
| scatter | 0.87 | 0.77 | 1.13 | 0.43 | 0.40 | 1.06 | 13.3 M / 10.5 M | 1.27 |
| joint_grid | 0.90 | 1.04 | 0.86 | 0.43 | 0.45 | 0.97 | 13.0 M / 19.6 M | 0.66 |
| bullets | 0.36 | 0.40 | 0.91 | 0.22 | 0.24 | 0.94 | 4.0 M / 3.4 M | 1.18 |

With four workers the times spread more from one session to the next: Box2D's own best for the pyramid was 0.75 ms in another session, and for the joint grid 0.41. So the joint grid counts as level and not as met.

The pinned Box2D makes every contact anew at each step, while Maul2D keeps one that hardly moves ([overview.md](overview.md)), so a scene at rest compares less work with more.

## Targets

Every target is a ratio of 1 or less: no slower than Box2D at the same work.

| target | large_pyramid | scatter | joint_grid | bullets |
| --- | --- | --- | --- | --- |
| time, 1 worker | met | not met, #391 | met | met |
| instructions per step | met | not met, #391 | met | not met, #393 |
| time, 4 workers | met | not met, #389 | level, #389 | met |

## Where the time goes

The issues carry callgrind profiles. In short:

- **Workers (#389).** The solve runs as Box2D's does: one task for the whole solve, whose ranges take blocks of each stage the calling thread publishes, with joints and contacts colored together and their selection, preparation, integration and the impulse store split into blocks. The pair search's tree queries run on the hooks too when many shapes moved. The solve's last stage also finds the bodies that left their fat boxes. What still runs on the calling thread is the refit of those (each proxy is refitted in place or reinserted into its tree, an order the tree's shape depends on), the merge of the pair list, the coloring of the constraints in slot and pair order, and islands and sleep, which cost next to nothing while sleep is off. With four workers on x86, the refit takes 0.13 ms of the joint grid's step, 0.03 ms of the scattered bodies' and 0.01 ms of the pyramid's, and planning the solve takes 0.07 ms of the pyramid's.
- **Contacts (#390).** A kept contact needs no collision test, which is what brought the pyramid level. The contact solve, preparation and the step's own glue cost 28% to 73% more than Box2D's counterparts. Polygon collision is on par.
- **Pairs (#391).** A proxy that leaves its fat box but stays near, inside the box of its leaf's ancestor four levels up, keeps its leaf and refits the boxes above it; one that jumps is reinserted. Box2D instead enlarges its proxies and rebuilds its trees in bulk, which would leave a tree out of AVL balance, and the snapshot check and the fixed query stack rely on that balance. With one worker, the refit and the pair search together cost about 0.24 ms of the scattered bodies' step against Box2D's 0.20, and 0.37 ms of the joint grid's against 0.34; the rest of the gap in those scenes is the narrowphase and the solve.
- **Joints (#392).** A color's revolute joints with no motor, limit or spring are solved eight at a time in SIMD lanes, as contacts are; Box2D solves its joints one at a time. The point pair keeps its f64 mass (`docs/internals/determinism.md`), in f64 lanes. Every other joint, and the overflow, passes through the generic scalar dispatch.
- **Bullets (#393).** Continuous collision costs four times Box2D's, and the contact solve costs far more than Box2D's for bodies that rarely touch.

Determinism comes first: no change for speed may break the rules in `docs/internals/determinism.md`, and each is measured against them.
