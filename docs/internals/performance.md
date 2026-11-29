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

Measured on a Ryzen 9 9950X under WSL2 against the pinned Box2D: times from the `linux-differential` preset (GCC 14), instructions from `linux-differential-clang` (Clang 20). A ratio is Maul2D's figure over Box2D's; above 1 is slower.

| scene | Maul2D ms, 1 worker | Box2D ms | ratio | Maul2D ms, 4 workers | Box2D ms | ratio | instructions per step, Maul2D / Box2D | ratio |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| large_pyramid | 5.31 | 3.88 | 1.37 | 4.88 | 1.22 | 4.01 | 53.3 M / 37.1 M | 1.44 |
| scatter | 1.90 | 0.98 | 1.94 | 1.81 | 0.53 | 3.42 | 17.9 M / 10.6 M | 1.68 |
| joint_grid | 3.74 | 1.70 | 2.21 | 3.73 | 0.82 | 4.58 | 35.2 M / 19.8 M | 1.78 |
| bullets | 1.15 | 0.63 | 1.83 | 2.31 | 0.56 | 4.14 | 7.7 M / 3.5 M | 2.22 |

## Targets

Every target is a ratio of 1 or less: no slower than Box2D at the same work.

| target | large_pyramid | scatter | joint_grid | bullets |
| --- | --- | --- | --- | --- |
| time, 1 worker | not met, #390 | not met, #391 | not met, #392 | not met, #393 |
| instructions per step | not met, #390 | not met, #391 | not met, #392 | not met, #393 |
| time, 4 workers | not met, #389 | not met, #389 | not met, #389 | not met, #389 |

## Where the time goes

The issues carry callgrind profiles. In short:

- **Workers (#389).** Maul2D runs three kinds of parallel loop: the narrowphase, each graph color of each contact stage in every substep, and the particle pass. Preparation, the joint solve, integration, islands, the pair update, continuous collision and sleep run on the calling thread, and the contact stages cost one dispatch per color per stage per substep. Box2D queues one task per worker for the whole solve, syncs its stages inside it, and runs almost every stage in parallel.
- **Contacts (#390).** The contact solve, preparation and the step's own glue cost 28% to 73% more than Box2D's counterparts. Polygon collision is on par.
- **Pairs (#391).** Finding and keeping pairs when many bodies move costs about twice Box2D's: proxies are reinserted one at a time where Box2D rebuilds in bulk, the pair list is sorted with `qsort` every step, and the contact stash is copied.
- **Joints (#392).** The joint point pair solves its 2x2 mass in f64 (`docs/internals/determinism.md`), and the joints pass through a generic dispatch.
- **Bullets (#393).** Continuous collision costs four times Box2D's, and the contact solve costs far more than Box2D's for bodies that rarely touch.

Determinism comes first: no change for speed may break the rules in `docs/internals/determinism.md`, and each is measured against them.
