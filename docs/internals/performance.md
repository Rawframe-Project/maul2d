# Performance

Maul2D follows Box2D v3's solver, so Box2D is the measure of its speed. The target: Maul2D is no slower than Box2D v3.2.0 at the same work, single-threaded and with workers. This page records how the two are compared, where they stand, and the issue that tracks each target not met. v3.1.1, the target until 1.12, stands beside it. Timings are never a CI gate (`docs/internals/maul-conventions.md`), so the numbers here are updated by hand, and a change meant to move them gives before and after figures in its pull request.

## How it is measured

`test/differential/` holds the Box2D differential. Its `differential_speed` program steps both libraries through the same backend, so they get the same calls:

- **large_pyramid**: 100 rows of 0.5 m boxes, 5050 bodies, on a static floor.
- **scatter**: 2400 circles and boxes dropped into a 40 m bin, where they fall and pile up.
- **joint_grid**: a 60 by 60 net of 0.25 m balls joined by 7080 revolute joints, hung from its two top corners.
- **bullets**: 1000 bullets of 0.1 m at 100 m/s in seeded directions, gravity off, inside a closed 30 m square of 0.5 m static walls. That is 1.7 m a step, so only continuous collision keeps them in.

Each scene runs 300 steps at 60 Hz with 4 substeps, with sleep off so every step does the full work. Each run prints a check of the scene's state (a height, a count) for both libraries, so they can be seen to do the same work: the pyramid stands, every bullet stays in.

With workers, both libraries run on one persistent thread pool (`task_pool.c`), so the comparison measures the libraries and not two schedulers. Like enkiTS, which Box2D's samples use, an idle thread spins briefly before it sleeps, and the thread that waits on a task runs its ranges too. On x64, Box2D is built with AVX2 and FMA, as Maul2D is.

```sh
cmake --preset linux-differential && cmake --build --preset linux-differential
out/linux-differential/differential_speed
cmake --preset linux-differential-clang && cmake --build --preset linux-differential-clang
test/differential/count_instructions.sh
```

`differential_speed` prints milliseconds per step, the fastest of three runs, for 1, 2, 4 and 8 workers. Run it on an idle machine: on a shared one, two runs can differ by 15%. `count_instructions.sh` counts the instructions each library retires inside its step (`m2World_Step`, `b2World_Step`), single-threaded, under callgrind. That measure is steady. It uses the Clang preset because valgrind 3.22 cannot decode an AVX2 `vmovq` that GCC 14 emits.

## Where it stands

Measured on a Ryzen 9 9950X under WSL2, all built with Clang 20 at `-O3` with AVX2: times on a quiet machine, the best of 24 runs in turn, instructions from the processor's own counter, one thread, start-up taken out. Maul2D is 1.13.0. A ratio is Maul2D's figure over that of Box2D v3.2.0; above 1 is slower.

| scene | workers | Maul2D ms | Box2D v3.1.1 ms | Box2D v3.2.0 ms | ratio |
| --- | --- | --- | --- | --- | --- |
| large_pyramid | 1 | 1.53 | 2.33 | 1.04 | 1.47 |
| scatter | 1 | 0.70 | 0.78 | 0.41 | 1.72 |
| joint_grid | 1 | 0.88 | 1.04 | 0.90 | 0.98 |
| bullets | 1 | 0.34 | 0.40 | 0.24 | 1.43 |
| large_pyramid | 4 | 0.55 | 0.76 | 0.35 | 1.56 |
| scatter | 4 | 0.34 | 0.37 | 0.22 | 1.56 |
| joint_grid | 4 | 0.43 | 0.42 | 0.31 | 1.39 |
| bullets | 4 | 0.20 | 0.23 | 0.17 | 1.15 |

| instructions per step, 1 worker | Maul2D | Box2D v3.1.1 | Box2D v3.2.0 | ratio |
| --- | --- | --- | --- | --- |
| large_pyramid | 25.8 M | 36.9 M | 20.1 M | 1.29 |
| scatter | 10.3 M | 10.5 M | 7.1 M | 1.45 |
| joint_grid | 12.8 M | 19.6 M | 21.4 M | 0.60 |
| bullets | 3.7 M | 3.4 M | 2.4 M | 1.57 |

With four workers the times spread more from one session to the next, by up to a fifth.

v3.2.0 keeps a contact that has moved less than 5 cm, Maul2D since 1.11 one within 5 mm ([overview.md](overview.md#kept-contacts)); v3.1.1 makes every contact anew. Maul2D solves friction twice a substep, Box2D once. Solving it once would save 1 to 3% of the pyramid's step and change every result, so it stays.

## Targets

Every target is a ratio of 1 or less: no slower than Box2D v3.2.0 at the same work. #465 lists the work that is left.

| target | large_pyramid | scatter | joint_grid | bullets |
| --- | --- | --- | --- | --- |
| time, 1 worker | not met, #465 | not met, #465 | met | not met, #465 |
| instructions per step | not met, #465 | not met, #465 | met | not met, #465 |
| time, 4 workers | not met, #465 | not met, #465 | not met, #389 | not met, #465 |

Against v3.1.1 all are met but two: the joint grid takes 1.04 times as long with four workers, and the bullets take 1.09 times the instructions.

## Where the time goes

The issues carry callgrind profiles. In short:

- **Workers (#389).** The solve runs as Box2D's does: one task for the whole solve, whose ranges take blocks of each stage the calling thread publishes, with joints and contacts colored together and their selection, preparation, integration and the impulse store split into blocks. The walk that finds the pairs runs on the hooks too when many shapes moved. The solve's last stage also finds the bodies that left their fat boxes. What still runs on the calling thread is the refit of those (each proxy is refitted in place or reinserted into its tree, an order the tree's shape depends on), the merge of the pair list, the coloring of the constraints in slot and pair order, and islands and sleep, which cost next to nothing while sleep is off. In the joint grid the refit is the largest of these.
- **Contacts (#465).** Every step chooses the contacts to solve and colors them. A block whose contacts all went on as they were keeps its rows ([overview.md](overview.md#kept-contacts)); the others are prepared from their shapes, bodies and manifolds. Box2D v3.2.0 keeps a contact's color and its place while it touches, so little of this is left to do. This is the largest gap in the pyramid.
- **Pairs (#391).** A fat box goes 0.1 m past the reach of its shape's contacts. Narrower ones hold fewer pairs but are left more often, and that costs more: at 0.04 m the joint grid took a fifth longer. A proxy that leaves its fat box but stays near, inside the box of its leaf's ancestor four levels up, keeps its leaf and refits the boxes above it; one that jumps is reinserted. The trees are then walked against each other for the pairs of the moved shapes, which share the way down and skip every branch where nothing moved. Box2D does the same, four boxes at a time, and rebuilds its trees in bulk before it, which would leave a tree out of AVL balance, and the snapshot check and the fixed query stack rely on that balance. Its fat boxes are tighter, so it holds fewer pairs.
- **Joints (#392).** A color's revolute and distance joints are solved eight at a time in SIMD lanes, as contacts are, in blocks of their own kind: plain revolute joints, those with a spring, a motor or a limit, and distance joints; Box2D solves its joints one at a time. The point pair keeps its f64 mass (`docs/internals/determinism.md`), in f64 lanes. Every other joint, and the overflow, passes through the generic scalar dispatch.
- **Bullets (#393).** Of the instructions beyond Box2D's, about 60% go into the trees and the pairs, and about a tenth into continuous collision.

Determinism comes first: no change for speed may break the rules in `docs/internals/determinism.md`, and each is measured against them.
