# Changelog

All notable changes to this project are recorded here. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and
the project uses [Semantic Versioning](https://semver.org/). From
1.0.0, a minor release only adds to the API, a patch release only
fixes, and there is no 2.0.0. A release that changes results is a
minor release, and its entry says what changes. A snapshot or journal
tape is read within the minor version that wrote it and refused
across minor versions, unless an entry says otherwise.

## [1.17.0](https://github.com/Rawframe-Project/maul2d/compare/v1.16.0...v1.17.0) (2027-01-01)


### Fixed

* **query:** ask a one-way piece at a joint by its own lean ([#554](https://github.com/Rawframe-Project/maul2d/issues/554)) ([785323c](https://github.com/Rawframe-Project/maul2d/commit/785323cf40d2abfe745e6b7c51677fa1350b323e)), refs [#553](https://github.com/Rawframe-Project/maul2d/issues/553)
* **query:** carry a mover over chains, bends and one-way rows ([#549](https://github.com/Rawframe-Project/maul2d/issues/549)) ([32cf478](https://github.com/Rawframe-Project/maul2d/commit/32cf478702c57e88214f137972d97ff23ae3063c)), refs [#548](https://github.com/Rawframe-Project/maul2d/issues/548) [#551](https://github.com/Rawframe-Project/maul2d/issues/551)
* **query:** let no mover hop at the joints of tiles ([#546](https://github.com/Rawframe-Project/maul2d/issues/546)) ([f78a1a9](https://github.com/Rawframe-Project/maul2d/commit/f78a1a92e675edfa166d829d81018e6c376331d8)), refs [#545](https://github.com/Rawframe-Project/maul2d/issues/545)
* **query:** let no ray begin inside a capsule it is in line with ([#559](https://github.com/Rawframe-Project/maul2d/issues/559)) ([70893e1](https://github.com/Rawframe-Project/maul2d/commit/70893e1beba46552a462def8d3a72ec9ae73ccc5))
* **solver:** let no body hang at a chain or pass it ([#538](https://github.com/Rawframe-Project/maul2d/issues/538)) ([e09cfc8](https://github.com/Rawframe-Project/maul2d/commit/e09cfc8d29739c5d81a53c8cf9dcb75c23ee3166))
* **solver:** let no order of the trees decide what stops a body ([#557](https://github.com/Rawframe-Project/maul2d/issues/557)) ([56adf92](https://github.com/Rawframe-Project/maul2d/commit/56adf926a74103cbc1c9ead441d24d25b310f624))
* **solver:** solve the two points of a contact together ([#542](https://github.com/Rawframe-Project/maul2d/issues/542)) ([a47c52c](https://github.com/Rawframe-Project/maul2d/commit/a47c52cfebe6b9a53adc4e95ee843b8f0325a3b0))

## [1.16.0](https://github.com/Rawframe-Project/maul2d/compare/v1.15.0...v1.16.0) (2027-01-01)

This release adds platforms that hold from one side only, and makes hits hold: a fast body no longer flies through a bullet, a round bullet stays in front of what strikes it, and nothing round goes through a flat wall that it meets at a flat angle any more. Joints, water, casts and worlds in which most bodies sleep take much less work. Results change where bullets fly, where bodies move fast near static shapes, where water touches a shape, where a joint has no body to move, below 240 substeps a second, and by a hair wherever a character walks by the mover or a shape is cast. `m2World_Hash` differs from 1.15 in every world with shapes, even where all bodies lie at the same bits, since it counts the one-way settings too. Twins, rollback peers and replays need the same version on all sides, as with every minor release: snapshots and tapes of 1.15 are refused by their version.

### Added

- **One-way shapes** ([#511](https://github.com/Rawframe-Project/maul2d/issues/511), [#524](https://github.com/Rawframe-Project/maul2d/pull/524)): set `m2ShapeDef.oneWay`, or call `m2Shape_SetOneWay`, and a shape holds only what it would push within 45 degrees of its direction. A character jumps through a platform from below and lands on top; bullets, water, casts and the mover follow the same rule. `oneWayMargin` says how deep something may already be in and still be held. In a world without one-way shapes nothing moves otherwise.

### Changed

- **Sleeping bodies cost almost nothing** ([#505](https://github.com/Rawframe-Project/maul2d/issues/505), [#512](https://github.com/Rawframe-Project/maul2d/pull/512)): a step passed over every sleeper, its contacts and its islands. Now it lists what moves. One ball awake among 2,000 sleepers takes 0.005 ms a step instead of 0.035. **No result changes by it,** in no world: there is nothing to look for or to tune again.
- **Bullets and bodies that move** ([#491](https://github.com/Rawframe-Project/maul2d/issues/491), [#495](https://github.com/Rawframe-Project/maul2d/pull/495)): a bullet in flight now meets the bodies that cross its way, however fast they are and however slow it is. Of 300 shots at a ragdoll thrown at 80 m/s 263 never touched it; now all do, and up to 13 miss one that also turns at 10 rad/s. `m2Body_EnableBullet` says when it holds and when not: the bullet must touch nothing, and the body must be no lighter than about three quarters of it.
- **What it costs:** each bullet in flight takes about as long as four other bodies. In a world of 4,000 moving boxes, 100 bullets add 10% to a step (0.40 to 0.44 ms) and 1,000 double it (0.80 ms). In 1.15.0 they added 2% and 21%, and missed. For hundreds of shots at once, rays or casts are cheaper. Worlds without bullets pay nothing.
- **Joints in lanes** ([#525](https://github.com/Rawframe-Project/maul2d/pull/525)): revolute joints with springs, motors or limits, and distance joints of every sort, are solved eight at a time, as plain revolute joints were. A step of 150 ragdolls takes 43% fewer instructions, one of ropes 33% and one of a cloth 47 to 60%. **No result changes.** A world with the default capacities holds about 125 KB more for it.
- **Casts** ([#520](https://github.com/Rawframe-Project/maul2d/pull/520)): the closest cast of a circle, a capsule or a box goes along its line and stops looking behind what it hit. In a pile of 3,000 bodies a cast of 20 to 100 m takes over 40 times fewer instructions, a ray 45% fewer. Short casts cost what they did.
- **Water and contacts** ([#519](https://github.com/Rawframe-Project/maul2d/pull/519), [#526](https://github.com/Rawframe-Project/maul2d/pull/526)): a step of falling water takes 46% less time and one of water at rest 19%. No result changes.
- **Fewer than 240 substeps a second** ([#530](https://github.com/Rawframe-Project/maul2d/pull/530)): contacts and joints are only as stiff as the substeps can carry. At 30 Hz with 4 substeps a hanging bridge of 30 planks swung at 29 m/s after 20 seconds and a net of boxes tore itself apart; now the bridge sways out as at 60 Hz and the net hangs still. Columns of four boxes no longer shake for good. The price is that boxes lie deeper in each other there; see below. Joints change below 240 substeps a second and contacts below 160; **at the defaults, 60 Hz with 4 substeps, this changes no bit.** A step of 0.0167 s is a hair below them.

### Fixed

- **Characters on chain floors** ([#531](https://github.com/Rawframe-Project/maul2d/issues/531), [#533](https://github.com/Rawframe-Project/maul2d/pull/533)): a character whose origin lies at its feet fell through a chain floor within half a second, in every release since 1.0.0, while one with its origin in the middle was held. The mover, the shape casts and the overlaps now ask where the shape is. So queries of shapes off their origin can answer otherwise at a chain; those of centered shapes, and at everything else, answer as before. A character with its origin over its head is let go once its middle is under the chain, where it was held until the head was. One that lands so hard that the core line of its capsule crosses the chain in one move is pushed away from the origin of the chain's body, which can be sideways; with the origin at the feet it fell through before ([#532](https://github.com/Rawframe-Project/maul2d/issues/532)).
- **Casts far away and at long floors** ([#521](https://github.com/Rawframe-Project/maul2d/issues/521), [#523](https://github.com/Rawframe-Project/maul2d/issues/523), [#522](https://github.com/Rawframe-Project/maul2d/pull/522)): a shape cast at something 30 km away or more could tell an overlap at the start or miss it, and one down at a floor of 4 km or more told an overlap from any height. Now the hit is right out to 1,000 km. A start within a millionth of the distance to a floor's far corner is still told as an overlap.
- **Walls met at a flat angle** ([#513](https://github.com/Rawframe-Project/maul2d/issues/513), [#518](https://github.com/Rawframe-Project/maul2d/pull/518)): a body that came at a wall at 2 to 12 degrees could go through it. Bullets did so since 0.1.0, ordinary fast bodies since 1.6.0. A ball of 5 cm at 200 m/s against a wall of 10 cm passed in up to 39 of 50 shots; now no ball passes, at any angle, nor do they at the edges of round posts.
- **Bullets that a fast body strikes** ([#495](https://github.com/Rawframe-Project/maul2d/pull/495)): one that a thin plate struck could lie behind the plate a step later. A ball now stays in front, at every speed and thickness tried. A tilted box is far better off, but not safe (see below), and a plate about as light as the bullet can spin round under the blow and leave it on the other side.
- **Shots from a fast car** ([#495](https://github.com/Rawframe-Project/maul2d/pull/495)): of 200 bullets fired ahead from a car at 20 to 80 m/s, 31 to 65 were caught by the car itself. Now none is.
- **A wall with the bullet flag** ([#495](https://github.com/Rawframe-Project/maul2d/pull/495)): a static or kinematic body that had `enableBullet` set, from a copied def, stopped no bullet. It is a wall like any other now.
- **Fast wheels** ([#518](https://github.com/Rawframe-Project/maul2d/pull/518)): a wheel that is not quite round lost 5% of its way at 40 m/s, which the notes of 1.15.0 named as open. It loses none now.
- **Long shapes** ([#514](https://github.com/Rawframe-Project/maul2d/issues/514), [#517](https://github.com/Rawframe-Project/maul2d/pull/517)): close to a shape of 40 m and more, casts, overlaps, the mover and water could measure up to 2 cm wrong or take a near miss for a touch. Now they are right to 0.1 mm at 100 m. Answers at shapes of every size move by a hair with it: a level floor's normal was off by up to 0.0001 rad and is now right to 0.000005. So a character takes another way than with 1.15, mostly by less than a thousandth of a millimeter; where it pushes something loose the difference grows, and one that tipped a crate as it pushed stood 9 mm elsewhere for a moment. Rays answer as before. A game that plays recorded input, or predicts characters on a client, needs the same version on both sides.
- **Water in exact columns** ([#517](https://github.com/Rawframe-Project/maul2d/pull/517)): drops let go one above the other, as from a tap, could stand as a tower for good. They fall apart now.
- **Joints with nothing to move** ([#507](https://github.com/Rawframe-Project/maul2d/pull/507), [#509](https://github.com/Rawframe-Project/maul2d/pull/509)): a joint with a disabled body, or with no dynamic one, reported a load, and one with a break limit could break by it. It rests without a load now.

### If you tuned a game by the old behavior

- **Below 160 substeps a second piles lie deeper,** as at 30 Hz with 4 substeps or 60 Hz with 2. A column of ten boxes of 1 m sinks in by 58 mm at either, no longer 33. In a heap, more pairs overlap by more than a tenth of a box:

  | Heap, after 40 seconds at 30 Hz | 1.15.0, 4 substeps | 1.16.0, 4 | 1.16.0, 8 | Box2D 3.1.1, 4 |
  | --- | ---: | ---: | ---: | ---: |
  | 10,000 boxes of 50 cm | 1,773 | 5,241 | 2,117 | 12,506 |
  | 10,000 boxes of 24 to 70 cm | 3,583 | 7,076 | 3,971 | 13,868 |
  | 5,000 bricks | 2,282 | 3,796 | 2,400 | 6,745 |

  A game that wants its heaps about as they were takes 8 substeps at 30 Hz. At 60 Hz with 4 substeps, the defaults, nothing changes: from 160 substeps a second on contacts are as stiff as before.
- Shots and thrown bodies hit more often. Look again at damage, and at walls that players may have learned to shoot through.
- A heavy body that hits a bullet can press it through a thin plate that rises toward the two. Of the blows that land it is about twice as many as before, since many more land: 37 to 71 of 300 shots with 100 or 1,000 times the bullet's mass. Plates that stand hold.

### Still open

- A bullet with corners that a fast thin plate strikes at an angle can still end behind the plate, or behind a wall that comes toward it: of 60 boxes of 10 cm at rest none up to 10 m/s, 3 at 20 m/s, 17 at 40 and 27 at 80 ([#515](https://github.com/Rawframe-Project/maul2d/issues/515)). In 1.15.0 it was 39 to 60 from 10 m/s on.
- A box that spins half a turn a step can pass a wall of 1 cm ([#516](https://github.com/Rawframe-Project/maul2d/issues/516)).
- **Chains:** a fast body can fall through a chain floor, bullets with corners more often than others, and a fast body can hang in the air at a chain's corner ([#532](https://github.com/Rawframe-Project/maul2d/issues/532)). Both are older than this release. The mend is the next piece of work.
- Against a wall of 400 m in one piece, some balls of 1 cm at 400 m/s still pass 1 cm.
- A body lighter than a bullet, and the others that `m2Body_EnableBullet` lists, can pass it as before.

### Cost

Milliseconds a step with one worker, before and after the change that is meant, taken by turns:

| World | Before | After |
| --- | ---: | ---: |
| 2,000 sleepers and one ball awake | 0.035 | 0.005 |
| Water, falling | 0.108 | 0.058 |
| Water, at rest | 0.402 | 0.325 |
| 4,000 moving boxes | 0.402 | 0.401 |
| The same with 100 bullets | 0.409 | 0.443 |
| The same with 1,000 bullets | 0.486 | 0.802 |

The joints, the casts and the memory of a step are given as counts of instructions above, since their times are not taken yet.

## [1.15.0](https://github.com/Rawframe-Project/maul2d/compare/v1.14.0...v1.15.0) (2026-12-28)

This release mends balls that roll fast: they could sink into the ground, or stand still for good. A step also no longer takes memory from the C library in large worlds. Results change wherever a circle, a capsule or a rounded polygon turns while it touches something; worlds without such shapes go on as before, with the same hashes. Twins, rollback peers and replays need the same version on all sides, as with every minor release: snapshots and tapes of 1.14 are refused by their version.

Not in it: a bullet can still fly through a fast body that crosses its way ([#491](https://github.com/Rawframe-Project/maul2d/issues/491)). The notes of 1.14.0 planned the fix for this release; it takes longer and comes in a later one.

### Fixed

- **Fast rolling balls** ([#502](https://github.com/Rawframe-Project/maul2d/issues/502), [#503](https://github.com/Rawframe-Project/maul2d/pull/503)): within a step the solver took a rolling ball for lifted, because it followed the point that had touched as the ball turned on. Gravity then pulled the ball into the ground, up to 6 cm deep, and on a static box it could stop for good while its velocity stayed as it was. That began at 15 m/s for a ball of 0.1 m radius and at 30 m/s for one of 0.5 m. Now balls of 0.1 to 1 m at 3 to 40 m/s go their whole way, and on a flat box they stay within 6 mm of its surface. **If you tuned a game's wheels or balls by how they behaved,** look at them again: they keep more of their speed.
- **A step that took memory** ([#497](https://github.com/Rawframe-Project/maul2d/issues/497), [#498](https://github.com/Rawframe-Project/maul2d/pull/498)): sorting many pairs or many moving shapes used the C library, which may allocate for a long list. On Linux a step did so with 2,400 bodies in motion among 30,000 that stood. Sorting now happens in place. No result changes by it.

### Still open

- A round body that is not quite a circle, such as a very short capsule, can still be held for some steps at a high spin: one of 0.5 m radius and 1 cm length lost 5% of its way in two seconds at 40 m/s.

### Cost

Counted in instructions a step with one worker, not timed: the joint grid is as before, the large pyramid takes 0.9% more, the scattered bodies, half of them balls, 2.1% more, and the bullets 9% less, since their balls no longer sink. Box2D 3.2.0 is still ahead where the [notes of 1.13.2](https://github.com/Rawframe-Project/maul2d/releases/tag/v1.13.2) say so.

## [1.14.0](https://github.com/Rawframe-Project/maul2d/compare/v1.13.2...v1.14.0) (2026-12-28)

This release begins a contact in time that could begin a step late, lets a bullet move against a body it is jointed to, and refuses more snapshots that no world has written. Results change where such a contact or such a bullet occurs, and the hash of nearly every world changes. Twins, rollback peers and replays need the same version on all sides, as with every minor release: snapshots and tapes of 1.13 are refused by their version.

Not in it: a bullet can still fly through a fast body that crosses its way ([#491](https://github.com/Rawframe-Project/maul2d/issues/491)). Up to 10 m/s no shot is missed; of 1,000 shots aimed at a ball of 0.5 m that crosses at 40 m/s, 677 hit. The fix is planned for 1.15.0.

### Changed

- **Contacts begin in time** ([#490](https://github.com/Rawframe-Project/maul2d/pull/490)): two shapes could come near enough for a contact while the boxes that find pairs did not meet yet, and the contact then began a step late. A box is now renewed before that can happen. It is rare: 3 of 50,980 contacts in 24 runs of 400 falling, flying and sleeping bodies. A world with such a contact goes on differently from there. The hash covers the boxes, so it changes for worlds without one too; in the scenes whose hashes the library pins, every body and every particle moves as before.
- **Hashes of worlds with chains** ([#494](https://github.com/Rawframe-Project/maul2d/pull/494)): `m2World_Hash` also changes for a world with things on a chain, though they move as before. A contact point that a link leaves to the next one is no longer kept in the contact.
- **Speed:** as before, but for the joint grid, whose steps take 4 to 6% less time than in 1.13.2, since the boxes are a centimeter wider. The pyramid, the scattered bodies and the bullets differ by 2% at most, no more than two runs do. Box2D 3.2.0 is still ahead where the [notes of 1.13.2](https://github.com/Rawframe-Project/maul2d/releases/tag/v1.13.2) say so, in all but the joint grid with one worker. Milliseconds a step, best of 24 runs in turn on a Ryzen 9 9950X under WSL2, with both versions measured anew:

  | Scene | Workers | 1.13.2 | 1.14.0 |
  | --- | --- | --- | --- |
  | large_pyramid | 1 | 1.337 | 1.350 |
  | scatter | 1 | 0.635 | 0.641 |
  | joint_grid | 1 | 0.715 | 0.683 |
  | bullets | 1 | 0.305 | 0.310 |
  | large_pyramid | 4 | 0.492 | 0.491 |
  | scatter | 4 | 0.328 | 0.324 |
  | joint_grid | 4 | 0.400 | 0.376 |
  | bullets | 4 | 0.192 | 0.196 |

  The times were taken with the change to the boxes alone. The fixes below do not touch the step of these scenes.

### Fixed

- **A bullet and the body it is jointed to** ([#496](https://github.com/Rawframe-Project/maul2d/pull/496)): a joint that keeps two bodies from colliding did not keep a bullet from stopping at the other one. A wheel that is a bullet, inside the car it is jointed to, held the car back: 23.1 m in a second at 30 m/s. **If you joint a bullet to a body that also holds your walls,** one ground body for everything, those walls no longer stop it. It never had a contact with them either. Set `enableConnectedCollision` on the joint if they should.
- **A restore refuses values that nothing uses** ([#487](https://github.com/Rawframe-Project/maul2d/issues/487), [#494](https://github.com/Rawframe-Project/maul2d/pull/494)): a snapshot made by hand could hold any number in a joint's field that its kind does not use, behind a contact's last point, in a point's unknown flags and in the impulses of a sensor's pair. Two worlds alike then had different hashes. `m2World_Restore` returns `m2_errorFormat` for it now.
- **An assertion far out** ([#492](https://github.com/Rawframe-Project/maul2d/issues/492)): a build with assertions stopped on two bodies more than 3.4e38 m apart. Release builds were not affected.

## [1.13.2](https://github.com/Rawframe-Project/maul2d/compare/v1.13.1...v1.13.2) (2026-12-27)

This release makes piles at rest and worlds with many moving shapes cheaper to step, and a restore refuses more snapshots that no world has written. No result changes, no golden line moves, and snapshots and tapes of 1.13.0 and 1.13.1 are read as before.

### Changed

- **Speed:** with one worker, a step of the joint grid takes 17% less time than in 1.13.1, one of the large box pyramid 10%, the scattered bodies 8% and the bullets 7%. With four workers the pyramid takes 8% less and the joint grid 7%; the scattered bodies and the bullets gain 3 and 5%, hardly more than two runs differ by.
- **Beside Box2D:** Box2D 3.2.0 is still ahead in seven of these eight rows, most of all in the scattered bodies and the pyramid. Only the joint grid with one worker is faster here. Milliseconds a step:

  | Scene | Workers | 1.13.1 | 1.13.2 | Box2D 3.2.0 |
  | --- | --- | --- | --- | --- |
  | large_pyramid | 1 | 1.44 | 1.30 | 0.99 |
  | scatter | 1 | 0.68 | 0.62 | 0.39 |
  | joint_grid | 1 | 0.84 | 0.70 | 0.86 |
  | bullets | 1 | 0.32 | 0.30 | 0.23 |
  | large_pyramid | 4 | 0.52 | 0.48 | 0.35 |
  | scatter | 4 | 0.32 | 0.31 | 0.22 |
  | joint_grid | 4 | 0.42 | 0.39 | 0.29 |
  | bullets | 4 | 0.19 | 0.18 | 0.17 |

  The best of 20 runs in turn, sleep off, on a Ryzen 9 9950X under WSL2, all built with Clang 20 and AVX2. The [performance page](https://github.com/Rawframe-Project/maul2d/blob/v1.13.2/docs/internals/performance.md) describes the scenes; its own table is still that of an older release.
- **Contacts at rest** ([#482](https://github.com/Rawframe-Project/maul2d/pull/482)): where the same contacts go on from one step to the next, the solver keeps what it had worked out for them and brings only gaps and impulses up to date. This is the pyramid's gain.
- **The search for pairs** ([#489](https://github.com/Rawframe-Project/maul2d/pull/489)): the shapes that moved are looked up together in one walk of the trees, where each was looked up by itself, and parts of the world where nothing moved are skipped. This is the gain of the other three scenes.
- **Memory:** a world takes about 9 bytes more for each contact pair of its capacity, 6 for each shape and 1 for each body. Snapshots keep their size.

### Fixed

- **A restore refuses bytes that say nothing** ([#484](https://github.com/Rawframe-Project/maul2d/issues/484), [#485](https://github.com/Rawframe-Project/maul2d/pull/485)): a snapshot made by hand could hold any bytes behind a circle, a capsule, a segment or a chain link, and two worlds with the same shapes then had different hashes. `m2World_Restore` returns `m2_errorFormat` for it now, as it does for a tree node's unused bytes. Snapshots that a world wrote hold zeros there and are read as before.
- **Comparing results by their bytes:** the head of `base.h` now says to compare the fields of a struct the library hands back, not its bytes, since some have padding that is not cleared.

## [1.13.1](https://github.com/Rawframe-Project/maul2d/compare/v1.13.0...v1.13.1) (2026-12-27)

This release credits code that Maul2D follows and did not name. **If you pass on 1.13.0 or an older release, as source or inside a program, add three license texts to it**: those of Box2D, LiquidFun and Chipmunk2D, which no earlier release contains. The code is the same as in 1.13.0: no result changes, no golden line moves, and snapshots and tapes of 1.13.0 are read as before.

### Fixed

- **Credits and license texts** ([#478](https://github.com/Rawframe-Project/maul2d/issues/478), [#479](https://github.com/Rawframe-Project/maul2d/pull/479)): parts of 26 source files follow code of Box2D, LiquidFun and Chipmunk2D, rewritten in our own form. The README said that the library uses no outside code, and that was wrong.
  - The three texts are in [`LICENSES/`](https://github.com/Rawframe-Project/maul2d/tree/v1.13.1/LICENSES). They fit every earlier release, so you can take them from there without an update.
  - `cmake --install` puts them in `share/licenses/maul2d/`, beside our own `LICENSE`.
  - Each of the files says at its top what is theirs and what is ours, and the [overview](https://github.com/Rawframe-Project/maul2d/blob/v1.13.1/docs/internals/overview.md#where-the-code-comes-from) lists them.

## [1.13.0](https://github.com/Rawframe-Project/maul2d/compare/v1.12.1...v1.13.0) (2026-12-27)

This release makes a step cheaper, most of all in piles and pyramids. **Every body steps to the same bits as in 1.12.1, but snapshots and tapes written by 1.12 are refused** with `m2_errorVersion`, and the world's hash can differ. Restore old snapshots with the version that wrote them. One golden line moves, `M2_JOURNAL_HASH`: a pair of shapes that does not touch no longer keeps the normal of a test that found nothing, and the hash covers that normal. The bytes of a snapshot and of a tape stay as they are, as do `M2_SNAPSHOT_VERSION` and `M2_JOURNAL_VERSION`.

### Changed

- **Speed:** with one worker, a step of the scattered bodies takes 17% less time than in 1.12.1, one of the large box pyramid 11%, the bullets 5% and the joint grid 2%. With four workers it is 9%, 8%, 6% and 1%.
- **Beside Box2D:** Box2D 3.2.0 is still ahead. With one worker its pyramid takes 0.68 times as long as ours, its scattered bodies 0.58 and its bullets 0.70, and only the joint grid is level. With four workers it is ahead in all four scenes. Milliseconds a step:

  | Scene | Workers | 1.12.1 | 1.13.0 | Box2D 3.1.1 | Box2D 3.2.0 |
  | --- | --- | --- | --- | --- | --- |
  | large_pyramid | 1 | 1.72 | 1.53 | 2.33 | 1.04 |
  | scatter | 1 | 0.84 | 0.70 | 0.78 | 0.41 |
  | joint_grid | 1 | 0.90 | 0.88 | 1.04 | 0.90 |
  | bullets | 1 | 0.36 | 0.34 | 0.40 | 0.24 |
  | large_pyramid | 4 | 0.60 | 0.55 | 0.76 | 0.35 |
  | scatter | 4 | 0.37 | 0.34 | 0.37 | 0.22 |
  | joint_grid | 4 | 0.44 | 0.43 | 0.42 | 0.31 |
  | bullets | 4 | 0.21 | 0.20 | 0.23 | 0.17 |

  The best of 24 runs in turn, sleep off, on a Ryzen 9 9950X under WSL2, all built with Clang 20 and AVX2. The [performance page](https://github.com/Rawframe-Project/maul2d/blob/v1.13.0/docs/internals/performance.md) describes the scenes; its own table is still that of 1.11.1.
- **Pairs that cannot touch** are no longer tested ([#470](https://github.com/Rawframe-Project/maul2d/pull/470)). In the scattered bodies, that spares 86% of the tests that found nothing.
- **Bodies and contacts at rest** cost less ([#471](https://github.com/Rawframe-Project/maul2d/pull/471)): slow bodies pass the check for fast ones by a bound, kept contacts go on eight at once, and contacts without restitution or rolling resistance skip those rows.
- **Memory:** a world takes 40 bytes more for each shape of its capacity. Snapshots keep their size.

## [1.12.1](https://github.com/Rawframe-Project/maul2d/compare/v1.12.0...v1.12.1) (2026-12-26)

This release mends a fault in games that roll back. A world that never met it steps to the same bits as in 1.12.0, no golden line moves, and snapshots and tapes of 1.12.0 are read as before. A tape of a session that met the fault replays without it, so to another hash, and a snapshot taken from such a world is refused, as it was by 1.12.0.

### Fixed

- **Shapes that vanish after a restore** ([#472](https://github.com/Rawframe-Project/maul2d/issues/472), [#473](https://github.com/Rawframe-Project/maul2d/pull/473)): after `m2World_Restore`, a shape created on a disabled body could hold another shape's place in the collision tree. When the first one was destroyed, or its body changed its type, the other shape went out of collision for good, and things fell through it. A teleport or a new geometry of the disabled body could move the other shape's box.
  - 1.10.0 to 1.12.0 have the fault, 1.9 does not.
  - In those versions, create the body enabled, give it its shapes and only then disable it with `m2Body_Enable`.

## [1.12.0](https://github.com/Rawframe-Project/maul2d/compare/v1.11.1...v1.12.0) (2026-12-26)

This release mends capsules that passed through each other. **Results change where ends or corners meet: capsules, segments, balls in line with them, and polygons that come corner to corner. Snapshots and tapes written by 1.11 are refused** with `m2_errorVersion`. Restore old snapshots with the version that wrote them. One golden line moves, `M2_STACK_HASH`. The bytes of a snapshot and of a tape stay as they are, as do `M2_SNAPSHOT_VERSION` and `M2_JOURNAL_VERSION`.

### Changed

- **Speed:** the solver prepares eight contacts at once ([#466](https://github.com/Rawframe-Project/maul2d/pull/466)). With one worker and sleep off, a step of the large box pyramid and one of the scattered bodies take 6% less time (Ryzen 9 9950X under WSL2, Clang 20 with AVX2). The bits stay the same.

### Fixed

- **Capsules end to end** ([#467](https://github.com/Rawframe-Project/maul2d/issues/467), [#468](https://github.com/Rawframe-Project/maul2d/pull/468)): two capsules that met end to end in one line passed through each other.
  - On a floor this was no rare case. In 600 meetings of two capsules lying there, they sank into each other in 35% with a friction of 0.6, and in all of them without friction. In the air they had to be in line within about a millimeter.
  - A capsule at the end of a segment did the same.
- **Touches that came too early** ([#468](https://github.com/Rawframe-Project/maul2d/pull/468)): a capsule that came at the end of another one or of a segment, a little out of line, touched it up to 20 cm before it was there. So did a ball in line with a capsule or a segment, and two pointed polygons that came tip to tip. Two boxes that came corner to corner touched less than a centimeter early. All of them now begin like every other contact, within 2 cm. A chain still stops nothing that comes at it from its ends.
- **Sensors** ([#468](https://github.com/Rawframe-Project/maul2d/pull/468)): a sensor capsule or segment saw a capsule that came exactly in line with it only once it was in by both radii, 19 cm for two that are 20 cm thick, and saw a ball in line up to 20 cm early. Both begin at the touch now.

## [1.11.1](https://github.com/Rawframe-Project/maul2d/compare/v1.11.0...v1.11.1) (2026-12-26)

This release makes a step cheaper. The simulation steps to the same bits as 1.11.0, no golden line moves, and snapshots and tapes written by 1.11.0 are read as before.

### Changed

- **Speed:** a step takes 7% to 11% fewer instructions with one worker and sleep off, in the four scenes of the [performance page](https://github.com/Rawframe-Project/maul2d/blob/v1.11.1/docs/internals/performance.md): 33.5 instead of 36.2 million in the large pyramid, 13.0 instead of 14.5 million in the joint grid.
- **Bodies that move:** the workers find the bodies that left their boxes in the broadphase, and the calling thread moves only those ([#458](https://github.com/Rawframe-Project/maul2d/pull/458)). It used to look at every moving body twice a step.
- **Contacts and joints:** the workers find which ones the solver has to solve ([#459](https://github.com/Rawframe-Project/maul2d/pull/459)). With four workers, planning the large pyramid's solve takes 0.07 ms instead of 0.11 (Ryzen 9 9950X under WSL2, Clang 20 with AVX2).
- **Islands and sleep:** with sleep off and nobody asleep, no island is built ([#461](https://github.com/Rawframe-Project/maul2d/pull/461)). With sleep on, building the islands and putting them to sleep takes 30% to 55% less time in the same four scenes (Mac, four workers).
- **Memory:** a world takes one byte more for each body of its capacity, one byte less for each contact pair and four bytes less for each joint. Snapshots keep their size.

## [1.11.0](https://github.com/Rawframe-Project/maul2d/compare/v1.10.0...v1.11.0) (2026-12-25)

This release makes columns of boxes stand that used to fall over by themselves. **Results change, and snapshots and tapes written by 1.10 and before are refused** with `m2_errorVersion`, those of 1.9 too, which 1.10 still read. Restore old snapshots with the version that wrote them. `M2_SNAPSHOT_VERSION` goes from 12 to 13; no tape record changes and `M2_JOURNAL_VERSION` stays at 12. Every golden line moves. Polygons that rest on each other step to other bits. The scenes of round shapes and joints step to the same ones, and their lines move only because the hash covers a new array.

### Changed

- **Stacks:** two polygons that hardly move against each other keep their contact from step to step instead of making it anew ([#454](https://github.com/Rawframe-Project/maul2d/issues/454), [#457](https://github.com/Rawframe-Project/maul2d/pull/457)).
  - With sleep off, ten boxes of 5 cm, twenty of 50 cm or fifty of 1 m now stand. In 1.10.0 each of these columns fell within 17 seconds on a flat floor that nothing disturbed.
  - Higher columns still fall: 100 boxes of 1 m, and 30 of 5 cm or of 2 cm. The user's page on [stacks](https://github.com/Rawframe-Project/maul2d/blob/v1.11.0/docs/user/bodies-and-shapes.md#stacks) says how high a column pushes itself upright, and what helps beyond that.
- **Speed:** a step of the large box pyramid takes 36% less time with one worker and 26% less with four, and one of the scattered bodies 23% and 14% less (Ryzen 9 9950X under WSL2, Clang 20 with AVX2).
  - Beside Box2D 3.1.1 on that machine, with one worker, the pyramid takes 0.85 times as long, the joint grid 0.88, the bullets 0.95 and the scattered bodies 1.20. With four workers all four scenes take longer than Box2D's, by 6% to 35%.
- **Memory:** a pair of shapes takes 24 bytes more in a snapshot, and twice that in the world. A pyramid of 3,240 boxes snapshots to 2.51 MB instead of 2.28 MB.
- **Snapshots of 1.9** are no longer read, since a world would go on from them to other bits ([#455](https://github.com/Rawframe-Project/maul2d/pull/455)).

### Fixed

- **Rotations near unit length:** `m2Body_SetTransform`, `m2Body_SetTargetTransform` and every cast, overlap and mover query take a rotation at unit length ([#457](https://github.com/Rawframe-Project/maul2d/pull/457)). They took one up to half a thousandth off as it came, which put a corner 100 m from the body's origin five centimeters away. A rotation read from a body sets the same bits again.

## [1.10.0](https://github.com/Rawframe-Project/maul2d/compare/v1.9.0...v1.10.0) (2026-12-25)

This release sizes a snapshot by what is in the world instead of by its capacities. The simulation steps to the same bits as 1.9.0. Two golden lines move, both of format bytes: `ROLLBACK_SNAPSHOT`, and `JOURNAL_TAPE`, because a tape embeds a snapshot. `M2_SNAPSHOT_VERSION` goes from 11 to 12; no tape record changes and `M2_JOURNAL_VERSION` stays at 12. **Snapshots written by 1.9 are still read**, and the world goes on from them to the same bits. Tapes written by 1.9 are refused with `m2_errorVersion`, as in every minor release.

### Changed

- **Snapshot size:** a snapshot holds the live objects, the lists up to their count and the tree nodes in use, not the room beside them ([#449](https://github.com/Rawframe-Project/maul2d/issues/449), [#450](https://github.com/Rawframe-Project/maul2d/pull/450)).
  - In a world with room for 4,096 bodies and shapes, 11 boxes take 5.7 KB instead of 7.5 MB, and 4,096 boxes take 3.3 MB. An object that is gone leaves about ten bytes until its slot is used again.
  - `m2World_GetSnapshotSize` stays fixed for the world's life and is now the most a snapshot takes. **Store or send the bytes `m2World_Snapshot` returns in `bytesOut`**, not that many.
  - `m2World_Snapshot` takes any buffer the snapshot fits in and zeroes the rest of it, up to `m2World_GetSnapshotSize`. `m2World_StartJournal` likewise needs only the room the tape's header and the snapshot take now.
  - A null buffer with capacity 0 asks for the size a snapshot takes now: `m2World_Snapshot` returns `m2_errorCapacity` with it and counts no misuse ([#452](https://github.com/Rawframe-Project/maul2d/pull/452)). It was refused as `m2_errorInvalid`.
  - `m2World_Restore` takes a buffer longer than the snapshot and does not read the rest, so a program that stores and restores `m2World_GetSnapshotSize` bytes goes on working.
  - A restore is faster: 33 µs instead of 345 µs for the 11 boxes, and 746 µs instead of 876 µs for the 4,096 (x64 with AVX2, one thread).
  - Writing the 11 boxes takes 1.1 µs instead of 92 µs into a buffer near the snapshot's size. Into a buffer of `m2World_GetSnapshotSize` bytes it takes 100 µs, since the rest is zeroed. Writing a world where every other body is gone got slower, 141 µs instead of 91 µs.
  - A world takes four bytes more for every slot of its bodies, shapes, chains, joints, particles and water volumes.

## [1.9.0](https://github.com/Rawframe-Project/maul2d/compare/v1.8.2...v1.9.0) (2026-12-25)

This release lets a body sleep under a steady force such as a wind, and fixes forces that piled up on a disabled body. A body steps to the same bits as in 1.8.2 unless a force was given to a disabled one. One golden line moves, `JOURNAL_TAPE`: the seeded walk behind it now makes the new call, so its tapes carry another record. The formats of snapshots and tapes do not change, but as in every minor release, those written by 1.8 are refused with `m2_errorVersion`.

### Added

- **Steady forces:** `m2Body_ApplyForceKeepAsleep` adds a force at the center of mass for the next step, as `m2Body_ApplyForce` does, but wakes nothing and keeps nothing awake ([#446](https://github.com/Rawframe-Project/maul2d/issues/446), [#447](https://github.com/Rawframe-Project/maul2d/pull/447)).
  - It is for a push applied before each step: a wind, a conveyor, a magnet. With `m2Body_ApplyForce`, such a push keeps a body awake for good, even where friction holds it.
  - An awake body moves to the same bits under both calls, and under the new one it falls asleep once it has rested long enough. A push too weak to bring it past its sleep threshold in that time does not keep it awake either.
  - A sleeping body takes nothing, now or when it wakes, and the journal gets no record. Call `m2Body_SetAwake` when the push becomes strong enough to move it.

### Fixed

- **Forces on a disabled body:** while every enabled body slept, the step did not clear the forces and torques given to a disabled body. They added up, and the first step after `m2Body_Enable` threw the body away. The step now drops them, as it did while anything was awake ([#447](https://github.com/Rawframe-Project/maul2d/pull/447)).

## [1.8.2](https://github.com/Rawframe-Project/maul2d/compare/v1.8.1...v1.8.2) (2026-12-22)

This release makes the step cheaper, above all in worlds with many revolute joints. The simulation steps to the same bits as 1.8.1, no golden line moves, and snapshots and tapes written by 1.8.0 and 1.8.1 are read as before.

### Changed

- **Revolute joints:** joints with no motor, limit or spring are solved eight at a time in SIMD lanes, as contacts already are ([#441](https://github.com/Rawframe-Project/maul2d/pull/441)).
  - A step of the grid of 7080 revolute joints takes 47% less time with one worker and 42% less with four (x64 with AVX2).
  - The other joint types, and revolute joints with a motor, a limit or a spring, are solved one at a time as before.
  - A world takes about 600 bytes more for every eight joints of its `jointCapacity`, plus 14 KB.
- **Body motion:** forces, damping and movement run on eight bodies at a time where eight dynamic bodies in a row have no locked axis ([#443](https://github.com/Rawframe-Project/maul2d/pull/443)).
  - With one worker on x64 with AVX2, a step takes 6% fewer instructions in the large box pyramid, 8% fewer in the scattered bodies, 11% fewer with the bullets, and 12% fewer in the joint grid on top of the change above.
  - A world takes 12 bytes more for every body of its `bodyCapacity`.

## [1.8.1](https://github.com/Rawframe-Project/maul2d/compare/v1.8.0...v1.8.1) (2026-12-22)

This release fixes `m2World_Step` writing outside its memory in worlds with many more joints than shapes, and makes solving contacts cheaper. **Update if a world's def has `jointCapacity` above 8 times `shapeCapacity`.** Every other world steps to the same bits as in 1.8.0, no golden line moves, and snapshots and tapes written by 1.8.0 are read as before.

### Fixed

- **Out-of-bounds write in the step:** a world that solves more joints than 8 times its `shapeCapacity` wrote past the end of an allocation in `m2World_Step` ([#436](https://github.com/Rawframe-Project/maul2d/issues/436), [#438](https://github.com/Rawframe-Project/maul2d/pull/438)).
  - Every release from 0.1.0 to 1.8.0 is affected, but only in such worlds. The default def, with room for 2048 shapes and 256 joints, is not.
  - The step's joint constraints were kept in memory sized by the world's contact pairs, 8 per shape slot, and not by `jointCapacity`. Past that size the step overwrote whatever memory followed, so an affected world could crash or step to wrong results.
  - The capacities come from the def the program passes to `m2CreateWorld`. A snapshot or a tape cannot change them.
  - If you cannot update yet, set `shapeCapacity` to at least `jointCapacity / 8`, rounded up. The world then refuses snapshots and tapes saved with the old `shapeCapacity`, with `m2_errorFormat`; updating has no such cost.

### Changed

- **Contact solving:** the solver keeps each body's velocity and its motion in the step together, and loads eight bodies at a time with a transpose instead of one number at a time ([#433](https://github.com/Rawframe-Project/maul2d/pull/433)).
  - A step takes 7% fewer instructions in the large box pyramid and 5% fewer in the scattered bodies (x64 with AVX2, one worker). A step of the grid of revolute joints takes about 1% more.

## [1.8.0](https://github.com/Rawframe-Project/maul2d/compare/v1.7.1...v1.8.0) (2026-12-05)

This release makes pair finding cheaper when many bodies move, with one worker and with several. The simulation steps to the same bits as 1.7.1. Only the two golden lines that pin format bytes move: `ROLLBACK_SNAPSHOT` and `JOURNAL_TAPE`. `M2_SNAPSHOT_VERSION` goes from 10 to 11, because the broadphase trees a snapshot carries take other shapes. A tape embeds a snapshot, so its bytes change with it, but no tape record changes and `M2_JOURNAL_VERSION` stays at 12. As in every minor release, snapshots and tapes written by 1.7 are refused with `m2_errorVersion`.

### Changed

- **Proxy refit:** a shape that leaves its fat box but stays near keeps its place in the broadphase tree, and only the boxes above it are refit ([#432](https://github.com/Rawframe-Project/maul2d/pull/432)).
  - Before, every such proxy was taken out of its tree and inserted again. Now it stays when its new box overlaps the old one and lies inside the box of its leaf's ancestor four levels up. A shape that jumps, such as a fast body or a teleported one, is still reinserted.
  - Trees stay AVL balanced, so the snapshot check and the query stack hold as before.
  - The tree's shape decides only the order in which a query meets its leaves, so no step, query or event changes. Only the snapshot's bytes do.
  - In the speed scenes on an M5 Pro (Release), the step takes 3% to 7% less time with one worker and 9% to 18% less with four, in the scattered bodies, the joint grid and the bullets.
- **Pair search on workers:** when 128 or more shapes moved in a step, the tree queries of the pair search run on the host's task hooks ([#430](https://github.com/Rawframe-Project/maul2d/pull/430)).
  - The candidates are sorted before they are read, so the pairs, and every bit after them, are the same at any worker count.
  - A pair table that fills during the parallel search is collected again serially in moved order, so the pairs dropped are the same as without workers.
  - With four workers, the step takes about 12% less time in the scattered bodies, the joint grid and the bullets.

## [1.7.1](https://github.com/Rawframe-Project/maul2d/compare/v1.7.0...v1.7.1) (2026-12-05)

This release fixes `m2ComputeHull` for clouds with a coordinate near the subnormal range. The simulation steps to the same bits as 1.7.0, no golden line moves, and snapshots and tapes written by 1.7.0 are read as before.

### Fixed

- **Hulls:** `m2ComputeHull` could leave one of its points outside the hull it returned, by more than the 0.02 m welding and 0.01 m merging it promises ([#426](https://github.com/Rawframe-Project/maul2d/issues/426), [#427](https://github.com/Rawframe-Project/maul2d/pull/427)).
  - It happened when a coordinate was subnormal, below about 1.2e-38. The turns of the hull's monotone chain underflowed in float and read as zero, so the chain dropped a point of the hull as collinear: in the cloud (-8, 0), (0, 0), (0, 0.05), (1e-44, -1.3), the point (0, 0.05) was left 0.05 m outside.
  - The turns are now taken in f64. Hulls of other clouds can differ too, where a float turn rounded to the other side of zero or of the merge tolerance.

## [1.7.0](https://github.com/Rawframe-Project/maul2d/compare/v1.6.0...v1.7.0) (2026-12-04)

This release changes how queries treat sensors. Closest casts and the character mover now pass over sensor shapes, as the step does, so a trigger zone no longer stops a sight line or a walking character; a filter can ask for the old behavior. The simulation steps to the same bits as 1.6.0, and no golden line moves. The snapshot and tape formats are unchanged, but as in every minor release, snapshots and tapes written by 1.6 are refused with `m2_errorVersion`.

### Changed

- **Query results:** closest casts and the character mover pass over sensors ([#422](https://github.com/Rawframe-Project/maul2d/pull/422)).
  - `m2World_CastRayClosest`, `m2World_CastCircleClosest`, `m2World_CastCapsuleClosest` and `m2World_CastPolygonClosest` no longer stop at a sensor: they hit what lies behind it, or miss.
  - `m2World_CollideMover` gives no plane for a sensor, so a character walks into a trigger zone instead of standing against it.
  - With the default filter, a game that cast against its trigger zones to find them gets other answers. Setting the new `m2QueryFilter.sensorsBlock` restores the 1.6 results; an all-hits cast or an overlap still finds them either way.
  - The all-hits casts and the overlap queries list sensors as before, and their documentation now says so.
  - The simulation is untouched: `test/hashes.txt` is the same as 1.6.0's, since no golden scene pins query results.

### Added

- **Sensors in queries** ([#422](https://github.com/Rawframe-Project/maul2d/pull/422)):
  - `m2QueryFilter.sensorsBlock`, false in `m2DefaultQueryFilter`, makes closest casts and the mover stop at sensors as in 1.6. `m2QueryFilter` grows from 16 to 24 bytes.
  - `m2CastHit.isSensor` marks a hit on a sensor, so an all-hits cast can name the triggers it passed before what blocked it; closest casts and `m2Shape_CastRay`, which casts at one shape, set it too. `m2CastHit` grows from 48 to 56 bytes.
  - Both fields go at the end of their structs. A program built against 1.6 that fills a filter from `m2DefaultQueryFilter`, or with a designated or zero initializer, gets the new behavior when rebuilt.

## [1.6.0](https://github.com/Rawframe-Project/maul2d/compare/v1.5.0...v1.6.0) (2026-12-04)

This release adds rolling resistance and a surface material id to shapes, a material for each link of a chain, and soft limits for revolute, prismatic and wheel joints. A dynamic body that moves more than a quarter of its thinnest width in a step no longer passes through thin static walls, and bullets keep moving along the shapes they touch. Joints are now solved color by color, so worlds whose joints share bodies step to other results, as do worlds with fast bodies or bullets against static shapes. Every golden line moves; five of the thirteen move only because the world hash now includes the new shape and joint values. `M2_SNAPSHOT_VERSION` goes from 9 to 10 and `M2_JOURNAL_VERSION` from 11 to 12. As in every minor release, snapshots and tapes written by 1.5 are refused with `m2_errorVersion`.

### Changed

- **Results:** three changes give existing worlds other results.
  - Joints are solved color by color, as contacts already were, instead of in slot order ([#395](https://github.com/Rawframe-Project/maul2d/pull/395)). A world whose joints share a dynamic body steps to other results. Joints that share none, and worlds without joints, step as before.
  - Fast dynamic bodies are swept against static shapes once a step ([#404](https://github.com/Rawframe-Project/maul2d/pull/404)); see Added.
  - Bullets keep their motion against the shapes they touch ([#400](https://github.com/Rawframe-Project/maul2d/pull/400), [#403](https://github.com/Rawframe-Project/maul2d/pull/403)); see Fixed.

  `m2World_Hash` also includes each shape's rolling resistance and each joint's limit spring, so every world's hash differs from 1.5's, including a world that steps to the same state. All thirteen golden lines move, the same in the scalar and AVX2 builds:
  - `STACK`: its joints are solved by color, the last link of its falling capsule chain is stopped on the ground instead of being held still, and its elevator's prismatic limit is soft (6 Hz).
  - `CONTACTS`:
    - two unflagged balls at 300 m/s stop at the thin wall;
    - a ball with rolling resistance 0.3 rolls to a stop;
    - the belt and the roller carry material ids, which the begin events carry.
  - `ROLLBACK` builds the `STACK` scene. `JOURNAL` hashes the seeded API walk's worlds, whose joints, bullets and fast bodies step differently and which set the new values.
  - `ROLLBACK_SNAPSHOT` and `JOURNAL_TAPE` hash a snapshot's and a tape's bytes, which change with the formats.
  - `BENCH_CHAIN30` and `BENCH_CHAIN2000` are revolute chains solved by color.
  - `FLUID`, `BENCH_PYRAMID15`, `BENCH_PYRAMID30`, `BENCH_JOINTFARM` and `BENCH_WATER` step to the same state; only the hash moves them.

  | Line | 1.5.0 | 1.6.0 |
  |---|---|---|
  | `STACK` | `b3238ceb722bb991` | `7aa9996eb2f3f670` |
  | `CONTACTS` | `dd005657805e70ca` | `ad5d99827724a77a` |
  | `FLUID` | `89566f4410d4b11c` | `129512e943baa02a` |
  | `ROLLBACK` | `5c83e1c8a5f16470` | `c2bec947a59c174d` |
  | `ROLLBACK_SNAPSHOT` | `9efe5ede9e675fd2` | `499e06513aed76a8` |
  | `JOURNAL` | `74b56dc450dc10c1` | `d2994032cbc81bda` |
  | `JOURNAL_TAPE` | `66aa6a5a5b5abeeb` | `543a226c7b15cb90` |
  | `BENCH_PYRAMID15` | `d16323c55ce611c3` | `cb97ae0170bcf1b2` |
  | `BENCH_PYRAMID30` | `03c4be656058313a` | `a9963bab1962d78e` |
  | `BENCH_CHAIN30` | `068decfc106c5ea2` | `69375464fe49a7fe` |
  | `BENCH_CHAIN2000` | `d4b1f43baa177ee7` | `6db27bad9afa35da` |
  | `BENCH_JOINTFARM` | `4d97fda24df98301` | `856b3fb3515b4581` |
  | `BENCH_WATER` | `49f8b8fd5d013281` | `e4336f30885f3431` |

- **Formats:** `M2_SNAPSHOT_VERSION` goes from 9 to 10, and `M2_JOURNAL_VERSION` from 11 to 12 ([#408](https://github.com/Rawframe-Project/maul2d/pull/408), [#409](https://github.com/Rawframe-Project/maul2d/pull/409), [#410](https://github.com/Rawframe-Project/maul2d/pull/410)).
  - A snapshot now holds each shape's rolling resistance and material id, each contact's rolling impulse, and each joint's limit spring.
  - The shape and chain create records hold the rolling resistance and the material id. A chain record also holds its link materials, after its points.
  - The revolute, prismatic and wheel records hold the limit spring.
- **Speed:** the step is cheaper, and more of it runs on the task hooks, with the same results.
  - The preparation, the joints, the integration and the bullet sweep run in stages on the task hooks, so a step with workers speeds up where it barely did ([#395](https://github.com/Rawframe-Project/maul2d/pull/395), [#399](https://github.com/Rawframe-Project/maul2d/pull/399)).
  - The integrator walks only the bodies that move ([#411](https://github.com/Rawframe-Project/maul2d/pull/411)).
  - The pair list is sorted with a radix sort ([#412](https://github.com/Rawframe-Project/maul2d/pull/412)).
- **Counters:** `m2Counters.colorCount` counts the colors that joints or contacts use, and `overflowCount` counts both in the serial bucket; `constraintCount` still counts contacts ([#395](https://github.com/Rawframe-Project/maul2d/pull/395)).

### Added

- **Rolling resistance:** `m2ShapeDef.rollingResistance` and `m2ChainDef.rollingResistance`, with `m2Shape_SetRollingResistance` and `m2Shape_GetRollingResistance` ([#408](https://github.com/Rawframe-Project/maul2d/pull/408)).
  - As in Box2D, a contact resists the pair's relative spin with the larger of the two coefficients times the larger radius, bounded by the contact's normal impulse. A ball rolling on a floor slows and stops.
  - The default is 0, which steps as before to the bit.
- **Surface material id:** `m2ShapeDef.materialId`, a `uint64_t`, 0 by default, with `m2Shape_SetMaterialId` and `m2Shape_GetMaterialId` ([#409](https://github.com/Rawframe-Project/maul2d/pull/409)).
  - It is the game's surface type, kept apart from `userData`, and the engine never reads it.
  - Ray and shape casts carry it as `m2CastHit.materialId` (0 on a miss), and `m2ContactBeginEvent` and `m2ContactData` carry `materialIdA` and `materialIdB`.
  - `m2ShapeDef` grows from 56 to 64 bytes.
- **A material per chain link:** `m2SurfaceMaterial` holds a link's friction, restitution, rolling resistance, tangent speed and material id, and `m2DefaultSurfaceMaterial` fills one ([#409](https://github.com/Rawframe-Project/maul2d/pull/409)).
  - `m2ChainDef.materials` and `materialCount` are either NULL and 0, so every link takes the chain def's own values, or one material per link.
  - Anything else is refused as invalid.
- **Soft joint limits:** `limitHertz` and `limitDampingRatio` on `m2RevoluteJointDef`, `m2PrismaticJointDef` and `m2WheelJointDef`, with `m2Joint_SetLimitHertz`, `m2Joint_SetLimitDampingRatio` and their readers ([#410](https://github.com/Rawframe-Project/maul2d/pull/410)).
  - Past its limit, the joint is pushed back by a spring of that frequency on the joint's own mass, so a ragdoll's elbow or a bump stop gives a little.
  - The spring only pushes.
  - 0 Hz, the default, keeps the limit rigid.
- **Fast bodies stop at thin walls:** a dynamic body that is not a bullet and moves more than a quarter of its thinnest width in a step, its turn included, is swept against the static shapes once a step, as Box2D v3 does ([#404](https://github.com/Rawframe-Project/maul2d/pull/404)).
  - The body stops at the first shape it would pass through. An unflagged ball at 300 m/s no longer passes a thin wall.
  - A body sliding along a shape it already touches keeps sliding.

### Fixed

- **Bullets against walls:** a bullet that rested or slid against a shape barely moved: every substep's sweep clamped it where it began, and in the Box2D differential's bullets scene it lost 56% of its motion ([#400](https://github.com/Rawframe-Project/maul2d/pull/400)). It now keeps its motion along the shape.
- **Thin bullets:** a bullet that is not a circle, such as a 1.1 m capsule, was swept only when it moved more than half its bounding radius in a substep, so it could pass into a wall and out the other side ([#400](https://github.com/Rawframe-Project/maul2d/pull/400)). It is now swept whenever it moves a quarter of its thinnest width in a substep, as Box2D compares the move with the shape's least extent.
- **Bullets on chains:** a bullet sliding along a chain stopped at the first seam between links and never moved again ([#403](https://github.com/Rawframe-Project/maul2d/pull/403)).

## [1.5.0](https://github.com/Rawframe-Project/maul2d/compare/v1.4.0...v1.5.0) (2026-11-29)

This release makes a sensor report only real overlap, measured where the step leaves the bodies, as Box2D v3.1 does, and validates polygons by their thickness and convexity instead of by length to width: a box 0.01 m thick is valid at any length, and a ring that winds more than once is refused. Worlds with sensors step to other events: one golden line moves. `M2_JOURNAL_VERSION` stays 11 and `M2_SNAPSHOT_VERSION` stays 9. As in every minor release, snapshots and tapes written by 1.4 are refused with `m2_errorVersion`.

### Changed

- **Results:** sensor events and overlaps come from the poses the step's solve left, and nearness no longer counts ([#385](https://github.com/Rawframe-Project/maul2d/pull/385)); see Added. Solid contacts step exactly as before. One golden line moves, the same in the scalar and AVX2 builds:
  - `CONTACTS` hashes its sensor zone's event stream, whose steps and counts change.

  | Line | 1.4.0 | 1.5.0 |
  |---|---|---|
  | `CONTACTS` | `6d21a40bb3c38814` | `dd005657805e70ca` |

- **Polygons:** `m2ValidatePolygon`, and so `m2MakePolygon`, `m2MakeBox` and `m2CreatePolygonShape`, apply a new rule ([#383](https://github.com/Rawframe-Project/maul2d/pull/383), [#386](https://github.com/Rawframe-Project/maul2d/pull/386)). Every edge is at least 0.01 m, every other vertex lies strictly inside each edge's line, and some vertex lies more than the linear slop (0.005 m) inside it. Every box valid in 1.4 is still valid. A hand-built polygon under 0.005 m thick across some edge is now refused; 1.4 accepted one only when it was short, under about 1.25 m (0.6 m for a triangle).

### Added

- **Sensors:** a shape is inside a sensor while the two overlap, touching included, at the poses the step's solve left ([#385](https://github.com/Rawframe-Project/maul2d/pull/385)). A ball 0.015 m above a sensor is no longer listed as inside, and a begin or end arrives on the first step in or out, not a step late. `m2World_GetSensorEvents` and `m2Shape_GetSensorOverlaps` follow it. A sensor pair that leaves the pair list between steps, such as a visitor teleported away, now ends with a sensor end event instead of a contact end.
- **Long thin boxes:** a box more than about 250 times as long as it is thick is valid ([#383](https://github.com/Rawframe-Project/maul2d/pull/383)), for example a 30 m wall 0.1 m thick, which 1.4 refused.

### Fixed

- **Polygons that wind twice:** `m2MakePolygon` accepted a ring that turns left at every corner but winds more than once, and building its shape tripped an assertion in the mass ([#386](https://github.com/Rawframe-Project/maul2d/pull/386)). A pentagram, which also winds twice, was accepted in 1.4 and stepped with its overlap counted twice in its mass. Both are now refused.
- **Decomposition docs:** the `m2DecomposeOutline` block says which slivers it drops: a spike or strip thinner than the slop, or a dense curve's cap that no 8-vertex piece can take in ([#388](https://github.com/Rawframe-Project/maul2d/pull/388)).

## [1.4.0](https://github.com/Rawframe-Project/maul2d/compare/v1.3.2...v1.4.0) (2026-11-28)

This release fixes the distance joint's spring, which held its weight almost rigidly, and gives the prismatic joint a spring along its axis. A distance spring now settles where it should, so worlds with distance springs step to other results: two golden lines move. `M2_JOURNAL_VERSION` goes from 10 to 11; `M2_SNAPSHOT_VERSION` stays 9. As in every minor release, snapshots and tapes written by 1.3 are refused with `m2_errorVersion`.

### Changed

- **Results:** a distance joint with its spring on steps to other results ([#374](https://github.com/Rawframe-Project/maul2d/pull/374)); see Fixed. A distance joint without a spring (a rod, a slack rope or a strut) steps exactly as before. Two golden lines move, the same in the scalar and AVX2 builds:
  - `JOURNAL` hashes the seeded API walk's worlds, which make distance springs and, from this release, prismatic springs ([#377](https://github.com/Rawframe-Project/maul2d/pull/377)) and the writers 1.3.0 added ([#376](https://github.com/Rawframe-Project/maul2d/pull/376)).
  - `JOURNAL_TAPE` hashes a tape's bytes, which carry the new journal version and an embedded snapshot taken after those steps.

  | Line | 1.3.2 | 1.4.0 |
  |---|---|---|
  | `JOURNAL` | `3479f22aa69c1583` | `74b56dc450dc10c1` |
  | `JOURNAL_TAPE` | `5a657a1f11dfaf87` | `66aa6a5a5b5abeeb` |

- **Formats:** `M2_JOURNAL_VERSION` goes from 10 to 11 ([#377](https://github.com/Rawframe-Project/maul2d/pull/377)): the prismatic joint's create record holds its def, which gained the spring's fields, and grows from 96 to 112 bytes. The snapshot's layout is unchanged.

### Added

- **Prismatic spring:** `m2PrismaticJointDef` gains `enableSpring`, `springHertz` and `springDampingRatio`, at its end ([#377](https://github.com/Rawframe-Project/maul2d/pull/377)). The spring pulls the travel along the axis back toward the separation at creation; set by frequency, it stretches under a hanging weight by g / (2 pi f)^2 whatever the mass. `m2Joint_EnableSpring`, `m2Joint_SetSpringHertz`, `m2Joint_SetSpringDampingRatio` and their readers take a prismatic joint. Off by default, so an existing def behaves as before.

### Fixed

- **Distance spring:** a distance joint with `enableSpring` and a `springHertz` above 0 now stretches under load as its frequency says ([#374](https://github.com/Rawframe-Project/maul2d/pull/374)). The solver held the spring rigid in its relax passes, so it barely stretched and crept for seconds: a ball on a 1 m spring of 2 Hz sat at 1.016 m after 4 s instead of 1.063 m, and at 1 Hz at 1.019 m instead of 1.253 m. The spring now pulls in every pass, as the other joints' springs do.

## [1.3.2](https://github.com/Rawframe-Project/maul2d/compare/v1.3.1...v1.3.2) (2026-11-28)

This release fixes which shape a closest sweep reports when two shapes tie, and stops the library's float flags from turning on trapping math under Clang. Nothing a step computes changes: no golden line moves, and the snapshot and journal formats keep their versions.

### Fixed

- **Queries:** a closest sweep (`m2World_CastCircleClosest`, `m2World_CastCapsuleClosest`, `m2World_CastPolygonClosest`) gives a tie to the lower shape index, as `m2CastHit` promises, also when the tied shapes sit on bodies of different types ([#368](https://github.com/Rawframe-Project/maul2d/pull/368)). The sweep walks the static bodies' shapes before the kinematic and dynamic ones, and it stopped testing a shape once that shape could only equal the best hit so far, so a dynamic body's shape in a lower slot lost a tie to a static one. `m2World_CastRayClosest` already kept the rule. The sweeps now also report a hit at exactly fraction 1, the end of the translation, as the ray casts always have; this holds for `m2World_CastCircleAll`, `m2World_CastCapsuleAll` and `m2World_CastPolygonAll` too. Only these queries change.
- **Build:** under Clang, the library's float flags no longer turn trapping math on ([#362](https://github.com/Rawframe-Project/maul2d/pull/362)). They turned the unsafe float optimizations off with `-fno-unsafe-math-optimizations`, which in Clang also asks for strict floating-point exceptions; they now turn each optimization off on its own. GCC compiles with the same options as before, and every golden value is unchanged.

## [1.3.1](https://github.com/Rawframe-Project/maul2d/compare/v1.3.0...v1.3.1) (2026-11-05)

This release makes the compiler check that the library never drops the result of one of its own internal `bool` functions by mistake. Nothing a program sees changes: no golden line moves, and the snapshot and journal formats keep their versions.

### Fixed

- Every internal function that returns `bool` carries `M2_NODISCARD` ([#342](https://github.com/Rawframe-Project/maul2d/pull/342)). 231 of them lacked it, so a call that dropped such a result could go on past a refusal, or with an out value left unset, and no compiler warned. With the mark, GCC 14 found 25 calls that drop a result. Each one is meant to, so each now says so with `(void)`:
  - 19 setters, whose parameter channel has already counted the misuse;
  - 5 second writes of a pair, which cannot fail once the first has passed;
  - 1 corner contact step in the polygon manifold, whose result nothing reads.

  `tools/check_nodiscard.py` keeps every new internal `bool` function marked.

## [1.3.0](https://github.com/Rawframe-Project/maul2d/compare/v1.2.2...v1.3.0) (2026-11-05)

This release adds four calls and settings from the 1.0 API review: a motor joint's budgets change at run time, a water volume's game data changes after creation, a chain's material reads back, and each body has its own sleep threshold. It also makes `M2_NODISCARD` warn under GCC 14's C23. Every golden line moves, but only by value: no result moves. `M2_SNAPSHOT_VERSION` goes from 8 to 9 and `M2_JOURNAL_VERSION` from 9 to 10. As in every minor release, snapshots and tapes written by 1.2 are refused with `m2_errorVersion`.

### Changed

- **Results:** every golden line moves, by value only, the same in the scalar and AVX2 builds ([#336](https://github.com/Rawframe-Project/maul2d/pull/336), [#338](https://github.com/Rawframe-Project/maul2d/pull/338)). No result moves.
  - The 11 world hash lines move because the world hash now covers each body's sleep threshold. Built with that array left out of the hash, they print 1.2.2's values.
  - `ROLLBACK_SNAPSHOT` hashes a snapshot's bytes, which gain the chain material arrays and the sleep thresholds. `JOURNAL_TAPE` hashes a tape's bytes, which carry the new journal version, the thresholds in the body create records and an embedded snapshot.

  | Line | 1.2.2 | 1.3.0 |
  |---|---|---|
  | `BENCH_CHAIN2000` | `2554521beecb135f` | `d4b1f43baa177ee7` |
  | `BENCH_CHAIN30` | `c9fd2db3a2d15e08` | `068decfc106c5ea2` |
  | `BENCH_JOINTFARM` | `043d06bccfc7f9b2` | `4d97fda24df98301` |
  | `BENCH_PYRAMID15` | `6b9d8f0f43cf9b65` | `d16323c55ce611c3` |
  | `BENCH_PYRAMID30` | `68a747f0547301f5` | `03c4be656058313a` |
  | `BENCH_WATER` | `12a22f226b422370` | `49f8b8fd5d013281` |
  | `CONTACTS` | `be1739f64f0dffe3` | `6d21a40bb3c38814` |
  | `FLUID` | `8543bafd11159c27` | `89566f4410d4b11c` |
  | `JOURNAL` | `47d5b04946d9c7fa` | `3479f22aa69c1583` |
  | `JOURNAL_TAPE` | `404c15ec9f9ac99d` | `5a657a1f11dfaf87` |
  | `ROLLBACK` | `8d7a22907589d94c` | `5c83e1c8a5f16470` |
  | `ROLLBACK_SNAPSHOT` | `a8990daefb7deb76` | `9efe5ede9e675fd2` |
  | `STACK` | `ee8019b97eba97d3` | `b3238ceb722bb991` |

- **Formats:** `M2_SNAPSHOT_VERSION` goes from 8 to 9 ([#336](https://github.com/Rawframe-Project/maul2d/pull/336)): the snapshot gains each chain's friction and restitution, and each body's sleep threshold ([#338](https://github.com/Rawframe-Project/maul2d/pull/338)). `M2_JOURNAL_VERSION` goes from 9 to 10 ([#338](https://github.com/Rawframe-Project/maul2d/pull/338)): the body create record now holds the def's sleep threshold, in bytes that were zero. The record stays 88 bytes. The new records of [#329](https://github.com/Rawframe-Project/maul2d/pull/329) and [#332](https://github.com/Rawframe-Project/maul2d/pull/332) leave the journal version as it is, since the reader checks the tape's `M2_ABI_VERSION` before any record.

### Added

- A body's sleep threshold ([#338](https://github.com/Rawframe-Project/maul2d/pull/338)). `m2BodyDef.sleepThreshold` sets the speed below which a body counts as resting, 0 for the default 0.05 m/s, and `m2Body_SetSleepThreshold` changes it later. The spin limit scales with it: 0.12 rad/s times the threshold over 0.05. `m2Body_GetSleepThreshold` reads it back. A body at the default sleeps on the same bits as before. The def stays 80 bytes: the field takes what was its trailing padding.
- `m2Chain_GetFriction` and `m2Chain_GetRestitution` ([#336](https://github.com/Rawframe-Project/maul2d/pull/336)). A chain keeps its own material, as its def or `m2Chain_SetFriction` and `m2Chain_SetRestitution` last set it, not any link's: `m2Shape_SetFriction` on one link does not change it. A restore checks it with the ranges the def and the setters use.
- `m2MotorJoint_SetMaxForce`, `m2MotorJoint_SetMaxTorque` and `m2MotorJoint_GetMaxTorque` ([#329](https://github.com/Rawframe-Project/maul2d/pull/329)). A motor joint's budgets change at run time, so a platform can let go of its rider or grip harder without being made again. Each setter takes 0 to `M2_FORCE_LIMIT`, wakes both bodies, and counts one misuse on another joint type.
- `m2WaterVolume_SetUserData` ([#332](https://github.com/Rawframe-Project/maul2d/pull/332)). A water volume's game data changes after creation, so the volume keeps its id.

### Fixed

- `M2_NODISCARD` is the attribute under GCC 14's C23 too ([#334](https://github.com/Rawframe-Project/maul2d/pull/334)). In C it waited for `__STDC_VERSION__` 202311L, but GCC 14 reports 202000L in its C23 mode. So under GCC the macro was empty, and a program could drop any status from the library without a warning. It now takes the attribute in any dialect after C17 whose compiler has it.

## [1.2.2](https://github.com/Rawframe-Project/maul2d/compare/v1.2.1...v1.2.2) (2026-11-04)

This release makes a body whose rotation is locked hold still whatever spin the host gives it, and makes `m2World_Restore` refuse three more kinds of state that the step would act on wrongly. No golden line moves, and the snapshot and journal formats keep their versions. One kind of snapshot written by 1.2.0 is now refused: see the frozen pairs below.

### Changed

- Results: no golden line moves ([#327](https://github.com/Rawframe-Project/maul2d/pull/327)). Only a body whose rotation is locked, and which `m2Body_SetAngularVelocity` gives a spin, moves differently: it no longer turns.
- `m2World_Restore` refuses one kind of snapshot that 1.2.0 wrote ([#320](https://github.com/Rawframe-Project/maul2d/pull/320)): one taken after a static shape was moved into a sleeping body it already paired with, and the world stepped since. 1.2.0 and 1.2.1 restored it and kept the stale contact. 1.2.2 refuses it with `m2_errorFormat`.

### Fixed

- A body whose rotation is locked holds still ([#327](https://github.com/Rawframe-Project/maul2d/pull/327)). `m2MotionLocks` promises that a locked axis's velocity is zeroed each substep, but the solver zeroed only the linear axes. A locked body given a spin with `m2Body_SetAngularVelocity` turned at it, and nothing slowed it down: a dynamic box and a kinematic one, each given 3 rad/s, had turned 3 rad after 60 steps. The step now zeroes a locked rotation's angular velocity as it does a locked linear axis's, so it reads 0 after the step. `m2Body_SetAngularVelocity` still stores the spin between steps.
- `m2World_Restore` holds each frozen pair to the manifold its shapes give ([#320](https://github.com/Rawframe-Project/maul2d/pull/320)). The step copies forward the manifold of a pair whose shapes are unmoved and whose bodies are each static or asleep for two step ends, and the touching flag decides which bodies a host call wakes. So a snapshot could say that two resting bodies do not touch. Two boxes slept in a stack, and the snapshot gave their pair 0 points: when the host teleported the lower box away, the upper one stayed asleep in the air at y 1.9991 instead of falling to y 0.9999. A restore now refuses a touching flag that disagrees with its manifold's point count, and a frozen pair whose manifold is not the one its shapes give at their bodies' poses. Only its impulses and its persisted bit may differ.
- `m2World_Restore` refuses a still body that moves ([#323](https://github.com/Rawframe-Project/maul2d/pull/323)): a static body with a velocity, a sleeping body with a velocity, and a non-dynamic body marked asleep. A static floor with a velocity dragged the box on it like a conveyor belt, a sleeping box with a velocity shot off when woken, and a kinematic platform marked asleep stood still while `m2Body_IsAwake` reported it awake. A static body made with a velocity of -0, which its def accepts, still restores.
- `m2World_Restore` refuses a water volume whose box has no area ([#325](https://github.com/Rawframe-Project/maul2d/pull/325)). `m2CreateWaterVolume` refuses such a box and no call changes it later, so only a snapshot could make one. The volume never acted: a box floating at y -0.2464 sank to y -6.5433. The restore and the create now put the box to the same test.

## [1.2.1](https://github.com/Rawframe-Project/maul2d/compare/v1.2.0...v1.2.1) (2026-11-04)

This release makes a static shape that a host moves into a sleeping body touch it on the next step, and makes `m2World_Restore` refuse contact pairs the broadphase never makes. No golden line moves, and the snapshot and journal formats keep their versions.

### Changed

- Results: no golden line moves ([#319](https://github.com/Rawframe-Project/maul2d/pull/319)). Only a pair that a host call moves out of date gets a new manifold: a static shape moved into a sleeping body it already held a pair with. A pair whose shapes did not really move computes the same manifold as before.

### Fixed

- A static shape that a host moves into a sleeping body touches it ([#319](https://github.com/Rawframe-Project/maul2d/pull/319)). The step copies a pair's manifold forward without computing it when both bodies are static or asleep. `m2Body_SetTransform` and geometry setters such as `m2Shape_SetPolygon` move a static shape without waking a sleeper it does not touch, so when the two already held a pair, its old manifold stayed. A static wall teleported or widened into a sleeping box reported no contact points, no touching flag and no begin event, and moving the wall again did not wake the box. A pair with a moved shape now gets a fresh manifold, the one the same wall moved in from far away gets.
- `m2World_Restore` refuses a pair the broadphase never makes ([#315](https://github.com/Rawframe-Project/maul2d/pull/315)): two shapes a mask or a negative group keeps apart, two sensors, two segments, a static shape with a kinematic one, two static shapes with a sensor among them, or the shapes of two bodies a joint without connected collision joins. The step kept such a pair until one of its shapes left its fat box, so the restored world pushed apart shapes the host keeps apart and reported a sensor inside another sensor. Two overlapping boxes pinned without connected collision ended 0.667 m apart after 30 steps with such a pair, instead of 0.6 m. A pair with a moved shape is still accepted, and so is a pair whose shapes drifted apart within their fat boxes.

## [1.2.0](https://github.com/Rawframe-Project/maul2d/compare/v1.1.0...v1.2.0) (2026-11-04)

This release makes a water volume lift a body the same wherever the body is. Far from the world origin, buoyancy used to lose most of its digits: 100 km out, a floating box was thrown hundreds of meters into the air. Four golden lines move, and the snapshot and journal formats keep their versions, but as in every minor release, snapshots and tapes written by 1.1.0 are refused with `m2_errorVersion`.

### Changed

- **Results:** four golden lines move, the same in the scalar and AVX2 builds ([#302](https://github.com/Rawframe-Project/maul2d/pull/302)): `FLUID`, `ROLLBACK`, `ROLLBACK_SNAPSHOT` and `JOURNAL`. Each runs a water volume. The golden fluid scene floats two crates in a pool 8 to 16 m from the origin (`FLUID`, and `ROLLBACK`, whose world holds the same scene), and the seeded API walk (`JOURNAL`) drops its bodies into a pool reaching 14 m either side of the origin. At that distance, world-space float sums round differently from body-relative ones, so the forces change in their last bits and the worlds step to other bits. `ROLLBACK_SNAPSHOT` hashes the bytes of a snapshot of that world; only the values inside it differ. The other nine lines hold. A body near the origin floats as before to within rounding.

### Fixed

- A water volume lifts a body the same wherever it is ([#302](https://github.com/Rawframe-Project/maul2d/pull/302)). Each shape's outline was built in world coordinates as 32-bit floats, and the submerged polygon's area and centroid were summed as a triangle fan about the world origin, so far from the origin the terms cancelled. Every outline is now built relative to the body's origin, and the world position enters once, as the 64-bit difference between the surface and the body's height. A 1 m box of density 1 dropped into water of density 2, its height after 120 steps of 1/60 s:

  | x | 1.1.0 | 1.2.0 |
  |---|---|---|
  | 0 | -0.122 | -0.122 |
  | 10,000 | -0.049 | -0.122 |
  | 100,000 | 765.8 | -0.122 |
  | 10,000,000 | -19.8 | -0.122 |

## [1.1.0](https://github.com/Rawframe-Project/maul2d/compare/v1.0.1...v1.1.0) (2026-11-03)

This release changes how `m2DecomposeOutline` triangulates an outline, so the long, thin triangles its ear clipping cuts no longer drop out of the pieces. Most concave outlines get new pieces of the same area, and fewer of them. No golden line moves, and the snapshot and journal formats keep their versions, but as in every minor release, snapshots and tapes written by 1.0.1 are refused with `m2_errorVersion`.

### Changed

- **Results:** `m2DecomposeOutline` returns new pieces for most concave outlines ([#299](https://github.com/Rawframe-Project/maul2d/pull/299)). They cover the same area, and on average there are fewer of them. Compared bit for bit with 1.0.1, 89% of 200,000 random star-shaped outlines of 4 to 16 corners on a 0.1 m grid get new pieces, and 96% of 200,000 such outlines of 3 to 64 corners off the grid. The grid outlines average 3.13 pieces, against 3.62. An outline whose triangulation no flip improves keeps its pieces bit for bit. No golden line moves.

### Fixed

- `m2DecomposeOutline` keeps the thin triangles its ear clipping cuts ([#299](https://github.com/Rawframe-Project/maul2d/pull/299)). Ear clipping takes the ear with the lowest corner index, which can cut a long, thin triangle across an outline. The polygon checks refuse a piece whose area is below 0.001 times its perimeter squared, and when no neighbor could fuse with such a triangle, the decomposition dropped it: a 10-corner outline of 16.62 square meters lost a triangle 4.9 m long holding 0.09 square meters. Between the ear clipping and the merge, the decomposition now flips an inner diagonal when the two triangles that share it form a strictly convex quad and the flip raises the worse of the two. A triangle's quality is twice its area over its longest edge squared; this is Lawson's local optimization, with that quality in place of the smallest angle. Area lost, measured:

  | Outlines | 1.0.1 | 1.1.0 |
  |---|---|---|
  | 200,000 star-shaped, 4 to 16 corners, 0.1 m grid | 201 lose area, the worst 0.5% | 0 measured |
  | 20,000 star-shaped, 3 to 64 corners, off the grid | 357 lose area, the worst 0.7% | 0 measured |

  The flips always end. On the hardest 64-corner outline measured, a decomposition took 325 flips and 382 µs, against 345 µs without them.

## [1.0.1](https://github.com/Rawframe-Project/maul2d/compare/v1.0.0...v1.0.1) (2026-11-03)

This release keeps every piece of an outline that `m2DecomposeOutline` splits when three of its corners lie on one straight line, as they do in a sprite outline traced on a grid. No golden line moves.

### Changed

- Results: no golden line moves ([#296](https://github.com/Rawframe-Project/maul2d/pull/296)). Only outlines whose merge pass tries a fuse that the polygon checks refuse get new pieces; in a comparison of 400,000 random outlines, each of them lost area or was refused before.

### Fixed

- `m2DecomposeOutline` keeps the pieces of an outline with a straight run ([#296](https://github.com/Rawframe-Project/maul2d/pull/296)). The merge pass fused two pieces when its convexity test, which works in double, found every corner of the union turning left. In float, a corner on a straight run can turn by a hair, so the pass fused pieces across it into one that the polygon checks refused, and the decomposition dropped it along with the valid pieces it was made of. A 6-corner outline of 17.86 square meters came back as one piece of about 5.2. The merge now fuses two pieces only when the union passes the polygon checks. Among 200,000 random star-shaped outlines of 4 to 16 corners on a 0.1 m grid, 521 lost more than 1% of their area and 27 were refused; now none loses more than 1%, and none is refused.

## [1.0.0](https://github.com/Rawframe-Project/maul2d/compare/v0.11.4...v1.0.0) (2026-11-03)

This release settles maul2d at 1.0.0. No golden line moves, and no library behavior changes. What changes is the promise ([#293](https://github.com/Rawframe-Project/maul2d/pull/293)): from 1.0.0, a minor release only adds to the API, a patch release only fixes, and there is no 2.0.0. A release that changes results is a minor release, and its entry says what changes. A snapshot or journal tape is read within the minor version that wrote it and refused across minor versions. The other pull requests in this release change no library code.

### Changed

- The 1.y versioning rule ([#293](https://github.com/Rawframe-Project/maul2d/pull/293)): a minor release only adds to the API, a patch release only fixes, and a release that changes results is a minor release whose entry says what changes. Within a minor version, a snapshot or tape replays onto the same bits.
- The binary interface ([#293](https://github.com/Rawframe-Project/maul2d/pull/293)). From 1.0, `M2_ABI_VERSION` is the major and minor version, the shared library's `SOVERSION` is `1.Y`, and the CMake package accepts any later 1.y. Before 1.0 `M2_ABI_VERSION` was the whole version, and only the release that wrote a snapshot or tape read it, so 1.0.0 refuses 0.11.4's snapshots and tapes with `m2_errorVersion`.
- Results: no golden line moves ([#281](https://github.com/Rawframe-Project/maul2d/pull/281), [#283](https://github.com/Rawframe-Project/maul2d/pull/283), [#285](https://github.com/Rawframe-Project/maul2d/pull/285), [#287](https://github.com/Rawframe-Project/maul2d/pull/287), [#293](https://github.com/Rawframe-Project/maul2d/pull/293)).

## [0.11.4](https://github.com/Rawframe-Project/maul2d/compare/v0.11.3...v0.11.4) (2026-11-02)

This release makes the world queries between steps see every shape where the last step left it. Results change: 7 of the 13 golden lines move, because the world hash covers each shape's broadphase box and moved flag. The simulation does not change: body and particle state is bit-identical, and no format version changes.

### Changed

- **Results:** 7 of the 13 golden lines move, the same in the scalar and AVX2 builds ([#278](https://github.com/Rawframe-Project/maul2d/pull/278)): `STACK`, `CONTACTS`, `ROLLBACK`, `JOURNAL`, `BENCH_CHAIN30` and `BENCH_CHAIN2000` hash moving shapes' fat boxes and moved flags, and `ROLLBACK_SNAPSHOT`'s bytes carry the trees and the moved flags, which the end-of-step refit now sets. `FLUID`, `JOURNAL_TAPE`, `BENCH_PYRAMID15`, `BENCH_PYRAMID30`, `BENCH_JOINTFARM` and `BENCH_WATER` hold. `test_golden` compiled against both versions with `m2World_Hash` replaced by a hash of only every body's transform and velocities and every particle's position and velocity agrees on 12 of the 13 lines, the seeded API walk and every per-step mix included; the 13th is `ROLLBACK_SNAPSHOT`, which hashes snapshot bytes. The snapshot and the tape keep their layout, and only the box values and moved flags inside a snapshot differ.

### Fixed

- Between steps, a query sees a shape that moved more than its broadphase box's 0.1 m margin in the last step ([#278](https://github.com/Rawframe-Project/maul2d/pull/278)). The step refit moving bodies' boxes at its start, before the pair update, so between two steps every tree still held each awake shape's box from before the last solve. The step now refits them once more at its end, after the sleep pass. The guide's events and queries page says that a query between steps sees each shape where the last step left it. Before and after the change:

  | Comparison | Before | After |
  |---|---|---|
  | `m2World_OverlapAabb` against a brute-force test of every shape's `m2Shape_GetAabb`, 9800 random queries over a world of 60 boxes on static, kinematic and dynamic bodies moving at up to 40 m/s per axis, every seventh teleported every five steps, over 40 steps | 165 leave a shape out | 0 |
  | A ray through the center of a ball falling at 20 m/s, after each of 30 steps | misses after 24 | 0 |
  | `m2World_CastRayAll` against `m2Shape_CastRay` on every shape, 9800 random rays in the same world | 237 miss a shape | 0 |

## [0.11.3](https://github.com/Rawframe-Project/maul2d/compare/v0.11.2...v0.11.3) (2026-11-02)

This release stops a bullet from passing a wall when more than 64 shapes crowd its path, and makes `m2World_CollideMover` with a short array hold the planes of the lowest shape slots, whatever order the broadphase trees yield them. No golden line moves.

### Changed

- Results: no golden line moves, in the scalar or AVX2 build ([#273](https://github.com/Rawframe-Project/maul2d/pull/273), [#276](https://github.com/Rawframe-Project/maul2d/pull/276)).

### Fixed

- A bullet advances against every shape in its path ([#276](https://github.com/Rawframe-Project/maul2d/pull/276)). It kept only the 64 shapes with the lowest slots among those whose boxes overlap a substep's sweep, and advanced against those alone. Small shapes beside the bullet's lane filled the 64 places, so a wall with a higher slot was never tested: with 400 circles 12 cm from the lane, a 300 m/s bullet flew through a wall it stops at with 200. The bullet now advances against every shape in its sweep that may stop it and keeps the earliest impact, which is the same in whatever order the broadphase trees yield the shapes. When no more than 64 shapes are in a sweep, the bullet stops at the same time as before.
- `m2World_CollideMover` with an array shorter than the planes it finds holds the planes of the lowest shape slots ([#273](https://github.com/Rawframe-Project/maul2d/pull/273)). It kept the planes the broadphase trees yielded first, then sorted only those. The trees' order follows their history, which the world hash does not cover, so two worlds with the same hash could hand a controller different planes: twelve posts around a capsule, with room for three, kept shapes 1, 2, 3 in one tree history and 1, 3, 4 in another. A short array now holds the planes of the lowest shape slots, in ascending order; the returned total is unchanged, and an array with room for every plane gets the same planes in the same order as before. Its `///` block and the guide's events and queries page say so.

## [0.11.2](https://github.com/Rawframe-Project/maul2d/compare/v0.11.1...v0.11.2) (2026-11-02)

This release keeps the contacts of a particle near more than 32 shapes, and speeds up a spring fill. No golden line moves.

### Changed

- The spring fill stops its scan a diameter above each particle ([#268](https://github.com/Rawframe-Project/maul2d/pull/268)). `m2CreateParticlesInPolygon` with `m2_springParticle` tested every pair of the particles it made, so its time grew with the square of the batch. A fill emits its lattice row by row from the bottom, so for each particle the scan now covers the rest of its row and the row above, fewer than 512 particles. An 80000-particle fill took 2.7 s and now takes 0.011 s (RelWithDebInfo, clang-20). The springs come out the same, in the same order, and the same fills reach the same `m2World_Hash` before and after.
- Results: no golden line moves, in the scalar or AVX2 build ([#268](https://github.com/Rawframe-Project/maul2d/pull/268), [#271](https://github.com/Rawframe-Project/maul2d/pull/271)).

### Fixed

- A particle near more than 32 shapes keeps the contacts it really has ([#271](https://github.com/Rawframe-Project/maul2d/pull/271)). A particle kept only the 32 overlapping shapes with the lowest slots before testing which ones it touches. Boxes are fattened by 0.1 m, so shapes far from touching filled those places, and a touching shape with a higher slot was never tested. `m2Counters.particleBodyContactsDropped` did not count it, and when the particle touched the crowd the counter never passed 28. A particle now tests every non-sensor shape whose box overlaps its own and keeps the four touching shapes with the lowest slots; every touch past four counts as a drop. The kept set depends only on which shapes touch, not on the order the broadphase trees yield them. When no more than 32 shapes overlap a particle's box, the kept contacts are the same as before, in the same order.

## [0.11.1](https://github.com/Rawframe-Project/maul2d/compare/v0.11.0...v0.11.1) (2026-11-02)

This release stops two shapes without area from colliding: a segment or a chain segment never pairs with another, as in Box2D. Such a pair could not hold a body anyway: it touched for a step before the body sank through. One golden line moves, and the snapshot and journal formats stay as they were.

### Changed

- Results: one golden value moves, `M2_JOURNAL_HASH`, the same in the scalar and AVX2 builds ([#265](https://github.com/Rawframe-Project/maul2d/pull/265)). The seeded API walk behind it attaches chains to random bodies, dynamic ones included. Their pairs with other segments and chains are no longer made, so the walk's worlds step to other bits. No other golden scene makes such a pair, and their lines hold. The snapshot (version 8) and journal tape (version 9) formats are unchanged.

### Fixed

- Two shapes without area never collide ([#265](https://github.com/Rawframe-Project/maul2d/pull/265)). A dynamic segment or chain set down on a segment or chain floor touched it for a step and then sank through: two lines have nothing inside to push each other out of. The broadphase no longer pairs a segment or a chain segment with another. A body that must land on one carries a circle, a capsule or a polygon. A sensor among them still pairs, so a segment sensor still detects a segment crossing it. `m2Segment`, `m2ChainSegment` and the guide's bodies and shapes page say so.

## [0.11.0](https://github.com/Rawframe-Project/maul2d/compare/v0.10.0...v0.11.0) (2026-11-02)

This release makes a rollback keep the end events a destroy or a disable queued between steps. To carry them, the snapshot and journal formats change, so 0.11.0 refuses 0.10.0's snapshots and tapes. No simulation result changes.

### Changed

- **Breaking:** the snapshot format is version 8 and the journal tape format is version 9 ([#254](https://github.com/Rawframe-Project/maul2d/pull/254)). A snapshot now carries the end events queued for the next step. 0.11.0 refuses 0.10.0's snapshots and tapes with `m2_errorVersion`.
- Results: only the two format golden values move, `M2_ROLLBACK_SNAPSHOT_HASH` and `M2_JOURNAL_TAPE_HASH`. Every simulation line stays, so the same calls step to the same bits as on 0.10.0.

### Fixed

- A rollback keeps the end events a destroy or a disable queued between steps ([#254](https://github.com/Rawframe-Project/maul2d/pull/254)). Destroying or disabling a touching shape between steps queues its contact and sensor end events for the next step. A snapshot taken between the destroy and that step left them out, so restoring it and stepping again never delivered them, and a begin event lost its end. A journal started in that gap lost them on replay too. A restore now brings them back. A snapshot whose queued ends carry another step count, or name a slot outside the shape pool, is refused with `m2_errorFormat`.

## [0.10.0](https://github.com/Rawframe-Project/maul2d/compare/v0.9.0...v0.10.0) (2026-11-01)

This release makes two kinds of argument refusals stricter, keeps a refused journal replay from changing anything a program can see, keeps host code from destroying the world it runs in, and stops `m2ComputeHull` from shrinking fine curves. A program that relied on the two old leniencies below needs to change. No golden value moves, so the same calls step to the same bits as on 0.9.0.

### Changed

- **Breaking:** a list read refuses a bad pair of array and capacity, as in maul3d ([#231](https://github.com/Rawframe-Project/maul2d/pull/231)). Only a null array with a capacity of 0 measures now:

  | Call | A negative capacity, or a null array with a capacity above 0 |
  |---|---|
  | The 19 list reads (the id lists, `m2Shape_GetSensorOverlaps`, `m2World_GetContactData`, the overlap and cast-all queries, `m2World_CollideMover`, `m2World_OverlapParticlesAabb`) | return 0 and count one misuse, instead of measuring |
  | `m2DecomposeOutline` | `m2_errorInvalid`, instead of succeeding |
  | `m2World_Snapshot` and `m2World_StartJournal` (a negative capacity) | `m2_errorInvalid` with one misuse, instead of `m2_errorCapacity` |

  A program that measured with `NULL` and a capacity other than 0 passes 0. `m2World_Restore` and `m2World_ReplayJournal` still answer a negative size with `m2_errorFormat` and no misuse, as for any bytes that are not a snapshot or tape.
- **Breaking:** `m2CreateWorld` checks the particle settings (radius, density, gravity scale and the eight strengths) even when `particleCapacity` is 0 ([#233](https://github.com/Rawframe-Project/maul2d/pull/233)). A def with a setting outside its range, NaN included, is refused in a world without particles too. Such a world used to be created and then refuse its own snapshots and tapes with `m2_errorFormat`.
- Results and formats: no golden value moves. The snapshot (version 7) and journal tape (version 8) formats are unchanged. As before 1.0.0, 0.10.0 reads only its own snapshots and tapes, and refuses 0.9.0's with `m2_errorVersion`.

### Fixed

- `m2ComputeHull` keeps every merged point within 0.01 m of the edge that replaces it ([#229](https://github.com/Rawframe-Project/maul2d/pull/229)). On a dense curve, such as a finely traced sprite outline, the merge used to eat the curve and return a smaller hull with `m2_success`: 256 points on a unit circle gave an octagon with points up to 0.09 m outside it. A curve that needs more than `M2_MAX_POLYGON_VERTICES` vertices to stay that close is now `m2_errorLimit`, as the header says for any hull of more vertices. A hull the old merge built correctly comes out the same.
- A refused `m2World_ReplayJournal` leaves the event streams as they were ([#236](https://github.com/Rawframe-Project/maul2d/pull/236)). It used to empty the last step's events and drop an end event that a destroy between steps had queued, so a host saw a contact begin and never end.
- A refused `m2World_ReplayJournal` leaves the counters as they were, except that misuse by host code the replay ran stays counted ([#238](https://github.com/Rawframe-Project/maul2d/pull/238)). It used to leave the last-step counts of the steps it ran before it failed. The `m2Counters` header and `docs/user/diagnostics.md` now say which counters a restore leaves: the last-step counts and the cumulative counts are not snapshotted, so right after a rollback the last-step counts still describe the step before it.
- `m2DestroyWorld` called from host code the world runs (a task hook, a debug draw callback, the allocator) is refused, as every other writer is ([#243](https://github.com/Rawframe-Project/maul2d/pull/243)). It counts one misuse and the world stays. It used to free the world while the world was still using it, and from a free hook during a destroy it freed the world twice.

## [0.9.0](https://github.com/Rawframe-Project/maul2d/compare/v0.8.0...v0.9.0) (2026-10-31)

This release settles the API ahead of 1.0.0. The step and the target transform now return a status. The diagnostics and the water volume take maul3d's names, and the public kinds have fixed sizes. Every call clears its outputs the same way when it fails. A program needs the changes below to build again. No golden value moves, so the same calls step to the same bits as on 0.8.0.

### Changed

- **Breaking:** `m2World_Step` returns `m2Result` and is marked `M2_NODISCARD` ([#221](https://github.com/Rawframe-Project/maul2d/pull/221)). A refused step still changes nothing and counts one misuse, as before; a program now sees the refusal in the status:

  | Input | Status |
  |---|---|
  | a null world | `m2_errorInvalid`, no misuse |
  | `dt` NaN, 0 or below | `m2_errorInvalid` |
  | a positive `dt` outside `M2_MIN_STEP` to `M2_STEP_LIMIT`, infinity included | `m2_errorLimit` |
  | a substep count below 1 | `m2_errorInvalid` |
  | a substep count above `M2_MAX_SUBSTEPS` | `m2_errorLimit` |
  | a call from host code the world is running | `m2_errorBusy` |

  Check the status; a refused step leaves the last step's contact events in place.
- **Breaking:** `m2Body_SetTargetTransform` returns `m2Result` and is marked `M2_NODISCARD` ([#195](https://github.com/Rawframe-Project/maul2d/pull/195)). It returns `m2_errorStale` for a stale id and `m2_errorInvalid` for a static body or a bad pose. For a `dt` outside `M2_MIN_STEP` to `M2_STEP_LIMIT`, it returns `m2_errorLimit` and counts a misuse. For a pose too far to reach within `M2_SPEED_LIMIT` in one step, it returns `m2_errorLimit` and counts no misuse, since a correct program can meet that.
- **Breaking:** the `m2Counters` and `m2Profile` fields take the family's names, as in maul3d ([#203](https://github.com/Rawframe-Project/maul2d/pull/203)). A count ends in `Count`, work lost without telling the caller in `Dropped`, and calls refused with a status in `Refused`:

  | Old name | New name |
  |---|---|
  | `bodies` | `bodyCount` |
  | `awakeBodies` | `awakeCount` |
  | `shapes` | `shapeCount` |
  | `joints` | `jointCount` |
  | `pairs` | `contactCount` |
  | `touchingPairs` | `touchingCount` |
  | `constraints` | `constraintCount` |
  | `graphColors` | `colorCount` |
  | `overflowConstraints` | `overflowCount` |
  | `pairOverflow` | `pairsDropped` |
  | `particlePairOverflow` | `particlePairsDropped` |
  | `particleBodyOverflow` | `particleBodyContactsDropped` |
  | `particlePoolFull` | `particleCreatesRefused` |
  | `misuse` | `misuseCount` |
  | `m2Profile.stepMs` | `m2Profile.step` |
  | `m2Profile.pairsMs` | `m2Profile.broadphase` |
  | `m2Profile.contactsMs` | `m2Profile.narrowphase` |
  | `m2Profile.solveMs` | `m2Profile.solve` |
  | `m2Profile.sleepMs` | `m2Profile.sleep` |

  `stepCount` keeps its name, and the profile is still in milliseconds. `awakeCount` now counts only enabled, awake dynamic bodies. `awakeBodies` also counted static, kinematic and disabled bodies, which never sleep.
- **Breaking:** the buoyancy volume is a water volume, as in maul3d, so its name no longer suggests the particle fluids ([#199](https://github.com/Rawframe-Project/maul2d/pull/199)). Every `m2FluidVolume` name is now `m2WaterVolume`: the id, `m2_nullWaterVolumeId`, the def, `m2DefaultWaterVolumeDef`, the create and destroy calls and `m2WaterVolume_*`. `m2WorldDef.fluidVolumeCapacity` is `waterVolumeCapacity`. `m2WaterVolumeDef` takes its box as `bounds`, an `m2WorldAabb`, in place of `regionLower` and `regionUpper`. `m2WorldAabb` is now declared in `core_math.h`.
- **Breaking:** `m2CreateWaterVolume` refuses a box without area, with `m2_errorInvalid` and one misuse ([#201](https://github.com/Rawframe-Project/maul2d/pull/201)). A box with area has its upper corner above the lower on both axes; a volume without one could never act. The default def's box is one point at the origin, so set `bounds` before creating.
- **Breaking:** `m2BodyType`, `m2JointType` and `m2ShapeType` are `int32_t` typedefs, and `m2ParticleFlags` is a `uint32_t` typedef, each with its constants in an anonymous enum ([#184](https://github.com/Rawframe-Project/maul2d/pull/184)). Their sizes no longer depend on the compiler. Code that names `enum m2BodyType` and the like uses the typedef. The constants keep their names and values. `m2ParticleDef.flags` is an `m2ParticleFlags`, and `m2Particle_GetFlags` returns one. `m2IsCpuBackendSupported` returns `bool`, and `m2Hash64` takes an `int64_t` byte count.
- **Breaking:** a call that fails clears its outputs, by the family rule:
  - Refused list reads zero the caller's array over its whole capacity, instead of leaving it as it was ([#183](https://github.com/Rawframe-Project/maul2d/pull/183)). These are the id lists, `m2Shape_GetSensorOverlaps`, `m2World_GetContactData`, the overlap and cast-all queries, `m2World_CollideMover` and `m2World_OverlapParticlesAabb`. A read that succeeds still writes only the items it reports.
  - A failed `m2World_Snapshot` zeroes its buffer over its capacity, `m2_errorCapacity` included ([#183](https://github.com/Rawframe-Project/maul2d/pull/183)). A ring of snapshot buffers sizes each one with `m2World_GetSnapshotSize` first, or snapshots into a spare and swaps it in on success.
  - The closest casts (`m2World_CastRayClosest`, `m2World_CastCircleClosest`, `m2World_CastCapsuleClosest`, `m2World_CastPolygonClosest`) and `m2Shape_CastRay` zero `hitOut`, with the null shape id, on a miss and on a refusal ([#166](https://github.com/Rawframe-Project/maul2d/pull/166)). A program that kept an earlier hit in `hitOut` across a miss keeps its own copy.
  - A call that the world's own host code makes, and that is refused with `m2_errorBusy`, leaves its count as it was. This covers `m2Body_Shatter`'s `countOut` ([#173](https://github.com/Rawframe-Project/maul2d/pull/173)), `m2World_StopJournal`'s `bytesOut` ([#178](https://github.com/Rawframe-Project/maul2d/pull/178)) and `m2CreateParticlesInPolygon`'s `countOut` ([#179](https://github.com/Rawframe-Project/maul2d/pull/179)). Such a call with a null count returns `m2_errorBusy` instead of `m2_errorInvalid`.
  - `m2Body_Shatter` fills `bodiesOut` with null ids on every failure, a null `countOut` included ([#173](https://github.com/Rawframe-Project/maul2d/pull/173)).
- **Breaking:** `m2Shape_GetSensorOverlaps` on a live shape that is not a sensor counts one misuse and zeroes the array over its capacity, as for a stale id ([#225](https://github.com/Rawframe-Project/maul2d/pull/225)).
- `m2World_OverlapParticlesAabb` refuses an inverted box, with one misuse and a zeroed list, as `m2World_OverlapAabb` already did ([#201](https://github.com/Rawframe-Project/maul2d/pull/201)). A flat or one-point box is still a fair query.
- Results and formats: the same calls step to the same bits as on 0.8.0, and no golden value moves. The snapshot (version 7) and journal tape (version 8) formats are unchanged. As before 1.0.0, 0.9.0 reads only its own snapshots and tapes, and refuses 0.8.0's with `m2_errorVersion`.

### Removed

- **Breaking:** `m2MinF`, `m2MaxF`, `m2AbsF`, `m2ClampF` and `m2UnwindAngle` are no longer in the public headers ([#197](https://github.com/Rawframe-Project/maul2d/pull/197)). A program uses its own min, max and abs. `m2MakeRot` still maps any angle into [-pi, pi]. `core_math.h` no longer pulls `<xmmintrin.h>` or `<arm_neon.h>` into a program built with MSVC.

### Fixed

- `m2DestroyWorld` no longer crashes when the allocator's free hook reads the world back ([#209](https://github.com/Rawframe-Project/maul2d/pull/209)). The world is emptied before its first pool is freed, so the hook finds every id stale and every list empty.
- `m2World_ReplayJournal` refuses a tape with `m2_errorFormat` when one of its void calls is refused ([#217](https://github.com/Rawframe-Project/maul2d/pull/217)). Before, it skipped the call and returned `m2_success`. Examples are a velocity edited to NaN and a step edited to a `dt` of 0. No tape a recording wrote is affected.
- `m2CreateParticle` and `m2CreateParticlesInPolygon` refuse particle flags with a bit the library does not define, with `m2_errorInvalid` and one misuse ([#215](https://github.com/Rawframe-Project/maul2d/pull/215)). A restore refuses undefined bits in particle flags, joint flags and motion locks with `m2_errorFormat`.
- `m2CreateMouseJoint` counts no misuse when it refuses a target too far from body B, and returns `m2_errorLimit` at any rotation of B ([#195](https://github.com/Rawframe-Project/maul2d/pull/195)). Before, a target past the float range with B turned exactly a quarter returned `m2_errorInvalid`; ordinary targets were never affected.
- `m2Body_GetLocalPointVelocity` counts one misuse for a stale id instead of two ([#192](https://github.com/Rawframe-Project/maul2d/pull/192)).
- `m2CreateWorld` refuses, with `m2_errorCapacity` and before allocating anything, a `jointCapacity` above 1,073,741,823. Above that, the joint edge count wrapped 32 bits ([#187](https://github.com/Rawframe-Project/maul2d/pull/187)).
- `m2World_Hash` covers a pool's generations in a world with more than 536,870,911 slots in that pool ([#184](https://github.com/Rawframe-Project/maul2d/pull/184)). Above that, the pool's byte count overflowed 32 bits and its generations dropped out of the hash.
- The dropped-work counters stop at `INT32_MAX` instead of overflowing ([#189](https://github.com/Rawframe-Project/maul2d/pull/189)). Worlds with more than 2^30 bodies or water volumes no longer overflow in the hash, the free rings or the restore check.

## [0.8.0](https://github.com/Rawframe-Project/maul2d/compare/v0.7.0...v0.8.0) (2026-10-29)

This release renames the API by the Maul family's naming rule, which maul3d follows too. Every change is a rename, so a program builds again once it uses the new names below, and nothing it computes changes.

### Changed

- **Breaking:** these are renamed, with their parameters and meaning unchanged ([#159](https://github.com/Rawframe-Project/maul2d/pull/159)):

  | Old name | New name |
  |---|---|
  | `m2World_ShatterBody` | `m2Body_Shatter` |
  | `m2World_SnapshotSize` | `m2World_GetSnapshotSize` |
  | `m2TaskFn` | `m2TaskFunction` |
  | `m2EnqueueTaskFn` | `m2EnqueueTaskFunction` |
  | `m2FinishTaskFn` | `m2FinishTaskFunction` |
  | `m2ResultName` | `m2GetResultName` |
  | `m2CpuSupportsBackend` | `m2IsCpuBackendSupported` |

  The `m2WorldDef` fields `enqueueTask` and `finishTask` keep their names.
- **Breaking:** the body switches are named as in maul3d ([#159](https://github.com/Rawframe-Project/maul2d/pull/159)). A body switched on and off as a whole is `m2Body_Enable` and `m2Body_IsEnabled`, and a bullet is a part switched on and off, `m2Body_EnableBullet` and `m2Body_IsBulletEnabled`:

  | Old name | New name |
  |---|---|
  | `m2Body_SetEnabled` | `m2Body_Enable` |
  | `m2BodyDef.isEnabled` | `m2BodyDef.enable` |
  | `m2Body_SetBullet` | `m2Body_EnableBullet` |
  | `m2Body_IsBullet` | `m2Body_IsBulletEnabled` |
  | `m2BodyDef.isBullet` | `m2BodyDef.enableBullet` |

  `m2Body_IsEnabled` keeps its name.
- **Breaking:** the shape geometry getters each read one shape type and refuse every other, so they name it ([#162](https://github.com/Rawframe-Project/maul2d/pull/162)):

  | Old name | New name |
  |---|---|
  | `m2Shape_GetCircle` | `m2CircleShape_GetCircle` |
  | `m2Shape_GetCapsule` | `m2CapsuleShape_GetCapsule` |
  | `m2Shape_GetPolygon` | `m2PolygonShape_GetPolygon` |
  | `m2Shape_GetSegment` | `m2SegmentShape_GetSegment` |
  | `m2Shape_GetChainSegment` | `m2ChainSegmentShape_GetChainSegment` |

  `m2Shape_SetCircle` and the other geometry setters keep their names: they take a shape of any type and change it.
- The arrays the list calls fill are named with `Out` in the headers (`idsOut`, `hitsOut`, `planesOut`, `overlapsOut`, `dataOut`, `piecesOut`, and `bufferOut` for `m2World_Snapshot`). No call changes.
- Results and formats: the same calls, renamed, step to the same bits as on 0.7.0, and no golden value moves. The snapshot (version 7) and journal tape (version 8) formats are unchanged, but as before 1.0.0, 0.8.0 reads only its own snapshots and tapes and refuses 0.7.0's with `m2_errorVersion`.

## [0.7.0](https://github.com/Rawframe-Project/maul2d/compare/v0.6.0...v0.7.0) (2026-10-28)

This release ends the API audit before 1.0.0. Every change is a rename or a new parameter order, so a program builds again once it follows the items below, and nothing it computes changes.

### Changed

- **Breaking:** the list queries take their filter before what they write, so each one ends with its filter, its array and the array's capacity ([#153](https://github.com/Rawframe-Project/maul2d/pull/153)).
  - `m2World_CastRayAll`, `m2World_CastCircleAll`, `m2World_CastCapsuleAll`, `m2World_CastPolygonAll`, `m2World_OverlapCircle`, `m2World_OverlapCapsule`, `m2World_OverlapPolygon`, `m2World_OverlapAabb` and `m2World_CollideMover` take `(world, ..., filter, out, capacity)`. The filter used to come last.
  - Move the `m2QueryFilter` argument from the end to just before the output array. A call left in the old order no longer compiles.
- **Breaking:** these are renamed, with their meaning unchanged ([#149](https://github.com/Rawframe-Project/maul2d/pull/149), [#150](https://github.com/Rawframe-Project/maul2d/pull/150), [#151](https://github.com/Rawframe-Project/maul2d/pull/151)):

  | Old name | New name |
  |---|---|
  | `M2_MOVER_PLANES` | `M2_MAX_MOVER_PLANES` |
  | `m2RatchetJointDef.ratchet` | `m2RatchetJointDef.toothAngle` |
  | `m2RatchetJoint_GetRatchet` | `m2RatchetJoint_GetToothAngle` |
  | `maxMotorTorque` (revolute and wheel defs) | `maxMotorEffort` |
  | `maxMotorForce` (prismatic def) | `maxMotorEffort` |
  | `m2Joint_SetMaxMotor` | `m2Joint_SetMaxMotorEffort` |
  | `m2Joint_GetMaxMotor` | `m2Joint_GetMaxMotorEffort` |

  A motor's `maxMotorEffort` is still a torque on revolute and wheel joints and a force on prismatic joints.
- Results and formats: the same calls, renamed and reordered, step to the same bits as on 0.6.0, and no golden value moves. The snapshot (version 7) and journal tape (version 8) formats are unchanged, but as before 1.0.0, 0.7.0 reads only its own snapshots and tapes and refuses 0.6.0's with `m2_errorVersion`.

## [0.6.0](https://github.com/Rawframe-Project/maul2d/compare/v0.5.0...v0.6.0) (2026-10-28)

This release settles most of the API before 1.0.0, so nearly every program needs changes to build against it. Each **Breaking** item says what to change.

### Added

- Three new statuses: `m2_errorFormat` (-8), `m2_errorLimit` (-9) and `m2_errorBusy` (-10), named by `m2ResultName` ([#133](https://github.com/Rawframe-Project/maul2d/pull/133)).
- Every fixed bound a call checks is now a public constant. `M2_MAX_*` is a count, `M2_*_LIMIT` a magnitude and `M2_MIN_*` a floor. New ones: `M2_MAX_OUTLINE_POINTS` and `M2_MAX_SHATTER_PIECES` (64 each), `M2_MAX_HULL_POINTS` (256), `M2_MAX_FILL_COLUMNS` (256) and `M2_MIN_PARTICLE_RADIUS` (0.02 m) ([#133](https://github.com/Rawframe-Project/maul2d/pull/133), [#141](https://github.com/Rawframe-Project/maul2d/pull/141)).
- Particles are created from a def like every other object: `m2ParticleDef` and `m2DefaultParticleDef` ([#109](https://github.com/Rawframe-Project/maul2d/pull/109)).
- New calls ([#98](https://github.com/Rawframe-Project/maul2d/pull/98), [#114](https://github.com/Rawframe-Project/maul2d/pull/114), [#123](https://github.com/Rawframe-Project/maul2d/pull/123)):
  - `m2Joint_EnableConnectedCollision` changes a live joint's connected collision;
  - `m2Joint_EnableSpring` turns a distance, wheel or revolute spring on or off;
  - `m2Chain_IsLoop` reads a chain's kind;
  - `m2DistanceJoint_GetLengthRange` reads what `m2DistanceJoint_SetLengthRange` sets;
  - `m2Joint_SetConstraintHertz` and `m2Joint_SetConstraintDampingRatio`, with their getters, soften the rows that hold a revolute, prismatic, gear, pulley or ratchet joint together;
  - `m2WeldJoint_SetLinearSpringHertz`, `SetLinearSpringDampingRatio`, `SetAngularSpringHertz` and `SetAngularSpringDampingRatio`, with their getters, tune a weld's two springs;
  - a motor joint's drive can change while the world runs.

### Changed

- **Breaking:** refusals return the family's statuses ([#133](https://github.com/Rawframe-Project/maul2d/pull/133)):
  - a writer called from host code the world is running (a task hook, a debug draw callback, the allocator) returns `m2_errorBusy`, not `m2_errorState`;
  - bad snapshot and tape bytes, a world of another shape included, return `m2_errorFormat`, not `m2_errorInvalid`, and count no misuse;
  - a value past a published bound, infinity included, returns `m2_errorLimit`, not `m2_errorInvalid`;
  - a NaN, or a value outside its parameter's documented range, is still `m2_errorInvalid`.
  Code that compares a status with `m2_errorInvalid` or `m2_errorState` needs the new cases.
- **Breaking:** bounds are renamed, with their values unchanged ([#133](https://github.com/Rawframe-Project/maul2d/pull/133)):

  | Old name | New name |
  |---|---|
  | `M2_HUGE` | `M2_LOCAL_LIMIT` |
  | `M2_MAX_SPEED` | `M2_SPEED_LIMIT` |
  | `M2_MAX_ACCELERATION` | `M2_ACCEL_LIMIT` |
  | `M2_MAX_GRAVITY_SCALE` | `M2_GRAVITY_SCALE_LIMIT` |
  | `M2_MAX_RATE` | `M2_RATE_LIMIT` |
  | `M2_MAX_COEFFICIENT` | `M2_COEFFICIENT_LIMIT` |
  | `M2_MAX_DENSITY` | `M2_DENSITY_LIMIT` |
  | `M2_MAX_RATIO` | `M2_RATIO_LIMIT` |
  | `M2_MAX_MASS` | `M2_MASS_LIMIT` |
  | `M2_MAX_INERTIA` | `M2_INERTIA_LIMIT` |
  | `M2_MAX_FORCE` | `M2_FORCE_LIMIT` |
  | `M2_MIN_TIME_STEP` | `M2_MIN_STEP` |
  | `M2_MAX_TIME_STEP` | `M2_STEP_LIMIT` |
  | `M2_MAX_ANGLE` | `M2_ANGLE_LIMIT` |
  | `M2_JOINT_REACH` | `M2_REACH_LIMIT` |
- **Breaking:** joints use one spring and constraint vocabulary ([#123](https://github.com/Rawframe-Project/maul2d/pull/123)).
  - Rename the def fields:
    - `hertz` and `dampingRatio` become `springHertz` and `springDampingRatio` on distance, wheel, motor and mouse joints;
    - they become `constraintHertz` and `constraintDampingRatio` on revolute and prismatic joints;
    - weld `linearHertz`, `linearDampingRatio`, `angularHertz` and `angularDampingRatio` become `linearSpringHertz`, `linearSpringDampingRatio`, `angularSpringHertz` and `angularSpringDampingRatio`.
  - A distance joint is a spring only with `enableSpring` on, and is a rigid rod with it off. A revolute joint's angular spring now needs the def's new `enableSpring`. Turn `enableSpring` on wherever a spring used to be on through its hertz alone.
  - `m2Joint_SetSpringHertz` and `m2Joint_SetSpringDampingRatio` set a revolute joint's spring, not its pin, and refuse prismatic, weld, gear, pulley and ratchet joints. Use `m2Joint_SetConstraintHertz` and `m2Joint_SetConstraintDampingRatio` for the pin.
- **Breaking:** one cast hit type ([#121](https://github.com/Rawframe-Project/maul2d/pull/121)).
  - `m2CastHit` replaces `m2RayCastResult` and `m2RayHit`, and has no hit flag.
  - `m2World_CastRayClosest`, `m2Shape_CastRay`, `m2World_CastCircleClosest`, `m2World_CastCapsuleClosest` and `m2World_CastPolygonClosest` return `bool` and write the hit through a new last parameter, `m2CastHit* hitOut`. A miss leaves `hitOut` as it was, and a null `hitOut` counts one misuse.
  - The casts that list every hit fill `m2CastHit` arrays.
- **Breaking:** sensor events have their own types, `m2SensorBeginEvent` and `m2SensorEndEvent`: {`sensorShapeId`, `visitorShapeId`, `step`} ([#125](https://github.com/Rawframe-Project/maul2d/pull/125)).
  - Read the sensor and the visitor directly, instead of testing both shapes of a contact pair.
  - A sensor begin no longer carries a normal, contact points or an approach speed.
- **Breaking:** snapshot and journal sizes are `int64_t` ([#127](https://github.com/Rawframe-Project/maul2d/pull/127)).
  - `m2World_SnapshotSize` and `m2World_GetJournalBaseSize` return it.
  - `m2World_Snapshot`, `m2World_Restore`, `m2World_StartJournal`, `m2World_StopJournal` and `m2World_ReplayJournal` take `int64_t` sizes and `int64_t*` outputs.
  - `M2_MAX_SNAPSHOT_BYTES` is gone, and `m2CreateWorld` no longer refuses a large world for its snapshot size. The one exception is a 32-bit target where a `size_t` cannot hold the size.
- **Breaking:** particles are created like other objects ([#109](https://github.com/Rawframe-Project/maul2d/pull/109)).
  - `m2CreateParticle` replaces `m2World_EmitParticle`.
  - `m2CreateParticlesInPolygon` replaces `m2World_FillPolygonWithParticles`. It returns `m2Result` and reports its count through `countOut`.
  - A fill the pool cuts short keeps what it made and returns `m2_errorCapacity`.
- **Breaking:** names follow one rule ([#114](https://github.com/Rawframe-Project/maul2d/pull/114), [#119](https://github.com/Rawframe-Project/maul2d/pull/119), [#98](https://github.com/Rawframe-Project/maul2d/pull/98), [#100](https://github.com/Rawframe-Project/maul2d/pull/100)):
  - `m2WorldDef.enableSleeping` becomes `enableSleep`, with `m2World_EnableSleep` and `m2World_IsSleepEnabled`;
  - every joint def's `collideConnected` becomes `enableConnectedCollision`, and `m2Joint_GetCollideConnected` becomes `m2Joint_IsConnectedCollisionEnabled`;
  - `m2Body_SetEnabled(world, body, bool)` replaces `m2Body_Enable` and `m2Body_Disable`;
  - `m2AabbResult` becomes `m2WorldAabb`, and `m2World_OverlapAabb` and `m2World_OverlapParticlesAabb` take one `m2WorldAabb` instead of two corners;
  - `m2Joint_GetLength` becomes `m2DistanceJoint_GetLength`, and `m2Joint_GetLimits` no longer reads a distance joint;
  - `m2Body_GetRotationalInertia` becomes `m2Body_GetCentralInertia`, and `m2Body_GetMass` moves to `maul2d/body.h`.
- **Breaking:** a pool sized 0 is full from the start ([#143](https://github.com/Rawframe-Project/maul2d/pull/143), [#117](https://github.com/Rawframe-Project/maul2d/pull/117)).
  - `m2CreateParticle`, `m2CreateParticlesInPolygon` and `m2CreateFluidVolume` return `m2_errorCapacity` and count no misuse in a world whose pool for them is sized 0. They used to return `m2_errorInvalid`.
  - `m2CreateChain` returns `m2_errorCapacity` when the shape pool cuts a chain short. `chainOut` still names the shorter chain.
- **Breaking:** `m2ComputeHull` hulls the whole cloud, up to `M2_MAX_HULL_POINTS` points. It returns `m2_errorLimit` for a larger cloud, or for one whose hull has more than `M2_MAX_POLYGON_VERTICES` vertices ([#141](https://github.com/Rawframe-Project/maul2d/pull/141)).
- **Breaking:** both formats change, so 0.6.0 refuses the snapshots and tapes of 0.5.0 with `m2_errorVersion`.
  - **Snapshot version 7.** The header holds the world's particle radius, and a snapshot restores only into a world with the same capacities and particle radius ([#105](https://github.com/Rawframe-Project/maul2d/pull/105)). Each chain's loop flag is part of the state ([#114](https://github.com/Rawframe-Project/maul2d/pull/114)).
  - **Journal tape version 8.** The header is 24 bytes and a restore record's size is 64 bits ([#127](https://github.com/Rawframe-Project/maul2d/pull/127)). The body and revolute records follow their new defs ([#100](https://github.com/Rawframe-Project/maul2d/pull/100), [#123](https://github.com/Rawframe-Project/maul2d/pull/123)).
- Results: a program that makes the same calls, with the renames above and `enableSpring` turned on wherever a spring was on, steps its bodies, contacts and particles to the same bits as on 0.5.0. Only the fixes below change results. `m2World_Hash` covers each joint's spring switch, so a world whose joints now turn `enableSpring` on hashes differently from 0.5.0, even though it steps the same.

### Removed

- **Breaking:** these have no replacement under the old name:
  - `m2BodyDef.fixedRotation`, `m2Body_SetFixedRotation` and `m2Body_IsFixedRotation`: lock rotation with `m2MotionLocks.angularZ` ([#100](https://github.com/Rawframe-Project/maul2d/pull/100));
  - `m2Joint_GetHertz`, `m2Joint_GetDampingRatio`, `m2Joint_GetAngularHertz` and `m2Joint_GetAngularDampingRatio`: use the `m2Joint_GetSpring*` calls ([#98](https://github.com/Rawframe-Project/maul2d/pull/98));
  - `m2Joint_SetAngularSpringHertz`, `m2Joint_SetAngularSpringDampingRatio` and their getters: use `m2Joint_SetSpringHertz` on a revolute and `m2WeldJoint_SetAngularSpringHertz` on a weld ([#123](https://github.com/Rawframe-Project/maul2d/pull/123));
  - `m2DistanceJoint_IsSpringEnabled`: use `m2Joint_IsSpringEnabled` ([#114](https://github.com/Rawframe-Project/maul2d/pull/114)).

### Fixed

- A bullet whose only shapes are segments or chain segments no longer passes through thin walls. Such a bullet's results change ([#137](https://github.com/Rawframe-Project/maul2d/pull/137)).
- Circle, capsule and rounded polygon casts give the right hit far from the origin and for very long rays, from about 1e9 m. They used to hit the center line, or report a hit at the ray's origin. A ray starting on a circle's surface hits at a fraction of 0, never slightly below it ([#138](https://github.com/Rawframe-Project/maul2d/pull/138), [#140](https://github.com/Rawframe-Project/maul2d/pull/140)).
- `m2ComputeHull` no longer ignores every point after the eighth ([#141](https://github.com/Rawframe-Project/maul2d/pull/141)).
- A particle spring or elastic triad whose ends are farther apart than `M2_REACH_LIMIT` stays finite, by treating the ends as that far apart. Before, it made the world's particle state non-finite. Nearer links keep their results ([#105](https://github.com/Rawframe-Project/maul2d/pull/105)).

### Security

- Recording a create, a particle fill or a shatter no longer writes bytes of the caller's memory into the journal tape. A def's padding and a polygon's normals and unused slots used to reach the tape, so two recordings of the same calls could differ. Every recorded def and polygon is now copied field by field ([#107](https://github.com/Rawframe-Project/maul2d/pull/107), [#116](https://github.com/Rawframe-Project/maul2d/pull/116)).
- A particle fill, or the replay of a tape carrying one, no longer hangs on a huge polygon. The fill checks its polygon as a shape's and bounds its rows ([#102](https://github.com/Rawframe-Project/maul2d/pull/102)).
- A snapshot whose spring rest lengths or triad corners lie outside what a fill makes is refused with `m2_errorFormat`, before it changes anything ([#105](https://github.com/Rawframe-Project/maul2d/pull/105)).

## [0.5.0](https://github.com/Rawframe-Project/maul2d/compare/v0.4.0...v0.5.0) (2026-10-27)

### Changed

- **Breaking:** `m2CreateWorld` refuses with `m2_errorCapacity` a definition whose world would snapshot to more than `M2_MAX_SNAPSHOT_BYTES` (1,073,741,801 bytes, about 840,000 shape slots), before it allocates anything. Every world within that size snapshots, restores and records a journal ([#92](https://github.com/Rawframe-Project/maul2d/pull/92)).

- No simulation result changes. The snapshot (version 6) and journal tape (version 7) formats are unchanged; as before 1.0.0, 0.5.0 reads only its own snapshots and tapes and refuses 0.4.0's with `m2_errorVersion`.

### Fixed

- A world's snapshot, restore and journal sizes are computed in 64 bits, and a snapshot is measured with the same per-array sizes the snapshot walk writes and the restore reads, so very large worlds no longer get a wrong size ([#92](https://github.com/Rawframe-Project/maul2d/pull/92)).
- `m2Shape_GetSensorOverlaps` and `m2World_GetContactData` measure with a null array at any capacity, as documented; a null array with a capacity above 0 used to crash ([#95](https://github.com/Rawframe-Project/maul2d/pull/95)).

## [0.4.0](https://github.com/Rawframe-Project/maul2d/compare/v0.3.0...v0.4.0) (2026-10-26)

### Changed

- **Breaking: snapshots and journal tapes are read only by the release
  that wrote them.** Both formats now start with the same 16 bytes as
  maul3d's: a magic, the writer's `M2_ABI_VERSION`, the format's own
  version and the header's size. Bytes from another release, another
  format version or another build are refused with `m2_errorVersion`
  instead of `m2_errorInvalid`, and so is a tape that starts with another
  release's snapshot. Before 1.0.0 every release is its own ABI version
  ([#65](https://github.com/Rawframe-Project/maul2d/pull/65)).
- **Breaking: the snapshot format is version 6.** It starts with the new
  prefix, and its magic is stored so that a hex dump reads `M2SN`. A
  snapshot written by an earlier release is refused
  ([#65](https://github.com/Rawframe-Project/maul2d/pull/65),
  [#76](https://github.com/Rawframe-Project/maul2d/pull/76)).
- **Breaking: the journal tape format is version 7.** It starts with the
  new prefix, its magic reads `M2JN` in a hex dump, and its
  set-mass-data record carries the inertia about the center of mass. A
  tape written by an earlier release is refused
  ([#65](https://github.com/Rawframe-Project/maul2d/pull/65),
  [#76](https://github.com/Rawframe-Project/maul2d/pull/76),
  [#80](https://github.com/Rawframe-Project/maul2d/pull/80)).
- **Breaking: `m2MassData` takes the inertia about the center of mass.**
  `centralInertia` replaces `rotationalInertia`, which was the inertia
  about the body origin, in `m2Body_SetMassData` and
  `m2Body_GetMassData`. Pass the inertia about the centroid, as most
  formulas give it (a disc's is m r^2 / 2), and drop any parallel-axis
  shift. A small inertia beside a far center is now kept as given: a
  1 kg body with its center 1 m from its origin and a central inertia of
  1e-10 used to read back as unable to turn
  ([#80](https://github.com/Rawframe-Project/maul2d/pull/80)).
- **Breaking on 32-bit x86: the public structs lay out as on x86-64.**
  Every 64-bit member of a public struct (a position's coordinates,
  `userData`, the filter bits, the event steps, the counters) is 8-byte
  aligned through `M2_ALIGN8`, so a program built against the old
  headers on 32-bit x86 must be rebuilt. Other targets keep their layout
  ([#78](https://github.com/Rawframe-Project/maul2d/pull/78)).
- The mouse joint pulls with a spring of the body's own mass, equally
  hard in every direction, with stiffness mass (2 pi hertz)^2. A body
  gripped at its center feels the same pull as before; gripped off its
  center, it is no longer slack across the arm
  ([#79](https://github.com/Rawframe-Project/maul2d/pull/79)).

### Fixed

- 32-bit x86 builds and gives the same bits as every other target. It
  did not build, and its tapes would have differed from x86-64's. GCC 14
  and Clang 20 on 32-bit x86 are now CI cells
  ([#78](https://github.com/Rawframe-Project/maul2d/pull/78)).
- A joint that pins a point on a long arm against a small inertia holds
  it. A 1 kg ball of radius 5 cm on a 1 m revolute pendulum flew about
  760 m within 5 s. The joints now build their point mass from the arms
  each substep reaches, in double, so the revolute and motor joints hold
  a 1 kg body by a point 1 m from its center within 1 cm while its mass
  times arm squared over inertia is up to 1e7
  ([#70](https://github.com/Rawframe-Project/maul2d/pull/70)). With its
  inertia stated about the center, the motor joint holds such a body up
  to 1e8 ([#80](https://github.com/Rawframe-Project/maul2d/pull/80)).
- A rigid weld holds a long arm within 0.25 mm up to a ratio of 1e8: it
  solves its point and its angle together, where solving them in turn
  let the anchor sag 1 cm at a ratio of 100 and more than 1 m from 1e4
  on. The mouse joint no longer throws such a body: from a ratio of 1e4
  on it flung it 90 to 155 m, and now holds it within 7 mm up to 1e7
  ([#79](https://github.com/Rawframe-Project/maul2d/pull/79)).
- A joint spring whose hertz is a subnormal float, with a damping ratio
  of 0, no longer turns every position it touches into NaN on the first
  step. Such a value is accepted by every def, setter and snapshot, and
  the bug was in every release since 0.1.0
  ([#72](https://github.com/Rawframe-Project/maul2d/pull/72)).
- `m2World_Restore` refuses a snapshot whose particle springs or triads
  join a dead particle, where it accepted it and left a world that
  `m2World_Validate` refuses
  ([#73](https://github.com/Rawframe-Project/maul2d/pull/73)).

## [0.3.0](https://github.com/Rawframe-Project/maul2d/releases/tag/v0.3.0) (2026-10-25)

### Changed

- **Breaking: the snapshot format is version 4.** Snapshots carry 32-bit
  slot generations and the particle and fluid volume pools' retired
  counts. A version 3 snapshot, or a tape that starts with one, is
  refused. A tape's records and header do not change, except the size of
  the snapshot it starts with, and the journal stays at version 4. The
  public ids, the API and the ABI do not change. Every golden hash
  moves, but only because the hash covers the wider generations: hashed
  at 16 bits, every world hash keeps its old value
  ([#61](https://github.com/Rawframe-Project/maul2d/pull/61)).

### Fixed

- A destroyed particle or fluid volume id no longer names a live object
  again after 65536 reuses of its slot. A fountain with 1000 particle
  slots emitting 1000 a second aliased the ids it held after about 18
  hours. Every pool now keeps 32-bit generations and retires a slot at
  its last one, so a pool of capacity n makes n × 2^32 objects over a
  world's life (about 136 years with 1000 slots at 1000 a second) where
  bodies, shapes, joints and chains used to run out after n × 65536. A
  restore keeps the pool's spent budget
  ([#61](https://github.com/Rawframe-Project/maul2d/pull/61)).

## [0.2.0](https://github.com/Rawframe-Project/maul2d/releases/tag/v0.2.0) (2026-10-25)

### Changed

- **Breaking:** `m2DecomposeOutline` refuses with `m2_errorInvalid`
  an outline whose pieces all fail validation, such as a triangle
  100 km long and 1 cm tall, where it returned `m2_success` with a
  count of 0. In both the fill and the measure call the count is left
  as it was, as for every refusal
  ([#53](https://github.com/Rawframe-Project/maul2d/pull/53)).
- On AVX2 the solver's min and max are one instruction each, with the
  same bits. The pyramid bench scenes run faster on GCC 14 (best of
  nine rounds in each of two runs: pyramid15 8.1 and 8.9 ms before, 7.6
  and 7.8 ms after; pyramid30 57.7 and 59.7 ms before, 49.7 and 54.5 ms
  after), and every bench hash is unchanged.
  The library is also built with SSE math on 32-bit x86 and the
  compiler's default trapping math, from the family's shared flags
  ([#56](https://github.com/Rawframe-Project/maul2d/pull/56)).

### Fixed

- `m2DecomposeOutline` refuses a clockwise outline far from the
  origin. Its winding test summed the area in float, so near 98304 m a
  small clockwise hexagon summed positive and split into two pieces.
  The area is now summed in double
  ([#53](https://github.com/Rawframe-Project/maul2d/pull/53)).
- Polygon validation accepts small polygons far from their body's
  origin. It summed the area for its thinness test in float, so
  `m2MakePolygon` refused every 0.25 m to 2 m box and right triangle at
  65536 m and 98304 m, most of them at 10000 m, and one at 1000 m.
  `m2ComputeHull`, the pieces of `m2DecomposeOutline`, the shape
  constructors, `m2Shape_SetPolygon`, `m2World_ShatterBody` and
  restore all go through the same check. The area is now summed in
  double, against the same threshold
  ([#53](https://github.com/Rawframe-Project/maul2d/pull/53)).
- A body woken and put back to sleep before a step end, by a long step
  that moves it or by a teleport followed by `m2Body_SetAwake(false)`,
  refreshes its contacts. It kept its old sleep streak, so its pairs
  kept the manifold from before the move: in the reproduction the
  contact points sat 0.4 m behind the box. The streak now starts from
  zero wherever a body is put to sleep
  ([#51](https://github.com/Rawframe-Project/maul2d/pull/51)).

## [0.1.1](https://github.com/Rawframe-Project/maul2d/releases/tag/v0.1.1) (2026-10-25)

### Fixed

- A static shape whose geometry a setter changes (`m2Shape_SetCircle`,
  `m2Shape_SetCapsule`, `m2Shape_SetPolygon`, `m2Shape_SetSegment`)
  collides over its new extent. Its broadphase box used to keep the old
  extent, so a ball dropped over the new part of a widened static box
  fell through it. On a dynamic body the box is refitted one step
  earlier than before, with the same result. The world hash differs
  from 0.1.0's after such a change, since the box is part of it
  ([#48](https://github.com/Rawframe-Project/maul2d/pull/48)).
- A restore holds each number that a def, a setter or a tape holds to
  a range to that same range, and checks each joint kind's own fields
  with that kind's validators. A snapshot from outside could restore
  values that turned the world invalid in its first step; such a
  snapshot is now refused, changes nothing and counts nothing. A
  snapshot a world writes still restores, and neither format version
  changes. Two solver paths could store an impulse one float past its
  limit; both now store the limit
  ([#45](https://github.com/Rawframe-Project/maul2d/pull/45)).
- A restore refuses a snapshot in which a shape of a static or sleeping
  body lies outside its broadphase box. Such a snapshot left the step,
  and the host's queries, finding the body where it was not. So that a
  world's own snapshots keep restoring, a body's boxes are refitted
  where it falls asleep, both in the step and in
  `m2Body_SetAwake(false)`. The world hash can therefore differ from
  0.1.0's when a body falls asleep past its box margin; in no golden
  scene does one
  ([#49](https://github.com/Rawframe-Project/maul2d/pull/49)).

## [0.1.0](https://github.com/Rawframe-Project/maul2d/releases/tag/v0.1.0) (2026-10-25)

### Changed

- **Breaking: the family API shape.** `m2World` is an opaque pointer,
  and `m2CreateWorld(def, &worldOut)` returns an `m2Result`. Every call
  on a world's objects takes the world first, and readers take
  `const m2World*`. Ids are `{index1, generation}`, with no world field.
  Creates, destroys, snapshots, restores, the journal calls and the
  polygon builders return an `m2Result` and write through `Out`
  parameters. The world table, `m2WorldId`, `m2World_IsValid`, the
  `*_GetWorld` getters, `m2SetAllocator`, `m2SetAssertHandler`,
  `m2LastResult`, `m2_errorConfig` and `m2WorldDef.workerCount` are
  removed. The allocator is part of `m2WorldDef`, which begins with its
  cookie and an ABI version that `m2CreateWorld` checks
  (`m2_errorVersion`). Worlds share nothing, so separate worlds may be
  created, stepped and destroyed on separate threads.
  ([#12](https://github.com/Rawframe-Project/maul2d/pull/12))
- **Breaking: misuse counting.** `m2Counters.misuse` counts the calling
  code's bugs: an invalid argument, a stale id, a writer called from
  host code. A stale id counts one misuse in every call, while a stale
  particle id counts nothing, since particles die on their own. Corrupt
  snapshot or tape bytes count nothing. Host code a replay runs (the
  task hooks and the allocator) counts like any other caller.
  Motor and limit calls on a joint without a motor or limit change
  nothing and count one misuse; for a distance joint, use
  `m2DistanceJoint_SetLengthRange`.
  ([#13](https://github.com/Rawframe-Project/maul2d/pull/13),
  [#14](https://github.com/Rawframe-Project/maul2d/pull/14),
  [#15](https://github.com/Rawframe-Project/maul2d/pull/15))
- **Breaking: ranges.** Defs, setters and tapes refuse values past the
  ranges in `base.h`, each listed in `docs/user/limits.md`: speeds up to
  1e5 m/s, masses from 1e-9 to 1e12 kg, time steps from 1e-6 to 10 s,
  `M2_JOINT_REACH` of 1e9 m, and the rest. These are the other refusals:
  - **Body-local lengths** beyond `M2_HUGE` (1e5 m) in shapes, chains,
    outlines and joint defs.
  - **Substeps:** more than `M2_MAX_SUBSTEPS` (64) in `m2World_Step`.
  - **Body defs** with a non-finite value, an unknown type, a negative
    damping or a zero rotation, and **world defs** with a non-finite
    gravity or particle setting.
  - **Velocities on a static body.**
  - **Negative dampings**, which used to be stored as 0.
  - **Mass data** whose fields do not fit together in
    `m2Body_SetMassData`.
  - **Outlines:** `m2DecomposeOutline` refuses an outline that touches
    itself, or one whose vertex comes within 0.005 m of an edge it does
    not end.

  ([#17](https://github.com/Rawframe-Project/maul2d/pull/17),
  [#22](https://github.com/Rawframe-Project/maul2d/pull/22),
  [#23](https://github.com/Rawframe-Project/maul2d/pull/23),
  [#24](https://github.com/Rawframe-Project/maul2d/pull/24),
  [#25](https://github.com/Rawframe-Project/maul2d/pull/25),
  [#26](https://github.com/Rawframe-Project/maul2d/pull/26),
  [#32](https://github.com/Rawframe-Project/maul2d/pull/32),
  [#34](https://github.com/Rawframe-Project/maul2d/pull/34),
  [#40](https://github.com/Rawframe-Project/maul2d/pull/40))
- **Breaking: what a restore or replay accepts.** `m2World_Restore`
  refuses a snapshot in any of these cases, and leaves the world as it
  was:
  - its arrays do not fit together (free queues, shape lists, owners,
    broadphase trees);
  - it holds shape geometry the world would not build;
  - its mass data is not what the body's shapes give it;
  - a body rotation in it is not of unit length.

  Replay refuses a tape record whose bool flags are not 0 or 1.
  Snapshots are format 3 and journal tapes format 4, so those written
  by 0.0.1 are refused.
  ([#23](https://github.com/Rawframe-Project/maul2d/pull/23),
  [#27](https://github.com/Rawframe-Project/maul2d/pull/27),
  [#29](https://github.com/Rawframe-Project/maul2d/pull/29),
  [#31](https://github.com/Rawframe-Project/maul2d/pull/31),
  [#39](https://github.com/Rawframe-Project/maul2d/pull/39))
- **Breaking: the world hash.** `m2World_Hash` and
  `m2World_GetHashParts` now also cover:
  - every setting the step reads;
  - the live slots, keyed by index;
  - the id pools;
  - the broadphase's fat boxes.

  So two worlds with the same hash step on to the same bits. Every
  hash value changes, and `m2WorldHashParts` gains a `volumes` part.
  Queries capped at a number of hits keep the lowest shape slots, so
  they choose the same shapes in every world that hashes the same.
  ([#37](https://github.com/Rawframe-Project/maul2d/pull/37),
  [#38](https://github.com/Rawframe-Project/maul2d/pull/38))
- **Breaking:** `m2World_ShatterBody` returns an `m2Result` and hands
  the count back through `countOut`, and `m2IsNormalizedRot` returns
  `bool`.
  ([#19](https://github.com/Rawframe-Project/maul2d/pull/19),
  [#20](https://github.com/Rawframe-Project/maul2d/pull/20))

### Added

- `m2DistanceJoint_IsSpringEnabled` reads a distance joint's spring
  toggle back.
  ([#21](https://github.com/Rawframe-Project/maul2d/pull/21))

### Fixed

- **The host's floating-point setting.** The library computes in its
  own setting (round to nearest, subnormals kept, every exception
  masked) on any host thread. A thread left in flush-to-zero,
  denormals-are-zero or another rounding mode therefore gets the same
  bits. Task hooks, draw callbacks and the allocator run in the host's
  own setting.
  ([#44](https://github.com/Rawframe-Project/maul2d/pull/44))
- **Saturation in the step.** Every velocity saturates at
  `M2_MAX_SPEED`, and every joint and contact impulse at
  `M2_IMPULSE_LIMIT`, and water and wind loads at `M2_MAX_FORCE`. A 2x2
  joint solve whose couplings would overflow solves its rows one at a
  time instead.
  ([#42](https://github.com/Rawframe-Project/maul2d/pull/42))
- **Far-apart joints.** A joint between two bodies far apart clamps
  its separation to `M2_JOINT_REACH`, where it used to leave NaN in the
  bodies.
  ([#35](https://github.com/Rawframe-Project/maul2d/pull/35))
- **Rotations.** Normalizing a rotation keeps its direction for any
  finite nonzero input. Very long, very short or infinite components
  used to give `{0, 0}`, NaN or the identity.
  ([#23](https://github.com/Rawframe-Project/maul2d/pull/23))
- **Far particles.** A particle far beyond the grid's reach no longer
  overflows its cell coordinate.
  ([#28](https://github.com/Rawframe-Project/maul2d/pull/28))
- **Polygons.** A created or set polygon is rebuilt from its vertices,
  so its normals are always the world's own.
  ([#31](https://github.com/Rawframe-Project/maul2d/pull/31))

## [0.0.1] - 2026-09-24

The first release of the reworked library.

### Added

- `m2Counters.pairOverflow`: body pairs dropped by the last pair
  update because the pair table was full. Dropping pairs used to be a
  debug-only assert.
- `bench/`: benchmark scenes that time Maul2D and pin their final
  world hashes in `bench/pins.txt`. CI fails when a pin moves.
- `MAUL2D_BUILD_SHARED` builds a shared library. Public functions
  carry the `M2_API` export macro and everything else is hidden.
- `test/hashes.txt` holds the expected determinism hashes, and
  `tools/check_hashes.py` compares a test run with them, so a change
  that moves a hash the same way on every platform is caught too.
- The library target requires C11 of its consumers through CMake, and
  a test compiles the umbrella header as C++ so the API stays usable
  from C++.
- Test for contacts past the last graph color (a plank carrying 40
  boxes).
- Test for the floating draft of a circle, a capsule and a rounded box
  at half the water's density.
- m2WorldDef.enableSleeping sets the sleep master switch at creation
  (default true), as in Maul3D.

### Changed

- The version history restarts at 0.0.1. Earlier numbered releases
  were withdrawn.
- Refusing a caller's input no longer asserts in debug builds.
  `M2_ASSERT` is kept for internal invariants; every refusal instead
  records its reason for `m2LastResult` and, for a stale or wrong-kind
  id, counts in `m2Counters.misuse`.
- The CMake options follow one family scheme: `MAUL2D_BUILD_TESTS`,
  `_BUILD_SAMPLES`, `_BUILD_BENCH`, `_BUILD_TOOLS`, `_BUILD_TESTBED`,
  `_BUILD_SHARED`, `_INSTALL`, `_WERROR`, `_SANITIZE`, `_TSAN` and
  `_COVERAGE`. Tests, samples, benchmarks and tools default to on only
  when the project is built on its own, not when it is added with
  `add_subdirectory`.
- Warnings are errors only with `MAUL2D_WERROR=ON` (CI turns it on),
  so a newer compiler no longer breaks a consumer's build.
- The CMake modules in `cmake/`, the package config template and the
  pkg-config template are shared with the sibling engine. The pkg-
  config file is relocatable and no longer lists a thread library the
  engine does not use.
- Every test suite uses the shared `test/test_harness.h` instead of
  its own copy of the check macro.
- CI is the family workflow shared with Maul3D: every test suite runs
  on every cell through CTest, hashes are compared across cells and
  with `test/hashes.txt`, and clang-tidy, the package consumer and a
  shared-library build are checked on every push. Releases ship Linux
  (x64 and arm64), macOS and Windows packages; the portable x64
  package is gone, build with `-DMAUL2D_SIMD=scalar` instead. The
  documentation site now carries the guide, the API reference and the
  changelog, and the browser testbed moves to `/testbed/`.
- The public `maul2d/math.h` header is now `maul2d/core_math.h`, so it
  can never shadow the C library's `math.h` when `include/maul2d`
  lands on an include path.
- The world's arrays are described once, in a table in
  `src/world_state.c`. Allocation, release, the snapshot walk and the
  memory footprint all read that table, so adding an array touches the
  struct and one table row instead of seven places.
  `m2World_MemoryBytes` now also counts the broadphase trees and the
  solver scratch.
- m2World_Step with a non-positive dt or fewer than one substep, and
  the joint parameter getters on a stale id, now refuse with
  m2_errorInvalid in every build instead of asserting in debug builds.
  A getter asked for a parameter its joint kind lacks refuses exactly
  once.
- The journal's op codes and payload structs live in one internal
  header shared by the recorders and replay, and replay dispatches
  through a command table instead of an 800-line switch. The wire
  format is unchanged.
- Each joint type lives in its own src/joint_<kind>.c: its def
  defaults, creation, type-specific API and solver rows, reached
  through a kind table instead of type switches. Joint types, joint
  flags and motion-lock bits are named constants. Results are bit-
  identical.
- m2World groups its 248 fields into per-subsystem blocks (bodies,
  shapes, joints, chains, particles, volumes, broadphase, contacts,
  solver scratch, events, recorder), and world_internal.h holds only
  that layout: cookies, kernels and helpers moved to their module
  headers, with new distance.h, island.h, ccd.h, buoyancy.h and
  query.h. maul2d/base.h includes <stdbool.h> like Maul3D's. Results
  are bit-identical.
- The step reads as its stages: m2World_Step and m2SolveStep hand
  their passes (the event window, hibernation, proxy refits, touch
  events, particle aging, velocity and position integration, joint
  breaks) to named functions. A length rule now holds functions to 80
  lines and source files to 1000: tools/check_lengths.py runs in CI,
  and the existing exceptions sit in tools/length-exceptions.txt with
  their reasons and a ceiling that may only shrink. Results are bit-
  identical.
- Comments no longer carry development-history markers (slice and rule
  codes, issue numbers, format versions); tools/check_comments.py
  enforces the conventions.md rule in CI next to the length rules.
- m2MakeRot and m2Atan2 are the engine's own: sine and cosine from a
  two-part pi/2 reduction and Taylor series, atan2 from an argument-
  halving identity and a Taylor series, accurate to about 4e-7 instead
  of the previous 2e-3. Every golden hash and bench pin was re-pinned
  (identical across gcc and clang, Release and Debug).
  docs/references.md lists the published sources behind the
  algorithms.
- The broadphase tree is rewritten: surface-area-guided insertion,
  strict AVL balance and moves that keep the proxy index without
  touching the free list. Every golden hash and bench pin is
  unchanged.
- Contact manifolds, ray casts, convex hulls, shape mass and the
  distance and shape cast kernels are rewritten from published sources
  (docs/references.md). Hashes and bench pins move; the pyramid bench
  settles exactly as before.
- Contact solver rewritten: one lane kernel runs every stage, and the
  graph-color overflow goes through the same kernel one constraint at
  a time instead of a separate scalar path. The soft push limit now
  applies to the scaled bias, so every contact pushes out at most 3
  m/s. Contact points alternate their solve order each substep, which
  removes most of the sideways drift of dropped stacks (the 30-row
  pyramid top drifted 8.6 cm, now 0.1 cm).
- Joint solver rewritten on scalar rows: each joint kind builds its
  rows (a Jacobian and a drive: rigid, held, spring or limit) from the
  pose the substep reached, and one row solver, a coupled-pair solver
  and a closed-form point pair serve all eleven kinds. Joint rows now
  follow the bodies' rotation within a step (arms, slide axes, rope
  directions and lengths), the distance and pulley ropes use their
  exact current length, and a singular coupled pair falls back to its
  rows one at a time instead of being skipped. Joint-heavy scenes run
  about 10% slower for now.
- The step reads as its stages: prepare, the substep (forces, warm
  start, biased solve, integrate, continuous, relax), then bounce,
  store and joint breaks; per-body integration split into velocity
  caps, locked axes and the pose update. Results are bit for bit
  unchanged.
- Particle neighbor pass rewritten (src/particle_pairs.c): particles
  sorted by cell are cut into one run per occupied cell, and each cell
  pairs with itself and the four cells ahead of it in key order. Pairs
  now come out cell by cell; the pair set is unchanged.
- Buoyancy volumes rewritten: a shape's immersion (area and centroid)
  comes from the exact circular segment or from clipping its outline
  at the surface; lift, drag and spin drag apply per body and volume.
- Particle model rewritten on double density relaxation (Clavet et al.
  2005) applied to velocities: density and near density from the pair
  weights q^2 and q^3, walls counting as neighbors; pressure above the
  rest density of the fill's square packing; cohesion below it and
  near pressure for tensile particles; powder spacing push; XSPH shear
  for viscous particles; approach damping linear and quadratic in the
  approach speed; shape-matched elastic triads and spring nets. Body
  contacts moved to particle_contacts.c. A tensile droplet now settles
  at the spacing where cohesion meets its near pressure.
- World def: particleTensilePressureStrength and
  particleTensileNormalStrength become particleCohesionStrength and
  particleNearPressureStrength; the default particlePressureStrength
  is 0.2 on the new pressure scale (water packs as densely as before).
- Mover kit redesigned: m2World_CollideMover fills m2MoverPlane
  entries; m2SolveMover returns the translation closest to the wish
  that no plane blocks, found exactly by trying the planes it may rest
  on, with a bitmask of the planes it rests on; m2ClipMoverVelocity
  strips the velocity pointing into those planes. m2CollisionPlane,
  pushLimit, m2SolvePlanes and m2ClipVector are gone.
- THIRD_PARTY.md now lists only the testbed's raylib: every kernel
  once adapted from Box2D, LiquidFun or Chipmunk2D has been replaced
  by the engine's own code, and a token-level similarity scan against
  those projects finds nothing beyond trivial shared idioms. (This
  was wrong: parts of some files still follow their code, see
  [#478](https://github.com/Rawframe-Project/maul2d/issues/478).) The
  README credits the published work in docs/references.md; comments
  and docs that measured the engine against another engine now state
  its own rules.
- Joint point pairs take their mass inverse once per step at the
  prepare arms instead of rebuilding and inverting it every pass
  (chain scenes about 7% faster), and the pose update runs the
  rotation helpers inline; the public m2MakeRot, m2MulRot,
  m2NormalizeRot and m2UnwindAngle are the same inline code, so
  rotations are bit for bit unchanged.
- m2Hash64 hashes eight bytes a round (xor, multiply by an odd
  constant, fold the high half) and the leftover bytes one at a time,
  instead of FNV-1a over every byte: about three times faster on a
  whole world. Every hash value changes; the golden hashes and bench
  pins are re-pinned, and gcc, clang and Debug agree.
- Public names follow the family rules: m2Aabb, m2AabbResult,
  m2World_OverlapAabb, m2World_OverlapParticlesAabb, m2Shape_GetAabb,
  m2Body_ComputeAabb and the drawAabbs flag spell the acronym as a
  word; m2Shape_CastRay, m2World_GetJournalBaseSize and
  m2World_GetHashParts lead with their verb; m2World_GetMemoryUsage
  returns an m2MemoryUsage, as in Maul3D. Forces and impulses take
  Maul3D's names: m2Body_ApplyForce and m2Body_ApplyLinearImpulse act
  at the center of mass, m2Body_ApplyForceAtPoint and
  m2Body_ApplyLinearImpulseAtPoint at a world point.
- m2SetAllocator takes Maul3D's hooks: alloc(size_t bytes, void*
  context) and free(memory, context) with one context pointer, both or
  neither (a half pair is refused). The alloc hook may return
  uninitialized memory; the engine zeroes it.
- Object ids carry their world's generation: the world field (was
  world0) holds the world slot in its low M2_WORLD_SLOT_BITS bits and
  the low bits of the world generation above them, so a world
  recycling a slot refuses the ids of the world before it. An id
  naming no live world now records m2_errorInvalid (it returned
  silently before). M2_EVENT_HASH and M2_JOURNAL_HASH, which digest
  raw ids, are re-pinned; gcc, clang and Debug agree.
- Collision and query filters are 64 bits wide, as in Maul3D:
  categoryBits and maskBits in m2ShapeDef, m2ChainDef, m2QueryFilter,
  m2ExplosionDef and m2Shape_SetFilter/GetFilter are uint64_t, and the
  default mask is UINT64_MAX. The journal records the wider fields, so
  M2_JOURNAL_HASH is re-pinned; gcc, clang and Debug agree.
- Lifetime functions follow the family form P + Create/Destroy +
  Object: m2CreateFluidVolume, m2DestroyFluidVolume and
  m2DestroyParticle (were m2World_CreateFluidVolume,
  m2World_DestroyFluidVolume and m2World_DestroyParticle).
- The snapshot header holds only the magic, the format version, a
  build configuration hash and the six world capacities, as in Maul3D.
  Step count, gravity, wind, the pair count and every pool cursor are
  state table rows, checked before any byte lands; a snapshot from
  another build is refused with m2_errorConfig. M2_JOURNAL_HASH, which
  covers the embedded snapshot, is re-pinned; gcc, clang and Debug
  agree.
- Shared code follows ADR 0004: src/hash.c holds the hash in both
  engines, src/simd.h and src/cpu.c are the same file in both once the
  prefix is renamed, and tools/check_family.py checks the shared files
  against the sibling repository (byte for byte, or after the rename
  for tools/family-renamed.txt) in the weekly CI job.
- src/simd.h gains the equality, division, square root and mask-and
  lanes Maul3D's kernel uses, so both engines carry one SIMD header.
- The README says no language bindings ship yet, and points to
  Maul3D's C# starter kit for the pattern; CI runs the bindings check
  where a repository has bindings.

### Removed

- `m2SetLastResult` from the public header. It was internal.
- The dual-backend harness and the `MAUL2D_BENCHMARKS` option, along
  with the performance comparison in the README that relied on them.
- `m2AssertFail` and the `M2_ASSERT` macro from the public header.
  They are internal; hosts keep `m2SetAssertHandler`.

### Fixed

- The broadphase checked every candidate pair against every joint in
  the world to decide whether jointed bodies may collide. Each body
  now keeps a list of its joints, so the check costs the body's joint
  count. A 2000-link revolute chain steps 2.2 times faster, and
  `m2Body_GetJoints` and body destruction no longer scan all joints.
- Queries documented as safe to call from many threads at once shared
  one world-owned scratch buffer, so concurrent readers could corrupt
  each other's results. Tree walks now run on a cursor that lives on
  the caller's stack, and overlap queries keep their sorted results
  directly in the caller's array. A four-thread reader test covers it.
- `m2World_CastRayAll` and `m2World_CastCircleAll` silently kept at
  most 64 hits even when the caller's array was larger. They now keep
  as many as the array holds.
- Journal replay is now atomic: a tape that fails part way, whether
  truncated, corrupt or recreating an object under a different id than
  the recording saw, is refused and the world is rolled back to where
  it was. An id mismatch used to be a debug-only assert, so release
  builds replayed onward into a different world.
- `m2World_Restore` refuses a snapshot whose header counters point
  outside the world's capacities before overwriting anything, instead
  of indexing past the arrays afterwards.
- A moving shape met at most 256 others per tree in the broadphase and
  silently ignored the rest. The tree walk now has no fixed limit.
- When both shapes of a pair moved, the pair was collected twice
  before duplicates were removed, so a nearly full pair table could
  drop pairs that fit. Each such pair is now recorded once.
- The pair merge wrote its output into the top of the same buffer it
  was still reading candidates from. With a nearly full table it could
  overwrite unread keys. It now merges into a buffer of its own.
- `m2LastResult` was set by only a handful of refusals and lived in
  one process-wide slot. Every refusal now records its reason (invalid
  input, full pool or allocation failure, unsupported CPU) and the
  slot is per thread.
- The misuse counter was incremented without synchronization from
  reader-class calls, a data race when readers run in parallel. It is
  now updated atomically.
- The generated API reference merged declarations that followed a
  trailing comment into the previous entry, so it listed 276 functions
  where the headers declare 289. `tools/gen_api.py` now parses each
  declaration on its own and is shared with Maul3D.
- Input checks that tested `x == x` let infinities through. They now
  use finite checks, so infinite positions, velocities and parameters
  are refused like NaN.
- The public headers used `_Static_assert`, which C++ and MSVC's
  default C mode reject, so a consumer that did not ask for C11 could
  not include them. The layout checks moved into the library's own
  sources.
- The CPU check that lets an AVX2 build refuse to run on an older CPU
  was compiled with the AVX2 flags itself, so the compiler was free to
  use AVX2 instructions before the check ran. It now lives in
  `src/cpu.c`, compiled without the backend's architecture flags.
- MSVC on arm64 ignores the `/fp:contract-` switch, so floating-point
  contraction was not reliably off there. Every source now turns it
  off with `#pragma fp_contract(off)` under MSVC, and the switch is
  only passed where the compiler knows it.
- Joint, shape and body parameter setters validate in one place for
  live calls and replay: non-finite or out-of-range values (a NaN
  motor speed or gear ratio, unordered limits, a negative max motor,
  an infinite friction) and parameters the joint kind lacks are
  refused and counted, where several were accepted before. A tampered
  journal channel byte is rejected instead of asserting in debug
  builds or writing an unrelated field; a stale m2DestroyJoint or
  shape setter now refuses; journal start, stop and replay record a
  reason when they fail (m2_errorConfig for a tape from another world
  shape); a failed shatter replay no longer leaks its pieces.
- The shape casts, overlaps, sweeps and
  m2World_FillPolygonWithParticles copied or read a caller polygon's
  vertices up to its count without a bound, so a count above
  M2_MAX_POLYGON_VERTICES overran a stack buffer; a NULL circle,
  capsule or polygon crashed. Every query now builds its proxy through
  one checked path and refuses bad shapes, non-finite poses, rays and
  boxes, and non-unit rotations.
- Body velocity, force, impulse, torque and teleport setters, gravity,
  wind drag, density, chain materials, motor offsets, mouse targets
  and particle lifetimes refuse non-finite values, which could poison
  the whole world; m2Body_SetTransform also refuses a non-unit
  rotation, which it stored as given and which sheared the body.
- m2World_Step refuses an infinite dt.
- Joint creation validated the bodies and the cookie but none of the
  def's numbers: a NaN or infinite anchor, axis, offset or target, a
  negative stiffness, damping or budget, an inverted limit or length
  range, or a correction factor outside [0, 1] was accepted and fed to
  the solver. Every joint kind now checks its def and refuses such
  input.
- m2World_Restore checked the header but trusted the arrays: a
  corrupted snapshot could carry out-of-range body, shape, joint,
  particle or tree indices, an oversized polygon count, invalid flags
  or non-finite state straight into the world. Every snapshot block is
  now checked against its description in the state table before any
  byte lands; a failed check refuses (m2_errorConfig for another build
  or world shape, m2_errorInvalid otherwise) and leaves the world
  untouched. m2UnwindAngle no longer asserts on angles beyond 1e6
  radians; it returns the documented clamped boundary.
- `m2World_ShatterBody` reports `m2_errorCapacity` when the world
  cannot seat every piece, and refuses a malformed piece polygon up
  front. Before, a full world returned 0 silently and a bad polygon
  left a shapeless piece body behind.
- `m2CreateChain` checks its points first: a NaN point or a zero-
  length segment is refused as `m2_errorInvalid` (before, the segments
  were built unchecked), and a full chain or shape pool is
  `m2_errorCapacity` instead of `m2_errorInvalid`. A chain that builds
  no segment no longer burns a chain id, which made a replay of the
  session mint different ids.
- Shape defs refuse an infinite density or friction and a NaN or
  infinite tangent speed.
- Capsule rotational inertia missed the offset of the end caps'
  centroids, and rounded polygons had the mass of their unrounded
  core. Both now match their closed forms.
- A ray starting inside a rounded polygon reported the exit point as a
  hit; it now hits at fraction 0 with a zero normal, like every other
  solid shape.
- GJK reported rounding noise as a small positive distance, with a
  noise normal, when the origin fell on the simplex of overlapping
  cores; it now reports the overlap.
- Buoyancy volumes ignored a rounded polygon's radius when measuring
  its submerged area, so rounded shapes floated too low or sank: a
  rounded box of half the water's density sank to the bottom. Rounded
  polygons and capsules now become polygons whose corner fans keep the
  true area, instead of a sharp core or a bounding-box fraction.
- A graph color stopped taking contacts at 256, a leftover of an old
  packing buffer, and every contact past it went to the serial
  overflow: in a 4000-box pile 87% of the contacts solved one by one.
  Colors now take any number of contacts; that pile steps in 3.4 ms
  instead of 5.9.
