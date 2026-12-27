<h1 align="center">Maul2D</h1>

<p align="center"><b>A 2D physics engine that can run time backward.</b><br>
Same inputs, same bits, on every platform and at every thread count.<br>
Written in C. No dependencies. MIT.</p>

<p align="center">
<a href="https://github.com/Rawframe-Project/maul2d/actions/workflows/ci.yml"><img src="https://github.com/Rawframe-Project/maul2d/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
<a href="https://github.com/Rawframe-Project/maul2d/releases"><img src="https://img.shields.io/github/v/release/Rawframe-Project/maul2d?color=ff7a1a" alt="Release"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/Rawframe-Project/maul2d?color=565d65" alt="License: MIT"></a>
</p>

<p align="center"><a href="https://rawframe-project.github.io/maul2d/testbed/"><img src="docs/media/bridge.webp" width="100%" alt="A freight train crosses a steel truss bridge at night. The bridge breaks under the locomotive, and train and steel fall into the water. Then time runs backward and the bridge stands again."></a></p>

<p align="center"><b><a href="https://rawframe-project.github.io/maul2d/testbed/">Play with it in your browser</a></b> (hold <kbd>R</kbd> to rewind) · <a href="docs/user/getting-started.md">Get started</a> · <a href="https://rawframe-project.github.io/maul2d/api.html">API reference</a></p>

The physics is flat, as in any 2D game: things move left, right, up and down, and turn. Only the drawing has depth, which Blender adds.

One world holds all of it: 15 of 98 joints break under the load, wagons roll on sprung wheels, and 6,300 water particles take the fall. Maul2D saved a snapshot at every tick, then ran time backward by restoring them. STATE is a hash of the world, and every restored one matches the original. Every clip on this page is a real run.

## See it move

<table>
<tr>
<td width="50%"><img src="docs/media/fluids.webp" width="100%" alt="A gate opens, a wave of water runs into a pyramid of crates and carries it to the wall. Then time runs backward."><br><b>Fluids.</b> Water, honey, sand and jelly that push bodies and get pushed back.</td>
<td width="50%"><img src="docs/media/destruction.webp" width="100%" alt="An explosion at the foot of a six-story frame brings it down into a heap. Then time runs backward and the frame stands again."><br><b>Destruction.</b> Explosions, joints that break above a load, and bodies that shatter into pieces.</td>
</tr>
<tr>
<td width="50%"><img src="docs/media/ragdolls.webp" width="100%" alt="Nine jointed figures fall past pegs, slide down a slope and push over a stack of crates."><br><b>Joints.</b> Eleven types, with motors, limits and springs. Enough for ragdolls, gears and pulleys.</td>
<td width="50%"><img src="docs/media/vehicles.webp" width="100%" alt="A car jumps a ramp, crosses a hanging plank bridge and drives into a wall of crates."><br><b>Vehicles.</b> Wheel joints with real suspension, on bridges, ramps and smooth terrain.</td>
</tr>
</table>

## 3,300 balls, one answer

<img src="docs/media/same-bits.webp" width="100%" alt="Thousands of bright and black steel balls pour through steel pins in what looks like random order, and settle into the words SAME BITS.">

These steel balls were dropped once to see where each one lands, then most of them were blackened and all were dropped again. The first run used one thread, the second used eight, and every ball landed in the same place.

That is what determinism gives you: send inputs over the network instead of positions, replay a match from a recording, and check a player's result on your server.

## Rollback in three calls

<img src="docs/media/rollback.svg" width="100%" alt="Rollback: ticks 202 to 205 are predicted, a late input arrives for tick 202, the snapshot of tick 201 is restored, and ticks 202 to 205 are simulated again with the right input.">

```c
int64_t size = m2World_GetSnapshotSize(world), written = 0;
bool ok = m2World_Snapshot(world, buffer, size, &written) == m2_success;

// ... a few predicted steps, then the other player's real input arrives ...

ok = ok && m2World_Restore(world, buffer, written) == m2_success; // back to that tick, bit for bit
ok = ok && m2World_Step(world, 1.0f / 60.0f, 4) == m2_success;    // forward again, with the right input
```

A snapshot is one flat buffer that holds the whole world: contacts, joints, particles and sleeping bodies. To record a whole session instead, use the [journal](docs/user/rollback-and-replay.md).

## Quick start

You need CMake 3.25 and GCC 14, Clang 19, Apple Clang, or `clang-cl` on Windows. Your own code can be C17 or C++17. Maul2D runs on Linux, Windows, macOS and WebAssembly, on x64, 32-bit x86, arm64 and wasm32.

```sh
git clone https://github.com/Rawframe-Project/maul2d.git
cd maul2d
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cmake --install build --prefix /path/to/prefix
```

On Windows, add `-T ClangCL` to the first `cmake` line and `--config Release` to the other two. Visual Studio needs its component "C++ Clang tools for Windows" for that.

```cmake
find_package(maul2d REQUIRED CONFIG)
target_link_libraries(game PRIVATE maul2d::maul2d)
```

Then build [your first world](docs/user/getting-started.md#a-first-world), or copy one of the [recipes](docs/user/recipes.md).

## How fast is it?

<img src="docs/media/benchmark.svg" width="100%" alt="Maul2D against Box2D 3.2.0, 1 thread: pyramid of 5,050 boxes 1.53 to 1.04 ms, net of 7,080 joints 0.88 to 0.9 ms, 1,000 bullets 0.34 to 0.24 ms, 2,400 falling bodies 0.7 to 0.41 ms. Maul2D against Box2D 3.2.0, 4 threads: pyramid of 5,050 boxes 0.55 to 0.35 ms, net of 7,080 joints 0.43 to 0.31 ms, 1,000 bullets 0.2 to 0.17 ms, 2,400 falling bodies 0.34 to 0.22 ms.">

Each heading is one match. The bar runs to the side of the winner, orange for Maul2D and grey for the rival, and the two times stand on the right. The bars are on a logarithmic scale: read the factors, not the lengths. Both engines step the same scenes on the same threads.

- **Behind:** Box2D 3.2.0 is ahead in seven of the eight, by 1.15 to 1.72 times. It keeps the order in which it solves its contacts while they touch; Maul2D works that out again in every step, which is the largest gap in the pyramid.
- **Even:** the net of joints on one thread, where Maul2D needs 0.60 times the instructions.

Against Box2D 3.1.1 Maul2D is faster in seven of the same eight. The times are the best of 24 runs, on Linux under WSL 2. The [performance page](docs/internals/performance.md) has the method, the instruction counts, both versions of Box2D and the open targets.

## Maul2D or Box2D?

[Box2D](https://github.com/erincatto/box2d) is excellent. Maul2D's solver follows its v3 design, and the [performance page](docs/internals/performance.md) times Maul2D against Box2D on the same scenes and lists the targets not met yet.

Both engines give the same results on every platform, and since v3.2 Box2D can snapshot a world and record a session too. They differ here:

| Choose Maul2D if you need | Choose Box2D if you need |
|---|---|
| Snapshots and recordings that belong to the stable API. Box2D [calls its snapshots experimental](https://github.com/erincatto/box2d/blob/v3.2.0/docs/recording.md#snapshot) | The faster engine today, with the longest track record |
| Saved state that moves between 32-bit and 64-bit builds and between patch releases | A snapshot that can make a new world by itself, and a viewer for recordings |
| Saved state checked as untrusted input before anything in the world changes | Your own code deciding which contacts count |
| Particle fluids in the same world | A large community, and bindings for many languages |

## What is inside

- **Shapes**: circles, capsules, rounded polygons, segments and one-way chain terrain.
- **Solver**: soft steps, warm starting, SIMD. Parallel work runs on your own task system, so the engine starts no threads.
- **Fast objects**: continuous collision, so bullets do not pass through walls.
- **Queries**: ray casts, shape casts, overlaps, and a mover kit for platformer characters.
- **Geometry**: convex hulls, splitting outlines into convex pieces, and shattering.
- **Events**: contact, sensor and joint events, with every begin matched by an end.

## Learn more

[Getting started](docs/user/getting-started.md) · [Fluids](docs/user/fluids.md) · [Joints](docs/user/joints.md) · [Rollback and replay](docs/user/rollback-and-replay.md) · [How determinism works](docs/internals/determinism.md) · [Changelog](CHANGELOG.md)

Need three dimensions? [Maul3D](https://github.com/Rawframe-Project/maul3d) makes the same promise in 3D.

## Stable API

Maul2D is at 1.x and stays there: a program that builds against one release builds against every later one. The [changelog](CHANGELOG.md) says when a release changes simulation results. Snapshots and recordings are read by the minor version that wrote them.

## Contributing

Bug reports and questions are welcome. Pull requests are accepted for issues a maintainer has approved; see [CONTRIBUTING.md](https://github.com/Rawframe-Project/.github/blob/main/CONTRIBUTING.md). Maul2D is developed with AI coding agents, directed and reviewed by its maintainers; outside contributions follow the [AI policy](https://github.com/Rawframe-Project/.github/blob/main/AI_POLICY.md).

## License

Maul2D is under the [MIT license](LICENSE). Parts of some source files follow other projects' code, rewritten in our own form, and stay under those projects' licenses too. Each file says at its top what is theirs and what is ours, and the overview [lists them](docs/internals/overview.md#where-the-code-comes-from):

- The contact solver, kept contacts, the joints, the step of a velocity, the sharing of work among threads, the clipping of polygons and some ray tests follow [Box2D](https://github.com/erincatto/box2d), copyright 2019 and 2022 Erin Catto, under the [MIT license](LICENSES/MIT-box2d.txt). The shape of the public API follows Box2D v3's as well.
- The elastic, spring and powder particles and the strengths particles start with follow [LiquidFun](https://github.com/google/liquidfun), copyright 2013 Google, Inc., under the [zlib license](LICENSES/Zlib-liquidfun.txt).
- The ratchet joint's choice of a tooth follows [Chipmunk2D](https://github.com/slembcke/Chipmunk2D), copyright 2007-2015 Scott Lembcke and Howling Moon Software, under the [MIT license](LICENSES/MIT-chipmunk2d.txt).

If you pass the library on, as source or inside a program, pass on `LICENSE` and the three texts in [LICENSES/](LICENSES) with it. An installed package has all four in `share/licenses/maul2d/`. The testbed is built on [raylib](https://github.com/raysan5/raylib).
