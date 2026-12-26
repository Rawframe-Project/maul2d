<h1 align="center">Maul2D</h1>

<p align="center"><b>A 2D physics engine that can run time backward.</b><br>
Same inputs, same bits, on every platform and at every thread count.<br>
Written in C. No dependencies. MIT.</p>

<p align="center">
<a href="https://github.com/Rawframe-Project/maul2d/actions/workflows/ci.yml"><img src="https://github.com/Rawframe-Project/maul2d/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
<a href="https://github.com/Rawframe-Project/maul2d/releases"><img src="https://img.shields.io/github/v/release/Rawframe-Project/maul2d?color=ff6a4d" alt="Release"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/Rawframe-Project/maul2d?color=2fb3ad" alt="License: MIT"></a>
</p>

<p align="center"><a href="https://rawframe-project.github.io/maul2d/testbed/"><img src="docs/media/rewind.webp" width="100%" alt="The word MAUL2D, built from blocks, is smashed by a ball and washed away by a wave. Then time runs backward and every block returns to its place."></a></p>

<p align="center"><b><a href="https://rawframe-project.github.io/maul2d/testbed/">Play with it in your browser</a></b> (hold <kbd>R</kbd> to rewind) · <a href="docs/user/getting-started.md">Get started</a> · <a href="https://rawframe-project.github.io/maul2d/api.html">API reference</a></p>

The loop above is one real run. Maul2D simulated the crash and saved a snapshot at every tick, then ran time backward by restoring them. The number at the bottom is a hash of the world, and every restored one matches the original.

## 3,300 balls, one answer

<img src="docs/media/same-bits.webp" width="100%" alt="Thousands of cream and coral balls pour through pegs in what looks like random order, and settle into the words SAME BITS.">

These balls were dropped once to see where each one lands, then painted and dropped again. The first run used one thread, the second used eight, and every ball landed in the same place.

That is what determinism gives you: send inputs over the network instead of positions, replay a match from a recording, and check a player's result on your server.

## See it move

<table>
<tr>
<td width="50%"><img src="docs/media/fluids.webp" width="100%" alt="A wall of water breaks free and topples a pyramid of crates, which then float."><br><b>Fluids.</b> Water, honey, sand and jelly that push bodies and get pushed back.</td>
<td width="50%"><img src="docs/media/destruction.webp" width="100%" alt="An explosion at the base of a six-storey tower brings it down."><br><b>Destruction.</b> Explosions, breakable joints, and bodies that shatter into pieces.</td>
</tr>
<tr>
<td width="50%"><img src="docs/media/ragdolls.webp" width="100%" alt="Nine ragdolls tumble down a slope into a stack of crates."><br><b>Joints.</b> Eleven types, with motors, limits and springs. Enough for ragdolls, gears and pulleys.</td>
<td width="50%"><img src="docs/media/vehicles.webp" width="100%" alt="A car jumps a ramp, crosses a hanging bridge and drives into a wall of crates."><br><b>Vehicles.</b> Wheel joints with real suspension, on bridges, ramps and smooth terrain.</td>
</tr>
</table>

## Rollback in three calls

<img src="docs/media/rollback.svg" width="100%" alt="Rollback: ticks 101 to 105 are predicted, a late input arrives for tick 102, the snapshot of tick 101 is restored, and ticks 102 to 105 are simulated again with the right input.">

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

## Maul2D or Box2D?

[Box2D](https://github.com/erincatto/box2d) is excellent. Maul2D's solver follows its v3 design, and Box2D is the measure of Maul2D's speed: the [performance page](docs/internals/performance.md) times it against Box2D v3.1.1 on the same scenes and lists the targets not met yet.

Both engines give the same results on every platform, and since v3.2 Box2D can snapshot a world and record a session too. They differ here:

| Choose Maul2D if you need | Choose Box2D if you need |
|---|---|
| Snapshots and recordings that belong to the stable API. Box2D [calls its snapshots experimental](https://github.com/erincatto/box2d/blob/v3.2.0/docs/recording.md#snapshot) | The engine with the longest track record |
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

[MIT](LICENSE). The library uses no outside code. The testbed is built on [raylib](https://github.com/raysan5/raylib).
