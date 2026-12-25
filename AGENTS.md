# Maul2D

A deterministic 2D physics engine for games in C: rigid bodies, joints, particle fluids, queries and a character mover, in a world that snapshots, restores and replays to the bit. [overview.md](docs/internals/overview.md) explains how the parts fit, and [maul-conventions.md](docs/internals/maul-conventions.md) has the Maul family's rules. Tests, documentation and pull requests follow the [repository standard](https://github.com/Rawframe-Project/.github/blob/main/docs/repository-standard.md).

It never compromises on:

1. **Same bits everywhere,** on every platform, compiler, SIMD backend and worker count.
2. **Exact rollback and replay.** A restore continues exactly as the original run; a journal replays onto the same bits, or is refused and changes nothing.
3. **Hostile input.** Every argument, snapshot and tape is refused with a status in every build, before anything changes.
4. **Fixed memory.** A world allocates its pools once; the step never allocates.

## Commands

```sh
tools/check.sh quick            # what the pre-push hook runs; builds nothing
tools/check.sh changed          # adds clang-tidy and the asan preset for the labels touched
tools/check.sh pr               # what the pull request check runs; full goes further
cmake --preset linux-clang-20-asan && cmake --build --preset linux-clang-20-asan
ctest --preset linux-clang-20-asan -L joints   # one suite: test/test_<label>.c
out/linux-clang-20-asan/test_golden | grep -E '^M2_[A-Z0-9_]+_HASH=' > test/hashes.txt   # regenerate golden values
```

CI is the full check: before a push, run the tests the change reaches, not a whole tier.

## What to know before a change

- **A moved golden line is a determinism bug** until the pull request says which change moved it and why, and the scalar and AVX2 builds agree. [release.md](docs/operations/release.md) says which release may carry one.
- **Order.** Every pass walks slots in ascending order, pairs stay sorted by key, ties break to the lower index, freed slots are reused first in, first out. Parallel work writes only per-item slots, or a set the calling thread sorts before reading.
- **State.** A new array a world owns goes into `src/world_state.c` with its check, and with `M2_STATE_HASH` when the step reads it. Otherwise rollback or the hash silently breaks. A snapshot leaves out the rows of dead slots, so a create writes every state array of its slot, and nothing reads a dead one.
- **Floating point.** No contraction; fused multiply-add only through `src/simd.h`, and min, max and abs through `m2MinF`, `m2MaxF` and `m2AbsF`.
- **Formats.** A change to the snapshot's bytes raises `M2_SNAPSHOT_VERSION`, to a tape's `M2_JOURNAL_VERSION`. Every public writer records itself in the journal after its checks pass, and replays through `src/journal_replay.c`.
- **Misuse.** A stale id counts one misuse, except a particle's; untrusted bytes and full pools count none. A writer checks `m2CheckWriter` first, so host code the world runs cannot change it.
- **Shared family files.** A file that also exists under `maul/files/` in the organization's `.github` repository, or that `maul/libraries.txt` there names for this library, is synced from it. Change it there first.

## Testing

- A promised output is pinned by a golden scene in `test/test_golden.c`; extend one before adding one.
- Determinism is tested with twins: the same calls in two worlds (serial and on tasks, recorded and replayed, rolled back and not) reach the same `m2World_Hash`.
- A suite that steps with workers is marked `THREADS`.
- A bug the walk or the soak finds becomes a test with the seed or the minimal scene.

## Pull requests

Scopes: `api`, `world`, `collision`, `solver`, `joints`, `fluid`, `query`, `geometry`, `journal`, `snapshot`, `simd`, `testbed`, `samples`, `build`, `bench`, `family`.

A change of results names the golden lines it moves and why. A change to the snapshot or tape bytes names the version it raises.
