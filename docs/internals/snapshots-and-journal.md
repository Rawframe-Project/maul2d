# Snapshots and the journal

A snapshot is the whole simulation as one flat block; a journal tape is a snapshot followed by the calls made since. Both are built on one description of the world's state, so neither can forget a field the other keeps.

## The state table

`src/world_state.c` lists every array a world owns, with its element size, its count (a capacity or a live cursor), whether it is state or step scratch, and the rule its values must follow. Creation allocates the pools from that table and destruction frees them, and `src/state_block.c` goes over the same entries to size, write, check and restore a snapshot. A new array added to the table is therefore allocated, saved, checked and restored at once. One count per kind of array (`m2StateCounts`) says how much of it a snapshot holds, and is the only definition of a snapshot's size. `m2World_Hash` comes from the same table: an entry marked `M2_STATE_HASH` is folded in, a per-object array by live slot keyed by the slot index, a counted array (pairs, springs, triads) up to its count. Each id pool's cursors, free queue in order and generations follow, since they decide where the next object lands and the id it gets. `m2World_GetHashParts` folds the same entries by part (world, bodies, contacts, joints, particles, volumes), each from its own seed. A new state array therefore states whether it is hashed. Each live shape's fat box and moved flag are hashed too, since pairs are found by querying the moved shapes' fat boxes. Left out on purpose: user data and surface types, which the step never reads; the tree's shape around the boxes, which decides only the order a query yields leaves in, so every capped query keeps the lowest shape slots ([determinism.md](determinism.md)); and the liveness arrays, which the slot keys already show.

## The state prefix

Every state format starts with the same 16 bytes, shared with maul3d, each a little-endian `uint32_t`:

| Offset | Field | Meaning |
|---|---|---|
| 0 | `magic` | Four ASCII bytes naming the library and the format, in order, so a hex dump of the bytes reads the name. Read as a little-endian `uint32_t`, it is the value whose bytes spell the name. |
| 4 | `abiVersion` | The writer's `M2_ABI_VERSION`. A reader refuses any other value with `m2_errorVersion`. |
| 8 | `formatVersion` | The format's own number, bumped whenever its bytes change. A reader refuses any other value with `m2_errorVersion`. |
| 12 | `headerBytes` | The size of the whole header, this prefix and the format's own fields, a multiple of 8. The content starts there. A reader refuses any other value with `m2_errorFormat`. |

A reader checks in this order:

- Bytes shorter than the prefix, or with another magic, are not this format: `m2_errorFormat`.
- Another ABI version means another minor version wrote them, and another format number another format: `m2_errorVersion`.
- Another header size, or bytes too short to hold the header, are corrupt: `m2_errorFormat`.
- The format's own fields follow. Another build hash is `m2_errorVersion`; another world shape is `m2_errorFormat`.

None of these refusals counts as misuse. A header embedded in another, such as a tape's snapshot, is checked the same way, and the outer reader returns its refusal.

The golden lines that pin a format's bytes hash them from offset 8, with each embedded header's `abiVersion` zeroed. A separate check confirms that each of those words is this release's, so a release bump moves no line.

`src/world_internal.c` writes and checks the prefix for both formats (`m2MakeStatePrefix`, `m2CheckStatePrefix`). The ABI version is the major and minor version: state is read within a minor version and refused across minor versions. The patch releases of one minor version keep the state layout and the results, and read each other's bytes; a change to either format's bytes, or to any result, lands only in a minor release, so another minor version refuses the bytes instead of reading them onto other bits.

## Snapshot format

A snapshot is a 176-byte header followed by the arrays in table order, raw and little-endian, floats as their IEEE bits:

- the prefix, with `magic` `M2SN` and the snapshot format number `M2_SNAPSHOT_VERSION`;
- `configHash` at offset 16: the format number and the settings that change what the bytes mean (float and position widths, the floating-point policy). The SIMD backend and the worker count are not in it, because the bytes are the same under all of them;
- the six capacities of the world that wrote it, at offset 24;
- its particle radius, widened to a double, at offset 48. A fill sets spring rest lengths and triad spawn corners from the radius, and the restore check bounds them by it, so a world with another radius is another world shape;
- the snapshot's own size, this header included, as a `uint64_t` at offset 56;
- how many elements of each kind of array follow, 27 `int32_t` counts at offset 64 in the order of `m2Extent`, and four bytes of zero.

Each array is as long as its count:

| Arrays | Elements in the snapshot | What is left out |
|---|---|---|
| The rows of an id pool: everything about a body, a shape, a chain, a joint, a particle, a volume | The live objects', in slot order | Dead slots, whose rows nothing reads |
| Of every slot: whether it lives, its generation, whether a shape moved | Up to the highest slot ever used | Slots never used, which hold what creation put there |
| A pool's ring of free slots | The freed ones, in the order they are handed out | The slots never used. They come first in the ring, ascending, so the highest slot used says which they are |
| Lists: moved shapes, pairs, queued end events, springs, triads | Up to the list's count | What is behind the count, which nothing reads |
| A broadphase tree's nodes | Up to `nodesUsed` | Free nodes, each linked to the next, that end the free list |

A pool hands out the slots it never used before the freed ones, so in a world that spawns and destroys, the highest slot used climbs to the capacity while few are live. That is why the rows go by the live slots and not up to the highest one: a dead slot costs its flag, its generation and its place in the ring. It needs that no row of a dead slot is ever read, so a create writes every state array of its slot. `test_restore` holds the library to it with a world whose dead rows are filled with nonsense beside a twin.

The checks read the bytes in place, by slot, through `m2StateColumn`: it finds a live slot's row through `restoreRows`, which `m2StateOpen` fills, and gives what creation leaves for a dead one. Every index in the bytes must name a slot once used. A restore writes the live rows, and puts the flags, the generations and the tree nodes the snapshot leaves out back to what creation gives (`m2StateSeed` and `m2StateLoad` in `src/state_block.c` share one description of it), up to the highest the world itself used; past that they were never touched. So a rollback costs what the two worlds have used and not their room, and the world hands out the same ids, and takes the same next snapshot, as the original.

Any change to the bytes bumps the format number.

### The form of 1.9

A snapshot of 1.9 (format 11) has the first 56 bytes of the header, and every array at its capacity. A restore still reads it, since no result has changed since: `m2StateBlock` says for either form where each array lies and how much of it is read, so one check and one copy serve both. From a snapshot of 1.9 the counts come from its own cursors, dead slots' rows are ignored, and each ring must start with them in order. Tapes of 1.9 are refused. `test/old_snapshot.h` writes this form for the tests, and `test_restore` holds it to the hash of the bytes 1.9.0 wrote for one scene. A release that changes a result must stop reading it, as the world would go on to other bits.

## Restoring untrusted bytes

`m2World_Restore` treats its buffer as hostile and checks all of it before a byte lands: the header against this build and this world's shape, then each array by its rule (indices within their pools, counts within capacities, flags that are flags, pair keys in order, tree links within the node pool, finite positions, joint anchors, axes and body centers of mass within `M2_LOCAL_LIMIT`, rotations of unit length, and every number the step multiplies within its range in `base.h`: velocities and speeds, gravity and scales, dampings, drags and spring rates, coefficients, densities, forces and budgets, every joint and contact impulse within `M2_IMPULSE_LIMIT`, and the last step's 1 / substep). Each range check is the validator the defs, the setters and replay use (`src/core.h`), so a value one path accepts every path accepts. Every body slot holds a unit rotation, a slot never used the identity, so the rotation rule holds for the whole array.

Then `src/snapshot_check.c`, with `src/snapshot_pairs.c` for the moved list, the pairs and the queued end events, checks how the arrays fit together, still on the incoming bytes: each free queue holds every dead slot that is not retired exactly once; each body's shape list holds exactly its live shapes and ends; chains and joints belong to live bodies; particle springs and triads join live particles; each live joint holds, in the fields its kind gives its own meaning, what its def and setters allow there (a distance joint's rest length and range, a gear's or pulley's ratio, a motor's or mouse's budget, a ratchet's tooth, angle and translation limits), while the state the step grows without a bound (a gear's phase, a ratchet's angle and tooth) need only be finite; each live water volume's box has area, its upper corner above its lower one on both axes, as its def must, since no call changes it later; each broadphase tree is balanced, with links that agree both ways, heights and boxes that follow the children, leaves that are exactly the live shapes of enabled bodies of its type, and a free list holding every other node; the moved list matches its flags; the pairs are in order and join live shapes in the broadphase, and each pair the next step keeps, one with no moved shape, is one the broadphase would make: the two shapes' kinds, their bodies' types and their filters let them pair (`m2SidesMayPair`, which the broadphase itself applies; two shapes on static bodies never pair, since a static mover queries only the dynamic tree), and no joint without connected collision joins their bodies. A host call that changes a filter, a body type or a joint between steps marks the shapes moved, and the step drops their pairs before reading one, so every snapshot a world writes keeps the rule; each pair's touching flag says what its manifold's point count says, and each frozen pair, one whose two ends are unmoved and each static or asleep for two step ends, holds exactly the manifold `m2ComputeManifold` gives its shapes at their bodies' poses, apart from the impulses the solver accumulates and the persisted bit. The step copies a frozen pair's manifold forward instead of computing it, and a host call wakes only the bodies a moved body touches, so a frozen pair that lied would decide what wakes. A host call that moves a shape wakes its sleeping body or marks the shape moved, and a body falling asleep computes its manifolds one more step before they freeze, so every snapshot a world writes keeps the rule; each end event queued for the next step carries the snapshot's step count and names two shape slots; each static body and each sleeping body is still, and only a dynamic body sleeps: the solver reads a static body's velocity and waking keeps a sleeper's, while a static def carries no velocity, the velocity setters refuse a static body, a type change to static and both ways into sleep zero the velocities, and every call that moves a body wakes it, so every world keeps the rule; and each shape of a static or sleeping body lies inside its fat box at the body's pose. The step refits a body's boxes only while it is awake and not static, so those boxes are used as they are; a world refits a body's boxes as it falls asleep, so every snapshot it writes keeps the rule. An awake body's boxes lag its pose by the last step in every snapshot, and the next step refits them before it queries anything. These are the structures a later call or step indexes through, so no snapshot that passes can drive the world out of its pools, around a loop or past the query stack. The check needs no allocation: trees are walked without a stack, down a child only after the child names its parent, and the free queues are proven distinct with `restoreMarks`, one byte per slot of the largest pool, which the world allocates at creation and the check clears before each use. The joint rule sorts the bodies of the kept pairs into the step's pair scratch, which holds nothing between steps, and looks each joint up there. Only then is the block copied in. A refusal of the arrays returns `m2_errorFormat`, and a refusal of the header follows [the state prefix](#the-state-prefix); neither counts misuse, so a hostile peer cannot move the counter, and the world is untouched.

Together the checks make every index a later call or step follows safe, every list a list and every tree a balanced tree, so a crafted snapshot can never drive the world outside its pools, around a loop or past the query stack. They also hold derived data to what the world would compute: a body's mass data must equal, bit for bit, what its shapes give it through the same sum the world runs (`m2BodyMassFromShapes` in `src/mass.c`), unless the body carries the override flag `m2Body_SetMassData` sets, and then it must be a dynamic body's data that the setter's own rules accept. Other derived values, such as manifolds and warm-start impulses, are held only to their per-array rules and ranges. A restored world is otherwise exactly the one that was saved: the last step's event streams clear, the end events a destroy or a disable queued for the next step come back with it, and the step continues as the original would have.

## Tape format

A tape is a 24-byte header, the embedded snapshot with its own header, then records:

- the header: the prefix, with `magic` `M2JN` and `M2_JOURNAL_VERSION`; then the embedded snapshot's size as an `int64_t` at offset 16. The world's shape travels in the snapshot's own header, which restore checks;
- each record: one op byte and that op's payload, a raw struct from `src/journal.h`. Most ops are one public call with its arguments; a chain, a shatter and a restore carry their variable-length data after a fixed header, a restore's size as an `int64_t`.

Every size of a snapshot or a tape, in the formats and in the API, is an `int64_t`, so a world is bounded by its capacities and memory, never by its formats. On a 32-bit target, `m2CreateWorld` refuses a world whose snapshot a `size_t` cannot hold, and a journal's capacity or a tape's size past `SIZE_MAX` is refused before any pointer is formed.

Both formats store structs raw: the records, the public defs they embed, and the structs a snapshot walks: the array elements `m2Transform`, `m2ShapeGeometry`, `m2Manifold`, `m2TreeNode`, `m2ContactEndEvent` and `m2SensorEndEvent`, and the broadphase trees' `m2DynamicTree`, held inline in the world. `src/format_layout.c` pins each of them to its x86-64 layout, every size and every member's offset, and refuses to build on a big-endian target. 32-bit x86 aligns a double or a 64-bit integer to 4 inside a struct, so every such member carries `M2_ALIGN8`, and that target writes the same bytes. A change to one of these structs is a format change. A record copies a caller's def field by field into zeroed memory and a caller's polygon in its canonical form (`m2CanonicalPolygon`: the normals the library computes and zero unused slots), never whole. The bytes the caller never set, between a def's fields or in a polygon's normals and unused slots, stay off the tape, and the same calls record the same bytes; `tools/check_records.py` refuses a whole copy in `src/`.

Every public writer records itself when a journal is running, after its checks pass, so a refused call leaves no record. A writer that is one operation records once: a chain records itself, not the segment shapes it creates, and its replay creates them again. A step is a record too, with its `dt` and substep count. A record that does not fit marks the tape as overflowed, and `m2World_StopJournal` reports it rather than return a tape that is silently short.

## Replay

`m2World_ReplayJournal` checks the header's snapshot size against the tape's length, restores the embedded snapshot (a refusal of the snapshot is the tape's, `m2_errorVersion` included), then applies each record through a table of commands (`src/journal_replay.c`) that call the same public entry points the recording called. A create must land on the id the recording saw, and a destroy that succeeded must succeed again; anything else means the tape does not describe this world.

Replay is atomic. Before it starts, the world is snapshotted into scratch memory from its own allocator; a replay that fails part way restores that backup, so a malformed, truncated or mismatched tape never leaves a half-built world. While the records apply, the world is marked as replaying: a value a record carries that the setter refuses is the tape's fault and counts no misuse, while a refusal from host code the replay runs (a task hook, the allocator) is the program's and counts.

The journal version moves whenever the tape's bytes change for the same calls. The golden `JOURNAL_TAPE` line pins those bytes, so a change to a recorded struct or to which calls are recorded shows in review.
