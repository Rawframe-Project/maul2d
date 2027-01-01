// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world: creation, stepping, tuning, snapshots, the command
// journal, counters and diagnostics.

#ifndef MAUL2D_WORLD_H
#define MAUL2D_WORLD_H

#include "maul2d/core_math.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/// Def cookie base. Default functions set internalValue to
/// M2_COOKIE ^ (sizeof(def) << 8) ^ defTypeTag; create calls reject
/// anything else, zero-initialized defs included. The high byte is
/// always nonzero, so no legal cookie can collide with small garbage.
#define M2_COOKIE 0x6D32C0DE

    /// A world: the bodies, shapes, joints, particles and volumes it owns,
    /// and everything a step needs. Worlds share nothing, so separate worlds
    /// may be created, stepped and destroyed on separate threads.
    typedef struct m2World m2World;

    /// A range job: run items [startIndex, endIndex).
    typedef void m2TaskFunction(int32_t startIndex, int32_t endIndex, void* taskContext);
    /// Splits [0, itemCount) into subranges of at least minRange and runs
    /// task over them on the host's scheduler; the return value is handed
    /// to finishTask, which waits until all of them are done.
    typedef void* m2EnqueueTaskFunction(m2TaskFunction* task, int32_t itemCount, int32_t minRange,
                                        void* taskContext, void* userContext);
    typedef void m2FinishTaskFunction(void* userTask, void* userContext);

    /// The def of a world. Initialize it with m2DefaultWorldDef.
    typedef struct m2WorldDef
    {
        // The cookie and the ABI version stay the first two fields in every
        // version, so that m2CreateWorld can refuse a def of another layout
        // before it reads anything else.
        int32_t internalValue;
        // M2_ABI_VERSION of the headers the program was built with.
        uint32_t version;
        m2Vec2 gravity;       // m/s^2, within M2_ACCEL_LIMIT per axis
        int32_t bodyCapacity; // fixed pool sizes: a world never grows
        /// Also sets the room for contact pairs, 8 for each shape. A pair is
        /// two shapes that are near each other. Where there are more, as in
        /// a dense heap of thin bodies, those that touch stay and then the
        /// nearest; see m2Counters.touchingDropped.
        int32_t shapeCapacity;
        int32_t jointCapacity;
        bool enableSleep; // islands may sleep
        /// particleCapacity above 0 builds the particle system into the
        /// world for its whole life, so every snapshot has the same shape
        /// and rollback stays safe at any point in history. Its parameters
        /// are fixed here like every other physics setting, and checked
        /// even when particleCapacity is 0.
        int32_t particleCapacity;    // 0: no fluids
        int32_t waterVolumeCapacity; // 0: no buoyancy volumes
        float particleRadius;        // meters, M2_MIN_PARTICLE_RADIUS to M2_LOCAL_LIMIT
        float particleDensity;       // kg/m^2; a particle weighs M2_MIN_MASS or more
        float particleGravityScale;  // within M2_GRAVITY_SCALE_LIMIT
        /// The particle model's strengths: the pressure above rest density,
        /// the damping of approach speed, shear viscosity for viscous
        /// particles, the spacing push of powder grains, the pull of
        /// spring nets and elastic triads, and for tensile particles the
        /// cohesion below rest density and the near pressure that keeps a
        /// droplet from collapsing. Each is 0 to M2_COEFFICIENT_LIMIT.
        float particlePressureStrength;
        float particleDampingStrength;
        float particleViscousStrength;
        float particlePowderStrength;
        float particleSpringStrength;
        float particleElasticStrength;
        float particleCohesionStrength;
        float particleNearPressureStrength;
        /// The host's task system. The step hands enqueueTask range jobs,
        /// one at a time; the host runs each on its own scheduler, splitting
        /// [0, itemCount) into subranges of at least minRange, and
        /// finishTask returns only when every subrange is done. The solve
        /// is one job for the whole solve: each subrange joins it and runs
        /// its share of every stage the calling thread publishes, busy-
        /// waiting between stages, so split it into as many subranges as
        /// threads you give the step. A subrange that runs inside
        /// enqueueTask or finishTask on the calling thread, or that waits
        /// too long for a stage, returns and leaves the work to the
        /// caller. Both null, the default, runs the work serially on the
        /// calling thread. Any executor and any split give the same bits.
        m2EnqueueTaskFunction* enqueueTask;
        m2FinishTaskFunction* finishTask;
        void* userTaskContext;
        /// The allocator the world takes all its memory from, kept for its
        /// lifetime. Zeroed, it is the C library's. Set both functions or
        /// neither.
        m2Allocator allocator;
    } m2WorldDef;

    /// THREADS. Readers (queries, getters, diagnostics, drawing) take a
    /// const world and may run at the same time as each other, never with
    /// m2World_Step or another writer. Writers (creates and destroys,
    /// setters, impulses, the step) need the world to themselves. Separate
    /// worlds share nothing. The host code a world runs (the task hooks,
    /// the debug draw callbacks, the allocator) must not change that world:
    /// its writers refuse with m2_errorBusy, or count one misuse where
    /// they return void. Readers stay open to it.
    ///
    /// FLOATING POINT. A call that computes runs in the library's own
    /// floating-point setting, whatever the calling thread's is: it rounds
    /// to nearest, keeps subnormals and masks every exception, and gives the
    /// thread back its rounding mode and flush-to-zero and denormals-are-zero
    /// bits as they were. A host may run its threads in any setting and
    /// still gets the same bits. The host code a world runs
    /// (the task hooks, the debug draw callbacks, the allocator) runs in the
    /// thread's own setting, and a range job sets the library's on whatever
    /// thread the host runs it.
    ///
    /// IDS. An id names an object of the world that issued it: a 1-based
    /// slot and a generation. A correct program never uses an id after
    /// destroying its object, so a stale id counts one misuse: a getter
    /// returns the zeroed value, a setter changes nothing, and a call that
    /// returns a status returns m2_errorStale. Particles are the exception:
    /// the world ends a particle on its own when its lifetime runs out, so
    /// a program may hold a dead particle id, and a stale particle id counts
    /// nothing. The validity queries (m2Body_IsValid and the others) count
    /// nothing either. An id carries no world: one passed to another world
    /// names whatever that world holds in the same slot and generation, and
    /// the library cannot tell. A slot takes a new generation each time it
    /// is reused, and after 2^32 objects it retires instead of starting
    /// over, so no id ever names two objects. A pool of capacity n
    /// therefore makes n * 2^32 objects over a world's life, snapshots
    /// included; then its creates return m2_errorCapacity.
    ///
    /// MISUSE. m2Counters.misuseCount counts the bugs of the calling code: an
    /// argument a correct program never passes, a stale id, a writer called
    /// from host code the world is running. Untrusted input is not misuse:
    /// a snapshot or journal tape that fails its checks, and a value one of
    /// a tape's ops refuses while it replays, return m2_errorInvalid and
    /// count nothing, so bytes from outside cannot inflate the counter.
    /// Host code a replay runs (a task hook, the allocator) is the calling
    /// code's: what it gets wrong counts, replay or not. A full pool counts
    /// nothing either.

    /// Returns the library's default world def with the version left zero.
    /// Call m2DefaultWorldDef instead, which stamps the version of the
    /// program's headers.
    ///
    /// @return The library's defaults: gravity (0, -10), 1024 bodies, 2048
    ///         shapes, 256 joints, sleeping on, no particles or volumes.
    /// @par Thread safety
    /// Safe from any thread.
    M2_API m2WorldDef m2DefaultWorldDefValues(void);

    /// Returns a world def with the library's defaults, a valid cookie and
    /// the ABI version of the headers the program is built with. It is
    /// built in the program, so m2CreateWorld can refuse a def made for
    /// another minor version's binary interface.
    ///
    /// @return The default def.
    /// @par Thread safety
    /// Safe from any thread.
    static inline m2WorldDef m2DefaultWorldDef(void)
    {
        m2WorldDef def = m2DefaultWorldDefValues();
        def.version = M2_ABI_VERSION;
        return def;
    }

    /// Creates a world. Every byte the world keeps is allocated here, from
    /// the def's allocator, and pools never grow; afterwards only a journal
    /// replay takes scratch memory from it, and gives it back.
    ///
    /// @param def       The world, from m2DefaultWorldDef.
    /// @param worldOut  Receives the world; null on any failure.
    /// @return m2_success, or the first failed check in this order:
    ///         m2_errorInvalid for a null argument; m2_errorUnsupported
    ///         when this CPU cannot run the library's SIMD backend;
    ///         m2_errorInvalid for a bad cookie; m2_errorVersion for a def
    ///         built for another binary interface; m2_errorInvalid for the
    ///         rest of the def (a capacity below 1, an allocator with one
    ///         function set, a NaN, a value outside its field's domain);
    ///         m2_errorLimit for a value past a published bound (a gravity
    ///         past M2_ACCEL_LIMIT, a particle radius below
    ///         M2_MIN_PARTICLE_RADIUS, a particle parameter past its
    ///         bound);
    ///         m2_errorCapacity, before anything is allocated, when the
    ///         world's snapshot size does not fit a size_t (only on a 32-bit
    ///         target), and when the allocator refuses or a size does not
    ///         fit.
    /// @par Thread safety
    /// Safe from any thread.
    M2_NODISCARD M2_API m2Result m2CreateWorld(const m2WorldDef* def, m2World** worldOut);

    /// Destroys a world and everything in it, and returns its memory to its
    /// allocator. Ids into it become meaningless. The world empties before
    /// its first free: the allocator's free hook may read it back and finds
    /// every id stale and every list empty, and every writer it calls is
    /// refused as busy. This call is a writer too: host code the world runs
    /// (a task hook, a debug draw callback, the allocator) that calls it
    /// counts one misuse, and the world stays.
    ///
    /// @param world  The world; null does nothing.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2DestroyWorld(m2World* world);

    /// Walks the whole world and checks its invariants: every live
    /// position, velocity and particle finite, every body rotation of unit
    /// length, every joint and jelly net
    /// attached to live objects, the counts consistent, the pairs in key
    /// order. It costs a full walk, so call it from debug paths; building
    /// with -DMAUL2D_VALIDATE=ON asserts it after every step.
    ///
    /// @param world  The world.
    /// @return True when the world is sound; false at the first broken
    ///         invariant and for a null world. It never stops the program.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API bool m2World_Validate(const m2World* world);

    /// Sets the gravity and wakes every sleeping dynamic body: a stack must
    /// not float in a world that turned upside down. A gravity beyond
    /// M2_ACCEL_LIMIT on either axis counts one misuse. Journaled.
    ///
    /// @param world    The world.
    /// @param gravity  The acceleration, m/s^2.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2World_SetGravity(m2World* world, m2Vec2 gravity);

    /// Reads the gravity.
    ///
    /// @param world  The world.
    /// @return The acceleration; zero for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2Vec2 m2World_GetGravity(const m2World* world);

    /// Sets the global wind. Each step every awake dynamic body feels
    /// -linearDrag * shapeArea * (bodyVelocity - windVelocity), added like
    /// gravity, so larger bodies catch more wind and everything drifts
    /// toward the wind's speed. Unlike gravity it wakes no sleeper, since
    /// wind is meant to gust. Regional wind is a water volume of density 0.
    /// A velocity beyond M2_SPEED_LIMIT on either axis or a drag outside 0 to
    /// M2_RATE_LIMIT counts one misuse. Journaled.
    ///
    /// @param world       The world.
    /// @param velocity    The air's velocity, m/s.
    /// @param linearDrag  The drag coefficient; 0, the default, is off and
    ///                    costs nothing.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2World_SetWind(m2World* world, m2Vec2 velocity, float linearDrag);

    /// Reads the global wind.
    ///
    /// @param world          The world; null writes zeros.
    /// @param velocityOut    Receives the air's velocity; (0, 0) for a null
    ///                       world. May be null.
    /// @param linearDragOut  Receives the drag coefficient; 0 for a null
    ///                       world. May be null.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API void m2World_GetWind(const m2World* world, m2Vec2* velocityOut, float* linearDragOut);

    /// One blast. Every dynamic, non-sensor shape whose category passes
    /// maskBits and whose closest point lies within radius + falloff gets
    /// an outward impulse at that point: full strength inside radius,
    /// fading to zero across the falloff band. A shape with the blast inside
    /// it, its rounding included, is pushed in the direction from the blast
    /// to its body's center of mass; a blast inside it at the center of mass
    /// itself pushes nothing.
    typedef struct m2ExplosionDef
    {
        m2Pos2 position;
        float radius;  // 0 to M2_LOCAL_LIMIT
        float falloff; // above 0, to M2_LOCAL_LIMIT
        float impulse; // N s at full strength, within M2_IMPULSE_LIMIT
        M2_ALIGN8 uint64_t maskBits;
        int32_t internalValue; // the cookie m2DefaultExplosionDef sets
    } m2ExplosionDef;

    /// Returns an explosion def: radius 1, falloff 0.5, impulse 1, every
    /// category.
    ///
    /// @return The default def; set the position.
    /// @par Thread safety
    /// Safe from any thread.
    M2_API m2ExplosionDef m2DefaultExplosionDef(void);

    /// Sets off an explosion. Each body's velocity saturates at M2_SPEED_LIMIT
    /// per axis. A bad def counts one misuse. Journaled as one
    /// operation.
    ///
    /// @param world  The world.
    /// @param def    The blast, from m2DefaultExplosionDef.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2World_Explode(m2World* world, const m2ExplosionDef* def);

    /// Allows or forbids sleep in the whole world. Forbidding wakes every
    /// sleeping dynamic body. Journaled.
    ///
    /// @param world  The world.
    /// @param flag   True to allow sleep.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2World_EnableSleep(m2World* world, bool flag);

    /// Tells whether the world allows sleep.
    ///
    /// @param world  The world.
    /// @return True when allowed; false for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API bool m2World_IsSleepEnabled(const m2World* world);

    /// Debug drawing: the world walks its state and calls back, and the
    /// host renders. Polygon vertices arrive body-local with the body's
    /// f64 origin and rotation, so a renderer can subtract its camera in
    /// doubles and stay steady far from the origin. A null callback skips
    /// that primitive. Colors are 0xRRGGBB hints. Start from a zeroed
    /// struct, so a field a later minor release adds stays off.
    typedef struct m2DebugDraw
    {
        void (*drawPolygon)(const m2Vec2* localVertices, int32_t count, m2Pos2 origin,
                            m2Rot rotation, uint32_t color, void* context);
        void (*drawCircle)(m2Pos2 center, float radius, m2Rot rotation, uint32_t color,
                           void* context);
        void (*drawCapsule)(m2Pos2 p1, m2Pos2 p2, float radius, uint32_t color, void* context);
        void (*drawSegment)(m2Pos2 p1, m2Pos2 p2, uint32_t color, void* context);
        void (*drawPoint)(m2Pos2 p, float size, uint32_t color, void* context);
        bool drawShapes;
        bool drawJoints;
        bool drawContacts;
        bool drawContactForces; // per-point normal and friction impulse arrows
        bool drawAabbs;
        /// World units per unit of impulse for the force arrows; 0 or less
        /// draws them at the raw impulse.
        float forceScale;
        void* context;
    } m2DebugDraw;

    /// Draws the world through the callbacks. The callbacks are host code
    /// the world runs: they may read the world, never change it.
    ///
    /// @param world  The world; null draws nothing.
    /// @param draw   The callbacks and options; null draws nothing.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API void m2World_Draw(const m2World* world, const m2DebugDraw* draw);

    /// Wall-clock times of the last step's phases, each in milliseconds.
    /// They are not deterministic and never enter a snapshot or a hash.
    typedef struct m2Profile
    {
        float step;        // the whole m2World_Step
        float broadphase;  // broadphase and pair update
        float narrowphase; // narrowphase manifolds
        float solve;       // solver, continuous collision included
        float sleep;       // islands and sleep accounting
    } m2Profile;

    /// What a world holds and what it did: observer data. Reading the
    /// counters never touches the simulation, a snapshot or the hash, and
    /// twins given the same calls report the same counts. The counts of
    /// live objects, awake bodies, pairs and steps come from world state,
    /// so a restore brings them back with it. The last-step counts
    /// (constraintCount, colorCount, overflowCount and the three counts of
    /// drops) describe the last step this world completed and are zero
    /// before it; particleCreatesRefused and misuseCount add up over the
    /// world's life. Neither kind is state: it is not hashed or
    /// snapshotted, and a restore leaves it as it is, so right after a
    /// rollback the last-step counts still describe the step before it. A
    /// refused m2World_ReplayJournal leaves every count as it was before
    /// the call; only misuse by host code the replay ran stays counted.
    typedef struct m2Counters
    {
        int32_t bodyCount;
        int32_t awakeCount; // enabled, awake dynamic bodies
        int32_t shapeCount;
        int32_t jointCount;
        int32_t contactCount;    // live broadphase pairs
        int32_t touchingCount;   // pairs whose shapes touch
        int32_t constraintCount; // solved last step
        int32_t colorCount;      // solver graph colors used last step
        int32_t overflowCount;   // constraints in the serial bucket last step
        M2_ALIGN8 uint64_t stepCount;
        // Counted in every build. Poll them once per frame and alarm on
        // growth: there is no per-call callback, so healthy calls pay
        // nothing for the diagnosis. The three counts of the last step's
        // drops stop at INT32_MAX.
        int32_t pairsDropped;                      // body pairs dropped last step (pair table full)
        int32_t particlePairsDropped;              // particle pairs dropped last step (budget)
        int32_t particleBodyContactsDropped;       // particle body contacts dropped last step
        M2_ALIGN8 uint64_t particleCreatesRefused; // creates refused by a full pool, cumulative
        M2_ALIGN8 uint64_t misuseCount;            // calls refused as misuse, cumulative
        /// The pairs dropped in all steps, cumulative: what pairsDropped says of
        /// the last step alone. Most were only near. A counter, not state: it is
        /// not hashed or snapshotted, and a restore leaves it as it is.
        M2_ALIGN8 uint64_t allPairsDropped;
        /// Those of them from steps whose table was full of pairs that touch,
        /// cumulative: bodies sink into each other, and a sensor may miss who is
        /// in it. Raise m2WorldDef.shapeCapacity when this grows. While it does
        /// not, dropped pairs do little: only where very many are dropped may two
        /// bodies meet some steps before their pair is found. A counter, not
        /// state, like allPairsDropped.
        M2_ALIGN8 uint64_t touchingDropped;
    } m2Counters;

    /// Sums the kinetic energy of the awake dynamic bodies, in f64 and in
    /// body order, so two worlds given the same calls report the same
    /// bits. Sleeping bodies add nothing.
    ///
    /// @param world  The world.
    /// @return The energy, joules; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API double m2World_GetKineticEnergy(const m2World* world);

    /// Reads the times of the last step.
    ///
    /// @param world  The world.
    /// @return The times; zeroed for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2Profile m2World_GetProfile(const m2World* world);

    /// Reads the counters.
    ///
    /// @param world  The world.
    /// @return The counters; zeroed for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2Counters m2World_GetCounters(const m2World* world);

    /// Advances the simulation. Identical worlds given identical calls
    /// reach identical bits on every supported platform. Feed the same dt
    /// every step: 1/60 with 4 substeps is the tuned default. A refused
    /// step changes nothing, and every refusal but a null world's counts
    /// one misuse. Journaled.
    ///
    /// @param world         The world.
    /// @param dt            The step, seconds, from M2_MIN_STEP (1e-6)
    ///                      to M2_STEP_LIMIT (10).
    /// @param substepCount  The solver substeps, 1 to M2_MAX_SUBSTEPS.
    /// @return m2_success; m2_errorInvalid for a null world, a dt that
    ///         is NaN or 0 or below, or a substep count below 1;
    ///         m2_errorLimit for a dt outside M2_MIN_STEP to
    ///         M2_STEP_LIMIT or a substep count above M2_MAX_SUBSTEPS;
    ///         m2_errorBusy from host code the world is running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2World_Step(m2World* world, float dt, int32_t substepCount);

    /// Counts the steps taken since creation; a restore brings back the
    /// snapshot's count.
    ///
    /// @param world  The world.
    /// @return The count; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API uint64_t m2World_GetStepCount(const m2World* world);

    /// Returns the most bytes a snapshot of this world can take. It goes by
    /// the world's capacities, is fixed for the world's life and fits a
    /// size_t. A snapshot takes less, by how much is in the world:
    /// m2World_Snapshot says how much.
    ///
    /// @param world  The world.
    /// @return The size in bytes; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API int64_t m2World_GetSnapshotSize(const m2World* world);

    /// Writes the whole simulation state into caller memory. A failed
    /// snapshot zeroes the buffer, so it never holds what looks like part
    /// of a snapshot: a host that keeps a ring of snapshot buffers sizes
    /// them with m2World_GetSnapshotSize first, or snapshots into a spare
    /// buffer and swaps it in on success. A snapshot's size goes by
    /// what is in the world, not by its capacities: store the bytes
    /// written, not the whole buffer. The rest of the buffer is zeroed, up
    /// to m2World_GetSnapshotSize at most, so a capacity near the
    /// snapshot's size spares that work.
    ///
    /// @param world      The world.
    /// @param bufferOut  Receives the snapshot, and zeros behind it up to
    ///                   the capacity or m2World_GetSnapshotSize, whichever
    ///                   is less; zeros over the whole capacity on failure.
    /// @param capacity   The length of bufferOut, in bytes, not below 0. A
    ///                   null bufferOut with capacity 0 measures: it returns
    ///                   m2_errorCapacity and the size needed, and counts no
    ///                   misuse.
    /// @param bytesOut   Receives the bytes written; with m2_errorCapacity,
    ///                   the size needed; 0 on any other failure.
    /// @return m2_success; m2_errorInvalid for a null world or bytesOut, a
    ///         null bufferOut with a capacity above 0 or a negative capacity;
    ///         m2_errorCapacity when capacity is below what the snapshot
    ///         takes now, which m2World_GetSnapshotSize never is.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_NODISCARD M2_API m2Result m2World_Snapshot(const m2World* world, void* bufferOut,
                                                  int64_t capacity, int64_t* bytesOut);

    /// Restores a snapshot of a world with the same shape: the same
    /// capacities and the same particle radius in its def. Everything,
    /// bodies, id pools and the step count included, returns to the
    /// snapshot's instant, bit for bit, and the event streams clear. End
    /// events a destroy or a disable queued for the next step are state:
    /// the snapshot carries them, and the next step delivers them. Only
    /// the minor version that wrote a snapshot reads it (M2_ABI_VERSION).
    /// The buffer is checked before any byte lands: a header from another
    /// minor version, build or world shape, an index or count out of range,
    /// flags that are not flags and non-finite state are refused, and the
    /// world stays as it was. The checks make every index safe; they do not
    /// rebuild every structural invariant (tree shape, list links), so
    /// restore only snapshots this library wrote. A restore while recording
    /// is recorded.
    ///
    /// @param world   The world.
    /// @param buffer  The snapshot.
    /// @param size    Its length, in bytes, or that of the buffer that holds
    ///                it: what lies past the snapshot is not read.
    /// @return m2_success; m2_errorVersion for a snapshot another minor
    ///         version or build wrote, and m2_errorFormat for other bytes
    ///         that fail the checks, a world of another shape included,
    ///         neither of which counts misuse; m2_errorInvalid for a null buffer, which
    ///         counts one; m2_errorBusy from host code the world is running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2World_Restore(m2World* world, const void* buffer, int64_t size);

    /// Hashes every piece of state the step reads and a call can change:
    /// the world's gravity, wind, sleeping switch and step count; every
    /// live body, shape, chain, joint, particle and water volume, each
    /// field keyed by its slot (pose, velocities, forces, mass data,
    /// damping, gravity scale, locks, dominance, sleep and enable state;
    /// geometry, materials, filter and sensor flag; joint anchors,
    /// lengths, ranges, motor, spring and break settings, targets and
    /// impulses; particle and volume settings); the contact pairs, their
    /// touching flags and manifolds; each shape's fat box and moved flag in
    /// the broadphase, from which the next pairs are found; the particle
    /// springs and triads; and each id pool's free order and generations,
    /// which decide where the next object lands and the id it gets. Two
    /// worlds with the same hash step on to the same bits. Not hashed: user
    /// data, events, and the broadphase tree's shape, which decides only
    /// the order a query meets the boxes in. The value changes between
    /// library versions. Present in every build: it is how a divergence is
    /// found.
    ///
    /// @param world  The world.
    /// @return The hash; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API uint64_t m2World_Hash(const m2World* world);

    /// A world's memory footprint.
    typedef struct m2MemoryUsage
    {
        M2_ALIGN8 int64_t
            persistentBytes; // everything creation allocated, the world struct included
    } m2MemoryUsage;

    /// Reports a world's memory footprint. It is fixed for the world's
    /// life: pools never grow, step scratch lives in them, and a journal's
    /// buffer is the host's.
    ///
    /// @param world  The world.
    /// @return The footprint; zeroed for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2MemoryUsage m2World_GetMemoryUsage(const m2World* world);

    /// Hashes of the world's parts, for hunting a divergence.
    typedef struct m2WorldHashParts
    {
        M2_ALIGN8 uint64_t world;     // step count, gravity, wind and sleeping
        M2_ALIGN8 uint64_t bodies;    // bodies, their shapes and chains, and their id pools
        M2_ALIGN8 uint64_t contacts;  // pairs, their touching flags and manifolds
        M2_ALIGN8 uint64_t joints;    // joint settings and impulses, and the joint id pool
        M2_ALIGN8 uint64_t particles; // particles and the jelly nets, and the particle id pool
        M2_ALIGN8 uint64_t volumes;   // water volumes and their id pool
    } m2WorldHashParts;

    /// Hashes each part of the world. Compare two runs part by part each
    /// step: the step where a part first differs names the moment, and the
    /// part names the subsystem. The values are diagnostics: they change
    /// between library versions, and m2World_Hash is not built from them.
    ///
    /// @param world  The world.
    /// @return The hashes; zeroed for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2WorldHashParts m2World_GetHashParts(const m2World* world);

    /// A water volume of a world: a 1-based slot and a generation.
    typedef struct m2WaterVolumeId
    {
        uint32_t index1; // 1-based slot, 0 = null
        uint32_t generation;
    } m2WaterVolumeId;

    static const m2WaterVolumeId m2_nullWaterVolumeId = {0, 0};

    /// Water without particles: an axis-aligned region and a horizontal
    /// surface. Every awake dynamic body whose origin lies in the region
    /// feels buoyancy on the part of each shape below the surface (exact
    /// for circles and polygons, a box fraction for capsules and
    /// segments), linear and angular drag, and the flow. Far cheaper than a
    /// particle pool where one would be overkill.
    typedef struct m2WaterVolumeDef
    {
        m2WorldAabb bounds;       // the region, world space; upper above lower on both axes
        M2_ALIGN8 double surface; // the waterline, world y
        float density;            // buoyant force per submerged area; 0 to M2_DENSITY_LIMIT
        float linearDrag;         // velocity damping per submerged area; 0 to M2_RATE_LIMIT
        float angularDrag;        // spin damping; 0 to M2_RATE_LIMIT
        m2Vec2 flow;              // the current, m/s, within M2_SPEED_LIMIT per axis
        M2_ALIGN8 uint64_t userData;
        int32_t internalValue; // the cookie m2DefaultWaterVolumeDef sets
    } m2WaterVolumeDef;

    /// Returns a water volume def: density 2, linear drag 1, angular drag
    /// 0.5, no flow, and a box of one point at the origin, which
    /// m2CreateWaterVolume refuses until the bounds are set.
    ///
    /// @return The default def; set the bounds and the surface.
    /// @par Thread safety
    /// Safe from any thread.
    M2_API m2WaterVolumeDef m2DefaultWaterVolumeDef(void);

    /// Creates a water volume. Journaled.
    ///
    /// @param world      The world.
    /// @param def        The volume, from m2DefaultWaterVolumeDef.
    /// @param volumeOut  Receives the volume; the null id on failure.
    /// @return m2_success; m2_errorInvalid for a bad def, a box with no
    ///         area among them (upper at or below lower on either axis,
    ///         which can never hold a body), or a null argument;
    ///         m2_errorLimit for a value past its published bound; m2_errorCapacity when the volume
    ///         pool is full, a pool of 0 included, which counts no misuse; m2_errorBusy from host
    ///         code the world is running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2CreateWaterVolume(m2World* world, const m2WaterVolumeDef* def,
                                                     m2WaterVolumeId* volumeOut);

    /// Destroys a water volume. Journaled.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume.
    /// @return m2_success; m2_errorInvalid for a null world;
    ///         m2_errorStale when it is already gone;
    ///         m2_errorBusy from host code the world is running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2DestroyWaterVolume(m2World* world, m2WaterVolumeId volumeId);

    /// Tells whether a volume id names a live volume. Counts no misuse.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume.
    /// @return True for a live volume.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API bool m2WaterVolume_IsValid(const m2World* world, m2WaterVolumeId volumeId);

    /// Moves a volume's waterline: a rising tide, a draining tank. A stale
    /// id or a non-finite surface counts one misuse. Journaled.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume.
    /// @param surface   The new waterline, world y.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2WaterVolume_SetSurface(m2World* world, m2WaterVolumeId volumeId, double surface);

    /// Reads a volume's waterline.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume; a stale id counts one misuse.
    /// @return The waterline; 0 for a stale id.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API double m2WaterVolume_GetSurface(const m2World* world, m2WaterVolumeId volumeId);

    /// Reads a volume's game data.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume; a stale id counts one misuse.
    /// @return The value; 0 for a stale id.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API uint64_t m2WaterVolume_GetUserData(const m2World* world, m2WaterVolumeId volumeId);

    /// Sets a volume's opaque game data, kept through snapshots and journals.
    ///
    /// @param world     The world.
    /// @param volumeId  The volume; a stale id changes nothing and counts one
    ///                  misuse.
    /// @param userData  Any value.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_API void m2WaterVolume_SetUserData(m2World* world, m2WaterVolumeId volumeId,
                                          uint64_t userData);

    /// Returns the most a journal tape can take before its first operation:
    /// its header and the snapshot it embeds. Size a tape as this plus room
    /// for the operations.
    ///
    /// @param world  The world.
    /// @return The size in bytes; 0 for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API int64_t m2World_GetJournalBaseSize(const m2World* world);

    /// Starts recording a journal into caller memory: a snapshot first,
    /// then every call that changes the world, the steps and the restores
    /// included, with floats as their exact bits. The buffer must stay
    /// valid until m2World_StopJournal.
    ///
    /// @param world     The world.
    /// @param buffer    Receives the tape.
    /// @param capacity  The length of buffer, in bytes, not below 0.
    /// @return m2_success; m2_errorInvalid for a null buffer, a negative
    ///         capacity or one a size_t cannot hold; m2_errorCapacity when capacity is below
    ///         what the header and the snapshot take now, which
    ///         m2World_GetJournalBaseSize never is; m2_errorState when the world is
    ///         already recording; m2_errorBusy from host code the world is
    ///         running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2World_StartJournal(m2World* world, void* buffer,
                                                      int64_t capacity);

    /// Stops recording. Operations that did not fit make the tape unusable:
    /// it is never cut short silently.
    ///
    /// @param world     The world.
    /// @param bytesOut  Receives the tape's size; 0 on failure, except that
    ///                  m2_errorBusy leaves it as it was.
    /// @return m2_success; m2_errorInvalid for a null world or bytesOut;
    ///         m2_errorCapacity when the operations overflowed the buffer;
    ///         m2_errorState when the world was not recording; m2_errorBusy
    ///         from host code the world is running.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2World_StopJournal(m2World* world, int64_t* bytesOut);

    /// Replays a tape: restores the snapshot it embeds and applies its
    /// operations through the same calls that recorded them. It is atomic:
    /// a tape that is malformed or truncated, that carries a value one of
    /// its calls refuses (a void call included), or that recreates an
    /// object under another id than the recording saw, is refused and the
    /// world stays as it was, its event streams and counters included; only
    /// misuse by host code the replay ran stays counted. Only the minor
    /// version that wrote a tape replays it (M2_ABI_VERSION); a tape from
    /// another minor version, build or world shape is refused too.
    ///
    /// @param world  The world.
    /// @param data   The tape.
    /// @param size   Its length, in bytes.
    /// @return m2_success; m2_errorVersion for a tape, or its embedded
    ///         snapshot, another minor version or build wrote, and
    ///         m2_errorFormat for another tape that fails its checks (a
    ///         record the world refuses included), neither of which counts
    ///         misuse; m2_errorInvalid for a null data pointer or a size a
    ///         size_t cannot hold, which counts one; m2_errorState while the
    ///         world is recording; m2_errorBusy from host code the world is
    ///         running; m2_errorCapacity when the allocator cannot give the
    ///         replay its scratch memory.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time.
    M2_NODISCARD M2_API m2Result m2World_ReplayJournal(m2World* world, const void* data,
                                                       int64_t size);

#ifdef __cplusplus
}
#endif

#endif // MAUL2D_WORLD_H
