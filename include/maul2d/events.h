// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Event streams: contact begin and end, sensor overlaps and joint
// breaks, collected during a step and read after it.

#ifndef MAUL2D_EVENTS_H
#define MAUL2D_EVENTS_H

#include "maul2d/joint.h"
#include "maul2d/shape.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /// A contact that began touching during a step. Begin and end events
    /// pair up: every path that ends a touching contact (separation, a lost
    /// pair, a destroyed shape or body, a filter or type change) emits its
    /// end. A begin carries what a game reacts to (where, which way, how
    /// hard), never the internal manifold, whose layout stays free to
    /// change.
    typedef struct m2ContactBeginEvent
    {
        m2ShapeId shapeIdA; // the lower shape index of the pair
        m2ShapeId shapeIdB;
        M2_ALIGN8 uint64_t step; // the step the event belongs to
        m2Vec2 normal;           // world frame, from shape A toward shape B
        float approachSpeed;     // closing speed along the normal, never negative
        int32_t pointCount;
        m2Pos2 points[2]; // world contact positions
        /// Each shape's surface type as the contact began; see m2ShapeDef.
        M2_ALIGN8 uint64_t materialIdA;
        M2_ALIGN8 uint64_t materialIdB;
    } m2ContactBeginEvent;

    /// A contact that stopped touching during a step.
    typedef struct m2ContactEndEvent
    {
        m2ShapeId shapeIdA; // the ids as they were when the touch ended
        m2ShapeId shapeIdB;
        M2_ALIGN8 uint64_t step;
    } m2ContactEndEvent;

    /// The contact events of the last step, in canonical order.
    typedef struct m2ContactEvents
    {
        const m2ContactBeginEvent* beginEvents;
        const m2ContactEndEvent* endEvents;
        int32_t beginCount;
        int32_t endCount;
    } m2ContactEvents;

    /// Returns the contact events of the last step. Events are polled,
    /// never called back. After a rollback, the steps simulated again emit
    /// their events again; a host that must see each once keys them by
    /// step and shape ids.
    ///
    /// @param world  The world.
    /// @return Arrays the world owns, in canonical order, valid until the
    ///         next m2World_Step or m2World_Restore of this world; a restore
    ///         clears them. Empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2ContactEvents m2World_GetContactEvents(const m2World* world);

    /// A shape that began overlapping a sensor during a step. Two sensors
    /// never detect each other, so every sensor event has exactly one
    /// sensor. Begin and end events pair up as contact events do.
    typedef struct m2SensorBeginEvent
    {
        m2ShapeId sensorShapeId;
        m2ShapeId visitorShapeId; // the shape inside the sensor
        M2_ALIGN8 uint64_t step;  // the step the event belongs to
    } m2SensorBeginEvent;

    /// A shape that stopped overlapping a sensor during a step.
    typedef struct m2SensorEndEvent
    {
        m2ShapeId sensorShapeId; // the ids as they were when the overlap ended
        m2ShapeId visitorShapeId;
        M2_ALIGN8 uint64_t step;
    } m2SensorEndEvent;

    /// The sensor events of the last step, in canonical pair order.
    typedef struct m2SensorEvents
    {
        const m2SensorBeginEvent* beginEvents;
        const m2SensorEndEvent* endEvents;
        int32_t beginCount;
        int32_t endCount;
    } m2SensorEvents;

    /// Returns the sensor events of the last step. A shape is inside a
    /// sensor while the two overlap, touching included, where the step's
    /// solve left them; nearness does not count. A destroyed or filtered
    /// overlap always emits its end.
    ///
    /// @param world  The world.
    /// @return Arrays the world owns, in canonical order, valid until the
    ///         next m2World_Step or m2World_Restore of this world. Empty for
    ///         a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2SensorEvents m2World_GetSensorEvents(const m2World* world);

    /// A joint that exceeded its break limits during a step. Its id is
    /// already stale when the event is read. Two worlds given the same
    /// calls break the same joints on the same step.
    typedef struct m2JointBreakEvent
    {
        m2JointId jointId; // the id the joint had
        M2_ALIGN8 uint64_t step;
        float force;  // the reaction force that broke it
        float torque; // the reaction torque that broke it
    } m2JointBreakEvent;

    /// The joint events of the last step.
    typedef struct m2JointEvents
    {
        const m2JointBreakEvent* breakEvents;
        int32_t breakCount;
    } m2JointEvents;

    /// Returns the joints that broke during the last step.
    ///
    /// @param world  The world.
    /// @return An array the world owns, in ascending joint order, valid
    ///         until the next m2World_Step or m2World_Restore of this world.
    ///         Empty for a null world.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API m2JointEvents m2World_GetJointEvents(const m2World* world);

    /// Lists the shapes inside a sensor, in canonical pair order: those
    /// that overlapped it where the last step left them. A shape moved
    /// since is counted again at the next step's end.
    ///
    /// @param world          The world.
    /// @param sensorShapeId  The sensor. A stale id or a shape that is not a
    ///                       sensor counts one misuse.
    /// @param overlapsOut    Receives up to capacity shape ids; zeros over the whole capacity on
    ///                       failure. May be null with a capacity of 0 to measure.
    /// @param capacity       The length of overlapsOut, not below 0.
    /// @return The number of shapes inside, which may exceed capacity.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API int32_t m2Shape_GetSensorOverlaps(const m2World* world, m2ShapeId sensorShapeId,
                                             m2ShapeId* overlapsOut, int32_t capacity);

    /// One contact touching now, as the solver last saw it. Compare its
    /// fields, not its bytes: the padding between them is not written.
    typedef struct m2ContactData
    {
        m2ShapeId shapeIdA;
        m2ShapeId shapeIdB;
        m2Vec2 normal; // world frame, from A to B
        int32_t pointCount;
        float separations[2];
        float normalImpulses[2];
        float tangentImpulses[2];
        M2_ALIGN8 uint64_t materialIdA; // each shape's surface type; see m2ShapeDef
        M2_ALIGN8 uint64_t materialIdB;
    } m2ContactData;

    /// Lists the solid contacts touching now, in canonical pair order.
    /// Sensor overlaps are not contacts and are left out.
    ///
    /// @param world     The world.
    /// @param dataOut   Receives up to capacity contacts; zeros over the whole capacity on failure.
    ///                  May be null with a capacity of 0 to measure.
    /// @param capacity  The length of dataOut, not below 0.
    /// @return The number of touching contacts, which may exceed capacity.
    /// @par Thread safety
    /// Safe from any thread; a world is used by one thread at a time, or by
    /// several readers at once.
    M2_API int32_t m2World_GetContactData(const m2World* world, m2ContactData* dataOut,
                                          int32_t capacity);

#ifdef __cplusplus
}
#endif

#endif // MAUL2D_EVENTS_H
