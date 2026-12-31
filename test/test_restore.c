// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Hostile snapshots that pass every per-array check but break how the
// arrays fit together: a free queue that hands a slot out twice, a shape
// list that loops, owners that are dead, broadphase trees with broken
// links, a moved list out of step with its flags, pairs out of order. Each
// edit is made at the field's place in a real snapshot, found through the
// state table, and each restore must refuse it, change nothing and count
// no misuse. fuzz_snapshot found these as heap overflows, stack overflows
// and invalid worlds.

#include "dynamic_tree.h"
#include "geometry.h"
#include "helpers.h"
#include "joint.h"
#include "joint_row.h"
#include "journal.h"
#include "snapshot_check.h"
#include "state_block.h"
#include "state_image.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include "maul2d/maul2d.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// Where a snapshot's header holds the snapshot's own size and its counts.
enum
{
    SIZE_AT = 56,
    COUNTS_AT = SIZE_AT + 8,
    HEADER_BYTES = COUNTS_AT + 4 * M2_STATE_EXTENTS + 4
};

typedef struct Scene
{
    m2World* world;
    uint8_t* valid; // the world's state image, which the edits copy
    int64_t size;
    m2BodyId ground;
    m2BodyId boxA;
    m2BodyId boxB;
    m2BodyId lift; // alone in the kinematic tree
} Scene;

static void TakeValid(Scene* scene, const char* what)
{
    scene->size = ImageSize(scene->world);
    scene->valid = (uint8_t*)malloc((size_t)scene->size);
    CHECK(scene->valid != NULL, what);
    CopyImage(scene->world, scene->valid, false);
}

// Makes a volume, which nothing touches, and takes two more slots each of
// the bodies, the shapes and the particles and frees them again: a snapshot
// holds the order of the freed slots.
static void UseAndFree(m2World* world)
{
    m2BodyDef bodyDef = m2DefaultBodyDef();
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.1f};
    m2BodyId bodies[2];
    m2ParticleId particles[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        bodyDef.position = (m2Pos2){-20.0 - (double)i, 20.0};
        bodies[i] = NewBody(world, &bodyDef);
        NewCircleShape(world, bodies[i], &shapeDef, &ball);
        particles[i] =
            EmitParticle(world, (m2Pos2){30.0 + (double)i, 9.0}, (m2Vec2){0.0f, 0.0f}, 0);
    }
    m2WaterVolumeDef pool = m2DefaultWaterVolumeDef();
    pool.bounds = (m2WorldAabb){{50.0, 50.0}, {51.0, 51.0}};
    CHECK(NewWaterVolume(world, &pool).index1 != 0, "the volume is made");
    for (int32_t i = 0; i < 2; ++i)
    {
        CHECK(m2DestroyBody(world, bodies[i]) == m2_success &&
                  m2DestroyParticle(world, particles[i]) == m2_success,
              "the spare body and particle go");
    }
}

// Three bodies, shapes on each (a chain on the ground), a joint and a few
// particles, stepped the given number of times so trees, and after the
// boxes land the pairs, hold state.
static Scene MakeSceneAfter(int32_t steps)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 16;
    def.jointCapacity = 4;
    def.particleCapacity = 8;
    def.waterVolumeCapacity = 1;
    scene.world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    scene.ground = NewBody(scene.world, &groundDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(5.0f, 0.5f);
    NewPolygonShape(scene.world, scene.ground, &shapeDef, &slab);
    m2Vec2 ridge[4] = {{-6.0f, 2.0f}, {-5.0f, 0.5f}, {-4.0f, 0.5f}, {-3.0f, 2.0f}};
    m2ChainDef chainDef = m2DefaultChainDef();
    chainDef.points = ridge;
    chainDef.count = 4;
    NewChain(scene.world, scene.ground, &chainDef);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    boxDef.position = (m2Pos2){0.0, 1.0};
    scene.boxA = NewBody(scene.world, &boxDef);
    boxDef.position = (m2Pos2){0.5, 2.0};
    scene.boxB = NewBody(scene.world, &boxDef);
    m2Polygon box = m2MakeBox(0.4f, 0.4f);
    NewPolygonShape(scene.world, scene.boxA, &shapeDef, &box);
    NewPolygonShape(scene.world, scene.boxB, &shapeDef, &box);
    boxDef.type = m2_kinematicBody;
    boxDef.position = (m2Pos2){8.0, 1.0};
    scene.lift = NewBody(scene.world, &boxDef);
    NewPolygonShape(scene.world, scene.lift, &shapeDef, &box);
    m2RevoluteJointDef pin = m2DefaultRevoluteJointDef();
    pin.bodyIdA = scene.boxA;
    pin.bodyIdB = scene.boxB;
    NewRevoluteJoint(scene.world, &pin);
    for (int32_t i = 0; i < 3; ++i)
    {
        EmitParticle(scene.world, (m2Pos2){3.0 + 0.1 * (double)i, 0.6}, (m2Vec2){0.0f, 0.0f}, 0);
    }
    UseAndFree(scene.world);
    for (int32_t i = 0; i < steps; ++i)
    {
        Step(scene.world, 1.0f / 60.0f, 4);
    }
    TakeValid(&scene, "the scene snapshots");
    return scene;
}

static Scene MakeScene(void)
{
    return MakeSceneAfter(10);
}

static void FreeScene(Scene* scene)
{
    free(scene->valid);
    m2DestroyWorld(scene->world);
}

// --- Reading and writing fields in a state image ----------------------------

// The open snapshot an edit writes into, when it writes into one: what is
// kept for every slot or once lies there as it does in an image.
static const m2StateBlock* s_packed;

static uint8_t* At(const Scene* scene, uint8_t* block, const void* field)
{
    if (s_packed != NULL)
    {
        return (uint8_t*)(uintptr_t)m2StateIncoming(scene->world, s_packed, field);
    }
    return ImageField(scene->world, block, field);
}

static int32_t GetI32(const uint8_t* array, int32_t index)
{
    int32_t value;
    memcpy(&value, array + (size_t)index * sizeof(value), sizeof(value));
    return value;
}

static void PutI32(uint8_t* array, int32_t index, int32_t value)
{
    memcpy(array + (size_t)index * sizeof(value), &value, sizeof(value));
}

static m2TreeNode GetNode(const uint8_t* nodes, int32_t index)
{
    m2TreeNode node;
    memcpy(&node, nodes + (size_t)index * sizeof(node), sizeof(node));
    return node;
}

static void PutNode(uint8_t* nodes, int32_t index, m2TreeNode node)
{
    memcpy(nodes + (size_t)index * sizeof(node), &node, sizeof(node));
}

typedef void (*Edit)(const Scene* scene, uint8_t* block);

// Restores an image of one world's state, packed into a snapshot, into a
// world.
static m2Result RestoreInto(m2World* world, const m2World* of, uint8_t* image)
{
    uint8_t* packed = NULL;
    int64_t size = PackImage(of, image, &packed);
    m2Result result = m2World_Restore(world, packed, size);
    free(packed);
    return result;
}

static m2Result RestoreImage(const Scene* scene, uint8_t* image)
{
    return RestoreInto(scene->world, scene->world, image);
}

// Whether a packed image differs from the packed valid one: an edit a
// snapshot leaves out would test nothing.
static bool PackDiffers(const Scene* scene, const uint8_t* packed, int64_t size)
{
    uint8_t* valid = NULL;
    int64_t validSize = PackImage(scene->world, scene->valid, &valid);
    bool differs = validSize != size || memcmp(valid, packed, (size_t)size) != 0;
    free(valid);
    return differs;
}

static void ExpectBytesRefused(const Scene* scene, const uint8_t* bytes, int64_t size,
                               const char* what)
{
    uint64_t hash = m2World_Hash(scene->world);
    uint64_t misuse = m2World_GetCounters(scene->world).misuseCount;
    m2Result result = m2World_Restore(scene->world, bytes, size);
    CHECK(result == m2_errorFormat, what);
    CHECK(m2World_Hash(scene->world) == hash &&
              m2World_GetCounters(scene->world).misuseCount == misuse,
          "a refused snapshot changes nothing and counts nothing");
}

// Opens a snapshot's arrays by its header's counts.
static bool OpenPacked(const Scene* scene, const uint8_t* packed, int64_t size, m2StateBlock* block)
{
    m2StateCounts counts;
    memcpy(&counts, packed + COUNTS_AT, sizeof(counts));
    size_t taken = 0;
    return m2StateOpen(scene->world, packed + HEADER_BYTES, (size_t)size - HEADER_BYTES, &counts,
                       block, &taken);
}

// The valid snapshot with an edit written into its bytes: for one that
// breaks what says how much of each array there is, which no world with
// such cursors could write. Returns its size; the caller frees *out.
static int64_t EditPacked(const Scene* scene, Edit edit, uint8_t** out)
{
    int64_t size = PackImage(scene->world, scene->valid, out);
    m2StateBlock block;
    CHECK(size > 0 && OpenPacked(scene, *out, size, &block), "the valid snapshot opens");
    s_packed = &block;
    edit(scene, *out);
    s_packed = NULL;
    return size;
}

static void ExpectPackedRefused(const Scene* scene, Edit edit, const char* what)
{
    uint8_t* packed = NULL;
    int64_t size = EditPacked(scene, edit, &packed);
    CHECK(PackDiffers(scene, packed, size), "the edit is in the snapshot");
    ExpectBytesRefused(scene, packed, size, what);
    free(packed);
}

static void ExpectRefused(const Scene* scene, Edit edit, const char* what)
{
    uint8_t* image = (uint8_t*)malloc((size_t)scene->size);
    CHECK(image != NULL, "a copy of the image");
    if (image == NULL)
    {
        return;
    }
    memcpy(image, scene->valid, (size_t)scene->size);
    edit(scene, image);
    uint8_t* packed = NULL;
    int64_t size = PackImage(scene->world, image, &packed);
    CHECK(size > 0 && PackDiffers(scene, packed, size), "the edit is in the snapshot");
    ExpectBytesRefused(scene, packed, size, what);
    free(packed);
    free(image);
}

// --- The edits ----------------------------------------------------------------

// Where a ring of capacity places, `used` of which were ever handed out,
// holds its k-th freed one: behind all the ones never used.
static int32_t FreedAt(int32_t head, int32_t capacity, int32_t used, int32_t k)
{
    return (head + capacity - used + k) % capacity;
}

// The body queue hands its first freed slot out twice: [..., 4, 4].
static void QueueRepeatsASlot(const Scene* scene, uint8_t* block)
{
    const m2Bodies* b = &scene->world->bodies;
    uint8_t* queue = At(scene, block, &b->freeQueue);
    int32_t first = FreedAt(b->freeHead, b->bodyCapacity, b->maxBodyIndex, 0);
    PutI32(queue, (first + 1) % b->bodyCapacity, GetI32(queue, first));
}

// The body queue hands out a live body.
static void QueueHoldsALiveSlot(const Scene* scene, uint8_t* block)
{
    const m2Bodies* b = &scene->world->bodies;
    PutI32(At(scene, block, &b->freeQueue),
           FreedAt(b->freeHead, b->bodyCapacity, b->maxBodyIndex, 0),
           (int32_t)scene->boxA.index1 - 1);
}

// The particle queue hands its first freed slot out twice.
static void ParticleQueueRepeatsASlot(const Scene* scene, uint8_t* block)
{
    const m2Particles* p = &scene->world->particles;
    uint8_t* queue = At(scene, block, &p->particleFreeQueue);
    int32_t first = FreedAt(p->particleFreeHead, p->particleCapacity, p->maxParticleIndex, 0);
    PutI32(queue, (first + 1) % p->particleCapacity, GetI32(queue, first));
}

// A body's shape list loops back onto its first shape.
static void ShapeListLoops(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    int32_t first = GetI32(At(scene, block, &w->bodies.bodyShapeHead), 0);
    uint8_t* next = At(scene, block, &w->shapes.shapeNext);
    int32_t last = first;
    while (GetI32(next, last) != -1)
    {
        last = GetI32(next, last);
    }
    PutI32(next, last, first);
}

// A listed shape names another body as its owner.
static void ShapeNamesAnotherBody(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    int32_t first = GetI32(At(scene, block, &w->bodies.bodyShapeHead), 0);
    PutI32(At(scene, block, &w->shapes.shapeBody), first, (int32_t)scene->boxA.index1 - 1);
}

// The chain belongs to a body slot no body holds.
static void ChainOnADeadBody(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->chains.chainBody), 0, 7);
}

// The joint's second body is a slot no body holds.
static void JointToADeadBody(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->joints.jointBodyB), 0, 7);
}

// A body's center of mass moves far past M2_LOCAL_LIMIT.
static void BodyCenterTooFar(const Scene* scene, uint8_t* block)
{
    m2Vec2 center = {1e30f, 0.0f};
    uint8_t* centers = At(scene, block, &scene->world->bodies.localCenters);
    memcpy(centers + (size_t)(scene->boxA.index1 - 1) * sizeof(center), &center, sizeof(center));
}

// One float of a body's mass data, as stored.
static void PutBodyFloat(const Scene* scene, uint8_t* block, const void* field, m2BodyId body,
                         float value)
{
    uint8_t* bytes = At(scene, block, field);
    memcpy(bytes + (size_t)(body.index1 - 1) * sizeof(float), &value, sizeof(value));
}

// A dynamic box's inverse mass doubles: no longer what its shape gives it.
static void DerivedMassLies(const Scene* scene, uint8_t* block)
{
    float invMass = scene->world->bodies.invMass[scene->boxA.index1 - 1];
    PutBodyFloat(scene, block, &scene->world->bodies.invMass, scene->boxA, 2.0f * invMass);
}

// A dynamic box's center of mass moves a millimeter off its shape's.
static void DerivedCenterMoves(const Scene* scene, uint8_t* block)
{
    m2Vec2 center = scene->world->bodies.localCenters[scene->boxA.index1 - 1];
    m2Vec2 moved = {center.x + 0.001f, center.y};
    uint8_t* centers = At(scene, block, &scene->world->bodies.localCenters);
    memcpy(centers + (size_t)(scene->boxA.index1 - 1) * sizeof(moved), &moved, sizeof(moved));
}

// The static ground claims an override, which only a dynamic body takes.
static void StaticOverride(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->bodies.massOverrides)[scene->ground.index1 - 1] = 1;
}

// A dynamic box claims an override with a negative inverse mass.
static void OverrideNegativeMass(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->bodies.massOverrides)[scene->boxA.index1 - 1] = 1;
    PutBodyFloat(scene, block, &scene->world->bodies.invMass, scene->boxA, -1.0f);
}

// The pin's anchor on its first body moves past M2_LOCAL_LIMIT.
static void JointAnchorTooFar(const Scene* scene, uint8_t* block)
{
    m2Vec2 anchor = {2.0f * M2_LOCAL_LIMIT, 0.0f};
    memcpy(At(scene, block, &scene->world->joints.jointLocalAnchorA), &anchor, sizeof(anchor));
}

// The dynamic tree's root, an interior node, loses its first child.
static uint8_t* DynamicTreeNodes(const Scene* scene, uint8_t* block, int32_t* root)
{
    const m2World* w = scene->world;
    m2DynamicTree tree;
    memcpy(&tree, At(scene, block, &w->broadphase.trees) + sizeof(tree) * m2_dynamicBody,
           sizeof(tree));
    *root = tree.root;
    return At(scene, block, &w->broadphase.treeNodes[m2_dynamicBody]);
}

static void TreeChildDisownsParent(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    m2TreeNode child = GetNode(nodes, top.child1);
    child.parent = top.child2;
    PutNode(nodes, top.child1, child);
}

// The root's second child points back at the root: a cycle.
static void TreeLoopsToRoot(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    top.child2 = root;
    PutNode(nodes, root, top);
}

// The root claims a height its children do not give it.
static void TreeHeightLies(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    top.height += 5;
    PutNode(nodes, root, top);
}

// The root's box no longer contains its first child's.
static void TreeBoxShrinks(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    top.aabb.upperBound = top.aabb.lowerBound;
    PutNode(nodes, root, top);
}

static void TreeNodePadSet(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    top.pad = 1;
    PutNode(nodes, root, top);
}

// The free list is dropped: its nodes belong nowhere.
static void TreeLosesFreeNodes(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    uint8_t* headers = At(scene, block, &w->broadphase.trees);
    m2DynamicTree tree;
    memcpy(&tree, headers + sizeof(tree) * m2_dynamicBody, sizeof(tree));
    tree.freeList = M2_NULL_NODE;
    memcpy(headers + sizeof(tree) * m2_dynamicBody, &tree, sizeof(tree));
}

// Two shapes swap proxies: each leaf names the other shape.
static void ProxiesSwap(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    uint8_t* proxies = At(scene, block, &w->broadphase.proxyIds);
    uint8_t* heads = At(scene, block, &w->bodies.bodyShapeHead);
    int32_t a = GetI32(heads, (int32_t)scene->boxA.index1 - 1);
    int32_t b = GetI32(heads, (int32_t)scene->boxB.index1 - 1);
    int32_t proxyA = GetI32(proxies, a);
    PutI32(proxies, a, GetI32(proxies, b));
    PutI32(proxies, b, proxyA);
}

// The moved list holds one shape twice.
static void MovedRepeatsAShape(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    PutI32(At(scene, block, &w->broadphase.movedCount), 0, 2);
    PutI32(At(scene, block, &w->broadphase.moved), 0, 0);
    PutI32(At(scene, block, &w->broadphase.moved), 1, 0);
    At(scene, block, &w->broadphase.inMoved)[0] = 1;
}

// The moved list holds a shape its flag says is not there.
static void MovedFlagMissing(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    PutI32(At(scene, block, &w->broadphase.movedCount), 0, 1);
    PutI32(At(scene, block, &w->broadphase.moved), 0, 0);
    At(scene, block, &w->broadphase.inMoved)[0] = 0;
}

// The first pair names a shape slot no shape holds.
static void PairNamesADeadShape(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    uint64_t key = ((uint64_t)0 << 32) | (uint64_t)(w->shapes.shapeCapacity - 1);
    PutI32(At(scene, block, &w->contacts.pairCount), 0, 1);
    memcpy(At(scene, block, &w->contacts.pairKeys), &key, sizeof(key));
}

// Queues one end event between the first two shape slots, as a destroy
// between steps would, then lets `change` spoil it.
static void QueueEnd(const Scene* scene, uint8_t* block, const void* countField,
                     const void* eventsField, void (*change)(const Scene*, m2ContactEndEvent*))
{
    m2ContactEndEvent e;
    memset(&e, 0, sizeof(e));
    e.shapeIdA = (m2ShapeId){1, 1};
    e.shapeIdB = (m2ShapeId){2, 1};
    memcpy(&e.step, At(scene, block, &scene->world->stepCount), sizeof(e.step));
    change(scene, &e);
    PutI32(At(scene, block, countField), 0, 1);
    memcpy(At(scene, block, eventsField), &e, sizeof(e));
}

static void FromTheNextStep(const Scene* scene, m2ContactEndEvent* e)
{
    (void)scene;
    e->step += 1;
}

static void PastTheShapePool(const Scene* scene, m2ContactEndEvent* e)
{
    e->shapeIdB.index1 = (uint32_t)scene->world->shapes.shapeCapacity + 1;
}

static void SlotZero(const Scene* scene, m2ContactEndEvent* e)
{
    (void)scene;
    e->shapeIdA.index1 = 0;
}

// A queued contact end stamped with a step that has not run.
static void QueuedEndFromAnotherStep(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    QueueEnd(scene, block, &w->events.pendingEndCount, &w->events.pendingEndEvents,
             FromTheNextStep);
}

// A queued contact end naming a slot past the shape pool.
static void QueuedEndPastThePool(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    QueueEnd(scene, block, &w->events.pendingEndCount, &w->events.pendingEndEvents,
             PastTheShapePool);
}

// A queued sensor end naming slot 0, which no id holds.
static void QueuedSensorEndSlotZero(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    QueueEnd(scene, block, &w->events.pendingSensorEndCount, &w->events.pendingSensorEnd, SlotZero);
}

// More queued contact ends than pairs.
static void QueuedEndsPastThePairs(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    PutI32(At(scene, block, &w->events.pendingEndCount), 0, w->contacts.pairCapacity + 1);
}

// A geometry edit on the first shape of a body, through the stored union.
static void EditGeometry(const Scene* scene, uint8_t* block, m2BodyId owner,
                         void (*change)(m2ShapeGeometry* geometry))
{
    const m2World* w = scene->world;
    int32_t s = GetI32(At(scene, block, &w->bodies.bodyShapeHead), (int32_t)owner.index1 - 1);
    uint8_t* geometries = At(scene, block, &w->shapes.shapeGeometry);
    m2ShapeGeometry geometry;
    memcpy(&geometry, geometries + (size_t)s * sizeof(geometry), sizeof(geometry));
    change(&geometry);
    memcpy(geometries + (size_t)s * sizeof(geometry), &geometry, sizeof(geometry));
}

static void TurnFirstNormal(m2ShapeGeometry* geometry)
{
    geometry->polygon.normals[0] = (m2Vec2){0.0f, 1.0f};
}

static void FifthVertex(m2ShapeGeometry* geometry)
{
    geometry->polygon.vertices[4].y = 1.0f; // a box has four
}

static void FifthNormal(m2ShapeGeometry* geometry)
{
    geometry->polygon.normals[4].x = -0.0f;
}

static void VertexPastTheCount(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->boxA, FifthVertex);
}

static void NormalPastTheCount(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->boxA, FifthNormal);
}

static void PolygonNormalLies(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->boxA, TurnFirstNormal);
}

static void UnfinishedGhost(m2ShapeGeometry* geometry)
{
    if (geometry->type == m2_chainSegmentShape)
    {
        geometry->chainSegment.ghost1.x = NAN;
    }
    else if (geometry->type == m2_polygonShape)
    {
        geometry->polygon.radius = -1.0f; // the ground's slab, when it heads the list
    }
}

static void GroundGeometryBroken(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->ground, UnfinishedGhost);
}

// A shape type is an int32_t: below zero names no type.
static void TypeMinusOne(m2ShapeGeometry* geometry)
{
    geometry->type = -1;
}

static void TypeInt32Min(m2ShapeGeometry* geometry)
{
    geometry->type = INT32_MIN;
}

static void ShapeTypeMinusOne(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->boxA, TypeMinusOne);
}

static void ShapeTypeInt32Min(const Scene* scene, uint8_t* block)
{
    EditGeometry(scene, block, scene->boxA, TypeInt32Min);
}

// Flag words and bytes hold only the bits the library defines.
static void ParticleFlagUndefined(const Scene* scene, uint8_t* block)
{
    uint32_t flags = 0x80000000u;
    memcpy(At(scene, block, &scene->world->particles.particleFlags), &flags, sizeof(flags));
}

static void ParticleFlagsAllSet(const Scene* scene, uint8_t* block)
{
    uint32_t flags = 0xFFFFFFFFu;
    memcpy(At(scene, block, &scene->world->particles.particleFlags), &flags, sizeof(flags));
}

static void JointFlagUndefined(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->joints.jointFlags)[0] |= 0x80u;
}

static void MotionLockUndefined(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->bodies.motionLocks)[scene->boxA.index1 - 1] |= 0x04u;
}

// The structural check stands on its own: these edits are refused by it
// alone, without the per-array checks that also catch them.
static void BodyTailNegative(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->bodies.freeTail), 0, -1);
}

static void BodyHighWaterPastCapacity(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->bodies.maxBodyIndex), 0,
           scene->world->bodies.bodyCapacity + 5);
}

static void BodyTypeUnknown(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->bodies.types)[scene->boxA.index1 - 1] = 7;
}

// The lift's leaf leaves the kinematic tree for its free list, so no walk
// meets the lift's shape, and the lift's type becomes 7: only the bound on
// the tree a shape's type picks can refuse it.
static void UntreedShapeOfUnknownType(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    uint8_t* headers = At(scene, block, &w->broadphase.trees);
    uint8_t* nodes = At(scene, block, &w->broadphase.treeNodes[m2_kinematicBody]);
    m2DynamicTree tree;
    memcpy(&tree, headers + sizeof(tree) * m2_kinematicBody, sizeof(tree));
    m2TreeNode leaf = GetNode(nodes, tree.root);
    leaf.height = -1;
    leaf.parent = tree.freeList;
    PutNode(nodes, tree.root, leaf);
    tree.freeList = tree.root;
    tree.root = M2_NULL_NODE;
    tree.nodeCount = 0;
    memcpy(headers + sizeof(tree) * m2_kinematicBody, &tree, sizeof(tree));
    At(scene, block, &w->bodies.types)[scene->lift.index1 - 1] = 7;
}

// The structural check refuses these bytes by itself, or opening does.
static void ExpectCheckRefuses(const Scene* scene, uint8_t* packed, int64_t size, const char* what)
{
    m2StateBlock block;
    CHECK(size > 0 &&
              (!OpenPacked(scene, packed, size, &block) || !m2SnapshotCheck(scene->world, &block)),
          what);
    free(packed);
}

// --- The fuzz finds ---------------------------------------------------------
//
// fuzz_snapshot found these as worlds that turned invalid a step after a
// restore. Each edit carries one mechanism:
//   crash-6834a002: a gravity scale times a gravity makes an infinite
//     velocity;
//   crash-b4ff047a: a wind drag on a moving body makes an infinite force;
//   crash-1844ca69, crash-1b23f4ae, crash-352f027c, crash-d2972878: a
//     spring impulse, warm started, overflows a body's spin; contact
//     impulses add to it;
//   crash-2eef07f3, crash-6becfced: a joint's point impulse, warm started;
//   crash-4c1b1e36: a joint's upper limit impulse, warm started.
// Past the range a restore holds each value to, the snapshot is refused.
// At the edge of the range the solver saturates what the values feed it,
// so the world steps on with every speed within M2_SPEED_LIMIT.

static void PutBodyVec(const Scene* scene, uint8_t* block, const void* field, m2BodyId body,
                       m2Vec2 value)
{
    memcpy(At(scene, block, field) + (size_t)(body.index1 - 1) * sizeof(value), &value,
           sizeof(value));
}

static void PutWorld(const Scene* scene, uint8_t* block, const void* field, const void* value,
                     size_t bytes)
{
    memcpy(At(scene, block, field), value, bytes);
}

static void Gravity(const Scene* scene, uint8_t* block, float scale, float gravity)
{
    PutBodyFloat(scene, block, &scene->world->bodies.gravityScales, scene->boxA, scale);
    m2Vec2 g = {0.0f, gravity};
    PutWorld(scene, block, &scene->world->gravity, &g, sizeof(g));
}

static void GravityPast(const Scene* scene, uint8_t* block)
{
    Gravity(scene, block, -1.0e30f, 1.0e30f);
}

static void GravityAtTheEdge(const Scene* scene, uint8_t* block)
{
    Gravity(scene, block, -M2_GRAVITY_SCALE_LIMIT, M2_ACCEL_LIMIT);
}

// The box moves through the wind, so it is awake: a sleeping body is
// still.
static void WindDrag(const Scene* scene, uint8_t* block, float drag)
{
    PutWorld(scene, block, &scene->world->windLinearDrag, &drag, sizeof(drag));
    PutBodyVec(scene, block, &scene->world->bodies.linearVelocities, scene->boxA,
               (m2Vec2){10.0f, 0.0f});
    At(scene, block, &scene->world->bodies.asleep)[scene->boxA.index1 - 1] = 0;
}

static void WindDragPast(const Scene* scene, uint8_t* block)
{
    WindDrag(scene, block, 1.0e38f);
}

static void WindDragAtTheEdge(const Scene* scene, uint8_t* block)
{
    WindDrag(scene, block, M2_RATE_LIMIT);
}

// Every contact point of the scene carries the same impulse.
static void ContactImpulses(const Scene* scene, uint8_t* block, float impulse)
{
    int32_t pairs = GetI32(At(scene, block, &scene->world->contacts.pairCount), 0);
    uint8_t* manifolds = At(scene, block, &scene->world->contacts.manifolds);
    for (int32_t i = 0; i < pairs; ++i)
    {
        m2Manifold m;
        memcpy(&m, manifolds + (size_t)i * sizeof(m), sizeof(m));
        for (int32_t k = 0; k < m.pointCount; ++k)
        {
            m.points[k].normalImpulse = impulse;
            m.points[k].tangentImpulse = -impulse;
        }
        memcpy(manifolds + (size_t)i * sizeof(m), &m, sizeof(m));
    }
}

// The pin is the scene's only joint, in slot 0.
static void PutJointFloat(const Scene* scene, uint8_t* block, const void* field, float value)
{
    memcpy(At(scene, block, field), &value, sizeof(value));
}

static void SpringImpulsePast(const Scene* scene, uint8_t* block)
{
    PutJointFloat(scene, block, &scene->world->joints.jointSpringImpulse, 1.0e38f);
}

static void ContactImpulsesPast(const Scene* scene, uint8_t* block)
{
    ContactImpulses(scene, block, 1.0e37f);
}

static void WarmStartAtTheEdge(const Scene* scene, uint8_t* block)
{
    PutJointFloat(scene, block, &scene->world->joints.jointSpringImpulse, M2_IMPULSE_LIMIT);
    ContactImpulses(scene, block, M2_IMPULSE_LIMIT);
}

static void PointImpulse(const Scene* scene, uint8_t* block, float impulse)
{
    m2Vec2 j = {impulse, -impulse};
    PutWorld(scene, block, &scene->world->joints.jointImpulse, &j, sizeof(j));
}

static void PointImpulsePast(const Scene* scene, uint8_t* block)
{
    PointImpulse(scene, block, -1.7e38f);
}

static void PointImpulseAtTheEdge(const Scene* scene, uint8_t* block)
{
    PointImpulse(scene, block, M2_IMPULSE_LIMIT);
}

static void UpperImpulsePast(const Scene* scene, uint8_t* block)
{
    PutJointFloat(scene, block, &scene->world->joints.jointUpperImpulse, -1.7e38f);
}

static void UpperImpulseAtTheEdge(const Scene* scene, uint8_t* block)
{
    PutJointFloat(scene, block, &scene->world->joints.jointUpperImpulse, -M2_IMPULSE_LIMIT);
}

static bool SpeedsInRange(const m2World* world, m2BodyId body)
{
    m2Vec2 v = m2Body_GetLinearVelocity(world, body);
    float w = m2Body_GetAngularVelocity(world, body);
    return fabsf(v.x) <= M2_SPEED_LIMIT && fabsf(v.y) <= M2_SPEED_LIMIT &&
           fabsf(w) <= M2_SPEED_LIMIT;
}

static void ExpectSteps(const Scene* scene, Edit edit, const char* what)
{
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene->size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes == NULL)
    {
        return;
    }
    memcpy(bytes, scene->valid, (size_t)scene->size);
    edit(scene, bytes);
    bool valid = RestoreImage(scene, bytes) == m2_success;
    for (int32_t step = 0; step < 10 && valid; ++step)
    {
        Step(scene->world, 1.0f / 60.0f, 4);
        valid = m2World_Validate(scene->world) && SpeedsInRange(scene->world, scene->boxA) &&
                SpeedsInRange(scene->world, scene->boxB);
    }
    CHECK(valid, what);
    CHECK(RestoreImage(scene, scene->valid) == m2_success, "the valid snapshot restores again");
    free(bytes);
}

// Whether the scene holds a contact point for the contact edits to reach.
static bool HasContactPoints(const m2World* world)
{
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        if (world->contacts.manifolds[i].pointCount > 0)
        {
            return true;
        }
    }
    return false;
}

static void TestFuzzFinds(void)
{
    Scene scene = MakeSceneAfter(60); // the boxes have landed
    CHECK(HasContactPoints(scene.world), "the boxes rest on the ground");
    ExpectRefused(&scene, GravityPast, "a gravity and a scale past their ranges are refused");
    ExpectRefused(&scene, WindDragPast, "a wind drag past its range is refused");
    ExpectRefused(&scene, SpringImpulsePast, "a spring impulse past the limit is refused");
    ExpectRefused(&scene, ContactImpulsesPast, "contact impulses past the limit are refused");
    ExpectRefused(&scene, PointImpulsePast, "a joint impulse past the limit is refused");
    ExpectRefused(&scene, UpperImpulsePast, "a limit impulse past the limit is refused");
    ExpectSteps(&scene, GravityAtTheEdge, "the strongest gravity steps into a valid world");
    ExpectSteps(&scene, WindDragAtTheEdge, "the strongest drag steps into a valid world");
    ExpectSteps(&scene, WarmStartAtTheEdge, "the largest warm start steps into a valid world");
    ExpectSteps(&scene, PointImpulseAtTheEdge,
                "the largest joint impulse steps into a valid world");
    ExpectSteps(&scene, UpperImpulseAtTheEdge,
                "the largest limit impulse steps into a valid world");
    FreeScene(&scene);
}

// --- Ranges at their edges ---------------------------------------------------
//
// A restore holds every value to the range its def, its setter and its
// replay take: the edge of each range restores, the next float past it is
// refused and changes nothing.

// The snapshot with some bytes written at an offset into a field's
// incoming bytes, restored; the scene is put back after.
static m2Result RestoreWithBytes(const Scene* scene, const void* field, size_t at,
                                 const void* value, size_t size)
{
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene->size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes == NULL)
    {
        return m2_errorCapacity;
    }
    memcpy(bytes, scene->valid, (size_t)scene->size);
    memcpy(At(scene, bytes, field) + at, value, size);
    uint64_t misuse = m2World_GetCounters(scene->world).misuseCount;
    m2Result result = RestoreImage(scene, bytes);
    CHECK(m2World_GetCounters(scene->world).misuseCount == misuse, "a restore counts no misuse");
    CHECK(RestoreImage(scene, scene->valid) == m2_success, "the valid snapshot restores again");
    free(bytes);
    return result;
}

static m2Result RestoreWithFloat(const Scene* scene, const void* field, size_t at, float value)
{
    return RestoreWithBytes(scene, field, at, &value, sizeof(value));
}

typedef struct Bound
{
    const char* name;
    const void* field;
    size_t at;  // byte offset of the float in the field's bytes
    float edge; // in the range
} Bound;

// The edge restores, and the next float away from the range is refused.
static void ExpectBound(const Scene* scene, Bound bound, float outward)
{
    float past = nextafterf(bound.edge, outward);
    bool edge = RestoreWithFloat(scene, bound.field, bound.at, bound.edge) == m2_success;
    bool refused = RestoreWithFloat(scene, bound.field, bound.at, past) == m2_errorFormat;
    if (!edge || !refused)
    {
        printf("FAIL: %s: the edge %g %s, the next float %g %s\n", bound.name, (double)bound.edge,
               edge ? "restores" : "is refused", (double)past, refused ? "is refused" : "restores");
        s_failures += 1;
    }
}

static void ExpectUpper(const Scene* scene, Bound bound)
{
    ExpectBound(scene, bound, INFINITY);
}

static void ExpectLower(const Scene* scene, Bound bound)
{
    ExpectBound(scene, bound, -INFINITY);
}

static void TestWorldAndBodyBounds(const Scene* scene)
{
    const m2World* w = scene->world;
    size_t body = (size_t)(scene->boxA.index1 - 1) * sizeof(float);
    size_t bodyVec = (size_t)(scene->boxA.index1 - 1) * sizeof(m2Vec2);
    // The kinematic lift carries the speed edges: the boxes have landed and
    // sleep, and a sleeping body is still.
    size_t lift = (size_t)(scene->lift.index1 - 1) * sizeof(float);
    size_t liftVec = (size_t)(scene->lift.index1 - 1) * sizeof(m2Vec2);
    float maxInvH = (float)M2_MAX_SUBSTEPS / M2_MIN_STEP;
    ExpectUpper(scene, (Bound){"gravity", &w->gravity, 4, M2_ACCEL_LIMIT});
    ExpectUpper(scene, (Bound){"wind velocity", &w->windVelocity, 0, M2_SPEED_LIMIT});
    ExpectUpper(scene, (Bound){"wind drag", &w->windLinearDrag, 0, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"wind drag", &w->windLinearDrag, 0, 0.0f});
    ExpectUpper(scene, (Bound){"1 / substep", &w->lastInvH, 0, maxInvH});
    ExpectLower(scene, (Bound){"1 / substep", &w->lastInvH, 0, 1.0f / M2_STEP_LIMIT});
    ExpectUpper(scene,
                (Bound){"velocity", &w->bodies.linearVelocities, liftVec + 4, M2_SPEED_LIMIT});
    ExpectLower(scene, (Bound){"spin", &w->bodies.angularVelocities, lift, -M2_SPEED_LIMIT});
    ExpectLower(scene,
                (Bound){"gravity scale", &w->bodies.gravityScales, body, -M2_GRAVITY_SCALE_LIMIT});
    ExpectUpper(scene, (Bound){"linear damping", &w->bodies.linearDampings, body, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"angular damping", &w->bodies.angularDampings, body, 0.0f});
    ExpectUpper(scene, (Bound){"force", &w->bodies.forces, bodyVec, M2_FORCE_LIMIT});
    ExpectLower(scene, (Bound){"torque", &w->bodies.torques, body, -M2_FORCE_LIMIT});
    ExpectUpper(scene,
                (Bound){"sleep threshold", &w->bodies.sleepThresholds, body, M2_SPEED_LIMIT});
    // A live body's threshold is positive; the slots no body holds keep 0
    // in the valid snapshot.
    CHECK(RestoreWithFloat(scene, &w->bodies.sleepThresholds, body, 0.0f) == m2_errorFormat &&
              RestoreWithFloat(scene, &w->bodies.sleepThresholds, body, -0.0f) == m2_errorFormat,
          "a live body with no sleep threshold is refused");
}

// Shape materials of the static ground, whose mass no body takes, and
// the ground chain's own material, which the step never reads.
static void TestShapeAndParticleBounds(const Scene* scene)
{
    const m2World* w = scene->world;
    size_t shape = (size_t)w->bodies.bodyShapeHead[scene->ground.index1 - 1] * sizeof(float);
    ExpectUpper(scene, (Bound){"density", &w->shapes.shapeDensity, shape, M2_DENSITY_LIMIT});
    ExpectLower(scene, (Bound){"density", &w->shapes.shapeDensity, shape, 0.0f});
    ExpectUpper(scene, (Bound){"friction", &w->shapes.shapeFriction, shape, M2_COEFFICIENT_LIMIT});
    ExpectUpper(scene, (Bound){"restitution", &w->shapes.shapeRestitution, shape, 1.0f});
    ExpectLower(scene, (Bound){"restitution", &w->shapes.shapeRestitution, shape, 0.0f});
    ExpectUpper(scene,
                (Bound){"tangent speed", &w->shapes.shapeTangentSpeed, shape, M2_SPEED_LIMIT});
    ExpectUpper(scene, (Bound){"rolling resistance", &w->shapes.shapeRollingResistance, shape,
                               M2_COEFFICIENT_LIMIT});
    ExpectLower(scene,
                (Bound){"rolling resistance", &w->shapes.shapeRollingResistance, shape, 0.0f});
    // Three floats a shape: a direction of length one or zero, and the margin.
    ExpectUpper(scene,
                (Bound){"one-way margin", &w->shapes.shapeOneWay, 3 * shape + 8, M2_LOCAL_LIMIT});
    ExpectLower(scene, (Bound){"one-way margin", &w->shapes.shapeOneWay, 3 * shape + 8, 0.0f});
    CHECK(RestoreWithFloat(scene, &w->shapes.shapeOneWay, 3 * shape + 4, 1.0f) == m2_success &&
              RestoreWithFloat(scene, &w->shapes.shapeOneWay, 3 * shape + 4, -1.0f) == m2_success &&
              RestoreWithFloat(scene, &w->shapes.shapeOneWay, 3 * shape + 4, 0.5f) ==
                  m2_errorFormat &&
              RestoreWithFloat(scene, &w->shapes.shapeOneWay, 3 * shape + 4, NAN) == m2_errorFormat,
          "a one-way direction is of length one");
    ExpectUpper(scene,
                (Bound){"chain friction", &w->chains.chainFriction, 0, M2_COEFFICIENT_LIMIT});
    ExpectLower(scene, (Bound){"chain friction", &w->chains.chainFriction, 0, 0.0f});
    ExpectUpper(scene, (Bound){"chain restitution", &w->chains.chainRestitution, 0, 1.0f});
    ExpectLower(scene, (Bound){"chain restitution", &w->chains.chainRestitution, 0, 0.0f});
    ExpectLower(scene,
                (Bound){"particle velocity", &w->particles.particleVelocities, 0, -M2_SPEED_LIMIT});
    ExpectUpper(scene, (Bound){"volume density", &w->volumes.wvDensity, 0, M2_DENSITY_LIMIT});
    ExpectUpper(scene, (Bound){"volume drag", &w->volumes.wvLinearDrag, 0, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"volume spin drag", &w->volumes.wvAngularDrag, 0, 0.0f});
    ExpectUpper(scene, (Bound){"volume flow", &w->volumes.wvFlow, 4, M2_SPEED_LIMIT});
}

// The joint channels every kind keeps the same way, on the pin in slot 0,
// and the impulses of a contact point.
static void TestImpulseAndChannelBounds(const Scene* scene)
{
    const m2World* w = scene->world;
    ExpectUpper(scene, (Bound){"hertz", &w->joints.jointHertz, 0, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"hertz", &w->joints.jointHertz, 0, 0.0f});
    ExpectUpper(scene, (Bound){"damping ratio", &w->joints.jointDamping, 0, M2_COEFFICIENT_LIMIT});
    ExpectUpper(scene, (Bound){"spring hertz", &w->joints.jointHertz2, 0, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"spring damping", &w->joints.jointDamping2, 0, 0.0f});
    ExpectUpper(scene, (Bound){"limit hertz", &w->joints.jointLimitHertz, 0, M2_RATE_LIMIT});
    ExpectLower(scene, (Bound){"limit hertz", &w->joints.jointLimitHertz, 0, 0.0f});
    ExpectUpper(scene,
                (Bound){"limit damping", &w->joints.jointLimitDamping, 0, M2_COEFFICIENT_LIMIT});
    ExpectLower(scene, (Bound){"motor speed", &w->joints.jointMotorSpeed, 0, -M2_SPEED_LIMIT});
    ExpectUpper(scene, (Bound){"max motor", &w->joints.jointMaxMotor, 0, M2_FORCE_LIMIT});
    ExpectLower(scene, (Bound){"max motor", &w->joints.jointMaxMotor, 0, 0.0f});
    ExpectUpper(scene, (Bound){"joint impulse", &w->joints.jointImpulse, 4, M2_IMPULSE_LIMIT});
    ExpectLower(scene,
                (Bound){"motor impulse", &w->joints.jointMotorImpulse, 0, -M2_IMPULSE_LIMIT});
    ExpectUpper(scene, (Bound){"lower impulse", &w->joints.jointLowerImpulse, 0, M2_IMPULSE_LIMIT});
    ExpectLower(scene,
                (Bound){"upper impulse", &w->joints.jointUpperImpulse, 0, -M2_IMPULSE_LIMIT});
    ExpectUpper(scene,
                (Bound){"spring impulse", &w->joints.jointSpringImpulse, 0, M2_IMPULSE_LIMIT});
    ExpectLower(scene, (Bound){"break force", &w->joints.jointBreakForce, 0, 0.0f});
    ExpectLower(scene, (Bound){"break torque", &w->joints.jointBreakTorque, 0, 0.0f});
    CHECK(RestoreWithFloat(scene, &w->joints.jointBreakForce, 0, INFINITY) == m2_success,
          "a break force of infinity, which never breaks, restores");
    size_t point = offsetof(m2Manifold, points);
    ExpectUpper(scene, (Bound){"normal impulse", &w->contacts.manifolds,
                               point + offsetof(m2ManifoldPoint, normalImpulse), M2_IMPULSE_LIMIT});
    ExpectLower(scene,
                (Bound){"tangent impulse", &w->contacts.manifolds,
                        point + offsetof(m2ManifoldPoint, tangentImpulse), -M2_IMPULSE_LIMIT});
}

static void TestRangeBounds(void)
{
    Scene scene = MakeSceneAfter(60);
    TestWorldAndBodyBounds(&scene);
    TestShapeAndParticleBounds(&scene);
    TestImpulseAndChannelBounds(&scene);
    FreeScene(&scene);
}

// A static ground and one dynamic box per joint kind, each box held to the
// ground by a joint of its kind, in the slot its kind's number names.
static Scene MakeJointScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.jointCapacity = 16;
    scene.world = NewWorld(&def);
    m2World* w = scene.world;
    m2BodyDef groundDef = m2DefaultBodyDef();
    scene.ground = NewBody(w, &groundDef);
    m2BodyId boxes[11];
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.2f, 0.2f);
    for (int32_t k = 0; k < 11; ++k)
    {
        m2BodyDef boxDef = m2DefaultBodyDef();
        boxDef.type = m2_dynamicBody;
        boxDef.position = (m2Pos2){(double)k, 2.0};
        boxes[k] = NewBody(w, &boxDef);
        NewPolygonShape(w, boxes[k], &shapeDef, &box);
    }
    m2BodyId g = scene.ground;
    m2DistanceJointDef distance = m2DefaultDistanceJointDef();
    distance.bodyIdA = g;
    distance.bodyIdB = boxes[m2_distanceJoint];
    NewDistanceJoint(w, &distance);
    m2RevoluteJointDef revolute = m2DefaultRevoluteJointDef();
    revolute.bodyIdA = g;
    revolute.bodyIdB = boxes[m2_revoluteJoint];
    NewRevoluteJoint(w, &revolute);
    m2PrismaticJointDef prismatic = m2DefaultPrismaticJointDef();
    prismatic.bodyIdA = g;
    prismatic.bodyIdB = boxes[m2_prismaticJoint];
    NewPrismaticJoint(w, &prismatic);
    m2WeldJointDef weld = m2DefaultWeldJointDef();
    weld.bodyIdA = g;
    weld.bodyIdB = boxes[m2_weldJoint];
    NewWeldJoint(w, &weld);
    m2WheelJointDef wheel = m2DefaultWheelJointDef();
    wheel.bodyIdA = g;
    wheel.bodyIdB = boxes[m2_wheelJoint];
    NewWheelJoint(w, &wheel);
    m2FilterJointDef filter = m2DefaultFilterJointDef();
    filter.bodyIdA = g;
    filter.bodyIdB = boxes[m2_filterJoint];
    NewFilterJoint(w, &filter);
    m2GearJointDef gear = m2DefaultGearJointDef();
    gear.bodyIdA = g;
    gear.bodyIdB = boxes[m2_gearJoint];
    NewGearJoint(w, &gear);
    m2PulleyJointDef pulley = m2DefaultPulleyJointDef();
    pulley.bodyIdA = boxes[m2_pulleyJoint];
    pulley.bodyIdB = boxes[m2_distanceJoint];
    pulley.groundAnchorA = (m2Pos2){(double)m2_pulleyJoint, 5.0};
    pulley.groundAnchorB = (m2Pos2){0.0, 5.0};
    NewPulleyJoint(w, &pulley);
    m2RatchetJointDef ratchet = m2DefaultRatchetJointDef();
    ratchet.bodyIdA = g;
    ratchet.bodyIdB = boxes[m2_ratchetJoint];
    NewRatchetJoint(w, &ratchet);
    m2MotorJointDef motor = m2DefaultMotorJointDef();
    motor.bodyIdA = g;
    motor.bodyIdB = boxes[m2_motorJoint];
    NewMotorJoint(w, &motor);
    m2MouseJointDef mouse = m2DefaultMouseJointDef();
    mouse.bodyIdA = g;
    mouse.bodyIdB = boxes[m2_mouseJoint];
    mouse.target = (m2Pos2){(double)m2_mouseJoint, 2.0};
    NewMouseJoint(w, &mouse);
    for (int32_t i = 0; i < 5; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    TakeValid(&scene, "the joint scene snapshots");
    return scene;
}

// The byte offset of a joint kind's float in a joint array: the scene puts
// each kind in its own slot, created in the order of the kinds.
static size_t Slot(const Scene* scene, m2JointType type)
{
    for (int32_t j = 0; j < scene->world->joints.jointCapacity; ++j)
    {
        if (scene->world->joints.jointAlive[j] != 0 && scene->world->joints.jointType[j] == type)
        {
            return (size_t)j * sizeof(float);
        }
    }
    CHECK(false, "the joint scene holds every kind");
    return 0;
}

// The softness of every joint that has one at the smallest hertz a rate
// takes, with no damping: a restore takes it, as a def or a setter does, and the world
// steps on to a valid state. h w rounded to zero there and the bias came
// out as 0 * inf, so the first step turned every position into a NaN
// (fuzz_snapshot).
static void TestVanishingSpringsStep(void)
{
    Scene scene = MakeJointScene();
    m2World* w = scene.world;
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes == NULL)
    {
        FreeScene(&scene);
        return;
    }
    memcpy(bytes, scene.valid, (size_t)scene.size);
    uint8_t* block = bytes;
    const float hertz = FLT_TRUE_MIN;
    const float zeta = 0.0f;
    for (int32_t j = 0; j < w->joints.maxJointIndex; ++j)
    {
        size_t at = (size_t)j * sizeof(float);
        uint32_t kind = 1u << w->joints.jointType[j];
        if ((kind & M2_FIRST_PAIR_KINDS) != 0)
        {
            memcpy(At(&scene, block, &w->joints.jointHertz) + at, &hertz, sizeof(hertz));
            memcpy(At(&scene, block, &w->joints.jointDamping) + at, &zeta, sizeof(zeta));
        }
        if ((kind & M2_SECOND_PAIR_KINDS) != 0)
        {
            memcpy(At(&scene, block, &w->joints.jointHertz2) + at, &hertz, sizeof(hertz));
            memcpy(At(&scene, block, &w->joints.jointDamping2) + at, &zeta, sizeof(zeta));
        }
    }
    CHECK(RestoreImage(&scene, bytes) == m2_success, "the smallest hertz with no damping restores");
    for (int32_t i = 0; i < 4; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Validate(w), "vanishing springs step into a valid world");
    free(bytes);
    FreeScene(&scene);
}

static void TestJointKindBounds(void)
{
    Scene scene = MakeJointScene();
    const m2Joints* j = &scene.world->joints;
    float reach = (float)M2_REACH_LIMIT;
    size_t at = Slot(&scene, m2_distanceJoint);
    ExpectUpper(&scene, (Bound){"distance length", &j->jointLength, at, 2.0f * reach});
    ExpectLower(&scene, (Bound){"distance length", &j->jointLength, at, 0.0f});
    ExpectLower(&scene, (Bound){"distance minimum", &j->jointLower, at, 0.0f});
    ExpectUpper(&scene, (Bound){"distance maximum", &j->jointUpper, at, reach});
    CHECK(RestoreWithFloat(&scene, &j->jointUpper, at, M2_OPEN_LENGTH) == m2_success,
          "a distance joint without a maximum restores");
    at = Slot(&scene, m2_revoluteJoint);
    ExpectLower(&scene, (Bound){"revolute lower", &j->jointLower, at, -M2_ANGLE_LIMIT});
    ExpectUpper(&scene, (Bound){"revolute upper", &j->jointUpper, at, M2_ANGLE_LIMIT});
    ExpectUpper(&scene, (Bound){"revolute reference", &j->jointRefAngle, at, M2_ANGLE_LIMIT});
    at = Slot(&scene, m2_prismaticJoint);
    ExpectLower(&scene, (Bound){"prismatic lower", &j->jointLower, at, -reach});
    ExpectLower(&scene, (Bound){"prismatic reference", &j->jointRefAngle, at, -M2_ANGLE_LIMIT});
    at = Slot(&scene, m2_wheelJoint);
    ExpectUpper(&scene, (Bound){"wheel upper", &j->jointUpper, at, reach});
    at = Slot(&scene, m2_weldJoint);
    ExpectUpper(&scene, (Bound){"weld reference", &j->jointRefAngle, at, M2_ANGLE_LIMIT});
    at = Slot(&scene, m2_motorJoint);
    ExpectUpper(&scene, (Bound){"motor force", &j->jointLength, at, M2_FORCE_LIMIT});
    ExpectLower(&scene, (Bound){"motor force", &j->jointLength, at, 0.0f});
    ExpectLower(&scene, (Bound){"motor offset", &j->jointRefAngle, at, -M2_ANGLE_LIMIT});
    ExpectUpper(&scene, (Bound){"motor correction", &j->jointDamping, at, 1.0f});
    at = Slot(&scene, m2_mouseJoint);
    ExpectUpper(&scene, (Bound){"mouse force", &j->jointLength, at, M2_FORCE_LIMIT});
    at = Slot(&scene, m2_gearJoint);
    ExpectUpper(&scene, (Bound){"gear ratio", &j->jointLength, at, M2_RATIO_LIMIT});
    ExpectUpper(&scene, (Bound){"gear ratio", &j->jointLength, at, -M2_MIN_RATIO});
    ExpectLower(&scene, (Bound){"gear ratio", &j->jointLength, at, M2_MIN_RATIO});
    CHECK(RestoreWithFloat(&scene, &j->jointRefAngle, at, 1.0e30f) == m2_success,
          "a gear's phase, which the step accumulates, restores at any finite value");
    at = Slot(&scene, m2_pulleyJoint);
    float ratio = j->jointLength[at / sizeof(float)];
    ExpectUpper(&scene, (Bound){"pulley ratio", &j->jointLength, at, M2_RATIO_LIMIT});
    ExpectLower(&scene, (Bound){"pulley ratio", &j->jointLength, at, M2_MIN_RATIO});
    ExpectUpper(&scene,
                (Bound){"pulley rope", &j->jointRefAngle, at, (1.0f + ratio) * 2.0f * reach});
    ExpectLower(&scene, (Bound){"pulley rope", &j->jointRefAngle, at, 0.0f});
    at = Slot(&scene, m2_ratchetJoint);
    ExpectUpper(&scene, (Bound){"ratchet tooth", &j->jointLength, at, M2_ANGLE_LIMIT});
    ExpectLower(&scene, (Bound){"ratchet tooth", &j->jointLength, at, M2_MIN_RATCHET_TOOTH});
    ExpectUpper(&scene, (Bound){"ratchet phase", &j->jointRefAngle, at, M2_ANGLE_LIMIT});
    CHECK(RestoreWithFloat(&scene, &j->jointUpper, at, 1.0e30f) == m2_success &&
              RestoreWithFloat(&scene, &j->jointLower, at, -1.0e30f) == m2_success,
          "a ratchet's angle and tooth, which the step accumulates, restore at any finite value");
    FreeScene(&scene);
}

// --- What nothing uses --------------------------------------------------------
//
// The hash covers every field of a joint and both points of a contact, also
// where the joint's kind or the point count leaves them alone. A world has
// one value there, so a snapshot with another is refused: a hash must not
// tell two equal worlds apart.

#define USED_BY(type) (1u << m2_##type##Joint)
#define EVERY_KIND    0x7FFu

// The words of a joint field and the kinds that use them.
typedef struct UsedField
{
    const char* name;
    const void* field;
    int32_t words; // of the field in one joint
    int32_t first; // of them, those meant here
    int32_t count;
    uint32_t users;
    bool takesAny; // a small positive number is a value for every user
} UsedField;

static void ExpectFieldUse(const Scene* scene, const UsedField* u)
{
    for (int32_t kind = 0; kind <= m2_ratchetJoint; ++kind)
    {
        size_t joint = Slot(scene, kind) / sizeof(float);
        bool used = (u->users & (1u << kind)) != 0;
        for (int32_t k = u->first; k < u->first + u->count; ++k)
        {
            size_t at = (joint * (size_t)u->words + (size_t)k) * sizeof(float);
            float value;
            memcpy(&value, At(scene, scene->valid, u->field) + at, sizeof(value));
            bool refused = RestoreWithFloat(scene, u->field, at, -value) == m2_errorFormat;
            bool taken = RestoreWithFloat(scene, u->field, at, 0.001f) == m2_success;
            if (used ? u->takesAny && !taken : !refused || taken)
            {
                printf("  %s, word %d of kind %d\n", u->name, k, kind);
                CHECK(false, "a joint field takes another value exactly where its kind uses it");
            }
        }
    }
}

static void TestUnusedJointFields(void)
{
    Scene scene = MakeJointScene();
    const m2Joints* j = &scene.world->joints;
    uint32_t motors = USED_BY(revolute) | USED_BY(prismatic) | USED_BY(wheel);
    uint32_t ranges = motors | USED_BY(distance);
    uint32_t points = motors | USED_BY(weld) | USED_BY(motor) | USED_BY(mouse);
    uint32_t springs = USED_BY(revolute) | USED_BY(prismatic) | USED_BY(weld) | USED_BY(motor);
    uint32_t axes = USED_BY(prismatic) | USED_BY(wheel) | USED_BY(motor);
    uint32_t noFilter = EVERY_KIND & ~USED_BY(filter);
    uint32_t noMotor = noFilter & ~USED_BY(motor);
    const UsedField fields[] = {
        {"anchor A", &j->jointLocalAnchorA, 2, 0, 2, noMotor & ~USED_BY(mouse), false},
        {"anchor B", &j->jointLocalAnchorB, 2, 0, 2, noMotor, false},
        {"length", &j->jointLength, 1, 0, 1, noFilter & ~motors & ~USED_BY(weld), false},
        {"hertz", &j->jointHertz, 1, 0, 1, noMotor, true},
        {"damping", &j->jointDamping, 1, 0, 1, noFilter, true},
        {"second hertz", &j->jointHertz2, 1, 0, 1, springs, true},
        {"second damping", &j->jointDamping2, 1, 0, 1, springs, true},
        {"limit hertz", &j->jointLimitHertz, 1, 0, 1, motors, true},
        {"limit damping", &j->jointLimitDamping, 1, 0, 1, motors, true},
        {"motor speed", &j->jointMotorSpeed, 1, 0, 1, motors, true},
        {"motor maximum", &j->jointMaxMotor, 1, 0, 1, motors | USED_BY(motor), true},
        {"lower", &j->jointLower, 1, 0, 1, ranges | USED_BY(ratchet), true},
        {"upper", &j->jointUpper, 1, 0, 1, ranges | USED_BY(ratchet), true},
        {"axis", &j->jointLocalAxisA, 2, 0, 2, axes, false},
        {"reference", &j->jointRefAngle, 1, 0, 1,
         springs | USED_BY(gear) | USED_BY(pulley) | USED_BY(ratchet), true},
        {"target", &j->jointTargets, 4, 0, 4, USED_BY(mouse) | USED_BY(pulley), true},
        {"second target", &j->jointTargetsB, 4, 0, 4, USED_BY(pulley), true},
        {"impulse x", &j->jointImpulse, 2, 0, 1, noFilter, true},
        {"impulse y", &j->jointImpulse, 2, 1, 1, points, true},
        {"motor impulse", &j->jointMotorImpulse, 1, 0, 1, points, true},
        {"lower impulse", &j->jointLowerImpulse, 1, 0, 1, ranges, true},
        {"upper impulse", &j->jointUpperImpulse, 1, 0, 1, ranges, true},
        {"spring impulse", &j->jointSpringImpulse, 1, 0, 1, USED_BY(revolute) | USED_BY(prismatic),
         true},
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f)
    {
        ExpectFieldUse(&scene, &fields[f]);
    }
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    for (int32_t kind = 0; bytes != NULL && kind <= m2_ratchetJoint; ++kind)
    {
        size_t joint = Slot(&scene, kind) / sizeof(float);
        uint32_t stored = (motors & (1u << kind)) != 0 ? 7u : kind == m2_distanceJoint ? 16u : 0u;
        for (uint32_t bit = 1; bit < 256; bit *= 2)
        {
            memcpy(bytes, scene.valid, (size_t)scene.size);
            At(&scene, bytes, &j->jointFlags)[joint] = (uint8_t)bit;
            CHECK((RestoreImage(&scene, bytes) == m2_success) == ((stored & bit) != 0),
                  "a joint takes the switches its kind stores");
        }
        memcpy(bytes, scene.valid, (size_t)scene.size);
        At(&scene, bytes, &j->jointCollide)[joint] = 1;
        CHECK((RestoreImage(&scene, bytes) == m2_success) == (kind != m2_filterJoint),
              "a filter joint keeps its bodies apart");
    }
    free(bytes);
    FreeScene(&scene);
}

// The first contact of the scene with a point count, or -1.
static int32_t ContactWith(const m2World* world, int32_t points)
{
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        if (world->contacts.manifolds[i].pointCount == points)
        {
            return i;
        }
    }
    return -1;
}

// The contact between two bodies' shapes, or -1.
static int32_t ContactBetween(const m2World* world, m2BodyId a, m2BodyId b)
{
    int32_t bodyA = (int32_t)a.index1 - 1;
    int32_t bodyB = (int32_t)b.index1 - 1;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        uint64_t key = world->contacts.pairKeys[i];
        int32_t one = world->shapes.shapeBody[key >> 32];
        int32_t two = world->shapes.shapeBody[key & 0xFFFFFFFFu];
        if ((one == bodyA && two == bodyB) || (one == bodyB && two == bodyA))
        {
            return i;
        }
    }
    return -1;
}

// A contact's points know one flag, and take or refuse impulses.
static void ExpectPoints(const Scene* scene, int32_t contact, m2Result withImpulse)
{
    const m2World* w = scene->world;
    CHECK(contact >= 0, "the scene has the contact");
    if (contact < 0)
    {
        return;
    }
    const void* field = &w->contacts.manifolds;
    size_t start = (size_t)contact * sizeof(m2Manifold);
    const m2Manifold* m = &w->contacts.manifolds[contact];
    CHECK(m->pointCount > 0, "and it has a point");
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        size_t point = start + (size_t)k * sizeof(m2ManifoldPoint);
        for (uint32_t bit = 1; bit <= 0x8000u; bit *= 2)
        {
            uint16_t flags = (uint16_t)bit;
            CHECK(RestoreWithBytes(scene, field, point + offsetof(m2ManifoldPoint, flags), &flags,
                                   sizeof(flags)) == (bit == 1 ? m2_success : m2_errorFormat),
                  "a point knows the persisted bit and no other");
        }
        size_t normal = point + offsetof(m2ManifoldPoint, normalImpulse);
        size_t tangent = point + offsetof(m2ManifoldPoint, tangentImpulse);
        CHECK(RestoreWithFloat(scene, field, normal, 0.5f) == withImpulse &&
                  RestoreWithFloat(scene, field, normal, -0.0f) == withImpulse,
              "a normal impulse is where a step may have left one");
        CHECK(RestoreWithFloat(scene, field, tangent, 0.5f) == withImpulse &&
                  RestoreWithFloat(scene, field, tangent, -0.0f) == withImpulse,
              "a tangent impulse too");
    }
    size_t rolling = start + offsetof(m2Manifold, rollingImpulse);
    CHECK(RestoreWithFloat(scene, field, rolling, 0.5f) == withImpulse &&
              RestoreWithFloat(scene, field, rolling, -0.0f) == withImpulse,
          "and a rolling one");
}

// Whether a contact holds an impulse.
static bool HoldsImpulse(const m2World* world, int32_t contact)
{
    return contact >= 0 && world->contacts.manifolds[contact].points[0].normalImpulse > 0.0f;
}

// No step solves a sensor's pair, so it holds no impulse. A pair of two
// sleepers, or of two bodies made static, is not solved either, but holds
// what the last step that solved it left.
static void TestImpulsesOfUnsolvedPairs(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    scene.world = NewWorld(&def);
    m2World* w = scene.world;
    m2BodyDef bd = m2DefaultBodyDef();
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(5.0f, 0.5f);
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2BodyId ground = NewBody(w, &bd);
    NewPolygonShape(w, ground, &sd, &slab);
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){0.0, 1.0};
    m2BodyId lower = NewBody(w, &bd);
    NewPolygonShape(w, lower, &sd, &box);
    bd.position = (m2Pos2){0.0, 2.0};
    m2BodyId upper = NewBody(w, &bd);
    NewPolygonShape(w, upper, &sd, &box);
    bd.gravityScale = 0.0f;
    bd.position = (m2Pos2){3.0, 0.9};
    m2BodyId sensor = NewBody(w, &bd);
    sd.isSensor = true;
    NewPolygonShape(w, sensor, &sd, &box);
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    TakeValid(&scene, "a stack and a sensor snapshot");
    ExpectPoints(&scene, ContactBetween(w, ground, sensor), m2_errorFormat);
    ExpectPoints(&scene, ContactBetween(w, lower, upper), m2_success);

    for (int32_t i = 0; i < 300; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    CHECK(!m2Body_IsAwake(w, lower) && !m2Body_IsAwake(w, upper), "the stack sleeps");
    CHECK(HoldsImpulse(w, ContactBetween(w, lower, upper)), "with the impulses it slept with");
    free(scene.valid);
    TakeValid(&scene, "two sleepers snapshot");
    ExpectPoints(&scene, ContactBetween(w, lower, upper), m2_success);

    m2Body_SetType(w, lower, m2_staticBody);
    m2Body_SetType(w, upper, m2_staticBody);
    CHECK(HoldsImpulse(w, ContactBetween(w, lower, upper)), "two bodies made static hold theirs");
    free(scene.valid);
    TakeValid(&scene, "a changed body type snapshots");
    ExpectPoints(&scene, ContactBetween(w, lower, upper), m2_success);
    FreeScene(&scene);
}

static void TestUnusedContactValues(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    scene.world = NewWorld(&def);
    m2World* w = scene.world;
    m2BodyDef bd = m2DefaultBodyDef();
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(5.0f, 0.5f);
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    NewPolygonShape(w, NewBody(w, &bd), &sd, &slab);
    bd.type = m2_dynamicBody;
    bd.position = (m2Pos2){-2.0, 1.0};
    NewCircleShape(w, NewBody(w, &bd), &sd, &ball);
    bd.position = (m2Pos2){0.0, 1.0};
    NewPolygonShape(w, NewBody(w, &bd), &sd, &box);
    bd.gravityScale = 0.0f;
    bd.position = (m2Pos2){2.0, 1.1}; // near the slab, and not on it
    NewCircleShape(w, NewBody(w, &bd), &sd, &ball);
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    TakeValid(&scene, "contacts with no, one and two points snapshot");
    for (int32_t points = 0; points <= 2; ++points)
    {
        int32_t contact = ContactWith(w, points);
        CHECK(contact >= 0, "the scene has a contact with each count");
        size_t start = (size_t)(contact < 0 ? 0 : contact) * sizeof(m2Manifold);
        for (size_t at = 0; at < sizeof(m2Manifold); at += sizeof(float))
        {
            // The ids and the count are no floats, and the sign bit of an id's
            // word is in its flags.
            bool past = at < sizeof(((m2Manifold*)NULL)->points)
                            ? at >= (size_t)points * sizeof(m2ManifoldPoint)
                            : points == 0;
            if (past)
            {
                CHECK(RestoreWithFloat(&scene, &w->contacts.manifolds, start + at, -0.0f) ==
                          m2_errorFormat,
                      "what a contact leaves unsaid is zero, its sign too");
            }
        }
        for (int32_t k = 0; k < points; ++k)
        {
            size_t at = (size_t)k * sizeof(m2ManifoldPoint) + offsetof(m2ManifoldPoint, separation);
            CHECK(RestoreWithFloat(&scene, &w->contacts.manifolds, start + at, 0.001f) ==
                      m2_success,
                  "and what it says is its own");
        }
    }
    FreeScene(&scene);
}

// --- What the step stores stays in range ------------------------------------
//
// A solve that scales a pair's impulse to its limit, or stores the old
// impulse plus a clamped difference, can round a float past the limit; a
// restore would then refuse the world's own snapshot. Each case below is
// an input that rounds past it before the stored value is held.

static void TestStoredImpulsesStayInRange(void)
{
    m2Vec2 zero = {0.0f, 0.0f};
    m2RowDrive still = {0.0f, 0.0f, 0.0f};
    // A point pair whose impulse, (21 2^46, 0), is scaled to 1e15: the
    // scaled component rounds to the float above 1e15.
    float mass = 0x1p40f;
    m2JointBodies heavy = {zero, 0.0f, zero, 0.0f, 0.0f, 0.0f, 1.0f / mass, 0.0f};
    m2Vec2 pair = zero;
    m2SolvePointPair(zero, zero, &heavy, (m2Vec2){-21.0f * 64.0f, 0.0f}, still, &pair,
                     M2_FORCE_LIMIT);
    CHECK(m2ValidImpulseVec(pair) && pair.x == M2_IMPULSE_LIMIT,
          "a point pair scaled to the limit stores the limit");
    // Two rows whose first impulse turns from just inside -1e15 to past
    // +1e15 in one solve: the old impulse plus the clamped difference
    // rounds to the float above 1e15.
    m2JointRow rows[2] = {{zero, 0.0f, {1.0f, 0.0f}, 0.0f}, {zero, 0.0f, {0.0f, 1.0f}, 0.0f}};
    m2JointBodies light = {zero, 0.0f, zero, 0.0f, 0.0f, 0.0f, 1.0f / mass, 0.0f};
    m2Vec2 rowPair = {-0x1.c6bf4cp+49f, 0.0f};
    m2SolveRowPair(rows, &light, (m2Vec2){-4096.0f, 0.0f}, still, &rowPair);
    CHECK(m2ValidImpulseVec(rowPair) && rowPair.x == M2_IMPULSE_LIMIT,
          "a row pair clamped to the limit stores the limit");
}

// --- Boxes of bodies the step does not refit -----------------------------------
//
// The step refits a body's boxes only while it is awake and not static.
// A snapshot that puts a static or sleeping body far from its boxes would
// leave them stale until something wakes or moves it, so the step and a
// host's queries would find the body where it is not (crash-8e3b702a
// moved the static ground to about 1e40 m, and a bullet near the origin
// found it there); a restore refuses it. Every world keeps those boxes
// right, and still restores its own snapshot.

static void PutTransform(const Scene* scene, uint8_t* block, m2BodyId body, m2Pos2 position)
{
    uint8_t* transforms = At(scene, block, &scene->world->bodies.transforms);
    m2Transform xf;
    memcpy(&xf, transforms + (size_t)(body.index1 - 1) * sizeof(xf), sizeof(xf));
    xf.p = position;
    memcpy(transforms + (size_t)(body.index1 - 1) * sizeof(xf), &xf, sizeof(xf));
}

static void StaticGroundFarAway(const Scene* scene, uint8_t* block)
{
    PutTransform(scene, block, scene->ground, (m2Pos2){1.0e30, 0.0});
}

static void SleepingBoxFarAway(const Scene* scene, uint8_t* block)
{
    PutTransform(scene, block, scene->boxA, (m2Pos2){0.0, 1.0e30});
}

// Its fat box goes 0.1 m past the reach of its contacts, a hundredth of a
// meter: 0.105 m along, the box is still inside and its reach is not.
static void SleepingBoxAtItsEdge(const Scene* scene, uint8_t* block)
{
    m2Pos2 place = m2Body_GetPosition(scene->world, scene->boxA);
    place.x += 0.105;
    PutTransform(scene, block, scene->boxA, place);
}

static void AwakeBoxMoved(const Scene* scene, uint8_t* block)
{
    PutTransform(scene, block, scene->boxA, (m2Pos2){50.0, 50.0});
}

// The world's own snapshot restores onto the same hash.
static bool RoundTripsAlone(m2World* world)
{
    int64_t size = m2World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)size);
    if (bytes == NULL)
    {
        return false;
    }
    uint64_t hash = m2World_Hash(world);
    bool restores = Snapshot(world, bytes, size) == size && Restore(world, bytes, size) &&
                    m2World_Hash(world) == hash;
    free(bytes);
    return restores;
}

// A world without gravity holding one box, made with the given velocity.
static m2World* CrawlWorld(m2Vec2 velocity, m2BodyId* box)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    bodyDef.linearVelocity = velocity;
    *box = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, *box, &shapeDef, &square);
    return world;
}

// A restored body may lie at any finite place, up to the largest double. It
// meets nothing that is far from it, though doubles there are up to 2e292 m
// apart, and the world goes on and stays valid.
static void TestBoxesAtTheEndOfTheWorld(void)
{
    static const m2Pos2 places[][2] = {
        {{-7.0e307, -1.4e308}, {2.0, 5.0}},   {{DBL_MAX, DBL_MAX}, {-DBL_MAX, -DBL_MAX}},
        {{1.0e300, 0.0}, {1.0e300, 1.0e284}}, {{1.0e40, 0.0}, {1.0e40, 1.0e24}},
        {{0.0, DBL_MAX}, {1.0e292, DBL_MAX}},
    };
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    scene.world = CrawlWorld((m2Vec2){0.0f, 0.0f}, &scene.boxA);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    bodyDef.type = m2_dynamicBody;
    bodyDef.position = (m2Pos2){5.0, 0.0};
    scene.boxB = NewBody(scene.world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(scene.world, scene.boxB, &shapeDef, &square);
    TakeValid(&scene, "a world of two boxes snapshots");
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    for (size_t i = 0; bytes != NULL && i < sizeof(places) / sizeof(places[0]); ++i)
    {
        memcpy(bytes, scene.valid, (size_t)scene.size);
        PutTransform(&scene, bytes, scene.boxA, places[i][0]);
        PutTransform(&scene, bytes, scene.boxB, places[i][1]);
        CHECK(RestoreImage(&scene, bytes) == m2_success, "bodies far out restore");
        for (int32_t step = 0; step < 4; ++step)
        {
            Step(scene.world, 1.0f / 60.0f, 4);
            CHECK(m2World_Validate(scene.world), "and their world stays valid as it steps");
        }
        CHECK(scene.world->contacts.pairCount == 0, "in which bodies far apart are no pair");
    }
    free(bytes);
    FreeScene(&scene);
}

// Two balls that touched, one of them 1e300 m off in the snapshot, in fat
// boxes that reach that far too: neither left its box, so the next step still
// has the pair. No float tells how far apart they are, and the contact is
// empty all the same.
static void TestPairFurtherThanAFloat(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    scene.world = NewWorld(&def);
    m2World* w = scene.world;
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Circle ball = {{0.0f, 0.0f}, 0.5f};
    m2BodyDef bd = m2DefaultBodyDef();
    bd.type = m2_dynamicBody;
    scene.boxA = NewBody(w, &bd);
    NewCircleShape(w, scene.boxA, &sd, &ball);
    bd.position = (m2Pos2){0.999, 0.0};
    NewCircleShape(w, NewBody(w, &bd), &sd, &ball);
    Step(w, 1.0f / 60.0f, 4);
    TakeValid(&scene, "two balls that touch snapshot");
    CHECK(HasContactPoints(w), "the balls touch");
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes != NULL)
    {
        memcpy(bytes, scene.valid, (size_t)scene.size);
        PutTransform(&scene, bytes, scene.boxA, (m2Pos2){1.0e300, 0.0});
        int32_t root = 0;
        uint8_t* nodes = DynamicTreeNodes(&scene, bytes, &root);
        for (int32_t n = 0; n < w->broadphase.trees[m2_dynamicBody].nodesUsed; ++n)
        {
            m2TreeNode node = GetNode(nodes, n);
            node.aabb.upperBound.x = 1.0e301;
            PutNode(nodes, n, node);
        }
        CHECK(RestoreImage(&scene, bytes) == m2_success, "the pair restores");
        Step(w, 1.0f / 60.0f, 4);
        CHECK(w->contacts.pairCount == 1 && !HasContactPoints(w) && m2World_Validate(w),
              "a pair no float can measure has no contact");
    }
    free(bytes);
    FreeScene(&scene);
}

static void TestRestingBoxes(void)
{
    Scene scene = MakeScene();
    ExpectRefused(&scene, StaticGroundFarAway, "a static body far from its boxes is refused");
    CHECK(m2Body_IsAwake(scene.world, scene.boxA), "the box is awake after 10 steps");
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes != NULL)
    {
        memcpy(bytes, scene.valid, (size_t)scene.size);
        AwakeBoxMoved(&scene, bytes);
        CHECK(RestoreImage(&scene, bytes) == m2_success,
              "an awake body away from its boxes restores: the next step refits them");
        free(bytes);
    }
    FreeScene(&scene);

    // Under the sleep tolerance, a 10 s step carries the box 0.4 m, past
    // the box margin, and it falls asleep at the step's end.
    m2BodyId box;
    m2World* world = CrawlWorld((m2Vec2){0.04f, 0.0f}, &box);
    Step(world, M2_STEP_LIMIT, 1);
    CHECK(!m2Body_IsAwake(world, box), "the crawling box falls asleep in one long step");
    Scene sleeping;
    memset(&sleeping, 0, sizeof(sleeping));
    sleeping.world = world;
    sleeping.boxA = box;
    TakeValid(&sleeping, "the sleeping world snapshots");
    uint64_t hash = m2World_Hash(world);
    CHECK(RestoreImage(&sleeping, sleeping.valid) == m2_success && m2World_Hash(world) == hash,
          "a body that fell asleep after moving past its margin restores its own snapshot");
    ExpectRefused(&sleeping, SleepingBoxFarAway, "a sleeping body far from its boxes is refused");
    ExpectRefused(&sleeping, SleepingBoxAtItsEdge,
                  "a sleeping body whose reach leaves its box is refused");
    FreeScene(&sleeping);

    // Asleep for two step ends, then woken by a velocity setter, which
    // leaves its sleep streak as it was: one 10 s step carries it 0.4 m
    // and puts it back to sleep, and its boxes must follow.
    world = CrawlWorld((m2Vec2){0.0f, 0.0f}, &box);
    Step(world, M2_STEP_LIMIT, 1);
    Step(world, 1.0f / 60.0f, 4);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(!m2Body_IsAwake(world, box) && world->bodies.sleepStreak[box.index1 - 1] == 2,
          "the box has been asleep for two step ends");
    m2Body_SetLinearVelocity(world, box, (m2Vec2){0.04f, 0.0f});
    Step(world, M2_STEP_LIMIT, 1);
    CHECK(!m2Body_IsAwake(world, box), "the woken box falls asleep again in one long step");
    CHECK(RoundTripsAlone(world),
          "a box woken and put back to sleep within one step restores its own snapshot");
    m2DestroyWorld(world);

    // Put to sleep by hand right after a step that carried it 1.7 m.
    world = CrawlWorld((m2Vec2){100.0f, 0.0f}, &box);
    Step(world, 1.0f / 60.0f, 4);
    m2Body_SetAwake(world, box, false);
    CHECK(RoundTripsAlone(world), "a body put to sleep by hand restores its own snapshot");
    m2DestroyWorld(world);
}

// --- The sleep streak ------------------------------------------------------------
//
// A body's sleep streak counts the step ends since it fell asleep; a pair
// whose ends have both slept two step ends keeps its manifold unrefreshed,
// since nothing in it has moved. A body woken and put back to sleep within
// one step has moved, and must count from zero again, or its pair keeps a
// manifold from before the move.

// The mean x of a manifold's points in its first body's frame.
static double MeanAnchorX(const m2Manifold* m)
{
    double sum = 0.0;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        sum += (double)m->points[k].anchorA.x;
    }
    return m->pointCount > 0 ? sum / (double)m->pointCount : 0.0;
}

static void TestResleptBodyRefreshesItsContacts(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &groundDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    shapeDef.friction = 0.0f;
    m2Polygon floor = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, ground, &shapeDef, &floor);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    boxDef.position = (m2Pos2){0.0, 1.0};
    m2BodyId box = NewBody(world, &boxDef);
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(world, box, &shapeDef, &square);
    Step(world, M2_STEP_LIMIT, 1);
    Step(world, 1.0f / 60.0f, 4);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(!m2Body_IsAwake(world, box) && world->bodies.sleepStreak[box.index1 - 1] == 2,
          "the box rests asleep for two step ends");

    // Woken, it slides 0.4 m in one 10 s step and falls asleep again.
    m2Body_SetLinearVelocity(world, box, (m2Vec2){0.04f, 0.0f});
    Step(world, M2_STEP_LIMIT, 1);
    CHECK(!m2Body_IsAwake(world, box), "the box is asleep again after sliding");
    Step(world, 1.0f / 60.0f, 4);
    double x = m2Body_GetPosition(world, box).x;
    CHECK(world->contacts.pairCount == 1 && x > 0.35, "the box rests on the ground 0.4 m on");
    double anchor = MeanAnchorX(&world->contacts.manifolds[0]);
    CHECK(fabs(anchor - x) < 0.01, "the contact points are under the box where it rests");

    // Asleep two step ends again, then moved by a teleport, which wakes it,
    // and put back to sleep by hand.
    Step(world, 1.0f / 60.0f, 4);
    CHECK(world->bodies.sleepStreak[box.index1 - 1] == 2, "the box rests asleep again");
    m2Body_SetTransform(world, box, (m2Pos2){x + 0.4, 1.0}, (m2Rot){1.0f, 0.0f});
    m2Body_SetAwake(world, box, false);
    Step(world, 1.0f / 60.0f, 4);
    anchor = MeanAnchorX(&world->contacts.manifolds[0]);
    CHECK(fabs(anchor - (x + 0.4)) < 0.01,
          "the contact points follow a box put to sleep by hand after a move");
    m2DestroyWorld(world);
}

// --- Particle links ------------------------------------------------------------

// A jelly block whose first particle has died: its springs and triads went
// with it, so slot 0 is dead and every link joins live particles.
static Scene MakeJellyScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.particleCapacity = 64;
    scene.world = NewWorld(&def);
    m2World* w = scene.world;
    m2BodyDef floorDef = m2DefaultBodyDef();
    floorDef.position = (m2Pos2){0.0, -0.2};
    scene.ground = NewBody(w, &floorDef);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(4.0f, 0.2f);
    NewPolygonShape(w, scene.ground, &sd, &slab);
    m2Polygon blob = m2MakeBox(0.25f, 0.25f);
    FillParticles(w, &blob, (m2Pos2){0.0, 0.6}, (m2Vec2){0.0f, 0.0f},
                  m2_springParticle | m2_elasticParticle);
    m2ParticleId first;
    CHECK(m2World_GetParticles(w, &first, 1) > 1 && m2DestroyParticle(w, first) == m2_success,
          "the jelly's first particle dies");
    for (int32_t i = 0; i < 5; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    CHECK(w->particles.particleAlive[0] == 0 && w->particles.particleSpringCount > 0 &&
              w->particles.particleTriadCount > 0,
          "the jelly keeps springs and triads around a dead slot 0");
    TakeValid(&scene, "the jelly snapshots");
    return scene;
}

static void SpringToADeadParticle(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->particles.particleSpringA), 0, 0);
}

static void TriadOnADeadParticle(const Scene* scene, uint8_t* block)
{
    PutI32(At(scene, block, &scene->world->particles.particleTriadC), 0, 0);
}

// What fuzz_snapshot found: one more spring counted, its slot naming the
// dead particle.
static void CountedSpringToADeadParticle(const Scene* scene, uint8_t* block)
{
    const m2Particles* p = &scene->world->particles;
    int32_t count = p->particleSpringCount;
    PutI32(At(scene, block, &p->particleSpringCount), 0, count + 1);
    PutI32(At(scene, block, &p->particleSpringA), count, 0);
    PutI32(At(scene, block, &p->particleSpringB), count, 1);
}

// m2World_Validate holds springs and triads to live particles, so a
// restore refuses one that is not: the world it accepts must validate.
static void TestParticleLinksJoinLiveParticles(void)
{
    Scene scene = MakeJellyScene();
    CHECK(RestoreImage(&scene, scene.valid) == m2_success, "the jelly snapshot restores");
    ExpectRefused(&scene, SpringToADeadParticle, "a spring to a dead particle is refused");
    ExpectRefused(&scene, TriadOnADeadParticle, "a triad on a dead particle is refused");
    ExpectRefused(&scene, CountedSpringToADeadParticle,
                  "a counted spring to a dead particle is refused");
    FreeScene(&scene);
}

// --- Pairs the broadphase never makes ------------------------------------------

// The shapes of the pair scene, by what each is for.
typedef enum PairShape
{
    pairGround,    // static
    pairLift,      // kinematic
    pairBox,       // dynamic, pinned to pairOther's body, no connected collision
    pairOther,     // dynamic
    pairLoner,     // dynamic, in group -1, pinned to pairPlain's body
    pairSensor,    // on pairLoner's body
    pairLine,      // a segment on pairLoner's body
    pairLonerToo,  // dynamic, in group -1
    pairDeaf,      // dynamic, its mask 0
    pairPlain,     // dynamic, default filter, connected collision on
    pairSensorToo, // on pairPlain's body
    pairLineToo,   // a segment on pairPlain's body
    pairTeamA,     // dynamic, group 2, its mask 0
    pairTeamB,     // dynamic, group 2, its mask 0
    pairStill,     // a sensor on a static body
    pairDeafLast,  // dynamic, its mask 0, in the highest slot
    pairShapeCount,
} PairShape;

static int32_t s_pairShapes[pairShapeCount]; // shape slots
static PairShape s_pair[2];                  // the pair OnlyPair writes

static m2BodyId PairBody(Scene* scene, m2BodyType type, double x)
{
    m2BodyDef def = m2DefaultBodyDef();
    def.type = type;
    def.position = (m2Pos2){x, 0.0};
    return NewBody(scene->world, &def);
}

static void PairBox(Scene* scene, m2BodyId body, PairShape slot, const m2ShapeDef* def)
{
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    s_pairShapes[slot] = (int32_t)NewPolygonShape(scene->world, body, def, &box).index1 - 1;
}

static void PairExtras(Scene* scene, m2BodyId body, PairShape sensor, PairShape line)
{
    m2ShapeDef def = m2DefaultShapeDef();
    def.isSensor = true;
    m2Circle circle = {{0.0f, 0.0f}, 1.0f};
    s_pairShapes[sensor] = (int32_t)NewCircleShape(scene->world, body, &def, &circle).index1 - 1;
    def.isSensor = false;
    m2Segment segment = {{-0.5f, 0.6f}, {0.5f, 0.6f}};
    s_pairShapes[line] = (int32_t)NewSegmentShape(scene->world, body, &def, &segment).index1 - 1;
}

// One body of each kind the pair rules name, 4 m apart with no gravity, so
// after a step nothing touches, no pair is held and the moved list is
// empty.
static Scene MakePairScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    scene.world = NewWorld(&def);
    m2ShapeDef plain = m2DefaultShapeDef();
    PairBox(&scene, PairBody(&scene, m2_staticBody, 0.0), pairGround, &plain);
    PairBox(&scene, PairBody(&scene, m2_kinematicBody, 4.0), pairLift, &plain);
    scene.boxA = PairBody(&scene, m2_dynamicBody, 8.0);
    PairBox(&scene, scene.boxA, pairBox, &plain);
    scene.boxB = PairBody(&scene, m2_dynamicBody, 12.0);
    PairBox(&scene, scene.boxB, pairOther, &plain);
    // Pinned at the point halfway between them, so each pin holds its
    // bodies where they are; this one names the higher body slot first.
    m2RevoluteJointDef pin = m2DefaultRevoluteJointDef();
    pin.bodyIdA = scene.boxB;
    pin.bodyIdB = scene.boxA;
    pin.localAnchorA = (m2Vec2){-2.0f, 0.0f};
    pin.localAnchorB = (m2Vec2){2.0f, 0.0f};
    NewRevoluteJoint(scene.world, &pin);
    m2ShapeDef loner = m2DefaultShapeDef();
    loner.groupIndex = -1;
    m2BodyId lonerBody = PairBody(&scene, m2_dynamicBody, 16.0);
    PairBox(&scene, lonerBody, pairLoner, &loner);
    PairExtras(&scene, lonerBody, pairSensor, pairLine);
    PairBox(&scene, PairBody(&scene, m2_dynamicBody, 20.0), pairLonerToo, &loner);
    m2ShapeDef deaf = m2DefaultShapeDef();
    deaf.maskBits = 0;
    PairBox(&scene, PairBody(&scene, m2_dynamicBody, 24.0), pairDeaf, &deaf);
    m2BodyId plainBody = PairBody(&scene, m2_dynamicBody, 28.0);
    PairBox(&scene, plainBody, pairPlain, &plain);
    PairExtras(&scene, plainBody, pairSensorToo, pairLineToo);
    pin.bodyIdA = lonerBody;
    pin.bodyIdB = plainBody;
    pin.localAnchorA = (m2Vec2){6.0f, 0.0f};
    pin.localAnchorB = (m2Vec2){-6.0f, 0.0f};
    pin.enableConnectedCollision = true;
    NewRevoluteJoint(scene.world, &pin);
    m2ShapeDef team = m2DefaultShapeDef();
    team.groupIndex = 2;
    team.maskBits = 0;
    PairBox(&scene, PairBody(&scene, m2_dynamicBody, 32.0), pairTeamA, &team);
    PairBox(&scene, PairBody(&scene, m2_dynamicBody, 36.0), pairTeamB, &team);
    m2ShapeDef still = m2DefaultShapeDef();
    still.isSensor = true;
    m2Circle zone = {{0.0f, 0.0f}, 1.0f};
    m2BodyId stillBody = PairBody(&scene, m2_staticBody, 44.0);
    s_pairShapes[pairStill] =
        (int32_t)NewCircleShape(scene.world, stillBody, &still, &zone).index1 - 1;
    PairBox(&scene, PairBody(&scene, m2_dynamicBody, 40.0), pairDeafLast, &deaf);
    Step(scene.world, 1.0f / 60.0f, 4);
    CHECK(scene.world->contacts.pairCount == 0 && scene.world->broadphase.movedCount == 0,
          "the pair scene holds no pair and no moved shape");
    TakeValid(&scene, "the pair scene snapshots");
    return scene;
}

// The snapshot holds one pair, s_pair, not touching.
static void OnlyPair(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    int32_t a = s_pairShapes[s_pair[0]];
    int32_t b = s_pairShapes[s_pair[1]];
    uint64_t key = a < b ? ((uint64_t)a << 32) | (uint64_t)b : ((uint64_t)b << 32) | (uint64_t)a;
    PutI32(At(scene, block, &w->contacts.pairCount), 0, 1);
    memcpy(At(scene, block, &w->contacts.pairKeys), &key, sizeof(key));
}

static void ExpectPairRefused(const Scene* scene, PairShape a, PairShape b, const char* what)
{
    s_pair[0] = a;
    s_pair[1] = b;
    ExpectRefused(scene, OnlyPair, what);
}

static void ExpectPairRestores(const Scene* scene, PairShape a, PairShape b, const char* what)
{
    s_pair[0] = a;
    s_pair[1] = b;
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene->size);
    CHECK(bytes != NULL, "a copy of the snapshot");
    if (bytes == NULL)
    {
        return;
    }
    memcpy(bytes, scene->valid, (size_t)scene->size);
    OnlyPair(scene, bytes);
    CHECK(RestoreImage(scene, bytes) == m2_success && scene->world->contacts.pairCount == 1, what);
    free(bytes);
    CHECK(RestoreImage(scene, scene->valid) == m2_success, "the pair scene restores again");
}

// A restore holds only pairs the broadphase would make: a pair it never
// makes would collide two shapes the host keeps apart, or report a sensor
// in another sensor, until one of them moves out of its box.
static void TestPairsTheBroadphaseNeverMakes(void)
{
    Scene scene = MakePairScene();
    ExpectPairRestores(&scene, pairBox, pairPlain, "a pair of two plain boxes restores");
    ExpectPairRestores(&scene, pairGround, pairBox, "a box on the ground restores");
    ExpectPairRestores(&scene, pairGround, pairSensor, "a sensor on the ground restores");
    ExpectPairRestores(&scene, pairLift, pairStill,
                       "a kinematic shape in a static sensor restores");
    ExpectPairRestores(&scene, pairTeamA, pairTeamB,
                       "a pair in one positive group restores whatever the masks");
    ExpectPairRestores(&scene, pairLoner, pairPlain,
                       "a pair of bodies pinned with connected collision restores");
    ExpectPairRefused(&scene, pairGround, pairLift, "a static and a kinematic shape are refused");
    ExpectPairRefused(&scene, pairGround, pairStill,
                      "two static shapes are refused, a sensor among them");
    ExpectPairRefused(&scene, pairSensor, pairSensorToo, "two sensors are refused");
    ExpectPairRefused(&scene, pairLine, pairLineToo, "two segments are refused");
    ExpectPairRefused(&scene, pairLoner, pairLonerToo, "one negative group is refused");
    ExpectPairRefused(&scene, pairDeaf, pairPlain, "a mask in the lower slot is refused");
    ExpectPairRefused(&scene, pairPlain, pairDeafLast, "a mask in the higher slot is refused");
    ExpectPairRefused(&scene, pairBox, pairOther,
                      "the pinned bodies' shapes are refused without connected collision");
    FreeScene(&scene);
}

// Snapshots the world and restores it into itself.
static bool RestoresItself(m2World* world)
{
    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    bool restored =
        bytes != NULL && Snapshot(world, bytes, size) == size && Restore(world, bytes, size);
    free(bytes);
    return restored;
}

// Boxes and capsules on a hilly chain, where a link often drops one of two
// points because the next link owns it. The dropped one leaves nothing in
// the contact, so the world restores its own snapshots.
static void TestDroppedChainPoints(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 128;
    m2World* world = NewWorld(&def);
    m2BodyDef bd = m2DefaultBodyDef();
    m2Vec2 points[34];
    for (int32_t i = 0; i < 34; ++i)
    {
        points[i] = (m2Vec2){(float)(16 - i), 0.35f * (float)((i * 7) % 5) - 0.7f};
    }
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = points;
    chain.count = 34;
    NewChain(world, NewBody(world, &bd), &chain);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.4f, 0.3f);
    m2Capsule capsule = {{-0.4f, 0.0f}, {0.4f, 0.0f}, 0.2f};
    bd.type = m2_dynamicBody;
    for (int32_t i = 0; i < 30; ++i)
    {
        bd.position = (m2Pos2){-12.0 + 0.8 * (double)i, 2.0 + (double)(i % 3)};
        m2BodyId body = NewBody(world, &bd);
        if (i % 2 == 0)
        {
            NewPolygonShape(world, body, &sd, &box);
        }
        else
        {
            NewCapsuleShape(world, body, &sd, &capsule);
        }
    }
    bool restores = true;
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        restores = restores && RestoresItself(world);
    }
    CHECK(ContactWith(world, 1) >= 0, "a link holds something by one point");
    CHECK(restores, "a world on a chain restores its own snapshot after every step");
    m2DestroyWorld(world);
}

// A host call between steps can leave a pair the broadphase would no
// longer make; it marks the pair's shapes moved, the next step drops the
// pair, and a snapshot taken before that step restores.
static void TestPairsLeftForTheNextStep(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &groundDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon floor = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, ground, &shapeDef, &floor);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    m2BodyId boxes[3];
    m2ShapeId shapes[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        boxDef.position = (m2Pos2){-4.0 + 4.0 * (double)i, 0.95};
        boxes[i] = NewBody(world, &boxDef);
        shapes[i] = NewPolygonShape(world, boxes[i], &shapeDef, &square);
    }
    Step(world, 1.0f / 60.0f, 4);
    CHECK(world->contacts.pairCount == 3, "each box touches the ground");

    m2Shape_SetFilter(world, shapes[0], 1, 0, 0);
    CHECK(RestoresItself(world), "a snapshot after a filter change restores");
    m2RevoluteJointDef pin = m2DefaultRevoluteJointDef();
    pin.bodyIdA = ground;
    pin.bodyIdB = boxes[1];
    NewRevoluteJoint(world, &pin);
    CHECK(RestoresItself(world), "a snapshot after a pin to the ground restores");
    m2Body_SetType(world, boxes[2], m2_kinematicBody);
    CHECK(RestoresItself(world), "a snapshot after a box turns kinematic restores");
    CHECK(world->contacts.pairCount == 3, "the restored world still holds the three pairs");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(world->contacts.pairCount == 0 && RestoresItself(world),
          "the next step drops the three pairs, and the world restores");
    m2DestroyWorld(world);
}

// Two boxes that touched drift apart slowly: their own boxes no longer
// overlap, but each stays inside its fat box, so no shape moves and the
// step keeps the pair. A snapshot of that world restores with the pair and
// continues as the world does.
static void TestPairsApartWithinTheMargin(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    m2ShapeId shapes[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        boxDef.position = (m2Pos2){(double)i, 0.0};
        boxDef.linearVelocity = (m2Vec2){i == 0 ? -0.3f : 0.3f, 0.0f};
        shapes[i] = NewPolygonShape(world, NewBody(world, &boxDef), &shapeDef, &square);
    }
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2WorldAabb left = m2Shape_GetAabb(world, shapes[0]);
    m2WorldAabb right = m2Shape_GetAabb(world, shapes[1]);
    CHECK(left.upperBound.x < right.lowerBound.x, "the two boxes no longer overlap");
    CHECK(world->contacts.pairCount == 1 && world->broadphase.movedCount == 0,
          "no shape left its fat box, and the step keeps the pair");

    int64_t size = m2World_GetSnapshotSize(world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(world, bytes, size) == size, "the world snapshots");
    if (bytes == NULL)
    {
        m2DestroyWorld(world);
        return;
    }
    Step(world, 1.0f / 60.0f, 4);
    uint64_t hash = m2World_Hash(world);
    CHECK(Restore(world, bytes, size) && world->contacts.pairCount == 1,
          "the snapshot restores with the pair");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_Hash(world) == hash, "the restored world continues as the world did");
    free(bytes);
    m2DestroyWorld(world);
}

// --- Frozen contacts ----------------------------------------------------------

static int32_t s_stackPair;  // the two stacked boxes: frozen
static int32_t s_ballPair;   // the ball on the chain floor: frozen
static int32_t s_sensorPair; // the ball in the static sensor: frozen
static int32_t s_liftPair;   // the box on the kinematic slab: never frozen

// The pair slot of two shapes, or -1.
static int32_t PairOf(const m2World* world, m2ShapeId x, m2ShapeId y)
{
    uint64_t a = (uint64_t)(x.index1 - 1);
    uint64_t b = (uint64_t)(y.index1 - 1);
    uint64_t key = a < b ? (a << 32) | b : (b << 32) | a;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        if (world->contacts.pairKeys[i] == key)
        {
            return i;
        }
    }
    return -1;
}

static m2ShapeId RestingBox(m2World* world, m2BodyType type, double x, double y, float half)
{
    m2BodyDef def = m2DefaultBodyDef();
    def.type = type;
    def.position = (m2Pos2){x, y};
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(half, 0.5f);
    return NewPolygonShape(world, NewBody(world, &def), &shapeDef, &box);
}

// Everything sleeps: on a one-sided chain floor, a stack of two boxes, a
// ball inside a static sensor and a capsule; beside it, a box on a still
// kinematic slab, a pair that never freezes. Each body has slept through
// two step ends, so the step copies the frozen pairs' manifolds forward.
static Scene MakeRestingScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    scene.world = NewWorld(&def);
    m2World* world = scene.world;
    m2BodyDef groundDef = m2DefaultBodyDef();
    scene.ground = NewBody(world, &groundDef);
    m2Vec2 floor[4] = {{10.0f, 0.0f}, {8.0f, 0.0f}, {-8.0f, 0.0f}, {-10.0f, 0.0f}};
    m2ChainDef chainDef = m2DefaultChainDef();
    chainDef.points = floor;
    chainDef.count = 4;
    NewChain(world, scene.ground, &chainDef);
    m2ShapeId low = RestingBox(world, m2_dynamicBody, 0.0, 0.5, 0.5f);
    m2ShapeId high = RestingBox(world, m2_dynamicBody, 0.0, 1.5, 0.5f);
    m2BodyDef ballDef = m2DefaultBodyDef();
    ballDef.type = m2_dynamicBody;
    ballDef.position = (m2Pos2){-4.0, 0.5};
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Circle round = {{0.0f, 0.0f}, 0.5f};
    m2ShapeId ball = NewCircleShape(world, NewBody(world, &ballDef), &shapeDef, &round);
    m2BodyDef zoneDef = m2DefaultBodyDef();
    zoneDef.position = (m2Pos2){-4.0, 0.5};
    m2ShapeDef sensorDef = m2DefaultShapeDef();
    sensorDef.isSensor = true;
    m2Circle zone = {{0.0f, 0.0f}, 1.0f};
    m2ShapeId sensor = NewCircleShape(world, NewBody(world, &zoneDef), &sensorDef, &zone);
    m2BodyDef capsuleDef = m2DefaultBodyDef();
    capsuleDef.type = m2_dynamicBody;
    capsuleDef.position = (m2Pos2){4.0, 0.3};
    m2Capsule lying = {{-0.5f, 0.0f}, {0.5f, 0.0f}, 0.3f};
    NewCapsuleShape(world, NewBody(world, &capsuleDef), &shapeDef, &lying);
    m2ShapeId slab = RestingBox(world, m2_kinematicBody, 12.0, 0.0, 1.0f);
    m2ShapeId rider = RestingBox(world, m2_dynamicBody, 12.0, 1.0, 0.5f);
    for (int32_t i = 0; i < 300; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    bool frozen = true;
    for (int32_t b = 0; b < world->bodies.maxBodyIndex; ++b)
    {
        frozen = frozen && (world->bodies.types[b] != (uint8_t)m2_dynamicBody ||
                            (world->bodies.asleep[b] != 0 && world->bodies.sleepStreak[b] == 2));
    }
    CHECK(frozen && world->broadphase.movedCount == 0,
          "every body of the resting scene has slept two step ends");
    s_stackPair = PairOf(world, low, high);
    s_ballPair = -1; // the chain segment under the ball
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        bool withBall = a == (int32_t)ball.index1 - 1 || b == (int32_t)ball.index1 - 1;
        bool withChain = world->shapes.shapeChain[a] >= 0 || world->shapes.shapeChain[b] >= 0;
        if (withBall && withChain && world->contacts.manifolds[i].pointCount > 0)
        {
            s_ballPair = i;
        }
    }
    s_sensorPair = PairOf(world, ball, sensor);
    s_liftPair = PairOf(world, slab, rider);
    CHECK(s_stackPair >= 0 && s_ballPair >= 0 && s_sensorPair >= 0 && s_liftPair >= 0 &&
              world->contacts.manifolds[s_stackPair].pointCount == 2 &&
              world->contacts.manifolds[s_ballPair].pointCount == 1 &&
              world->contacts.manifolds[s_sensorPair].pointCount > 0 &&
              world->contacts.manifolds[s_liftPair].pointCount == 2,
          "the stack, the ball, the sensor and the slab each hold a touching pair");
    TakeValid(&scene, "the resting scene snapshots");
    return scene;
}

static m2Manifold GetManifold(const Scene* scene, uint8_t* block, int32_t pair)
{
    m2Manifold m;
    memcpy(&m, At(scene, block, &scene->world->contacts.manifolds) + (size_t)pair * sizeof(m),
           sizeof(m));
    return m;
}

static void PutManifold(const Scene* scene, uint8_t* block, int32_t pair, const m2Manifold* m)
{
    memcpy(At(scene, block, &scene->world->contacts.manifolds) + (size_t)pair * sizeof(*m), m,
           sizeof(*m));
}

// The stack's pair says the boxes no longer touch, its flag agreeing.
static void StackApart(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.pointCount = 0;
    PutManifold(scene, block, s_stackPair, &m);
    At(scene, block, &scene->world->contacts.pairTouching)[s_stackPair] = 0;
}

static void StackSunk(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.points[1].separation -= 0.05f;
    PutManifold(scene, block, s_stackPair, &m);
}

static void StackTurned(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.normal = (m2Vec2){-m.normal.x, -m.normal.y};
    PutManifold(scene, block, s_stackPair, &m);
}

static void StackRenamed(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.points[0].id ^= 1u;
    PutManifold(scene, block, s_stackPair, &m);
}

static void BallShifted(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_ballPair);
    m.points[0].anchorA.y += 0.01f;
    PutManifold(scene, block, s_ballPair, &m);
}

static void StackShifted(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.points[1].anchorB.x += 0.01f;
    PutManifold(scene, block, s_stackPair, &m);
}

// The ball's overlap with the sensor says it left, its flag agreeing.
static void SensorLeft(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_sensorPair);
    m.pointCount = 0;
    PutManifold(scene, block, s_sensorPair, &m);
    At(scene, block, &scene->world->contacts.pairTouching)[s_sensorPair] = 0;
}

static void LiftFlagLies(const Scene* scene, uint8_t* block)
{
    At(scene, block, &scene->world->contacts.pairTouching)[s_liftPair] = 0;
}

// What the snapshot's own state may hold: the stack's impulses and
// persisted bits, and the manifold of a pair the next step computes.
static void StackImpulses(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_stackPair);
    m.points[0].normalImpulse += 1.0f;
    m.points[1].tangentImpulse += 0.5f;
    m.points[0].flags ^= 1u;
    PutManifold(scene, block, s_stackPair, &m);
}

static void LiftSunk(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_liftPair);
    m.points[0].separation -= 0.05f;
    PutManifold(scene, block, s_liftPair, &m);
}

// Says that a pair keeps its contact, from two unturned bodies.
static void KeepPair(const Scene* scene, uint8_t* block, int32_t pair, m2KeptContact kept)
{
    memcpy(At(scene, block, &scene->world->contacts.keptContacts) + (size_t)pair * sizeof(kept),
           &kept, sizeof(kept));
}

static const m2KeptContact s_plainKept = {{1.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}};

static void StackKept(const Scene* scene, uint8_t* block)
{
    KeepPair(scene, block, s_stackPair, s_plainKept);
}

static void BallKept(const Scene* scene, uint8_t* block)
{
    KeepPair(scene, block, s_ballPair, s_plainKept);
}

static void LiftKept(const Scene* scene, uint8_t* block)
{
    KeepPair(scene, block, s_liftPair, s_plainKept);
}

static void LiftKeptOnePoint(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_liftPair);
    m.pointCount = 1;
    PutManifold(scene, block, s_liftPair, &m);
    KeepPair(scene, block, s_liftPair, s_plainKept);
}

static void LiftKeptHalfTurned(const Scene* scene, uint8_t* block)
{
    m2KeptContact kept = s_plainKept;
    kept.rotationB.c = 0.0f;
    KeepPair(scene, block, s_liftPair, kept);
}

static void LiftKeptEndless(const Scene* scene, uint8_t* block)
{
    m2KeptContact kept = s_plainKept;
    kept.separations[1] = -INFINITY;
    KeepPair(scene, block, s_liftPair, kept);
}

static void LiftKeptLongNormal(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_liftPair);
    m.normal = (m2Vec2){1.0e30f, 0.0f};
    PutManifold(scene, block, s_liftPair, &m);
    KeepPair(scene, block, s_liftPair, s_plainKept);
}

static void LiftKeptFarPoint(const Scene* scene, uint8_t* block)
{
    m2Manifold m = GetManifold(scene, block, s_liftPair);
    m.points[1].anchorB.x = 1.0e30f;
    PutManifold(scene, block, s_liftPair, &m);
    KeepPair(scene, block, s_liftPair, s_plainKept);
}

static void LiftKeptDeep(const Scene* scene, uint8_t* block)
{
    m2KeptContact kept = s_plainKept;
    kept.separations[0] = -1.0e30f;
    KeepPair(scene, block, s_liftPair, kept);
}

static void ExpectRestingRestores(const Scene* scene, Edit edit, const char* what)
{
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene->size);
    CHECK(bytes != NULL, "a copy of the resting snapshot");
    if (bytes == NULL)
    {
        return;
    }
    memcpy(bytes, scene->valid, (size_t)scene->size);
    edit(scene, bytes);
    CHECK(RestoreImage(scene, bytes) == m2_success, what);
    free(bytes);
    CHECK(RestoreImage(scene, scene->valid) == m2_success, "the resting scene restores again");
}

// The step copies a frozen pair's manifold forward, and a host call wakes
// only the bodies a moved body touches: a stack that says it does not
// touch would leave its top box asleep in the air once the bottom one is
// moved away. A restore holds every frozen pair to the manifold its
// shapes give, and every touching flag to its manifold.
static void TestFrozenContacts(void)
{
    Scene scene = MakeRestingScene();
    CHECK(RestoreImage(&scene, scene.valid) == m2_success, "the resting scene restores");
    ExpectRefused(&scene, StackApart, "a resting stack that says it does not touch is refused");
    ExpectRefused(&scene, StackSunk, "a resting contact at another depth is refused");
    ExpectRefused(&scene, StackTurned, "a resting contact with another normal is refused");
    ExpectRefused(&scene, StackRenamed, "a resting contact with another feature is refused");
    ExpectRefused(&scene, StackShifted, "a resting contact at another point is refused");
    ExpectRefused(&scene, BallShifted, "a ball on the chain at another point is refused");
    ExpectRefused(&scene, SensorLeft, "a sleeping ball that says it left its sensor is refused");
    ExpectRefused(&scene, LiftFlagLies, "a touching flag its contact does not give is refused");
    ExpectRefused(&scene, StackKept, "a resting contact that says it is kept is refused");
    ExpectRefused(&scene, BallKept, "a kept contact of a ball is refused");
    ExpectRefused(&scene, LiftKeptOnePoint, "a kept contact of one point is refused");
    ExpectRefused(&scene, LiftKeptHalfTurned, "a kept contact without a rotation is refused");
    ExpectRefused(&scene, LiftKeptEndless, "a kept contact of no finite depth is refused");
    ExpectRefused(&scene, LiftKeptLongNormal, "a kept normal of another length is refused");
    ExpectRefused(&scene, LiftKeptFarPoint, "a kept point past every shape is refused");
    ExpectRefused(&scene, LiftKeptDeep, "a kept contact deeper than any shape is refused");
    ExpectRestingRestores(&scene, LiftKept, "a kept contact the next step may end restores");
    ExpectRestingRestores(&scene, StackImpulses,
                          "a resting contact restores with its own impulses and persisted bits");
    ExpectRestingRestores(&scene, LiftSunk,
                          "a contact the next step computes restores whatever its depth");
    FreeScene(&scene);
}

// The snapshots a world writes as its contacts freeze or thaw restore: the
// step a stack falls asleep, when its manifolds are one solve old, and
// the moment a static wall is teleported into a sleeping box, before the
// step gives their pair a fresh manifold.
static void TestFrozenContactsTheWorldWrites(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon slab = m2MakeBox(10.0f, 0.5f);
    NewPolygonShape(world, NewBody(world, &groundDef), &shapeDef, &slab);
    m2ShapeId wall = RestingBox(world, m2_staticBody, 1.15, 1.0, 0.5f);
    m2ShapeId low = RestingBox(world, m2_dynamicBody, 0.0, 1.0, 0.5f);
    RestingBox(world, m2_dynamicBody, 0.0, 2.0, 0.5f);
    m2BodyId lowBody = m2Shape_GetBody(world, low);
    bool fellAsleep = false;
    for (int32_t i = 0; i < 300 && !fellAsleep; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        fellAsleep = !m2Body_IsAwake(world, lowBody);
    }
    CHECK(fellAsleep && world->bodies.sleepStreak[lowBody.index1 - 1] == 1,
          "the stack falls asleep this step");
    CHECK(RestoresItself(world), "a snapshot the step a stack falls asleep restores");
    for (int32_t i = 0; i < 3; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2BodyId wallBody = m2Shape_GetBody(world, wall);
    m2Body_SetTransform(world, wallBody, (m2Pos2){0.9, 1.0}, m2Body_GetRotation(world, wallBody));
    CHECK(!m2Body_IsAwake(world, lowBody) && RestoresItself(world),
          "a snapshot after a static wall is teleported into a sleeping box restores");
    Step(world, 1.0f / 60.0f, 4);
    CHECK(world->contacts.manifolds[PairOf(world, wall, low)].pointCount == 2 &&
              RestoresItself(world),
          "the next step gives the pair its contact, and the world restores");
    m2DestroyWorld(world);
}

// --- Still bodies ------------------------------------------------------------

// A static floor, made with a velocity of -0, which its def takes as none;
// a box asleep on it; a box sliding along it; and a kinematic platform
// moving overhead.
static Scene MakeStillScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    scene.world = NewWorld(&def);
    m2World* world = scene.world;
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2BodyDef floorDef = m2DefaultBodyDef();
    floorDef.linearVelocity = (m2Vec2){-0.0f, 0.0f};
    scene.ground = NewBody(world, &floorDef);
    m2Polygon floor = m2MakeBox(20.0f, 0.5f);
    NewPolygonShape(world, scene.ground, &shapeDef, &floor);
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    boxDef.position = (m2Pos2){0.0, 1.0};
    scene.boxA = NewBody(world, &boxDef);
    NewPolygonShape(world, scene.boxA, &shapeDef, &square);
    boxDef.position = (m2Pos2){-10.0, 1.0};
    boxDef.enableSleep = false;
    scene.boxB = NewBody(world, &boxDef);
    NewPolygonShape(world, scene.boxB, &shapeDef, &square);
    m2BodyDef liftDef = m2DefaultBodyDef();
    liftDef.type = m2_kinematicBody;
    liftDef.position = (m2Pos2){0.0, 5.0};
    liftDef.linearVelocity = (m2Vec2){0.5f, 0.0f};
    scene.lift = NewBody(world, &liftDef);
    NewPolygonShape(world, scene.lift, &shapeDef, &square);
    for (int32_t i = 0; i < 120; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    m2Body_SetLinearVelocity(world, scene.boxB, (m2Vec2){2.0f, 0.0f});
    CHECK(!m2Body_IsAwake(world, scene.boxA) && m2Body_IsAwake(world, scene.boxB),
          "one box sleeps on the floor and the other slides");
    TakeValid(&scene, "the still scene snapshots");
    return scene;
}

static void PutVelocity(const Scene* scene, uint8_t* block, m2BodyId body, m2Vec2 v, float w)
{
    const m2World* world = scene->world;
    int32_t b = (int32_t)body.index1 - 1;
    memcpy(At(scene, block, &world->bodies.linearVelocities) + (size_t)b * sizeof(v), &v,
           sizeof(v));
    memcpy(At(scene, block, &world->bodies.angularVelocities) + (size_t)b * sizeof(w), &w,
           sizeof(w));
}

static void PutAsleep(const Scene* scene, uint8_t* block, m2BodyId body)
{
    At(scene, block, &scene->world->bodies.asleep)[body.index1 - 1] = 1;
}

static void FloorSlides(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->ground, (m2Vec2){5.0f, 0.0f}, 0.0f);
}

static void FloorSpins(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->ground, (m2Vec2){0.0f, 0.0f}, 1.0f);
}

static void SleeperFalls(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->boxA, (m2Vec2){0.0f, -1.0f}, 0.0f);
}

static void SleeperSpins(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->boxA, (m2Vec2){0.0f, 0.0f}, -2.0f);
}

static void LiftSleeps(const Scene* scene, uint8_t* block)
{
    PutAsleep(scene, block, scene->lift);
}

static void FloorSleeps(const Scene* scene, uint8_t* block)
{
    PutAsleep(scene, block, scene->ground);
}

// What a world may hold: a kinematic body and an awake box moving faster.
static void LiftSpeedsUp(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->lift, (m2Vec2){3.0f, -1.0f}, 2.0f);
}

static void SliderSpeedsUp(const Scene* scene, uint8_t* block)
{
    PutVelocity(scene, block, scene->boxB, (m2Vec2){4.0f, 1.0f}, -1.0f);
}

static void ExpectStillRestores(const Scene* scene, Edit edit, const char* what)
{
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene->size);
    CHECK(bytes != NULL, "a copy of the still snapshot");
    if (bytes == NULL)
    {
        return;
    }
    memcpy(bytes, scene->valid, (size_t)scene->size);
    edit(scene, bytes);
    CHECK(RestoreImage(scene, bytes) == m2_success, what);
    free(bytes);
    CHECK(RestoreImage(scene, scene->valid) == m2_success, "the still scene restores again");
}

// A static body and a sleeping one are still, and only a dynamic body
// sleeps: the solver reads a static body's velocity, waking keeps a
// sleeper's, and the step does not move a kinematic body marked asleep.
static void TestStillBodies(void)
{
    Scene scene = MakeStillScene();
    CHECK(RestoreImage(&scene, scene.valid) == m2_success,
          "the still scene restores, its floor made with a velocity of -0");
    ExpectRefused(&scene, FloorSlides, "a static floor that slides is refused");
    ExpectRefused(&scene, FloorSpins, "a static floor that spins is refused");
    ExpectRefused(&scene, SleeperFalls, "a sleeping box that falls is refused");
    ExpectRefused(&scene, SleeperSpins, "a sleeping box that spins is refused");
    ExpectRefused(&scene, LiftSleeps, "a kinematic body asleep is refused");
    ExpectRefused(&scene, FloorSleeps, "a static body asleep is refused");
    ExpectStillRestores(&scene, LiftSpeedsUp, "a kinematic body restores at another velocity");
    ExpectStillRestores(&scene, SliderSpeedsUp, "an awake box restores at another velocity");

    m2Body_SetAwake(scene.world, scene.boxB, false);
    CHECK(RestoresItself(scene.world), "a snapshot after a box is put to sleep by hand restores");
    m2Body_SetAwake(scene.world, scene.boxB, true);
    m2Body_SetLinearVelocity(scene.world, scene.boxB, (m2Vec2){2.0f, 0.0f});
    m2Body_SetType(scene.world, scene.boxB, m2_staticBody);
    m2Body_SetType(scene.world, scene.lift, m2_staticBody);
    CHECK(RestoresItself(scene.world),
          "a snapshot after a sliding box and a moving platform turn static restores");
    FreeScene(&scene);
}

// --- Water volume boxes ------------------------------------------------------

// Two pools and a slot never used, whose box keeps its zeros: a pool a box
// floats in, and one with the widest box a def takes.
static Scene MakePoolScene(void)
{
    Scene scene;
    memset(&scene, 0, sizeof(scene));
    m2WorldDef def = m2DefaultWorldDef();
    def.waterVolumeCapacity = 3;
    scene.world = NewWorld(&def);
    m2WaterVolumeDef pool = m2DefaultWaterVolumeDef();
    pool.bounds = (m2WorldAabb){{-10.0, -10.0}, {10.0, 0.0}};
    pool.density = 2.0f;
    NewWaterVolume(scene.world, &pool);
    pool.bounds = (m2WorldAabb){{-DBL_MAX, -DBL_MAX}, {DBL_MAX, -1.0e300}};
    NewWaterVolume(scene.world, &pool);
    m2BodyDef boxDef = m2DefaultBodyDef();
    boxDef.type = m2_dynamicBody;
    boxDef.position = (m2Pos2){0.0, -0.5};
    scene.boxA = NewBody(scene.world, &boxDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon square = m2MakeBox(0.5f, 0.5f);
    NewPolygonShape(scene.world, scene.boxA, &shapeDef, &square);
    for (int32_t i = 0; i < 10; ++i)
    {
        Step(scene.world, 1.0f / 60.0f, 4);
    }
    TakeValid(&scene, "the pool scene snapshots");
    return scene;
}

static void PutPoolBox(const Scene* scene, uint8_t* block, m2Pos2 lower, m2Pos2 upper)
{
    memcpy(At(scene, block, &scene->world->volumes.wvLower), &lower, sizeof(lower));
    memcpy(At(scene, block, &scene->world->volumes.wvUpper), &upper, sizeof(upper));
}

static void PoolInverted(const Scene* scene, uint8_t* block)
{
    PutPoolBox(scene, block, (m2Pos2){10.0, 0.0}, (m2Pos2){-10.0, -10.0});
}

static void PoolWithoutWidth(const Scene* scene, uint8_t* block)
{
    PutPoolBox(scene, block, (m2Pos2){3.0, -10.0}, (m2Pos2){3.0, 0.0});
}

static void PoolWithoutHeight(const Scene* scene, uint8_t* block)
{
    PutPoolBox(scene, block, (m2Pos2){-10.0, -2.0}, (m2Pos2){10.0, -2.0});
}

// The thinnest box a def takes: one double wide and one double high.
static void PoolThinnest(const Scene* scene, uint8_t* block)
{
    PutPoolBox(scene, block, (m2Pos2){nextafter(3.0, 0.0), nextafter(-2.0, -3.0)},
               (m2Pos2){3.0, -2.0});
}

// A water volume's box has area, as its def must, and no call changes it:
// a box without area holds no body's origin, so the volume would never
// act. Slots no volume holds are not read.
static void TestWaterBoxes(void)
{
    Scene scene = MakePoolScene();
    CHECK(RestoreImage(&scene, scene.valid) == m2_success,
          "the pools restore, the widest box among them and an unused slot beside");
    ExpectRefused(&scene, PoolInverted, "a pool whose corners are swapped is refused");
    ExpectRefused(&scene, PoolWithoutWidth, "a pool without width is refused");
    ExpectRefused(&scene, PoolWithoutHeight, "a pool without height is refused");
    uint8_t* bytes = (uint8_t*)malloc((size_t)scene.size);
    CHECK(bytes != NULL, "a copy of the pool snapshot");
    if (bytes != NULL)
    {
        memcpy(bytes, scene.valid, (size_t)scene.size);
        PoolThinnest(&scene, bytes);
        CHECK(RestoreImage(&scene, bytes) == m2_success, "the thinnest pool a def takes restores");
        free(bytes);
    }
    FreeScene(&scene);

    // The create draws the same line.
    m2WorldDef worldDef = m2DefaultWorldDef();
    worldDef.waterVolumeCapacity = 1;
    m2World* fresh = NewWorld(&worldDef);
    m2WaterVolumeDef pool = m2DefaultWaterVolumeDef();
    m2WaterVolumeId id;
    pool.bounds = (m2WorldAabb){{3.0, -10.0}, {3.0, 0.0}};
    bool flatRefused = m2CreateWaterVolume(fresh, &pool, &id) == m2_errorInvalid;
    pool.bounds = (m2WorldAabb){{nextafter(3.0, 0.0), nextafter(-2.0, -3.0)}, {3.0, -2.0}};
    bool thinMade = m2CreateWaterVolume(fresh, &pool, &id) == m2_success;
    CHECK(flatRefused && thinMade,
          "the create refuses the pool without width and takes the thinnest, as a restore does");
    m2DestroyWorld(fresh);
}

static void TestCheckStandsAlone(void)
{
    Scene scene = MakeScene();
    uint8_t* packed = NULL;
    int64_t size = PackImage(scene.world, scene.valid, &packed);
    m2StateBlock block;
    CHECK(size > 0 && OpenPacked(&scene, packed, size, &block) &&
              m2SnapshotCheck(scene.world, &block),
          "the structural check accepts the valid snapshot");
    free(packed);
    size = EditPacked(&scene, BodyTailNegative, &packed);
    ExpectCheckRefuses(&scene, packed, size, "a negative tail is refused by the check alone");
    size = EditPacked(&scene, BodyHighWaterPastCapacity, &packed);
    ExpectCheckRefuses(&scene, packed, size,
                       "a high-water mark past the pool is refused before the check");
    const Edit types[] = {BodyTypeUnknown, UntreedShapeOfUnknownType};
    const char* const refusals[] = {
        "an unknown body type is refused by the check alone",
        "an untreed shape of an unknown type is refused by the bound on its tree"};
    uint8_t* image = (uint8_t*)malloc((size_t)scene.size);
    CHECK(image != NULL, "a copy of the image");
    for (int32_t k = 0; k < 2 && image != NULL; ++k)
    {
        memcpy(image, scene.valid, (size_t)scene.size);
        types[k](&scene, image);
        size = PackImage(scene.world, image, &packed);
        ExpectCheckRefuses(&scene, packed, size, refusals[k]);
    }
    free(image);
    FreeScene(&scene);
}

// A freed particle slot comes alive: a live slot its ring hands out too.
static void FreedParticleAlive(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    int32_t highWater = GetI32(At(scene, block, &w->particles.maxParticleIndex), 0);
    At(scene, block, &w->particles.particleAlive)[highWater - 1] = 1;
}

// The first box's shape names the ground's chain, which sits on another
// body.
static void ShapeClaimsAnotherBodysChain(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    int32_t s = GetI32(At(scene, block, &w->bodies.bodyShapeHead), (int32_t)scene->boxA.index1 - 1);
    PutI32(At(scene, block, &w->shapes.shapeChain), s, 0);
}

// The dynamic tree's root names its own first child as its parent.
static void TreeRootHasAParent(const Scene* scene, uint8_t* block)
{
    int32_t root = 0;
    uint8_t* nodes = DynamicTreeNodes(scene, block, &root);
    m2TreeNode top = GetNode(nodes, root);
    top.parent = top.child1;
    PutNode(nodes, root, top);
}

// The dynamic tree's first free node links back to itself: a free list
// that never ends. The tree says it has used every node, so that the free
// ones are in the snapshot.
static void FreeListLoops(const Scene* scene, uint8_t* block)
{
    const m2World* w = scene->world;
    m2DynamicTree tree;
    uint8_t* header = At(scene, block, &w->broadphase.trees) + sizeof(tree) * m2_dynamicBody;
    memcpy(&tree, header, sizeof(tree));
    tree.nodesUsed = w->broadphase.treeNodeCapacity;
    memcpy(header, &tree, sizeof(tree));
    uint8_t* nodes = At(scene, block, &w->broadphase.treeNodes[m2_dynamicBody]);
    m2TreeNode first = GetNode(nodes, tree.freeList);
    first.parent = tree.freeList;
    PutNode(nodes, tree.freeList, first);
}

static void TestHostileStructures(void)
{
    Scene scene = MakeScene();
    int32_t root = 0;
    m2DynamicTree tree;
    memcpy(&tree, &scene.world->broadphase.trees[m2_dynamicBody], sizeof(tree));
    root = tree.root;
    CHECK(root != M2_NULL_NODE &&
              scene.world->broadphase.treeNodes[m2_dynamicBody][root].height > 0,
          "the dynamic tree has an interior root");
    CHECK(RestoreImage(&scene, scene.valid) == m2_success, "the valid snapshot restores");

    ExpectRefused(&scene, QueueRepeatsASlot, "a body queue that repeats a slot is refused");
    ExpectRefused(&scene, QueueHoldsALiveSlot, "a body queue that holds a live body is refused");
    ExpectRefused(&scene, ParticleQueueRepeatsASlot,
                  "a particle queue that repeats a slot is refused");
    ExpectRefused(&scene, ShapeListLoops, "a shape list that loops is refused");
    ExpectRefused(&scene, ShapeNamesAnotherBody, "a shape on another body's list is refused");
    ExpectRefused(&scene, ChainOnADeadBody, "a chain on a dead body is refused");
    ExpectRefused(&scene, JointToADeadBody, "a joint to a dead body is refused");
    ExpectRefused(&scene, JointAnchorTooFar, "a joint anchor beyond M2_LOCAL_LIMIT is refused");
    ExpectRefused(&scene, BodyCenterTooFar, "a center of mass beyond M2_LOCAL_LIMIT is refused");
    ExpectRefused(&scene, DerivedMassLies, "mass data its shapes do not give is refused");
    ExpectRefused(&scene, DerivedCenterMoves, "a center its shapes do not give is refused");
    ExpectRefused(&scene, StaticOverride, "an override on a static body is refused");
    ExpectRefused(&scene, OverrideNegativeMass, "an override no setter would take is refused");
    ExpectRefused(&scene, TreeChildDisownsParent,
                  "a tree child that disowns its parent is refused");
    ExpectRefused(&scene, TreeLoopsToRoot, "a tree that loops is refused");
    ExpectRefused(&scene, TreeHeightLies, "a tree height that lies is refused");
    ExpectRefused(&scene, TreeBoxShrinks, "a tree box that misses a child is refused");
    ExpectRefused(&scene, TreeLosesFreeNodes, "a tree that loses its free nodes is refused");
    ExpectRefused(&scene, ProxiesSwap, "swapped proxies are refused");
    ExpectRefused(&scene, MovedRepeatsAShape, "a moved list that repeats a shape is refused");
    ExpectRefused(&scene, MovedFlagMissing, "a moved shape without its flag is refused");
    ExpectRefused(&scene, PairNamesADeadShape, "a pair with a dead shape is refused");
    ExpectRefused(&scene, QueuedEndFromAnotherStep,
                  "a queued end from a step that has not run is refused");
    ExpectRefused(&scene, QueuedEndPastThePool, "a queued end past the shape pool is refused");
    ExpectRefused(&scene, QueuedSensorEndSlotZero, "a queued sensor end on slot 0 is refused");
    ExpectPackedRefused(&scene, QueuedEndsPastThePairs, "more queued ends than pairs are refused");
    ExpectRefused(&scene, PolygonNormalLies, "a polygon whose normal lies is refused");
    ExpectPackedRefused(&scene, FreedParticleAlive,
                        "a live particle at the pool's high-water mark is refused");
    ExpectRefused(&scene, ShapeClaimsAnotherBodysChain,
                  "a shape that names another body's chain is refused");
    ExpectRefused(&scene, TreeRootHasAParent, "a tree root that names a parent is refused");
    ExpectRefused(&scene, FreeListLoops, "a free list that loops is refused");
    ExpectRefused(&scene, GroundGeometryBroken, "a broken ground geometry is refused");
    ExpectRefused(&scene, VertexPastTheCount, "a vertex past a polygon's count is refused");
    ExpectRefused(&scene, NormalPastTheCount, "a normal past it is refused, be it minus zero");
    ExpectRefused(&scene, TreeNodePadSet, "a tree node's padding is refused unless zero");
    ExpectRefused(&scene, ShapeTypeMinusOne, "a shape type of -1 is refused");
    ExpectRefused(&scene, ShapeTypeInt32Min, "a shape type of INT32_MIN is refused");
    ExpectRefused(&scene, ParticleFlagUndefined, "a particle flag no m2_*Particle has is refused");
    ExpectRefused(&scene, ParticleFlagsAllSet, "particle flags of all ones are refused");
    ExpectRefused(&scene, JointFlagUndefined, "a joint flag the library never sets is refused");
    ExpectRefused(&scene, MotionLockUndefined, "a motion lock bit no lock has is refused");

    CHECK(RestoreImage(&scene, scene.valid) == m2_success && m2World_Validate(scene.world),
          "the valid snapshot still restores");
    FreeScene(&scene);
}

// --- Spent slots ----------------------------------------------------------------

// One pool under test: its own world, its creates and destroys through the
// public calls, and its generations and counts inside the world.
typedef struct SpentPool
{
    m2World* world;
    uint32_t* generations;
    const int32_t* retired;
    int32_t capacity;
    m2Result (*create)(m2World* world, uint32_t* index1, uint32_t* generation);
    m2Result (*destroy)(m2World* world, uint32_t index1, uint32_t generation);
    bool (*valid)(const m2World* world, uint32_t index1, uint32_t generation);
} SpentPool;

static m2BodyId s_owner; // the body a shape, chain or joint pool hangs on
static m2BodyId s_other; // a joint's second body

static m2Result CreateBodyIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2BodyDef def = m2DefaultBodyDef();
    m2BodyId id = m2_nullBodyId;
    m2Result result = m2CreateBody(world, &def, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyBodyIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyBody(world, (m2BodyId){index1, generation});
}

static bool BodyValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2Body_IsValid(world, (m2BodyId){index1, generation});
}

static m2Result CreateShapeIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2ShapeDef def = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    m2ShapeId id = m2_nullShapeId;
    m2Result result = m2CreatePolygonShape(world, s_owner, &def, &box, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyShapeIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyShape(world, (m2ShapeId){index1, generation});
}

static bool ShapeValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2Shape_IsValid(world, (m2ShapeId){index1, generation});
}

static m2Result CreateChainIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2Vec2 points[4] = {{-3.0f, 0.0f}, {-1.0f, 0.0f}, {1.0f, 0.0f}, {3.0f, 0.0f}};
    m2ChainDef def = m2DefaultChainDef();
    def.points = points;
    def.count = 4;
    m2ChainId id = m2_nullChainId;
    m2Result result = m2CreateChain(world, s_owner, &def, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyChainIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyChain(world, (m2ChainId){index1, generation});
}

static bool ChainValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2Chain_IsValid(world, (m2ChainId){index1, generation});
}

static m2Result CreateJointIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2RevoluteJointDef def = m2DefaultRevoluteJointDef();
    def.bodyIdA = s_owner;
    def.bodyIdB = s_other;
    m2JointId id = m2_nullJointId;
    m2Result result = m2CreateRevoluteJoint(world, &def, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyJointIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyJoint(world, (m2JointId){index1, generation});
}

static bool JointValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2Joint_IsValid(world, (m2JointId){index1, generation});
}

static m2Result CreateParticleIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2ParticleId id = {0, 0};
    m2ParticleDef def = m2DefaultParticleDef();
    m2Result result = m2CreateParticle(world, &def, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyParticleIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyParticle(world, (m2ParticleId){index1, generation});
}

static bool ParticleValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2Particle_IsValid(world, (m2ParticleId){index1, generation});
}

static m2Result CreateVolumeIn(m2World* world, uint32_t* index1, uint32_t* generation)
{
    m2WaterVolumeDef def = m2DefaultWaterVolumeDef();
    def.bounds = (m2WorldAabb){{-1.0, -1.0}, {1.0, 1.0}};
    m2WaterVolumeId id = {0, 0};
    m2Result result = m2CreateWaterVolume(world, &def, &id);
    *index1 = id.index1;
    *generation = id.generation;
    return result;
}

static m2Result DestroyVolumeIn(m2World* world, uint32_t index1, uint32_t generation)
{
    return m2DestroyWaterVolume(world, (m2WaterVolumeId){index1, generation});
}

static bool VolumeValid(const m2World* world, uint32_t index1, uint32_t generation)
{
    return m2WaterVolume_IsValid(world, (m2WaterVolumeId){index1, generation});
}

enum
{
    SPENT_CAPACITY = 2
};

// Every slot starts one generation short of the last. The first round of
// creates takes the last generation and frees the slot under it; the
// second retires each slot, so no id is ever named twice, and then the
// pool is full for good.
static void SpendPool(const SpentPool* pool)
{
    for (int32_t i = 0; i < pool->capacity; ++i)
    {
        pool->generations[i] = M2_LAST_GENERATION - 1u;
    }
    uint32_t index1[2 * SPENT_CAPACITY];
    uint32_t generation[2 * SPENT_CAPACITY];
    int32_t made = 0;
    for (int32_t k = 0; k < 2 * pool->capacity; ++k)
    {
        if (pool->create(pool->world, &index1[k], &generation[k]) != m2_success ||
            pool->destroy(pool->world, index1[k], generation[k]) != m2_success)
        {
            break;
        }
        made += 1;
    }
    int32_t lastRound = 0;
    int32_t revived = 0;
    for (int32_t k = 0; k < made; ++k)
    {
        lastRound += generation[k] == M2_LAST_GENERATION && k >= pool->capacity ? 1 : 0;
        revived += pool->valid(pool->world, index1[k], generation[k]) ? 1 : 0;
    }
    uint32_t spareIndex = 0;
    uint32_t spareGeneration = 0;
    CHECK(made == 2 * pool->capacity && lastRound == pool->capacity && revived == 0,
          "each slot names its last generation once, and no destroyed id names anything");
    CHECK(*pool->retired == pool->capacity &&
              pool->create(pool->world, &spareIndex, &spareGeneration) == m2_errorCapacity,
          "then every slot has retired and the pool is full");
}

// The world's snapshot of its spent pool restores; one that says fewer
// slots retired, or that puts a retired slot back in the ring, does not.
static void RestoreSpentPool(const SpentPool* pool, const void* freeQueue, const void* freeHead,
                             const void* freeCount)
{
    int64_t imageSize = ImageSize(pool->world);
    uint8_t* image = (uint8_t*)malloc((size_t)imageSize);
    uint8_t* packed = NULL;
    CHECK(image != NULL, "a state image");
    if (image == NULL)
    {
        return;
    }
    uint64_t hash = m2World_Hash(pool->world);
    CopyImage(pool->world, image, false);
    int64_t size = PackImage(pool->world, image, &packed);
    CHECK(size > 0 && m2World_Restore(pool->world, packed, size) == m2_success &&
              m2World_Hash(pool->world) == hash,
          "a spent pool round-trips");
    free(packed);

    PutI32(ImageField(pool->world, image, pool->retired), 0, pool->capacity - 1);
    size = PackImage(pool->world, image, &packed);
    CHECK(size > 0 && m2World_Restore(pool->world, packed, size) == m2_errorFormat,
          "a snapshot that hides a retired slot is refused");
    free(packed);

    int32_t head = GetI32(ImageField(pool->world, image, freeHead), 0);
    PutI32(ImageField(pool->world, image, freeQueue), head, 0);
    PutI32(ImageField(pool->world, image, freeCount), 0, 1);
    size = PackImage(pool->world, image, &packed);
    CHECK(size > 0 && m2World_Restore(pool->world, packed, size) == m2_errorFormat,
          "a snapshot whose ring hands out a retired slot is refused");
    CHECK(m2World_Hash(pool->world) == hash, "and neither changes the world");
    free(packed);
    free(image);
}

static m2World* SpentWorld(int32_t bodies, int32_t shapes, int32_t joints, int32_t particles,
                           int32_t volumes)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = bodies;
    def.shapeCapacity = shapes;
    def.jointCapacity = joints;
    def.particleCapacity = particles;
    def.waterVolumeCapacity = volumes;
    return NewWorld(&def);
}

// Every pool retires a slot at its last generation instead of wrapping, so a
// stale id never names a later object.
static void TestSpentSlotsRetire(void)
{
    const int32_t n = SPENT_CAPACITY;
    m2World* w = SpentWorld(n, 1, 1, 0, 0);
    SpentPool bodies = {w,        w->bodies.generations, &w->bodies.retiredCount,
                        n,        CreateBodyIn,          DestroyBodyIn,
                        BodyValid};
    SpendPool(&bodies);
    RestoreSpentPool(&bodies, &w->bodies.freeQueue, &w->bodies.freeHead, &w->bodies.freeCount);
    m2DestroyWorld(w);

    m2BodyDef owner = m2DefaultBodyDef();
    w = SpentWorld(1, n, 1, 0, 0);
    s_owner = NewBody(w, &owner);
    SpentPool shapes = {w,
                        w->shapes.shapeGenerations,
                        &w->shapes.shapeRetiredCount,
                        n,
                        CreateShapeIn,
                        DestroyShapeIn,
                        ShapeValid};
    SpendPool(&shapes);
    RestoreSpentPool(&shapes, &w->shapes.shapeFreeQueue, &w->shapes.shapeFreeHead,
                     &w->shapes.shapeFreeCount);
    m2DestroyWorld(w);

    w = SpentWorld(1, n, 1, 0, 0);
    s_owner = NewBody(w, &owner);
    SpentPool chains = {w,
                        w->chains.chainGenerations,
                        &w->chains.chainRetiredCount,
                        n,
                        CreateChainIn,
                        DestroyChainIn,
                        ChainValid};
    SpendPool(&chains);
    RestoreSpentPool(&chains, &w->chains.chainFreeQueue, &w->chains.chainFreeHead,
                     &w->chains.chainFreeCount);
    m2DestroyWorld(w);

    w = SpentWorld(2, 1, n, 0, 0);
    owner.type = m2_dynamicBody;
    s_owner = NewBody(w, &owner);
    s_other = NewBody(w, &owner);
    SpentPool joints = {w,
                        w->joints.jointGenerations,
                        &w->joints.jointRetiredCount,
                        n,
                        CreateJointIn,
                        DestroyJointIn,
                        JointValid};
    SpendPool(&joints);
    RestoreSpentPool(&joints, &w->joints.jointFreeQueue, &w->joints.jointFreeHead,
                     &w->joints.jointFreeCount);
    m2DestroyWorld(w);

    w = SpentWorld(1, 1, 1, n, 0);
    SpentPool particles = {w,
                           w->particles.particleGenerations,
                           &w->particles.particleRetiredCount,
                           n,
                           CreateParticleIn,
                           DestroyParticleIn,
                           ParticleValid};
    SpendPool(&particles);
    RestoreSpentPool(&particles, &w->particles.particleFreeQueue, &w->particles.particleFreeHead,
                     &w->particles.particleFreeCount);
    m2DestroyWorld(w);

    w = SpentWorld(1, 1, 1, 0, n);
    SpentPool volumes = {w,          w->volumes.wvGenerations, &w->volumes.wvRetiredCount,
                         n,          CreateVolumeIn,           DestroyVolumeIn,
                         VolumeValid};
    SpendPool(&volumes);
    RestoreSpentPool(&volumes, &w->volumes.wvFreeQueue, &w->volumes.wvFreeHead,
                     &w->volumes.wvFreeCount);
    m2DestroyWorld(w);
}

// Replays a copy of a tape with `size` bytes of `value` at `offset`: the
// replay refuses it with m2_errorFormat, changes nothing and counts
// nothing.
static void ExpectPatchRefused(m2World* world, const uint8_t* tape, int64_t bytes, int64_t offset,
                               const void* value, size_t size, const char* what)
{
    uint8_t* edited = (uint8_t*)malloc((size_t)bytes);
    CHECK(edited != NULL, "a copy of the tape");
    if (edited == NULL)
    {
        return;
    }
    memcpy(edited, tape, (size_t)bytes);
    memcpy(edited + offset, value, size);
    uint64_t hash = m2World_Hash(world);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    CHECK(m2World_ReplayJournal(world, edited, bytes) == m2_errorFormat, what);
    CHECK(m2World_Hash(world) == hash && m2World_GetCounters(world).misuseCount == misuse,
          "a refused tape changes nothing and counts nothing");
    free(edited);
}

// Records no recording writes, each refused with the whole tape: a shape
// created or reshaped with a chain link's type, an op code past the
// table, a restore of no bytes, of more bytes than the tape holds or of
// bytes that are no snapshot, a chain of too few points or more than the
// tape holds, and a shatter of no pieces or more than the tape holds.
// Each tape is recorded with one record, which starts after the header
// and snapshot.
static void TestMalformedRecordsAreRefused(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 16;
    m2World* world = NewWorld(&def);
    m2BodyDef groundDef = m2DefaultBodyDef();
    m2BodyId ground = NewBody(world, &groundDef);
    m2BodyDef rockDef = m2DefaultBodyDef();
    rockDef.type = m2_dynamicBody;
    rockDef.position = (m2Pos2){0.0, 3.0};
    m2BodyId rock = NewBody(world, &rockDef);
    m2ShapeDef sd = m2DefaultShapeDef();
    m2Polygon block = m2MakeBox(1.0f, 0.5f);
    NewPolygonShape(world, rock, &sd, &block);
    int64_t record = FirstRecord(world) + 1; // past the op byte
    int64_t capacity = 2 * m2World_GetJournalBaseSize(world) + 4096;
    uint8_t* tape = (uint8_t*)malloc((size_t)capacity);
    CHECK(tape != NULL, "the tape buffer");
    if (tape == NULL)
    {
        m2DestroyWorld(world);
        return;
    }
    const int32_t chainLink = m2_chainSegmentShape;
    const int32_t tooFew = 2;
    const int32_t tooMany = INT32_MAX;
    const int32_t none = 0;

    m2Segment edge = {{-1.0f, 0.0f}, {1.0f, 0.0f}};
    CHECK(StartJournal(world, tape, capacity), "the journal starts");
    m2ShapeId rim = NewSegmentShape(world, ground, &sd, &edge);
    int64_t bytes = StopJournal(world);
    ExpectPatchRefused(
        world, tape, bytes,
        record + (int64_t)(offsetof(m2OpCreateShape, geometry) + offsetof(m2ShapeGeometry, type)),
        &chainLink, sizeof(chainLink), "a shape created as a chain link on a tape is refused");
    uint8_t* longer = (uint8_t*)malloc((size_t)bytes + 1);
    CHECK(longer != NULL, "a tape one byte longer");
    if (longer != NULL)
    {
        memcpy(longer, tape, (size_t)bytes);
        longer[bytes] = 0;
        CHECK(ReplayJournal(world, longer, bytes), "the recorded tape replays");
        ExpectPatchRefused(world, longer, bytes + 1, bytes, &(uint8_t){m2_opCount}, 1,
                           "an op code past the table on a tape is refused");
        free(longer);
    }

    edge.point2 = (m2Vec2){2.0f, 0.0f};
    record = FirstRecord(world) + 1;
    CHECK(StartJournal(world, tape, capacity), "the journal starts again");
    m2Shape_SetSegment(world, rim, &edge);
    bytes = StopJournal(world);
    ExpectPatchRefused(
        world, tape, bytes,
        record + (int64_t)(offsetof(m2OpSetGeometry, geometry) + offsetof(m2ShapeGeometry, type)),
        &chainLink, sizeof(chainLink), "a shape reshaped as a chain link on a tape is refused");

    int64_t snapshotSize = m2World_GetSnapshotSize(world);
    uint8_t* snapshot = (uint8_t*)malloc((size_t)snapshotSize);
    CHECK(snapshot != NULL && Snapshot(world, snapshot, snapshotSize) == snapshotSize,
          "a snapshot to restore while recording");
    record = FirstRecord(world) + 1;
    CHECK(StartJournal(world, tape, capacity), "the journal starts for a restore");
    CHECK(Restore(world, snapshot, snapshotSize), "the restore is recorded");
    bytes = StopJournal(world);
    const int64_t noBytes = 0;
    const int64_t pastTheTape = snapshotSize + 1;
    uint8_t notAMagic = (uint8_t)(tape[record + (int64_t)sizeof(int64_t)] ^ 0xFFu);
    ExpectPatchRefused(world, tape, bytes, record, &noBytes, sizeof(noBytes),
                       "a restore of no bytes on a tape is refused");
    ExpectPatchRefused(world, tape, bytes, record, &pastTheTape, sizeof(pastTheTape),
                       "a restore longer than the tape is refused");
    ExpectPatchRefused(world, tape, bytes, record + (int64_t)sizeof(int64_t), &notAMagic, 1,
                       "a restore of bytes that are no snapshot is refused");
    free(snapshot);

    m2Vec2 ridge[4] = {{-6.0f, 2.0f}, {-5.0f, 0.5f}, {-4.0f, 0.5f}, {-3.0f, 2.0f}};
    m2ChainDef chainDef = m2DefaultChainDef();
    chainDef.points = ridge;
    chainDef.count = 4;
    record = FirstRecord(world) + 1;
    CHECK(StartJournal(world, tape, capacity), "the journal starts for a chain");
    NewChain(world, ground, &chainDef);
    bytes = StopJournal(world);
    int64_t countAt = record + (int64_t)offsetof(m2OpChainHeader, count);
    ExpectPatchRefused(world, tape, bytes, countAt, &tooFew, sizeof(tooFew),
                       "a chain of two points on a tape is refused");
    ExpectPatchRefused(world, tape, bytes, countAt, &tooMany, sizeof(tooMany),
                       "a chain of more points than the tape holds is refused");

    m2Polygon pieces[2] = {m2MakeBox(0.5f, 0.5f), m2MakeBox(0.5f, 0.5f)};
    m2BodyId made[2];
    int32_t madeCount = 0;
    record = FirstRecord(world) + 1;
    CHECK(StartJournal(world, tape, capacity), "the journal starts for a shatter");
    CHECK(m2Body_Shatter(world, rock, pieces, 2, made, 2, &madeCount) == m2_success &&
              madeCount == 2,
          "the rock shatters");
    bytes = StopJournal(world);
    int64_t piecesAt = record + (int64_t)offsetof(m2OpShatterHeader, pieceCount);
    ExpectPatchRefused(world, tape, bytes, piecesAt, &none, sizeof(none),
                       "a shatter of no pieces on a tape is refused");
    ExpectPatchRefused(world, tape, bytes, piecesAt, &tooMany, sizeof(tooMany),
                       "a shatter of more pieces than the tape holds is refused");

    free(tape);
    m2DestroyWorld(world);
}

static void TestJournalRecordRoom(void)
{
    // A record's room on a tape is its op byte and payload against what
    // is left, at every capacity an int64_t names and for every payload a
    // record can carry.
    CHECK(m2JournalRecordFits(0, 10, 9) && !m2JournalRecordFits(0, 10, 10),
          "a record takes its op byte and its payload");
    CHECK(m2JournalRecordFits(INT64_MAX - 10, INT64_MAX, 9) &&
              !m2JournalRecordFits(INT64_MAX - 10, INT64_MAX, 10),
          "the same at the largest capacity");
    CHECK(!m2JournalRecordFits(INT64_MAX, INT64_MAX, 0), "a full tape takes no record");
    CHECK(!m2JournalRecordFits(24, INT64_MAX, INT64_MAX),
          "a payload as large as a tape does not fit behind its header");
    int64_t snapshot = (int64_t)INT32_MAX + 1;
    CHECK(m2JournalRecordFits(24 + snapshot, 24 + 2 * snapshot + 9, snapshot + 8) &&
              !m2JournalRecordFits(24 + snapshot, 24 + 2 * snapshot + 8, snapshot + 8),
          "the restore of a snapshot past INT32_MAX bytes fits a tape with room for it");
    CHECK(!m2JournalRecordFits(0, 10, -1), "a negative payload takes no room");

    // A replayed record's tail is measured the same way: a count whose
    // bytes pass what an int32_t holds is measured whole, never wrapped.
    m2ReplayCursor cursor = {NULL, NULL, 4 * snapshot, 0, m2_errorFormat};
    int64_t tail = 0;
    CHECK(m2ReplayTailFits(&cursor, 0x20000001, 8, &tail) && tail == (int64_t)0x20000001 * 8,
          "a tail past INT32_MAX bytes is measured whole");
    cursor.size = 64;
    CHECK(!m2ReplayTailFits(&cursor, 0x20000001, 8, &tail), "and does not fit a short tape");
    CHECK(m2ReplayTailFits(&cursor, 8, 8, &tail) && !m2ReplayTailFits(&cursor, 9, 8, &tail),
          "a tail fits up to the tape's end");
    CHECK(!m2ReplayTailFits(&cursor, -1, 8, &tail), "a negative count never fits");
}

// A world with the given particle radius holding one spring and elastic
// fill, and its state image.
typedef struct LinkScene
{
    m2World* world;
    uint8_t* image;
} LinkScene;

static LinkScene MakeLinkScene(float radius)
{
    LinkScene scene;
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 32;
    def.particleRadius = radius;
    scene.world = NewWorld(&def);
    m2Polygon drop = m2MakeBox(2.0f * radius, 2.0f * radius);
    CHECK(FillParticles(scene.world, &drop, (m2Pos2){0.0, 1.0}, (m2Vec2){0.0f, 0.0f},
                        m2_springParticle | m2_elasticParticle) > 1,
          "the drop fills");
    CHECK(scene.world->particles.particleSpringCount > 0 &&
              scene.world->particles.particleTriadCount > 0,
          "with springs and triads");
    scene.image = (uint8_t*)malloc((size_t)ImageSize(scene.world));
    CHECK(scene.image != NULL, "a state image");
    CopyImage(scene.world, scene.image, false);
    return scene;
}

// Where the scene's image holds a field.
static uint8_t* LinkField(const LinkScene* scene, const void* field)
{
    return ImageField(scene->world, scene->image, field);
}

// A restored particle 1e98 m from its spring and triad partners: the
// links take their ends as M2_REACH_LIMIT apart along each axis, so the
// world steps on finite.
static void TestDistantLinkEndStaysFinite(void)
{
    LinkScene scene = MakeLinkScene(0.05f);
    m2World* world = scene.world;
    int32_t distant = world->particles.particleTriadA[0];
    uint8_t* positions = LinkField(&scene, &world->particles.particlePositions);
    m2Pos2 at;
    memcpy(&at, positions + (size_t)distant * sizeof(m2Pos2), sizeof(at));
    at.x = -1.0e98;
    memcpy(positions + (size_t)distant * sizeof(m2Pos2), &at, sizeof(at));
    CHECK(RestoreInto(world, world, scene.image) == m2_success,
          "a particle at any finite position restores");
    for (int32_t i = 0; i < 4; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Validate(world), "its springs and triads step it on finite");
    free(scene.image);
    m2DestroyWorld(world);
}

// A spring's rest length and a triad's spawn corners are what a fill
// makes; a snapshot that holds others is refused.
static void TestLinkShapesInRange(void)
{
    LinkScene scene = MakeLinkScene(0.05f);
    m2World* world = scene.world;
    uint64_t hash = m2World_Hash(world);
    uint8_t* rests = LinkField(&scene, &world->particles.particleSpringRest);
    float rest;
    memcpy(&rest, rests, sizeof(rest));
    float huge = 1.0e30f;
    memcpy(rests, &huge, sizeof(huge));
    CHECK(RestoreInto(world, world, scene.image) == m2_errorFormat,
          "a spring longer than a particle diameter is refused");
    float zero = 0.0f;
    memcpy(rests, &zero, sizeof(zero));
    CHECK(RestoreInto(world, world, scene.image) == m2_errorFormat, "and so is one of no length");
    memcpy(rests, &rest, sizeof(rest));
    uint8_t* corners = LinkField(&scene, &world->particles.particleTriadPB);
    float corner;
    memcpy(&corner, corners + sizeof(float), sizeof(corner));
    memcpy(corners + sizeof(float), &huge, sizeof(huge));
    CHECK(RestoreInto(world, world, scene.image) == m2_errorFormat,
          "a triad corner past one stride is refused");
    memcpy(corners + sizeof(float), &corner, sizeof(corner));
    CHECK(m2World_Hash(world) == hash && m2World_GetCounters(world).misuseCount == 0,
          "and the refusals change nothing, counting no misuse");
    CHECK(RestoreInto(world, world, scene.image) == m2_success, "the snapshot as written restores");
    free(scene.image);
    m2DestroyWorld(world);
}

// The particle radius is part of a world's shape: a fill in a world of
// radius 0.1 makes springs longer than a world of radius 0.05 can, and
// its snapshots, an empty world's too, restore only into a world of
// radius 0.1.
static void TestRestoreKeepsTheParticleRadius(void)
{
    LinkScene scene = MakeLinkScene(0.1f);
    m2WorldDef def = m2DefaultWorldDef();
    def.particleCapacity = 32;
    def.particleRadius = 0.05f;
    m2World* narrower = NewWorld(&def);
    uint64_t hash = m2World_Hash(narrower);
    CHECK(RestoreInto(narrower, scene.world, scene.image) == m2_errorFormat,
          "a snapshot from a world of another particle radius is refused");
    def.particleRadius = 0.1f;
    m2World* same = NewWorld(&def);
    int64_t emptySize = m2World_GetSnapshotSize(same);
    uint8_t* empty = (uint8_t*)malloc((size_t)emptySize);
    CHECK(empty != NULL && Snapshot(same, empty, emptySize) == emptySize,
          "an empty world snapshots");
    CHECK(m2World_Restore(narrower, empty, emptySize) == m2_errorFormat,
          "and is refused there too, holding no particle");
    free(empty);
    CHECK(m2World_Hash(narrower) == hash && m2World_GetCounters(narrower).misuseCount == 0,
          "changing nothing and counting no misuse");
    CHECK(RestoreInto(same, scene.world, scene.image) == m2_success &&
              m2World_Hash(same) == m2World_Hash(scene.world),
          "and restores into a world of its own radius");
    m2DestroyWorld(same);
    m2DestroyWorld(narrower);
    free(scene.image);
    m2DestroyWorld(scene.world);
}

// A snapshot that fails writes none of its bytes, so it zeroes the caller's
// buffer over its whole capacity: an earlier snapshot left in it is never
// taken for the new one.
static void TestFailedSnapshotClearsItsBuffer(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    m2World* world = NewWorld(&def);
    int64_t size = SnapshotBytes(world);
    uint8_t* buffer = (uint8_t*)malloc((size_t)size);
    CHECK(buffer != NULL, "the buffer is allocated");
    bool zeroed = true;
    int64_t bytes = 0;

    memset(buffer, 0x5A, (size_t)size);
    CHECK(m2World_Snapshot(world, buffer, size - 1, &bytes) == m2_errorCapacity && bytes == size,
          "a buffer one byte short is refused with the size it needs");
    for (int64_t i = 0; i < size - 1; ++i)
    {
        zeroed = zeroed && buffer[i] == 0;
    }
    CHECK(zeroed && buffer[size - 1] == 0x5A, "and zeroed over its capacity alone");

    memset(buffer, 0x5A, (size_t)size);
    CHECK(m2World_Snapshot(NULL, buffer, size, &bytes) == m2_errorInvalid && bytes == 0,
          "a null world is refused");
    CHECK(m2World_Snapshot(world, buffer, size, NULL) == m2_errorInvalid,
          "and so is a null bytesOut");
    for (int64_t i = 0; i < size; ++i)
    {
        zeroed = zeroed && buffer[i] == 0;
    }
    CHECK(zeroed, "each zeroing the buffer");

    memset(buffer, 0x5A, (size_t)size);
    uint64_t misuse = m2World_GetCounters(world).misuseCount;
    bytes = 0;
    CHECK(m2World_Snapshot(world, NULL, 0, &bytes) == m2_errorCapacity && bytes == size &&
              m2World_GetCounters(world).misuseCount == misuse,
          "no buffer of no capacity measures, and counts no misuse");
    CHECK(m2World_Snapshot(world, NULL, size, &bytes) == m2_errorInvalid && bytes == 0 &&
              m2World_GetCounters(world).misuseCount == misuse + 1,
          "a null buffer with a capacity is refused as invalid");
    misuse = m2World_GetCounters(world).misuseCount;
    CHECK(m2World_Snapshot(world, buffer, -1, &bytes) == m2_errorInvalid && bytes == 0,
          "a negative capacity is refused as invalid");
    CHECK(m2World_GetCounters(world).misuseCount == misuse + 1 && buffer[0] == 0x5A,
          "counting one misuse and leaving a buffer of unknown length");

    // A snapshot that succeeds zeroes the rest of the capacity, no more, so
    // a buffer sent whole carries nothing the memory held before.
    const int64_t behind = 100;
    uint8_t* roomy = (uint8_t*)malloc((size_t)(size + behind + 1));
    CHECK(roomy != NULL, "a buffer with room behind the snapshot");
    if (roomy != NULL)
    {
        memset(roomy, 0x5A, (size_t)(size + behind + 1));
        CHECK(m2World_Snapshot(world, roomy, size + behind, &bytes) == m2_success && bytes == size,
              "a roomier buffer takes the same snapshot");
        bool cleared = true;
        for (int64_t i = size; i < size + behind; ++i)
        {
            cleared = cleared && roomy[i] == 0;
        }
        CHECK(cleared && roomy[size + behind] == 0x5A, "and is zeroed up to its capacity alone");
        CHECK(m2World_Snapshot(world, roomy, size, &bytes) == m2_success && bytes == size,
              "a buffer the snapshot just fits in takes it");
    }
    free(roomy);

    // Never past the size a host asks for, whatever the capacity says.
    int64_t most = m2World_GetSnapshotSize(world);
    uint8_t* beyond = (uint8_t*)malloc((size_t)most + 64);
    CHECK(beyond != NULL && size < most, "a buffer longer than any snapshot");
    if (beyond != NULL)
    {
        memset(beyond, 0x5A, (size_t)most + 64);
        uint64_t before = m2World_GetCounters(world).misuseCount;
        CHECK(m2World_Snapshot(world, beyond, most + 64, &bytes) == m2_success && bytes == size,
              "a capacity past the most a snapshot takes");
        bool kept = beyond[most - 1] == 0;
        for (int64_t i = most; i < most + 64; ++i)
        {
            kept = kept && beyond[i] == 0x5A;
        }
        CHECK(kept, "leaves the memory past that as it was");
        CHECK(m2World_Snapshot(world, beyond, size - 1, &bytes) == m2_errorCapacity &&
                  m2World_GetCounters(world).misuseCount == before,
              "and a buffer too short counts no misuse");
    }
    free(beyond);
    free(buffer);
    m2DestroyWorld(world);
}

// --- Size by content --------------------------------------------------------

// Every count in the header is held to its pool and to the cursors behind
// it before an array is read by it, and so is the size: a snapshot with
// any of them changed is refused, whatever room the buffer has.
static void TestHeaderCounts(void)
{
    Scene scene = MakeScene();
    m2World* w = scene.world;
    int64_t most = m2World_GetSnapshotSize(w);
    int64_t size = SnapshotBytes(w);
    uint8_t* bytes = (uint8_t*)malloc((size_t)most);
    CHECK(bytes != NULL && size < most && Snapshot(w, bytes, most) == most, "the scene snapshots");
    const int32_t wrong[] = {-1, INT32_MIN, INT32_MAX, 1 << 20};
    for (int32_t e = 0; e < (int32_t)M2_STATE_EXTENTS; ++e)
    {
        uint8_t* counts = bytes + COUNTS_AT;
        int32_t held = GetI32(counts, e);
        for (int32_t k = 0; k < 6; ++k)
        {
            PutI32(counts, e, k < 4 ? wrong[k] : k == 4 ? held + 1 : held - 1);
            ExpectBytesRefused(&scene, bytes, most, "a count the cursors do not give is refused");
        }
        PutI32(counts, e, held);
    }
    // One freed body more and one freed shape fewer take the same bytes.
    uint8_t* counts = bytes + COUNTS_AT;
    int32_t freedBodies = GetI32(counts, m2_extent_bodyRing);
    int32_t freedShapes = GetI32(counts, m2_extent_shapeRing);
    CHECK(freedBodies == 2 && freedShapes == 2, "the scene freed two of each");
    PutI32(counts, m2_extent_bodyRing, freedBodies + 1);
    PutI32(counts, m2_extent_shapeRing, freedShapes - 1);
    ExpectBytesRefused(&scene, bytes, most, "counts that only make up for each other are refused");
    PutI32(counts, m2_extent_bodyRing, freedBodies);
    PutI32(counts, m2_extent_shapeRing, freedShapes);
    for (int32_t k = 0; k < 2; ++k)
    {
        // The size's two words, and the padding behind the counts.
        PutI32(bytes + SIZE_AT, k, GetI32(bytes + SIZE_AT, k) + 1);
        ExpectBytesRefused(&scene, bytes, most, "a size its counts do not give is refused");
        PutI32(bytes + SIZE_AT, k, GetI32(bytes + SIZE_AT, k) - 1);
    }
    PutI32(bytes + HEADER_BYTES - 4, 0, 1);
    ExpectBytesRefused(&scene, bytes, most, "a header padded with more than 0 is refused");
    PutI32(bytes + HEADER_BYTES - 4, 0, 0);

    // Each length short of the whole, in a buffer that ends there, so a
    // read past it is a sanitizer's finding.
    for (int64_t cut = 0; cut < size; cut += cut < 512 ? 1 : 97)
    {
        uint8_t* part = (uint8_t*)malloc((size_t)cut + 1);
        CHECK(part != NULL, "a cut copy");
        if (part != NULL)
        {
            memcpy(part + 1, bytes, (size_t)cut);
            ExpectBytesRefused(&scene, part + 1, cut, "a snapshot cut short is refused");
        }
        free(part);
    }
    uint64_t hash = m2World_Hash(w);
    Step(w, 1.0f / 60.0f, 4);
    CHECK(Restore(w, bytes, size) && m2World_Hash(w) == hash, "its own bytes restore");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    uint64_t later = m2World_Hash(w);
    memset(bytes + size, 0xA5, (size_t)(most - size));
    CHECK(Restore(w, bytes, most) && m2World_Hash(w) == hash,
          "and so does the whole buffer, whatever lies behind them");
    for (int32_t i = 0; i < 30; ++i)
    {
        Step(w, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Hash(w) == later, "and the world steps on to the same bits");
    free(bytes);
    FreeScene(&scene);
}

// A joint of one of the eleven kinds, by its defaults.
static m2JointId JoinByKind(m2World* world, int32_t kind, m2BodyId a, m2BodyId b)
{
#define M2_JOIN(at, Kind)                                                                          \
    if (kind == (at))                                                                              \
    {                                                                                              \
        m2##Kind##JointDef def = m2Default##Kind##JointDef();                                      \
        def.bodyIdA = a;                                                                           \
        def.bodyIdB = b;                                                                           \
        return New##Kind##Joint(world, &def);                                                      \
    }
    M2_JOIN(0, Revolute)
    M2_JOIN(1, Distance)
    M2_JOIN(2, Prismatic)
    M2_JOIN(3, Weld)
    M2_JOIN(4, Wheel)
    M2_JOIN(5, Filter)
    M2_JOIN(6, Gear)
    M2_JOIN(7, Pulley)
    M2_JOIN(8, Ratchet)
    M2_JOIN(9, Motor)
    M2_JOIN(10, Mouse)
#undef M2_JOIN
    return m2_nullJointId;
}

// A shape of one of the four kinds a body takes by itself.
static void AddByKind(m2World* world, m2BodyId body, int32_t kind, bool sensor)
{
    m2ShapeDef def = m2DefaultShapeDef();
    def.isSensor = sensor;
    m2Polygon box = m2MakeBox(0.4f, 0.4f);
    m2Circle ball = {{0.1f, 0.0f}, 0.4f};
    m2Capsule log = {{-0.2f, 0.0f}, {0.2f, 0.0f}, 0.2f};
    m2Segment edge = {{-0.4f, 0.4f}, {0.4f, 0.4f}};
    m2ShapeId id = kind == 0   ? NewPolygonShape(world, body, &def, &box)
                   : kind == 1 ? NewCircleShape(world, body, &def, &ball)
                   : kind == 2 ? NewCapsuleShape(world, body, &def, &log)
                               : NewSegmentShape(world, body, &def, &edge);
    CHECK(id.index1 != 0, "every kind of shape is made");
}

// Some of every kind of object: `count` boxes, joined in pairs, a chain on
// the first, particles joined by springs and triads, and a volume.
static void Populate(m2World* world, int32_t count, m2BodyId* bodies)
{
    for (int32_t i = 0; i < count; ++i)
    {
        m2BodyDef def = m2DefaultBodyDef();
        def.type = i % 3 == 0 ? m2_staticBody : i % 3 == 1 ? m2_dynamicBody : m2_kinematicBody;
        def.position = (m2Pos2){0.7 * (double)i, 1.0};
        def.enable = i % 5 != 3; // some of each type start disabled
        bodies[i] = NewBody(world, &def);
        AddByKind(world, bodies[i], i % 4, i % 7 == 6);
        if (i % 3 == 2)
        {
            m2JointId joint = JoinByKind(world, i / 3 % 11, bodies[i - 1], bodies[i]);
            CHECK(joint.index1 != 0, "every kind of joint is made");
        }
    }
    m2Vec2 ridge[4] = {{-6.0f, 2.0f}, {-5.0f, 0.5f}, {-4.0f, 0.5f}, {-3.0f, 2.0f}};
    m2ChainDef chainDef = m2DefaultChainDef();
    chainDef.points = ridge;
    chainDef.count = 4;
    NewChain(world, bodies[0], &chainDef);
    m2Polygon drop = m2MakeBox(0.3f, 0.3f);
    FillParticles(world, &drop, (m2Pos2){0.0, 6.0}, (m2Vec2){0.0f, 0.0f},
                  m2_springParticle | m2_elasticParticle);
    m2WaterVolumeDef pool = m2DefaultWaterVolumeDef();
    pool.bounds = (m2WorldAabb){{-9.0, -3.0}, {9.0, 0.0}};
    NewWaterVolume(world, &pool);
}

static m2World* RoomyWorld(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    def.jointCapacity = 32;
    def.particleCapacity = 512;
    def.waterVolumeCapacity = 8;
    return NewWorld(&def);
}

// A rollback from a fuller world leaves nothing of it behind: the world
// goes on as one that never held more, by its ids, its hash and the bytes
// of its next snapshot.
static void TestRollbackFromAFullerWorld(void)
{
    enum
    {
        FEW = 6,
        MANY = 60
    };
    m2BodyId bodies[MANY];
    m2World* world = RoomyWorld();
    Populate(world, FEW, bodies);
    CHECK(m2DestroyBody(world, bodies[4]) == m2_success &&
              m2DestroyBody(world, bodies[1]) == m2_success,
          "two bodies leave freed places, the later one first");
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    int64_t most = m2World_GetSnapshotSize(world);
    int64_t small = SnapshotBytes(world);
    uint8_t* saved = (uint8_t*)malloc((size_t)most);
    uint8_t* a = (uint8_t*)malloc((size_t)most);
    uint8_t* b = (uint8_t*)malloc((size_t)most);
    CHECK(saved != NULL && a != NULL && b != NULL, "the buffers");
    CHECK(Snapshot(world, saved, most) == most, "the small state snapshots");

    m2BodyId more[MANY];
    Populate(world, MANY, more);
    for (int32_t i = 0; i < MANY; i += 7)
    {
        CHECK(m2DestroyBody(world, more[i]) == m2_success, "some go again");
    }
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(SnapshotBytes(world) > 2 * small, "more in the world is more in its snapshot");
    CHECK(Restore(world, saved, most), "the world rolls back");
    CHECK(SnapshotBytes(world) == small && Snapshot(world, a, most) == most &&
              memcmp(a, saved, (size_t)most) == 0,
          "to a snapshot of the same bytes");

    m2World* fresh = RoomyWorld();
    CHECK(Restore(fresh, saved, small), "a world that never held more takes the snapshot");
    m2BodyId next[2][MANY];
    Populate(world, MANY, next[0]);
    Populate(fresh, MANY, next[1]);
    CHECK(memcmp(next[0], next[1], sizeof(next[0])) == 0, "both hand out the same ids");
    CHECK(next[0][0].index1 == bodies[5].index1 + 1u,
          "the places never used first, then the freed ones");
    for (int32_t i = 0; i < 20; ++i)
    {
        Step(world, 1.0f / 60.0f, 4);
        Step(fresh, 1.0f / 60.0f, 4);
    }
    CHECK(m2World_Hash(world) == m2World_Hash(fresh), "and step on to the same bits");
    CHECK(Snapshot(world, a, most) == most && Snapshot(fresh, b, most) == most &&
              memcmp(a, b, (size_t)most) == 0,
          "and to the same snapshot");
    CHECK(m2World_Validate(world), "a valid world");
    m2DestroyWorld(fresh);
    free(saved);
    free(a);
    free(b);
    m2DestroyWorld(world);
}

// Fills the rows of every slot not in use with bytes no creation leaves.
static void SpoilDeadRows(m2World* world)
{
    const uint8_t* const alive[6] = {
        world->bodies.alive,      world->shapes.shapeAlive,       world->chains.chainAlive,
        world->joints.jointAlive, world->particles.particleAlive, world->volumes.wvAlive};
    size_t rows = 0;
    const m2StateArray* table = m2StateTable(&rows);
    for (size_t i = 0; i < rows; ++i)
    {
        const m2StateArray* array = &table[i];
        if ((array->flags & M2_STATE_SNAPSHOT) == 0 || (array->flags & M2_STATE_POINTER) == 0 ||
            array->extent >= M2_STATE_POOLS)
        {
            continue;
        }
        uint8_t* data = *(uint8_t**)(void*)((uint8_t*)world + array->offset);
        for (size_t slot = 0; slot < m2StateExtent(world, array->extent); ++slot)
        {
            if (alive[array->extent][slot] == 0)
            {
                memset(data + slot * array->elementSize, 0xA5, array->elementSize);
            }
        }
    }
}

// A dead slot's row is never read, which is what lets a snapshot leave it
// out: a world whose dead rows hold nonsense takes the same calls to the
// same ids, bits and snapshots as its twin.
static void TestDeadSlotsAreNeverRead(void)
{
    enum
    {
        COUNT = 40
    };
    m2World* twins[2] = {RoomyWorld(), RoomyWorld()};
    m2BodyId bodies[2][COUNT];
    int64_t most = m2World_GetSnapshotSize(twins[0]);
    uint8_t* bytes[2] = {(uint8_t*)malloc((size_t)most), (uint8_t*)malloc((size_t)most)};
    CHECK(bytes[0] != NULL && bytes[1] != NULL, "the buffers");
    for (int32_t round = 0; round < 6; ++round)
    {
        SpoilDeadRows(twins[1]);
        for (int32_t t = 0; t < 2; ++t)
        {
            Populate(twins[t], COUNT, bodies[t]);
            CHECK(Snapshot(twins[t], bytes[t], most) == most, "the new objects snapshot");
        }
        CHECK(memcmp(bytes[0], bytes[1], (size_t)most) == 0, "a create writes its whole row");
        for (int32_t t = 0; t < 2; ++t)
        {
            for (int32_t i = 0; i < 15; ++i)
            {
                Step(twins[t], 1.0f / 60.0f, 4);
            }
        }
        CHECK(memcmp(bodies[0], bodies[1], sizeof(bodies[0])) == 0, "both hand out the same ids");
        SpoilDeadRows(twins[1]);
        for (int32_t t = 0; t < 2; ++t)
        {
            // Most go, so later rounds take slots freed as well as fresh.
            for (int32_t i = 0; i < COUNT - 1; ++i)
            {
                CHECK(m2DestroyBody(twins[t], bodies[t][(i * 7) % COUNT]) == m2_success, "it goes");
            }
            m2ParticleId swarm[256];
            int32_t count = m2World_GetParticles(twins[t], swarm, 256);
            for (int32_t i = 0; i < count; i += 1 + i % 2)
            {
                CHECK(m2DestroyParticle(twins[t], swarm[i]) == m2_success, "it goes");
            }
        }
        SpoilDeadRows(twins[1]);
        for (int32_t t = 0; t < 2; ++t)
        {
            for (int32_t i = 0; i < 15; ++i)
            {
                Step(twins[t], 1.0f / 60.0f, 4);
            }
            CHECK(m2World_Validate(twins[t]) && Snapshot(twins[t], bytes[t], most) == most,
                  "both stay valid");
        }
        CHECK(m2World_Hash(twins[0]) == m2World_Hash(twins[1]), "both reach the same bits");
        CHECK(memcmp(bytes[0], bytes[1], (size_t)most) == 0, "and the same snapshot");
    }
    for (int32_t t = 0; t < 2; ++t)
    {
        free(bytes[t]);
        m2DestroyWorld(twins[t]);
    }
}

// A snapshot goes by what is in the world: the same ten boxes take the same
// bytes in a world of any room, but for the capacities in the header.
static void TestSizeGoesByContent(void)
{
    int64_t taken[2];
    for (int32_t k = 0; k < 2; ++k)
    {
        m2WorldDef def = m2DefaultWorldDef();
        def.bodyCapacity = k == 0 ? 16 : 4096;
        def.shapeCapacity = k == 0 ? 16 : 4096;
        def.jointCapacity = k == 0 ? 4 : 1024;
        m2World* world = NewWorld(&def);
        m2ShapeDef shapeDef = m2DefaultShapeDef();
        m2Polygon box = m2MakeBox(0.5f, 0.5f);
        for (int32_t i = 0; i < 10; ++i)
        {
            m2BodyDef bodyDef = m2DefaultBodyDef();
            bodyDef.type = i == 0 ? m2_staticBody : m2_dynamicBody;
            bodyDef.position = (m2Pos2){0.0, 1.05 * (double)i};
            NewPolygonShape(world, NewBody(world, &bodyDef), &shapeDef, &box);
        }
        for (int32_t i = 0; i < 30; ++i)
        {
            Step(world, 1.0f / 60.0f, 4);
        }
        taken[k] = SnapshotBytes(world);
        CHECK(taken[k] < m2World_GetSnapshotSize(world), "which is less than its room");
        // Shots fired and gone: a dead slot costs its generation, whether it
        // lives and its place in the ring, and nothing of its row.
        const int32_t shots = def.bodyCapacity - 10;
        for (int32_t i = 0; i < 2 * shots; ++i)
        {
            m2BodyDef bodyDef = m2DefaultBodyDef();
            bodyDef.position = (m2Pos2){50.0, 50.0};
            m2BodyId shot = NewBody(world, &bodyDef);
            NewPolygonShape(world, shot, &shapeDef, &box);
            CHECK(m2DestroyBody(world, shot) == m2_success, "a shot goes");
        }
        Step(world, 1.0f / 60.0f, 4); // which empties the list of moved shapes
        CHECK(SnapshotBytes(world) == taken[k] + (int64_t)shots * (9 + 10),
              "a dead body takes 9 bytes and a dead shape 10");
        m2DestroyWorld(world);
    }
    CHECK(taken[0] == taken[1] && taken[0] < 16384, "ten boxes take the same in any world");
}

// A snapshot may hold a moving body outside its boxes, which no world
// writes: the first step after the restore brings the boxes to it, so it
// meets what lies there in that step.
static void TestBodyOutsideItsBoxesMeetsInTheFirstStep(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.gravity = (m2Vec2){0.0f, 0.0f};
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Polygon box = m2MakeBox(0.5f, 0.5f);
    bodyDef.position = (m2Pos2){50.0, 0.0};
    NewPolygonShape(world, NewBody(world, &bodyDef), &shapeDef, &box);
    bodyDef.type = m2_dynamicBody;
    bodyDef.position = (m2Pos2){0.0, 0.0};
    m2BodyId mover = NewBody(world, &bodyDef);
    NewPolygonShape(world, mover, &shapeDef, &box);
    Step(world, 1.0f / 60.0f, 4);
    CHECK(m2World_GetCounters(world).touchingCount == 0, "the boxes lie apart");

    uint8_t* image = (uint8_t*)malloc((size_t)ImageSize(world));
    CHECK(image != NULL, "room for the image");
    if (image != NULL)
    {
        CopyImage(world, image, false);
        double x = 49.1;
        memcpy(ImageField(world, image, &world->bodies.transforms) + sizeof(m2Transform), &x,
               sizeof(x));
        CHECK(RestoreInto(world, world, image) == m2_success, "a body outside its box restores");
        CHECK(m2Body_GetPosition(world, mover).x == 49.1, "at its new place");
        Step(world, 1.0f / 60.0f, 4);
        CHECK(m2World_GetCounters(world).touchingCount == 1, "and touches in the first step");
        free(image);
    }
    m2DestroyWorld(world);
}

// The counts of dropped pairs and contacts in m2Counters stop at INT32_MAX:
// a step whose candidates all meet each other drops more than 32 bits
// count, and wrapping would report a few drops, or a negative number, for
// the worst overflow. The scene that drops 2^31 pairs takes minutes a
// step, so this checks the count the three counters share.
static void TestDropCountsStopAtInt32Max(void)
{
    int32_t count = 0;
    m2CountDrops(&count, 5);
    CHECK(count == 5, "drops add up");
    count = INT32_MAX - 1;
    m2CountDrops(&count, 1);
    CHECK(count == INT32_MAX, "up to INT32_MAX");
    m2CountDrops(&count, 1);
    CHECK(count == INT32_MAX, "and stop there");
    count = 7;
    m2CountDrops(&count, (int64_t)1 << 40);
    CHECK(count == INT32_MAX, "a count past 32 bits stops there too");
}

// Where a shape's stored geometry lies in a snapshot of its world.
static int64_t FindGeometry(const m2World* world, const uint8_t* bytes, int64_t size, int32_t shape)
{
    m2ShapeGeometry geometry = world->shapes.shapeGeometry[shape];
    for (int64_t at = 0; at + (int64_t)sizeof(geometry) <= size; ++at)
    {
        if (memcmp(bytes + at, &geometry, sizeof(geometry)) == 0)
        {
            return at;
        }
    }
    return -1;
}

// Counts the bytes of a shape's geometry that a restore takes with another
// value. It must take none past what the shape says, from byte used on.
static int32_t UnusedBytesTaken(m2World* world, int32_t shape, size_t used)
{
    static uint8_t s_bytes[1 << 18];
    int64_t size = 0;
    m2Result written = m2World_Snapshot(world, s_bytes, (int64_t)sizeof(s_bytes), &size);
    int64_t at = written == m2_success ? FindGeometry(world, s_bytes, size, shape) : -1;
    if (at < 0)
    {
        return -1;
    }
    int32_t taken = 0;
    for (size_t i = used; i < sizeof(m2ShapeGeometry); ++i)
    {
        s_bytes[at + (int64_t)i] = 1;
        taken += m2World_Restore(world, s_bytes, size) != m2_errorFormat ? 1 : 0;
        s_bytes[at + (int64_t)i] = 0;
    }
    return m2World_Restore(world, s_bytes, size) == m2_success ? taken : -1;
}

// A world writes zeros where a shape's geometry says nothing, so a
// snapshot with anything else there is not one a world wrote.
static void TestUnusedGeometryIsRefused(void)
{
    m2WorldDef def = m2DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 8;
    m2World* world = NewWorld(&def);
    m2BodyDef bodyDef = m2DefaultBodyDef();
    m2BodyId body = NewBody(world, &bodyDef);
    m2ShapeDef shapeDef = m2DefaultShapeDef();
    m2Circle circle = {{0.0f, 3.0f}, 0.25f};
    NewCircleShape(world, body, &shapeDef, &circle);
    m2Capsule capsule = {{0.0f, 5.0f}, {1.0f, 5.0f}, 0.25f};
    NewCapsuleShape(world, body, &shapeDef, &capsule);
    m2Segment segment = {{0.0f, 7.0f}, {1.0f, 7.0f}};
    NewSegmentShape(world, body, &shapeDef, &segment);
    m2Vec2 points[4] = {{3.0f, 9.0f}, {2.0f, 9.0f}, {1.0f, 9.0f}, {0.0f, 9.0f}};
    m2ChainDef chain = m2DefaultChainDef();
    chain.points = points;
    chain.count = 4;
    NewChain(world, body, &chain);

    CHECK(UnusedBytesTaken(world, 0, offsetof(m2ShapeGeometry, circle) + sizeof(m2Circle)) == 0,
          "bytes past a circle are refused");
    CHECK(UnusedBytesTaken(world, 1, offsetof(m2ShapeGeometry, capsule) + sizeof(m2Capsule)) == 0,
          "bytes past a capsule are refused");
    CHECK(UnusedBytesTaken(world, 2, offsetof(m2ShapeGeometry, segment) + sizeof(m2Segment)) == 0,
          "bytes past a segment are refused");
    CHECK(UnusedBytesTaken(world, 3,
                           offsetof(m2ShapeGeometry, chainSegment) + sizeof(m2ChainSegment)) == 0,
          "bytes past a chain's link are refused");
    m2DestroyWorld(world);
}

int main(void)
{
    TestHostileStructures();
    TestCheckStandsAlone();
    TestParticleLinksJoinLiveParticles();
    TestPairsTheBroadphaseNeverMakes();
    TestPairsLeftForTheNextStep();
    TestPairsApartWithinTheMargin();
    TestFrozenContacts();
    TestFrozenContactsTheWorldWrites();
    TestStillBodies();
    TestWaterBoxes();
    TestFuzzFinds();
    TestRangeBounds();
    TestJointKindBounds();
    TestUnusedJointFields();
    TestUnusedContactValues();
    TestImpulsesOfUnsolvedPairs();
    TestDroppedChainPoints();
    TestVanishingSpringsStep();
    TestStoredImpulsesStayInRange();
    TestRestingBoxes();
    TestBoxesAtTheEndOfTheWorld();
    TestPairFurtherThanAFloat();
    TestResleptBodyRefreshesItsContacts();
    TestSpentSlotsRetire();
    TestJournalRecordRoom();
    TestMalformedRecordsAreRefused();
    TestDistantLinkEndStaysFinite();
    TestLinkShapesInRange();
    TestRestoreKeepsTheParticleRadius();
    TestBodyOutsideItsBoxesMeetsInTheFirstStep();
    TestDropCountsStopAtInt32Max();
    TestFailedSnapshotClearsItsBuffer();
    TestDeadSlotsAreNeverRead();
    TestHeaderCounts();
    TestRollbackFromAFullerWorld();
    TestSizeGoesByContent();
    TestUnusedGeometryIsRefused();
    if (s_failures > 0)
    {
        printf("%d failure(s)\n", s_failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
