#ifndef RAMON_MOVE_WORLD_H
#define RAMON_MOVE_WORLD_H

/**
 * ramon/move/world.h -- 2D/3D physics simulation World executing on ramon's
 * background SimLoop thread, with GravityFields, pairwise Bound collision
 * resolution, arena boundary walls, automatic body sleep, and TimeCache
 * tick backtracking.
 */

#include "vex.h"
#include "vector/vector.h"
#include "gravity/gravity.h"
#include "move/body.h"
#include "time/loop.h"
#include "time/cache.h"

enum {
    WORLD_MAX_BODIES = 64,
    WORLD_MAX_FIELDS = 16
};

;;CLASSNAME("World")
CLASS(World);

static inline World World_zero()
{
    World out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

World World_0();
#define World(...) CONSTRUCTOR_DISPATCH(World, __VA_ARGS__)
fn World_destroy(World *world);

/** Background SimLoop & TimeCache integration */
bool World_attach(World world, SimLoop loop);
fn World_detach(World world);
bool World_enableCache(World world, u32 maxTicks);
bool World_backtrack(World world, u64 tick);
u64 World_oldestCachedTick(World world);
u64 World_newestCachedTick(World world);
u32 World_cachedCount(World world);

/** Scene authoring */
bool World_addBody(World world, Body body);
fn World_removeBody(World world, Body body);
u32 World_bodyCount(World world);
bool World_addField(World world, GravityField field);
fn World_clearFields(World world);
fn World_setBounds2D(World world, f32 minX, f32 minY, f32 maxX, f32 maxY);
fn World_setBounds3D(World world, vec3f minCorner, vec3f maxCorner);
fn World_clearBounds(World world);
fn World_wakeAll(World world);

/** Stepping (called by SimLoop thread or manually in tests) */
bool World_step(World world, u64 tick, f32 dtSeconds);
u32 World_awakeCount(World world);

#endif
