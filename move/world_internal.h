#ifndef RAMON_MOVE_WORLD_INTERNAL_H
#define RAMON_MOVE_WORLD_INTERNAL_H

#include "move/world.h"
#include "move/body_internal.h"
#include <pthread.h>

/**
 * Snapshot record stored per tick in World's TimeCache.
 *
 * u32 bodyCount                        - number of bodies captured
 * BodySnapshot bodies[WORLD_MAX_BODIES] - per-body position, velocity, sleep
 */
typedef struct WorldSnapshot {
    u32 bodyCount;
    BodySnapshot bodies[WORLD_MAX_BODIES];
} WorldSnapshot;

/**
 * Private state of a 2D/3D physics World.
 *
 * pthread_mutex_t lock                  - guards body/field lists and stepping
 * SimLoop loop                          - optional attached background SimLoop
 * i32 loopSlot                          - registered slot id (-1 if detached)
 * TimeCache cache                       - optional tick-indexed backtrack cache
 * Body bodies[WORLD_MAX_BODIES]         - borrowed Body handles
 * u32 bodyCount                         - active body count
 * GravityField fields[WORLD_MAX_FIELDS] - active force fields
 * u32 fieldCount                        - active field count
 * bool hasBounds                        - true when arena wall box is enabled
 * bool bounds2D                         - true for 2D XY wall containment
 * vec3f boundsMin                       - arena box minimum corner
 * vec3f boundsMax                       - arena box maximum corner
 */
struct WorldData {
    pthread_mutex_t lock;
    SimLoop loop;
    i32 loopSlot;
    TimeCache cache;
    Body bodies[WORLD_MAX_BODIES];
    u32 bodyCount;
    GravityField fields[WORLD_MAX_FIELDS];
    u32 fieldCount;
    bool hasBounds;
    bool bounds2D;
    vec3f boundsMin;
    vec3f boundsMax;
};

#endif
