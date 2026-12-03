#ifndef RAMON_MOVE_SCROLL_PHYSICS_INTERNAL_H
#define RAMON_MOVE_SCROLL_PHYSICS_INTERNAL_H

#include "move/scroll_physics.h"
#include "re/atomic/atomic.h"

/**
 * Internal state for ramon's 2D ScrollPhysics controller.
 *
 * SpinLock          lock               - protects cross-thread SimLoop / UI reads
 * SimLoop           loop               - optional attached background SimLoop
 * i32               loopSlot           - registered stepper slot (-1 when detached)
 * ScrollPhysicsMode mode               - DEADSTOP / BLIT / STRETCH / INERTIA
 * f32               maxX / maxY        - clamped scroll limits (>= 0)
 * f32               offsetX / offsetY  - clamped content scroll position
 * f32               velX / velY        - momentum velocity (units/sec)
 * f32               overX / overY      - rubber-band overscroll displacement
 * f32               overVelX / overVelY - spring-damper velocity for overscroll
 * f32               friction           - exponential velocity damping (>= 100 stops immediately)
 * f32               acceleration       - wheel delta multiplier
 * f32               stiffness          - spring stiffness k for overscroll return
 * f32               damping            - spring damping c for overscroll return
 * f32               maxOvershoot       - maximum elastic displacement at edges
 * f32               backwardReturnGain - multiplier for active backward pull (default 2.0)
 */
struct ScrollPhysicsData {
    SpinLock lock;
    SimLoop loop;
    i32 loopSlot;
    ScrollPhysicsMode mode;
    f32 maxX;
    f32 maxY;
    f32 offsetX;
    f32 offsetY;
    f32 velX;
    f32 velY;
    f32 overX;
    f32 overY;
    f32 overVelX;
    f32 overVelY;
    f32 friction;
    f32 acceleration;
    f32 stiffness;
    f32 damping;
    f32 maxOvershoot;
    f32 backwardReturnGain;
};

#endif
