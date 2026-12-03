#ifndef RAMON_MOVE_SCROLL_PHYSICS_H
#define RAMON_MOVE_SCROLL_PHYSICS_H

/**
 * ramon/move/scroll_physics.h -- 2D scroll momentum, rubber-band overscroll,
 * and critically-damped spring physics owned by graphvex/ramon.
 *
 * Drives all ScrollPanel motion consistently through ramon rather than ad-hoc
 * UI widget math: supports DEADSTOP, BLIT, INERTIA, and STRETCH modes, 2x
 * stronger active backward return against overscroll, inertia-into-edge bounce,
 * zero artificial pause/settle freezes, and optional background SimLoop
 * attachment alongside deterministic ScrollPhysics_step(dt) stepping.
 */

#include "vex.h"
#include "time/loop.h"

;;CLASSNAME("ScrollPhysicsMode")

/**
 * Motion and boundary response policy for ScrollPhysics.
 *
 * SCROLL_PHYSICS_DEADSTOP - zero momentum, immediate hard clamp at bounds
 * SCROLL_PHYSICS_BLIT     - zero momentum, integer-snapped scroll offset
 * SCROLL_PHYSICS_STRETCH  - momentum glide + rubber-band overscroll + damped spring return
 * SCROLL_PHYSICS_INERTIA  - momentum glide using friction, hard-clamped at bounds
 */
typedef enum ScrollPhysicsMode {
    SCROLL_PHYSICS_DEADSTOP = 0,
    SCROLL_PHYSICS_BLIT     = 1,
    SCROLL_PHYSICS_STRETCH  = 2,
    SCROLL_PHYSICS_INERTIA  = 3
} ScrollPhysicsMode;

;;CLASSNAME("ScrollPhysicsSnapshot")

/**
 * Immutable 2D scroll physics state published by ScrollPhysics.
 *
 * f32  offsetX    - clamped scroll offset X in [0, maxX]
 * f32  offsetY    - clamped scroll offset Y in [0, maxY]
 * f32  overshootX - rubber-band overscroll X beyond [0, maxX]
 * f32  overshootY - rubber-band overscroll Y beyond [0, maxY]
 * f32  velocityX  - current horizontal momentum velocity (units/sec)
 * f32  velocityY  - current vertical momentum velocity (units/sec)
 * bool active     - true while momentum or spring-back remains in motion
 * u8   _pad[3]    - alignment padding
 */
typedef struct ScrollPhysicsSnapshot {
    f32 offsetX;
    f32 offsetY;
    f32 overshootX;
    f32 overshootY;
    f32 velocityX;
    f32 velocityY;
    bool active;
    u8 _pad[3];
} ScrollPhysicsSnapshot;

;;CLASSNAME("ScrollPhysics")
CLASS(ScrollPhysics);

static inline ScrollPhysics ScrollPhysics_zero()
{
    ScrollPhysics out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

/**
 * Constructs a ScrollPhysics controller allocated from Ramon_arena().
 * @return owned ScrollPhysics handle, or zero handle on allocation failure
 */
ScrollPhysics ScrollPhysics_0();
#define ScrollPhysics(...) CONSTRUCTOR_DISPATCH(ScrollPhysics, __VA_ARGS__)

/**
 * Detaches from any SimLoop and frees ScrollPhysics back to Ramon_arena().
 * @param sp pointer to target ScrollPhysics handle
 */
fn ScrollPhysics_destroy(ScrollPhysics *sp);

/** Optional background SimLoop attachment */
bool ScrollPhysics_attach(ScrollPhysics sp, SimLoop loop);
fn ScrollPhysics_detach(ScrollPhysics sp);

/** Mode, bounds, and tuning setters */
fn ScrollPhysics_setMode(ScrollPhysics sp, ScrollPhysicsMode mode);
ScrollPhysicsMode ScrollPhysics_mode(ScrollPhysics sp);
fn ScrollPhysics_setBounds(ScrollPhysics sp, f32 maxX, f32 maxY);
fn ScrollPhysics_setFriction(ScrollPhysics sp, f32 friction);
f32 ScrollPhysics_friction(ScrollPhysics sp);
fn ScrollPhysics_setAcceleration(ScrollPhysics sp, f32 acceleration);
f32 ScrollPhysics_acceleration(ScrollPhysics sp);
fn ScrollPhysics_setSpring(ScrollPhysics sp, f32 stiffness, f32 damping);
fn ScrollPhysics_setMaxOvershoot(ScrollPhysics sp, f32 maxOvershoot);
fn ScrollPhysics_setBackwardReturnGain(ScrollPhysics sp, f32 gain);

/** Direct offset control and motion stop */
fn ScrollPhysics_setOffset(ScrollPhysics sp, f32 x, f32 y);
fn ScrollPhysics_stop(ScrollPhysics sp);
fn ScrollPhysics_clearVelocity(ScrollPhysics sp);

/**
 * Applies a scroll step delta (already sign-oriented in content coordinates).
 * Handles resisted outward rubber-band pull, 2x stronger active backward
 * return, and momentum velocity impulse.
 * @param sp            target ScrollPhysics
 * @param stepX         desired horizontal content offset delta
 * @param stepY         desired vertical content offset delta
 * @param allowX        true when horizontal axis is permitted to move/overscroll
 * @param allowY        true when vertical axis is permitted to move/overscroll
 */
fn ScrollPhysics_applyStep(ScrollPhysics sp, f32 stepX, f32 stepY,
                           bool allowX, bool allowY);

/**
 * Advances momentum decay, boundary impact bounce, and critically-damped
 * spring-back using fixed-substep integration.
 * @param sp        target ScrollPhysics
 * @param dtSeconds elapsed seconds (> 0)
 * @return true while motion or overscroll remains active, false at rest
 */
bool ScrollPhysics_step(ScrollPhysics sp, f32 dtSeconds);

/** Thread-safe snapshot and scalar getters */
ScrollPhysicsSnapshot ScrollPhysics_snapshot(ScrollPhysics sp);
f32 ScrollPhysics_offsetX(ScrollPhysics sp);
f32 ScrollPhysics_offsetY(ScrollPhysics sp);
f32 ScrollPhysics_overshootX(ScrollPhysics sp);
f32 ScrollPhysics_overshootY(ScrollPhysics sp);
f32 ScrollPhysics_velocityX(ScrollPhysics sp);
f32 ScrollPhysics_velocityY(ScrollPhysics sp);
bool ScrollPhysics_isActive(ScrollPhysics sp);

#endif
