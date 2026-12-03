#include "vex.h"
#include "re/type/re_type.h"
#include "move/scroll_physics_internal.h"
#include "nio/ramon_memory.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: ScrollPhysics ============================================================================
 * 2D scroll motion, momentum glide, rubber-band overscroll, and critically-
 * damped spring-back physics controller owned by graphvex/ramon. Replaces
 * ad-hoc scroll physics in UI tiers so every scrollable surface shares the
 * same fixed-substep spring-damper integration, 2x active backward return,
 * inertia-into-edge bounce, and zero-pause spring recovery.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: ScrollPhysics (ramon/move/scroll_physics.c)
 * ============================================================================
 * Arena-backed 2D scroll physics controller steppable by SimLoop or direct
 * ScrollPhysics_step(dt) calls.
 *
 * --CONSTANTS----------------------------
 * private  const f32 SP_DEADSTOP_FRICTION      friction floor for zero inertia (100)
 * private  const f32 SP_DEFAULT_FRICTION       default inertia damping (8.0)
 * private  const f32 SP_DEFAULT_STIFFNESS      critically-damped spring k (180.0)
 * private  const f32 SP_DEFAULT_DAMPING        critically-damped spring c (26.8)
 * private  const f32 SP_DEFAULT_MAX_OVERSHOOT  maximum rubber-band travel (110.0)
 * private  const f32 SP_DEFAULT_BACK_GAIN      active backward pull multiplier (2.0)
 *
 * --CONSTRUCTORS-------------------------
 * public   ScrollPhysics_0()                   creates default ScrollPhysics * --FUNCTIONS----------------------------
 * public   ScrollPhysics_destroy(...)          detaches and frees ScrollPhysics public   ScrollPhysics_attach/detach(...)    optional SimLoop background stepping
 * public   ScrollPhysics_applyStep(...)        applies wheel/pan step delta
 * public   ScrollPhysics_step(...)             fixed-substep momentum & spring integration
 * public   ScrollPhysics_stop(...)             clears velocity and overshoot
 *
 * --GETTERS------------------------------
 * public   ScrollPhysics_snapshot(...)         thread-safe state snapshot
 * public   ScrollPhysics_offsetX/Y(...)        clamped scroll offset
 * public   ScrollPhysics_overshootX/Y(...)     overscroll displacement
 * public   ScrollPhysics_velocityX/Y(...)      current momentum velocity
 * public   ScrollPhysics_isActive(...)         true while in motion
 *
 * --SETTERS------------------------------
 * public   ScrollPhysics_setMode(...)          DEADSTOP / BLIT / STRETCH / INERTIA
 * public   ScrollPhysics_setBounds(...)        sets [0, maxX] x [0, maxY]
 * public   ScrollPhysics_setFriction(...)      sets damping rate
 * public   ScrollPhysics_setAcceleration(...)  sets input multiplier
 * public   ScrollPhysics_setSpring(...)        sets spring stiffness and damping
 * public   ScrollPhysics_setOffset(...)        sets clamped scroll offset
 * ============================================================================
 */

static const f32 SP_DEADSTOP_FRICTION = 100.0f;
static const f32 SP_DEFAULT_FRICTION = 8.0f;
static const f32 SP_DEFAULT_STIFFNESS = 180.0f;
static const f32 SP_DEFAULT_DAMPING = 26.8f;
static const f32 SP_DEFAULT_MAX_OVERSHOOT = 110.0f;
static const f32 SP_DEFAULT_BACK_GAIN = 2.0f;
static const f32 SP_MAX_SUBSTEP_SEC = 0.008f;

;;GETTER
static SpinLock *spLockPtr(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
static SimLoop spLoopField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SimLoop_zero();

    return (*d).loop;
}

;;GETTER
static i32 spLoopSlotField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return -1;

    return (*d).loopSlot;
}

;;SETTER
static fn spSetLoopBinding(ScrollPhysics sp, SimLoop loop, i32 slot)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).loop = loop;
    (*d).loopSlot = slot;
}

;;GETTER
static ScrollPhysicsMode spModeField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SCROLL_PHYSICS_DEADSTOP;

    return (*d).mode;
}

;;SETTER
static fn spSetModeField(ScrollPhysics sp, ScrollPhysicsMode mode)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).mode = mode;
}

;;GETTER
static f32 spMaxXField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).maxX;
}

;;GETTER
static f32 spMaxYField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).maxY;
}

;;SETTER
static fn spSetBoundsFields(ScrollPhysics sp, f32 maxX, f32 maxY)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).maxX = (isfinite(maxX) && maxX > 0.0f) ? maxX : 0.0f;
    (*d).maxY = (isfinite(maxY) && maxY > 0.0f) ? maxY : 0.0f;
}

;;GETTER
static f32 spOffsetXField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).offsetX;
}

;;GETTER
static f32 spOffsetYField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).offsetY;
}

;;SETTER
static fn spSetOffsetFields(ScrollPhysics sp, f32 x, f32 y)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).offsetX = x;
    (*d).offsetY = y;
}

;;GETTER
static f32 spVelXField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).velX;
}

;;GETTER
static f32 spVelYField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).velY;
}

;;SETTER
static fn spSetVelFields(ScrollPhysics sp, f32 vx, f32 vy)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).velX = vx;
    (*d).velY = vy;
}

;;GETTER
static f32 spOverXField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).overX;
}

;;GETTER
static f32 spOverYField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).overY;
}

;;GETTER
static f32 spOverVelXField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).overVelX;
}

;;GETTER
static f32 spOverVelYField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).overVelY;
}

;;SETTER
static fn spSetOverFields(ScrollPhysics sp, f32 ox, f32 oy, f32 ovx, f32 ovy)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).overX = ox;
    (*d).overY = oy;
    (*d).overVelX = ovx;
    (*d).overVelY = ovy;
}

;;GETTER
static f32 spFrictionField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SP_DEADSTOP_FRICTION;

    return (*d).friction;
}

;;SETTER
static fn spSetFrictionField(ScrollPhysics sp, f32 friction)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).friction = (isfinite(friction) && friction >= 0.0f) ? friction : 0.0f;
}

;;GETTER
static f32 spAccelField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return 1.0f;

    return (*d).acceleration;
}

;;SETTER
static fn spSetAccelField(ScrollPhysics sp, f32 accel)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).acceleration = (isfinite(accel) && accel > 0.0f) ? accel : 0.0f;
}

;;GETTER
static f32 spStiffnessField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SP_DEFAULT_STIFFNESS;

    return (*d).stiffness;
}

;;GETTER
static f32 spDampingField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SP_DEFAULT_DAMPING;

    return (*d).damping;
}

;;SETTER
static fn spSetSpringFields(ScrollPhysics sp, f32 stiffness, f32 damping)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).stiffness = (isfinite(stiffness) && stiffness > 1.0f) ? stiffness : SP_DEFAULT_STIFFNESS;
    (*d).damping = (isfinite(damping) && damping > 0.5f) ? damping : SP_DEFAULT_DAMPING;
}

;;GETTER
static f32 spMaxOvershootField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SP_DEFAULT_MAX_OVERSHOOT;

    return (*d).maxOvershoot;
}

;;SETTER
static fn spSetMaxOvershootField(ScrollPhysics sp, f32 maxOver)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).maxOvershoot = (isfinite(maxOver) && maxOver >= 0.0f) ? maxOver : SP_DEFAULT_MAX_OVERSHOOT;
}

;;GETTER
static f32 spBackGainField(ScrollPhysics sp)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return SP_DEFAULT_BACK_GAIN;

    return (*d).backwardReturnGain;
}

;;SETTER
static fn spSetBackGainField(ScrollPhysics sp, f32 gain)
{
    ScrollPhysicsData *d = sp.pointer;
    if (!d || d == FREED)
        return;

    (*d).backwardReturnGain = (isfinite(gain) && gain >= 1.0f) ? gain : SP_DEFAULT_BACK_GAIN;
}

static f32 clampAxis(f32 val, f32 limit)
{
    if (!isfinite(val) || val < 0.0f)
        return 0.0f;

    if (val > limit)
        return limit;

    return val;
}

static bool spIsActiveLocked(ScrollPhysics sp)
{
    return fabsf(spVelXField(sp)) >= 0.05f ||
           fabsf(spVelYField(sp)) >= 0.05f ||
           fabsf(spOverXField(sp)) > 1e-3f ||
           fabsf(spOverYField(sp)) > 1e-3f ||
           fabsf(spOverVelXField(sp)) >= 0.5f ||
           fabsf(spOverVelYField(sp)) >= 0.5f;
}

static bool spSimLoopCallback(u64 tick, f32 dtSeconds, any userdata)
{
    (discard) tick;
    ScrollPhysicsData *sd = (ScrollPhysicsData*) userdata;
    if (!sd || sd == FREED)
        return false;
    ScrollPhysics sp = ScrollPhysics_zero();
    sp.id = TYPE_BYTE_ARRAY;
    sp.pointer = sd;
    return ScrollPhysics_step(sp, dtSeconds);
}

;;CONSTRUCTOR
ScrollPhysics ScrollPhysics_0()
{
    ScrollPhysicsData *d = (ScrollPhysicsData*) MemoryArena_alloc(Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(ScrollPhysicsData));
    if (!d)
        return ScrollPhysics_zero();

    memset(d, 0, sizeof(ScrollPhysicsData));
    ScrollPhysics sp = ScrollPhysics_zero();
    sp.id = TYPE_BYTE_ARRAY;
    sp.pointer = d;
    spSetLoopBinding(sp, SimLoop_zero(), -1);
    spSetModeField(sp, SCROLL_PHYSICS_DEADSTOP);
    spSetBoundsFields(sp, 0.0f, 0.0f);
    spSetOffsetFields(sp, 0.0f, 0.0f);
    spSetVelFields(sp, 0.0f, 0.0f);
    spSetOverFields(sp, 0.0f, 0.0f, 0.0f, 0.0f);
    spSetFrictionField(sp, SP_DEADSTOP_FRICTION);
    spSetAccelField(sp, 1.0f);
    spSetSpringFields(sp, SP_DEFAULT_STIFFNESS, SP_DEFAULT_DAMPING);
    spSetMaxOvershootField(sp, SP_DEFAULT_MAX_OVERSHOOT);
    spSetBackGainField(sp, SP_DEFAULT_BACK_GAIN);
    return sp;
}

;;DECONSTRUCT
fn ScrollPhysics_destroy(ScrollPhysics *sp)
{
    if (!sp)
        return;

    ScrollPhysics h = *sp;
    if (!h.pointer || h.pointer == FREED)
        return;

    ScrollPhysics_detach(*sp);
    (discard) Object_free(*sp);
}

bool ScrollPhysics_attach(ScrollPhysics sp, SimLoop loop)
{
    if (!sp.pointer || sp.pointer == FREED || !loop.pointer || loop.pointer == FREED)
        return false;

    ScrollPhysics_detach(sp);
    i32 slot = SimLoop_register(loop, spSimLoopCallback, sp.pointer);
    if (slot < 0)
        return false;

    SpinLock_lock(spLockPtr(sp));
    spSetLoopBinding(sp, loop, slot);
    SpinLock_unlock(spLockPtr(sp));
    return true;
}

fn ScrollPhysics_detach(ScrollPhysics sp)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    SimLoop loop = spLoopField(sp);
    i32 slot = spLoopSlotField(sp);
    spSetLoopBinding(sp, SimLoop_zero(), -1);
    SpinLock_unlock(spLockPtr(sp));

    if (loop.pointer && loop.pointer != FREED && slot >= 0)
        SimLoop_unregister(loop, slot);
}

fn ScrollPhysics_setMode(ScrollPhysics sp, ScrollPhysicsMode mode)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetModeField(sp, mode);
    if (mode == SCROLL_PHYSICS_DEADSTOP || mode == SCROLL_PHYSICS_BLIT) {
        spSetFrictionField(sp, SP_DEADSTOP_FRICTION);
        spSetVelFields(sp, 0.0f, 0.0f);
        spSetOverFields(sp, 0.0f, 0.0f, 0.0f, 0.0f);
    } else if (spFrictionField(sp) >= SP_DEADSTOP_FRICTION) {
        spSetFrictionField(sp, SP_DEFAULT_FRICTION);
    }
    if (mode == SCROLL_PHYSICS_BLIT) {
        f32 bx = floorf(spOffsetXField(sp) + 0.5f);
        f32 by = floorf(spOffsetYField(sp) + 0.5f);
        spSetOffsetFields(sp, clampAxis(bx, spMaxXField(sp)), clampAxis(by, spMaxYField(sp)));
    }
    SpinLock_unlock(spLockPtr(sp));
}

ScrollPhysicsMode ScrollPhysics_mode(ScrollPhysics sp)
{
    return spModeField(sp);
}

fn ScrollPhysics_setBounds(ScrollPhysics sp, f32 maxX, f32 maxY)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetBoundsFields(sp, maxX, maxY);
    f32 cx = clampAxis(spOffsetXField(sp), spMaxXField(sp));
    f32 cy = clampAxis(spOffsetYField(sp), spMaxYField(sp));
    spSetOffsetFields(sp, cx, cy);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_setFriction(ScrollPhysics sp, f32 friction)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetFrictionField(sp, friction);
    if (friction >= SP_DEADSTOP_FRICTION)
        spSetVelFields(sp, 0.0f, 0.0f);

    SpinLock_unlock(spLockPtr(sp));
}

f32 ScrollPhysics_friction(ScrollPhysics sp)
{
    return spFrictionField(sp);
}

fn ScrollPhysics_setAcceleration(ScrollPhysics sp, f32 acceleration)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetAccelField(sp, acceleration);
    SpinLock_unlock(spLockPtr(sp));
}

f32 ScrollPhysics_acceleration(ScrollPhysics sp)
{
    return spAccelField(sp);
}

fn ScrollPhysics_setSpring(ScrollPhysics sp, f32 stiffness, f32 damping)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetSpringFields(sp, stiffness, damping);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_setMaxOvershoot(ScrollPhysics sp, f32 maxOvershoot)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetMaxOvershootField(sp, maxOvershoot);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_setBackwardReturnGain(ScrollPhysics sp, f32 gain)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetBackGainField(sp, gain);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_setOffset(ScrollPhysics sp, f32 x, f32 y)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    f32 cx = clampAxis(x, spMaxXField(sp));
    f32 cy = clampAxis(y, spMaxYField(sp));
    if (spModeField(sp) == SCROLL_PHYSICS_BLIT) {
        cx = floorf(cx + 0.5f);
        cy = floorf(cy + 0.5f);
    }
    spSetOffsetFields(sp, cx, cy);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_stop(ScrollPhysics sp)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetVelFields(sp, 0.0f, 0.0f);
    spSetOverFields(sp, 0.0f, 0.0f, 0.0f, 0.0f);
    SpinLock_unlock(spLockPtr(sp));
}

fn ScrollPhysics_clearVelocity(ScrollPhysics sp)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    spSetVelFields(sp, 0.0f, 0.0f);
    SpinLock_unlock(spLockPtr(sp));
}

static fn applyAxisStretchStep(f32 cur, f32 mx, f32 step, f32 maxOver, f32 backGain,
                               f32 *ioRaw, f32 *ioOver, f32 *ioOverVel, bool *outStretching)
{
    f32 over = *ioOver;
    f32 overVel = *ioOverVel;
    f32 raw = cur + step;

    if (over < 0.0f && step > 0.0f) {
        over += step * backGain;
        if (over >= 0.0f) {
            raw = cur + (over / backGain);
            over = 0.0f;
            overVel = 0.0f;
        } else {
            raw = cur;
            overVel = step * backGain * 14.0f;
            *outStretching = true;
        }
    } else if (over > 0.0f && step < 0.0f) {
        over += step * backGain;
        if (over <= 0.0f) {
            raw = cur + (over / backGain);
            over = 0.0f;
            overVel = 0.0f;
        } else {
            raw = cur;
            overVel = step * backGain * 14.0f;
            *outStretching = true;
        }
    } else if (raw < 0.0f) {
        f32 deltaOver = cur > 0.0f ? raw : step;
        f32 resist = maxOver > 1e-3f ? (1.0f - (fabsf(over) / maxOver)) : 0.0f;
        if (resist < 0.12f)
            resist = 0.12f;

        over += deltaOver * 0.55f * resist;
        overVel = 0.0f;
        *outStretching = true;
    } else if (raw > mx) {
        f32 deltaOver = cur < mx ? (raw - mx) : step;
        f32 resist = maxOver > 1e-3f ? (1.0f - (fabsf(over) / maxOver)) : 0.0f;
        if (resist < 0.12f)
            resist = 0.12f;

        over += deltaOver * 0.55f * resist;
        overVel = 0.0f;
        *outStretching = true;
    } else {
        over = 0.0f;
        overVel = 0.0f;
    }

    if (over < -maxOver)
        over = -maxOver;

    if (over > maxOver)
        over = maxOver;

    *ioRaw = raw;
    *ioOver = over;
    *ioOverVel = overVel;
}

fn ScrollPhysics_applyStep(ScrollPhysics sp, f32 stepX, f32 stepY,
                           bool allowX, bool allowY)
{
    if (!sp.pointer || sp.pointer == FREED)
        return;

    SpinLock_lock(spLockPtr(sp));
    f32 sx = allowX && isfinite(stepX) ? stepX : 0.0f;
    f32 sy = allowY && isfinite(stepY) ? stepY : 0.0f;
    f32 curX = spOffsetXField(sp);
    f32 curY = spOffsetYField(sp);
    f32 mx = spMaxXField(sp);
    f32 my = spMaxYField(sp);
    f32 rawX = curX + sx;
    f32 rawY = curY + sy;
    f32 overX = spOverXField(sp);
    f32 overY = spOverYField(sp);
    f32 overVelX = spOverVelXField(sp);
    f32 overVelY = spOverVelYField(sp);
    ScrollPhysicsMode mode = spModeField(sp);
    f32 fric = spFrictionField(sp);
    bool stretchingX = false;
    bool stretchingY = false;

    if (mode == SCROLL_PHYSICS_STRETCH) {
        f32 maxOver = spMaxOvershootField(sp);
        f32 backGain = spBackGainField(sp);
        if (allowX)
            applyAxisStretchStep(curX, mx, sx, maxOver, backGain,
                                 &rawX, &overX, &overVelX, &stretchingX);
        else {
            overX = 0.0f;
            overVelX = 0.0f;
        }
        if (allowY)
            applyAxisStretchStep(curY, my, sy, maxOver, backGain,
                                 &rawY, &overY, &overVelY, &stretchingY);
        else {
            overY = 0.0f;
            overVelY = 0.0f;
        }
    } else {
        overX = 0.0f;
        overY = 0.0f;
        overVelX = 0.0f;
        overVelY = 0.0f;
    }

    spSetOverFields(sp, overX, overY, overVelX, overVelY);

    f32 nextVx = 0.0f;
    f32 nextVy = 0.0f;
    bool noInertia = (mode == SCROLL_PHYSICS_DEADSTOP ||
                      mode == SCROLL_PHYSICS_BLIT ||
                      fric >= SP_DEADSTOP_FRICTION);
    if (!noInertia) {
        if (!stretchingX && allowX)
            nextVx = sx * 16.0f;
        if (!stretchingY && allowY)
            nextVy = sy * 16.0f;
    }
    spSetVelFields(sp, nextVx, nextVy);

    f32 clampedX = clampAxis(rawX, mx);
    f32 clampedY = clampAxis(rawY, my);
    if (mode == SCROLL_PHYSICS_BLIT) {
        clampedX = floorf(clampedX + 0.5f);
        clampedY = floorf(clampedY + 0.5f);
    }
    spSetOffsetFields(sp, clampedX, clampedY);
    SpinLock_unlock(spLockPtr(sp));
}

static fn stepOverscrollSpring(f32 *ioOver, f32 *ioOverVel,
                               f32 stiffness, f32 damping, f32 dt)
{
    f32 over = *ioOver;
    f32 vel = *ioOverVel;
    if (fabsf(over) <= 1e-4f && fabsf(vel) <= 1e-3f) {
        *ioOver = 0.0f;
        *ioOverVel = 0.0f;
        return;
    }

    f32 acc = (-stiffness * over) - (damping * vel);
    vel += acc * dt;
    over += vel * dt;

    if (fabsf(over) < 0.2f && fabsf(vel) < 2.0f) {
        over = 0.0f;
        vel = 0.0f;
    }
    *ioOver = over;
    *ioOverVel = vel;
}

bool ScrollPhysics_step(ScrollPhysics sp, f32 dtSeconds)
{
    if (!sp.pointer || sp.pointer == FREED || !isfinite(dtSeconds) || dtSeconds <= 0.0f)
        return false;

    SpinLock_lock(spLockPtr(sp));
    if (!spIsActiveLocked(sp)) {
        spSetVelFields(sp, 0.0f, 0.0f);
        spSetOverFields(sp, 0.0f, 0.0f, 0.0f, 0.0f);
        SpinLock_unlock(spLockPtr(sp));
        return false;
    }

    f32 remaining = dtSeconds > 0.1f ? 0.1f : dtSeconds;
    ScrollPhysicsMode mode = spModeField(sp);
    f32 fric = spFrictionField(sp);
    f32 k = spStiffnessField(sp);
    f32 c = spDampingField(sp);
    f32 maxOver = spMaxOvershootField(sp);
    f32 mx = spMaxXField(sp);
    f32 my = spMaxYField(sp);

    f32 ox = spOffsetXField(sp);
    f32 oy = spOffsetYField(sp);
    f32 vx = spVelXField(sp);
    f32 vy = spVelYField(sp);
    f32 ovX = spOverXField(sp);
    f32 ovY = spOverYField(sp);
    f32 ovVx = spOverVelXField(sp);
    f32 ovVy = spOverVelYField(sp);

    while (remaining > 1e-5f) {
        f32 subDt = remaining > SP_MAX_SUBSTEP_SEC ? SP_MAX_SUBSTEP_SEC : remaining;
        remaining -= subDt;

        f32 nextX = ox + vx * subDt;
        f32 nextY = oy + vy * subDt;

        if (mode == SCROLL_PHYSICS_STRETCH) {
            if (nextX < 0.0f && vx < 0.0f) {
                ovX += nextX;
                ovVx = vx * 0.45f;
                vx = 0.0f;
                nextX = 0.0f;
            } else if (nextX > mx && vx > 0.0f) {
                ovX += (nextX - mx);
                ovVx = vx * 0.45f;
                vx = 0.0f;
                nextX = mx;
            }

            if (nextY < 0.0f && vy < 0.0f) {
                ovY += nextY;
                ovVy = vy * 0.45f;
                vy = 0.0f;
                nextY = 0.0f;
            } else if (nextY > my && vy > 0.0f) {
                ovY += (nextY - my);
                ovVy = vy * 0.45f;
                vy = 0.0f;
                nextY = my;
            }

            if (ovX < -maxOver)
                ovX = -maxOver;
            if (ovX > maxOver)
                ovX = maxOver;
            if (ovY < -maxOver)
                ovY = -maxOver;
            if (ovY > maxOver)
                ovY = maxOver;

            stepOverscrollSpring(&ovX, &ovVx, k, c, subDt);
            stepOverscrollSpring(&ovY, &ovVy, k, c, subDt);
        } else {
            ovX = 0.0f;
            ovY = 0.0f;
            ovVx = 0.0f;
            ovVy = 0.0f;
        }

        f32 decay = expf(-fric * subDt);
        vx *= decay;
        vy *= decay;
        if (fabsf(vx) < 0.05f)
            vx = 0.0f;
        if (fabsf(vy) < 0.05f)
            vy = 0.0f;

        ox = clampAxis(nextX, mx);
        oy = clampAxis(nextY, my);
        if (mode == SCROLL_PHYSICS_BLIT) {
            ox = floorf(ox + 0.5f);
            oy = floorf(oy + 0.5f);
        }
    }

    spSetOffsetFields(sp, ox, oy);
    spSetVelFields(sp, vx, vy);
    spSetOverFields(sp, ovX, ovY, ovVx, ovVy);
    bool active = spIsActiveLocked(sp);
    SpinLock_unlock(spLockPtr(sp));
    return active;
}

ScrollPhysicsSnapshot ScrollPhysics_snapshot(ScrollPhysics sp)
{
    ScrollPhysicsSnapshot out;
    memset(&out, 0, sizeof(ScrollPhysicsSnapshot));
    if (!sp.pointer || sp.pointer == FREED)
        return out;

    ScrollPhysics mutSp = (ScrollPhysics ) sp;
    SpinLock_lock(spLockPtr(mutSp));
    out.offsetX = spOffsetXField(sp);
    out.offsetY = spOffsetYField(sp);
    out.overshootX = spOverXField(sp);
    out.overshootY = spOverYField(sp);
    out.velocityX = spVelXField(sp);
    out.velocityY = spVelYField(sp);
    out.active = spIsActiveLocked(sp);
    SpinLock_unlock(spLockPtr(mutSp));
    return out;
}

f32 ScrollPhysics_offsetX(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).offsetX;
}

f32 ScrollPhysics_offsetY(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).offsetY;
}

f32 ScrollPhysics_overshootX(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).overshootX;
}

f32 ScrollPhysics_overshootY(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).overshootY;
}

f32 ScrollPhysics_velocityX(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).velocityX;
}

f32 ScrollPhysics_velocityY(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).velocityY;
}

bool ScrollPhysics_isActive(ScrollPhysics sp)
{
    return ScrollPhysics_snapshot(sp).active;
}
