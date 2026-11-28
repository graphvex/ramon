#ifndef RAMON_ANIM_ANIM_H
#define RAMON_ANIM_ANIM_H

/**
 * ramon/anim/anim.h -- UI-agnostic, thread-safe property animation timeline
 * supporting scalar f32, lib vec2f/vec3f, RGBA8 color, 7x3 Curve families,
 * damped spring physics, background SimLoop attachment, and TimeCache rewind.
 */

#include "vex.h"
#include "vector/vector.h"
#include "anim/curve.h"
#include "time/loop.h"

;;CLASSNAME("AnimState")

/**
 * Lifecycle state of an Anim timeline.
 */
typedef enum AnimState {
    ANIM_STATE_IDLE     = 0,
    ANIM_STATE_RUNNING  = 1,
    ANIM_STATE_PAUSED   = 2,
    ANIM_STATE_FINISHED = 3
} AnimState;

;;CLASSNAME("AnimSnapshot")

/**
 * Immutable thread-safe snapshot published by Anim for UI/render reads
 * and TimeCache backtracking.
 *
 * f32 elapsed   - elapsed timeline seconds
 * f32 progress  - normalized progress in [0, 1]
 * f32 value     - current scalar value
 * f32 velocity  - instantaneous velocity (units/sec)
 * vec3f vec     - current vector value (vec2 uses x,y)
 * u32 colorRGBA - current packed RGBA8 color
 * AnimState state - lifecycle state
 */
typedef struct AnimSnapshot {
    f32 elapsed;
    f32 progress;
    f32 value;
    f32 velocity;
    vec3f vec;
    u32 colorRGBA;
    AnimState state;
} AnimSnapshot;

;;CLASSNAME("Anim")

typedef struct Anim Anim;

Anim *Anim_0();
Anim *Anim_5(f32 from, f32 to, f32 durationSec, CurveKind kind, CurveDir dir);
#define Anim(...) CONSTRUCTOR_DISPATCH(Anim, __VA_ARGS__)

Anim *Anim_color(u32 fromRGBA, u32 toRGBA, f32 durationSec,
                 CurveKind kind, CurveDir dir);
Anim *Anim_vec2(vec2f from, vec2f to, f32 durationSec,
                CurveKind kind, CurveDir dir);
Anim *Anim_vec3(vec3f from, vec3f to, f32 durationSec,
                CurveKind kind, CurveDir dir);
fn Anim_destroy(Anim *anim);

/** Background SimLoop attachment */
bool Anim_attach(Anim *anim, SimLoop *loop);
fn Anim_detach(Anim *anim);

/** Configuration */
fn Anim_setRange(Anim *anim, f32 from, f32 to);
fn Anim_setColorRange(Anim *anim, u32 fromRGBA, u32 toRGBA);
fn Anim_setVec2Range(Anim *anim, vec2f from, vec2f to);
fn Anim_setVec3Range(Anim *anim, vec3f from, vec3f to);
fn Anim_setDuration(Anim *anim, f32 durationSec);
fn Anim_setDelay(Anim *anim, f32 delaySec);
fn Anim_setCurve(Anim *anim, CurveKind kind, CurveDir dir);
fn Anim_setSpring(Anim *anim, f32 stiffness, f32 damping);
fn Anim_setLoop(Anim *anim, bool loop);
fn Anim_setPingPong(Anim *anim, bool pingPong);

/** Playback & deterministic scrub/step */
fn Anim_start(Anim *anim);
fn Anim_restart(Anim *anim);
fn Anim_pause(Anim *anim);
fn Anim_resume(Anim *anim);
fn Anim_stop(Anim *anim);
fn Anim_reverse(Anim *anim);
fn Anim_seek(Anim *anim, f32 timeSec);
bool Anim_step(Anim *anim, f32 dtSeconds);

/** Thread-safe snapshot & backtrack restore */
AnimSnapshot Anim_readSnapshot(const Anim *anim);
fn Anim_restoreSnapshot(Anim *anim, const AnimSnapshot *snap);

/** Thread-safe convenience queries */
AnimState Anim_state(const Anim *anim);
bool Anim_isRunning(const Anim *anim);
f32 Anim_progress(const Anim *anim);
f32 Anim_value(const Anim *anim);
f32 Anim_velocity(const Anim *anim);
u32 Anim_colorValue(const Anim *anim);
vec2f Anim_vec2Value(const Anim *anim);
vec3f Anim_vec3Value(const Anim *anim);
CurveKind Anim_curveKind(const Anim *anim);
CurveDir Anim_curveDir(const Anim *anim);
f32 Anim_duration(const Anim *anim);

#endif
