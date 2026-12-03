#ifndef RAMON_KEYFRAME_KEYFRAME_H
#define RAMON_KEYFRAME_KEYFRAME_H

/**
 * ramon/keyframe/keyframe.h -- multi-stop Keyframe & Track timelines with
 * per-segment Curve (7x3), background SimLoop attachment, and TimeCache
 * backtracking/scrubbing.
 */

#include "vex.h"
#include "anim/curve.h"
#include "anim/anim.h"
#include "time/loop.h"
#include "time/cache.h"

enum {
    TRACK_MAX_KEYFRAMES = 32
};

;;CLASSNAME("Keyframe")

/**
 * Single keyframe stop on a Track.
 *
 * f32 timeSec     - timestamp in seconds
 * f32 value       - scalar value at this stop
 * u32 colorRGBA   - packed RGBA8 color at this stop
 * CurveKind curve - curve family used to interpolate into the next stop
 * CurveDir dir    - curve direction used to interpolate into the next stop
 */
typedef struct Keyframe {
    f32 timeSec;
    f32 value;
    u32 colorRGBA;
    CurveKind curve;
    CurveDir dir;
} Keyframe;

;;CLASSNAME("TrackSnapshot")

/**
 * Cached / published sample of a Track at a specific tick.
 *
 * f32 timeSec   - track playback timestamp
 * f32 value     - evaluated scalar value
 * f32 velocity  - evaluated instantaneous velocity
 * u32 colorRGBA - evaluated RGBA8 color
 * AnimState state - playback state
 */
typedef struct TrackSnapshot {
    f32 timeSec;
    f32 value;
    f32 velocity;
    u32 colorRGBA;
    AnimState state;
} TrackSnapshot;

;;CLASSNAME("Track")
CLASS(Track);

static inline Track Track_zero()
{
    Track out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

Track Track_0();
#define Track(...) CONSTRUCTOR_DISPATCH(Track, __VA_ARGS__)
fn Track_destroy(Track *track);

/** Keyframe authoring (kept sorted by timeSec) */
bool Track_addKeyframe(Track track, f32 timeSec, f32 value, u32 colorRGBA,
                       CurveKind curve, CurveDir dir);
fn Track_clearKeyframes(Track track);
u32 Track_keyframeCount(Track track);

/** Background SimLoop & TimeCache integration */
bool Track_attach(Track track, SimLoop loop);
fn Track_detach(Track track);
bool Track_enableCache(Track track, u32 maxTicks);
bool Track_backtrack(Track track, u64 tick);
u64 Track_oldestCachedTick(Track track);
u64 Track_newestCachedTick(Track track);
u32 Track_cachedCount(Track track);

/** Playback & deterministic scrub */
fn Track_setLoop(Track track, bool loop);
fn Track_setPingPong(Track track, bool pingPong);
fn Track_start(Track track);
fn Track_restart(Track track);
fn Track_pause(Track track);
fn Track_resume(Track track);
fn Track_stop(Track track);
fn Track_seek(Track track, f32 timeSec);
bool Track_step(Track track, u64 tick, f32 dtSeconds);

/** Thread-safe snapshot & queries */
TrackSnapshot Track_readSnapshot(Track track);
f32 Track_value(Track track);
f32 Track_velocity(Track track);
u32 Track_color(Track track);
f32 Track_time(Track track);
f32 Track_duration(Track track);
AnimState Track_state(Track track);

#endif
