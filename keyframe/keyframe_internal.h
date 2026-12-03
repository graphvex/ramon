#ifndef RAMON_KEYFRAME_KEYFRAME_INTERNAL_H
#define RAMON_KEYFRAME_KEYFRAME_INTERNAL_H

#include "keyframe/keyframe.h"
#include <pthread.h>

/**
 * Private state of a multi-stop Keyframe Track.
 *
 * pthread_mutex_t lock                  - guards track edits & background ticks
 * SimLoop loop                          - optional attached background SimLoop
 * i32 loopSlot                          - registered slot id (-1 if detached)
 * TimeCache cache                       - optional tick-indexed backtrack cache
 * Keyframe keys[TRACK_MAX_KEYFRAMES]    - sorted keyframe stops
 * u32 keyCount                          - number of valid stops
 * f32 currentTime                       - current playback time in seconds
 * bool loopEnabled                      - true to wrap at end
 * bool pingPong                         - true to bounce at ends
 * bool reversed                         - true when stepping backward
 * AnimState state                       - lifecycle state
 * TrackSnapshot snap                    - latest published snapshot
 */
struct TrackData {
    pthread_mutex_t lock;
    SimLoop loop;
    i32 loopSlot;
    TimeCache cache;
    Keyframe keys[TRACK_MAX_KEYFRAMES];
    u32 keyCount;
    f32 currentTime;
    bool loopEnabled;
    bool pingPong;
    bool reversed;
    AnimState state;
    TrackSnapshot snap;
};

#endif
