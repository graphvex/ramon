#ifndef RAMON_ANIM_ANIM_INTERNAL_H
#define RAMON_ANIM_ANIM_INTERNAL_H

#include "anim/anim.h"
#include <pthread.h>

/**
 * Value representation mode of an Anim timeline.
 */
typedef enum AnimValueKind {
    ANIM_VAL_SCALAR = 0,
    ANIM_VAL_COLOR  = 1,
    ANIM_VAL_VEC2   = 2,
    ANIM_VAL_VEC3   = 3
} AnimValueKind;

/**
 * Private state of a thread-safe Anim timeline.
 *
 * pthread_mutex_t lock    - synchronizes background loop writes & main reads
 * SimLoop loop            - optional attached background SimLoop
 * i32 loopSlot            - registered slot id in SimLoop (-1 if detached)
 * AnimValueKind valKind   - scalar, RGBA8 color, vec2f, or vec3f
 * CurveKind curveKind     - curve family (NORMAL..BOUNCE)
 * CurveDir curveDir       - IN, OUT, or IN_OUT
 * bool useSpring          - true when driven by damped spring solver
 * f32 fromVal             - starting scalar
 * f32 toVal               - ending scalar
 * u32 fromRGBA            - starting RGBA8 color
 * u32 toRGBA              - ending RGBA8 color
 * vec3f fromVec           - starting vector (vec2 uses x,y)
 * vec3f toVec             - ending vector (vec2 uses x,y)
 * f32 duration            - duration in seconds
 * f32 delay               - startup delay in seconds
 * f32 elapsed             - elapsed seconds (includes delay)
 * f32 springStiffness     - spring stiffness k
 * f32 springDamping       - spring damping c
 * f32 springPos           - spring normalized position in [0, 1]
 * f32 springVel           - spring normalized velocity
 * bool loopEnabled        - true to wrap on completion
 * bool pingPong           - true to alternate direction on wrap
 * bool reversed           - true when moving backward to start
 * AnimState state         - current lifecycle state
 * AnimSnapshot snap       - latest published snapshot
 */
struct AnimData {
    pthread_mutex_t lock;
    SimLoop loop;
    i32 loopSlot;
    AnimValueKind valKind;
    CurveKind curveKind;
    CurveDir curveDir;
    bool useSpring;
    f32 fromVal;
    f32 toVal;
    u32 fromRGBA;
    u32 toRGBA;
    vec3f fromVec;
    vec3f toVec;
    f32 duration;
    f32 delay;
    f32 elapsed;
    f32 springStiffness;
    f32 springDamping;
    f32 springPos;
    f32 springVel;
    bool loopEnabled;
    bool pingPong;
    bool reversed;
    AnimState state;
    AnimSnapshot snap;
};

#endif
