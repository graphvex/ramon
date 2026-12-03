#include "vex.h"
#include "re/type/re_type.h"
#include "anim/anim_internal.h"
#include "nio/ramon_memory.h"

#include <math.h>
#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: Anim (graphvex/ramon/anim/anim.c)
 * ============================================================================
 * UI-agnostic, thread-safe animation timeline supporting scalar f32, lib
 * vec2f/vec3f, and RGBA8 color interpolation across all 7x3 Curve families
 * plus damped spring physics. Runs on ramon's background SimLoop thread and
 * publishes immutable AnimSnapshots for main-thread reads and TimeCache rewind.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: Anim (ramon/anim/anim.c)
 * ============================================================================
 * Background-stepped animation player with deterministic seek and snapshot
 * restore.
 *
 * --CONSTRUCTORS-------------------------
 * public   Anim_0(...)               creates idle scalar Anim public   Anim_5(...)               creates scalar Anim with curve & dir
 * public   Anim_color(...)           creates RGBA8 color Anim public   Anim_vec2(...)            creates lib vec2f Anim public   Anim_vec3(...)            creates lib vec3f Anim * --FUNCTIONS----------------------------
 * public   Anim_destroy(...)         detaches from SimLoop and frees
 * public   Anim_attach(...)          registers stepper on background SimLoop public   Anim_detach(...)          unregisters stepper from SimLoop public   Anim_step(...)            advances timeline by dtSeconds
 * public   Anim_seek(...)            scrubs timeline deterministically
 * public   Anim_readSnapshot(...)    thread-safe snapshot copy
 * public   Anim_restoreSnapshot(...) restores timeline from cached snapshot
 * ============================================================================
 */

;;GETTER
static pthread_mutex_t *anLock(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
static SimLoop anLoop(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return SimLoop_zero();

    return (*d).loop;
}

;;GETTER
static i32 anLoopSlot(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return -1;

    return (*d).loopSlot;
}

;;SETTER
static fn anSetLoopBinding(Anim a, SimLoop loop, i32 slot)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).loop = loop;
    (*d).loopSlot = slot;
}

;;SETTER
static fn anSetValKind(Anim a, AnimValueKind k)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).valKind = k;
}

;;GETTER
static CurveKind anCurveKind(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return CURVE_EASE;

    return (*d).curveKind;
}

;;GETTER
static CurveDir anCurveDir(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return CURVE_OUT;

    return (*d).curveDir;
}

;;GETTER
static bool anUseSpring(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).useSpring;
}

;;SETTER
static fn anSetCurveFields(Anim a, CurveKind k, CurveDir dir, bool spring)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).curveKind = k;
    (*d).curveDir = dir;
    (*d).useSpring = spring;
}

;;GETTER
static f32 anFromVal(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).fromVal;
}

;;GETTER
static f32 anToVal(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 1.0f;

    return (*d).toVal;
}

;;SETTER
static fn anSetScalarRange(Anim a, f32 from, f32 to)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).fromVal = from;
    (*d).toVal = to;
}

;;GETTER
static u32 anFromRGBA(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).fromRGBA;
}

;;GETTER
static u32 anToRGBA(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0u;

    return (*d).toRGBA;
}

;;SETTER
static fn anSetColorRangeFields(Anim a, u32 fromC, u32 toC)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).fromRGBA = fromC;
    (*d).toRGBA = toC;
}

;;GETTER
static vec3f anFromVec(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).fromVec;
}

;;GETTER
static vec3f anToVec(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).toVec;
}

;;SETTER
static fn anSetVecRangeFields(Anim a, vec3f fromV, vec3f toV)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).fromVec = fromV;
    (*d).toVec = toV;
}

;;GETTER
static f32 anDuration(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.5f;

    return (*d).duration;
}

;;SETTER
static fn anSetDurationField(Anim a, f32 dur)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).duration = dur;
}

;;GETTER
static f32 anDelay(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).delay;
}

;;SETTER
static fn anSetDelayField(Anim a, f32 delay)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).delay = delay;
}

;;GETTER
static f32 anElapsed(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).elapsed;
}

;;SETTER
static fn anSetElapsed(Anim a, f32 elapsed)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).elapsed = elapsed;
}

;;GETTER
static f32 anSpringK(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 180.0f;

    return (*d).springStiffness;
}

;;GETTER
static f32 anSpringC(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 14.0f;

    return (*d).springDamping;
}

;;GETTER
static f32 anSpringPos(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).springPos;
}

;;GETTER
static f32 anSpringVel(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).springVel;
}

;;SETTER
static fn anSetSpringParams(Anim a, f32 k, f32 c)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).springStiffness = k;
    (*d).springDamping = c;
}

;;SETTER
static fn anSetSpringState(Anim a, f32 pos, f32 vel)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return;

    (*d).springPos = pos;
    (*d).springVel = vel;
}

;;GETTER
static bool anLoopEnabled(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).loopEnabled;
}

;;SETTER
static fn anSetLoopEnabled(Anim a, bool loop)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).loopEnabled = loop;
}

;;GETTER
static bool anPingPong(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).pingPong;
}

;;SETTER
static fn anSetPingPongFlag(Anim a, bool pp)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).pingPong = pp;
}

;;GETTER
static bool anReversed(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).reversed;
}

;;SETTER
static fn anSetReversed(Anim a, bool rev)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).reversed = rev;
}

;;GETTER
static AnimState anState(Anim a)
{
    AnimData *d = a.pointer;
    if (!d || d == FREED)
        return ANIM_STATE_IDLE;

    return (*d).state;
}

;;SETTER
static fn anSetState(Anim a, AnimState st)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).state = st;
}

;;GETTER
static AnimSnapshot anSnap(Anim a)
{
    AnimData *d = a.pointer;
    AnimSnapshot empty;
    memset(&empty, 0, sizeof(AnimSnapshot));
    if (!d || d == FREED)
        return empty;

    return (*d).snap;
}

;;SETTER
static fn anSetSnap(Anim a, AnimSnapshot snap)
{
    AnimData *d = a.pointer;
    if (d && d != FREED)
        (*d).snap = snap;
}

;;GETTER
static f32 snapElapsed(const AnimSnapshot *s)
{
    return s ? (*s).elapsed : 0.0f;
}

;;GETTER
static f32 snapProgress(const AnimSnapshot *s)
{
    return s ? (*s).progress : 0.0f;
}

;;GETTER
static f32 snapValue(const AnimSnapshot *s)
{
    return s ? (*s).value : 0.0f;
}

;;GETTER
static f32 snapVelocity(const AnimSnapshot *s)
{
    return s ? (*s).velocity : 0.0f;
}

;;GETTER
static vec3f snapVec(const AnimSnapshot *s)
{
    return s ? (*s).vec : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static u32 snapColor(const AnimSnapshot *s)
{
    return s ? (*s).colorRGBA : 0u;
}

;;GETTER
static AnimState snapState(const AnimSnapshot *s)
{
    return s ? (*s).state : ANIM_STATE_IDLE;
}

;;SETTER
static fn snapSetAll(AnimSnapshot *s, f32 elapsed, f32 progress, f32 value,
                     f32 velocity, vec3f v, u32 colorRGBA, AnimState state)
{
    if (!s)
        return;

    (*s).elapsed = elapsed;
    (*s).progress = progress;
    (*s).value = value;
    (*s).velocity = velocity;
    (*s).vec = v;
    (*s).colorRGBA = colorRGBA;
    (*s).state = state;
}

static fn publishLocked(Anim a, f32 progress, f32 eased, f32 velNorm)
{
    f32 from = anFromVal(a);
    f32 to = anToVal(a);
    f32 val = from + (to - from) * eased;
    f32 dur = anDuration(a);
    f32 vel = dur > 0.0001f ? ((to - from) * velNorm / dur) : 0.0f;
    u32 col = Curve_lerpRGBA(anFromRGBA(a), anToRGBA(a), eased);
    vec3f vec = Curve_lerpVec3(anFromVec(a), anToVec(a), eased);

    AnimSnapshot snap;
    memset(&snap, 0, sizeof(AnimSnapshot));
    snapSetAll(&snap, anElapsed(a), progress, val, vel, vec, col, anState(a));
    anSetSnap(a, snap);
}

static bool animLoopStep([[maybe_unused]] u64 tick, f32 dtSeconds, any ud)
{
    AnimData *ad = (AnimData*) ud;
    if (!ad || ad == FREED)
        return false;
    Anim a = Anim_zero();
    a.id = TYPE_BYTE_ARRAY;
    a.pointer = ad;
    return Anim_step(a, dtSeconds);
}

static fn wakeIfAttached(Anim a)
{
    SimLoop loop = anLoop(a);
    if (loop.pointer && loop.pointer != FREED)
        SimLoop_wake(loop);
}

;;CONSTRUCTOR
Anim Anim_5(f32 from, f32 to, f32 durationSec, CurveKind kind, CurveDir dir)
{
    AnimData *d = (AnimData*) MemoryArena_alloc(Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(AnimData));
    if (!d)
        return Anim_zero();

    memset(d, 0, sizeof(AnimData));
    Anim a = Anim_zero();
    a.id = TYPE_BYTE_ARRAY;
    a.pointer = d;
    pthread_mutex_init(anLock(a), nullptr);
    anSetLoopBinding(a, SimLoop_zero(), -1);
    anSetValKind(a, ANIM_VAL_SCALAR);
    anSetCurveFields(a, kind, dir, false);
    anSetScalarRange(a, from, to);
    anSetColorRangeFields(a, 0xFFFFFFFFu, 0xFFFFFFFFu);
    anSetVecRangeFields(a, vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 0.0f, 0.0f));
    anSetDurationField(a, durationSec > 0.001f ? durationSec : 0.001f);
    anSetDelayField(a, 0.0f);
    anSetElapsed(a, 0.0f);
    anSetSpringParams(a, 180.0f, 14.0f);
    anSetSpringState(a, 0.0f, 0.0f);
    anSetState(a, ANIM_STATE_IDLE);
    publishLocked(a, 0.0f, 0.0f, 0.0f);
    return a;
}

;;CONSTRUCTOR
Anim Anim_0()
{
    return Anim_5(0.0f, 1.0f, 0.5f, CURVE_EASE, CURVE_OUT);
}

Anim Anim_color(u32 fromRGBA, u32 toRGBA, f32 durationSec,
                 CurveKind kind, CurveDir dir)
{
    Anim a = Anim_5(0.0f, 1.0f, durationSec, kind, dir);
    if (!a.pointer)
        return Anim_zero();

    pthread_mutex_lock(anLock(a));
    anSetValKind(a, ANIM_VAL_COLOR);
    anSetColorRangeFields(a, fromRGBA, toRGBA);
    publishLocked(a, 0.0f, 0.0f, 0.0f);
    pthread_mutex_unlock(anLock(a));
    return a;
}

Anim Anim_vec2(vec2f from, vec2f to, f32 durationSec,
                CurveKind kind, CurveDir dir)
{
    Anim a = Anim_5(0.0f, 1.0f, durationSec, kind, dir);
    if (!a.pointer)
        return Anim_zero();

    pthread_mutex_lock(anLock(a));
    anSetValKind(a, ANIM_VAL_VEC2);
    anSetVecRangeFields(a,
                        vec3f(vec2f_x(from), vec2f_y(from), 0.0f),
                        vec3f(vec2f_x(to), vec2f_y(to), 0.0f));
    publishLocked(a, 0.0f, 0.0f, 0.0f);
    pthread_mutex_unlock(anLock(a));
    return a;
}

Anim Anim_vec3(vec3f from, vec3f to, f32 durationSec,
                CurveKind kind, CurveDir dir)
{
    Anim a = Anim_5(0.0f, 1.0f, durationSec, kind, dir);
    if (!a.pointer)
        return Anim_zero();

    pthread_mutex_lock(anLock(a));
    anSetValKind(a, ANIM_VAL_VEC3);
    anSetVecRangeFields(a, from, to);
    publishLocked(a, 0.0f, 0.0f, 0.0f);
    pthread_mutex_unlock(anLock(a));
    return a;
}

;;DECONSTRUCT
fn Anim_destroy(Anim *anim)
{
    if (!anim)
        return;

    Anim h = *anim;
    if (!h.pointer || h.pointer == FREED)
        return;

    Anim_detach(*anim);
    pthread_mutex_destroy(anLock(*anim));
    (discard) Object_free(*anim);
}

bool Anim_attach(Anim anim, SimLoop loop)
{
    if (!anim.pointer || anim.pointer == FREED || !loop.pointer || loop.pointer == FREED)
        return false;

    Anim_detach(anim);
    i32 slot = SimLoop_register(loop, animLoopStep, anim.pointer);
    if (slot < 0)
        return false;

    pthread_mutex_lock(anLock(anim));
    anSetLoopBinding(anim, loop, slot);
    pthread_mutex_unlock(anLock(anim));
    return true;
}

fn Anim_detach(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    SimLoop loop = anLoop(anim);
    i32 slot = anLoopSlot(anim);
    anSetLoopBinding(anim, SimLoop_zero(), -1);
    pthread_mutex_unlock(anLock(anim));

    if (loop.pointer && loop.pointer != FREED && slot >= 0)
        SimLoop_unregister(loop, slot);
}

fn Anim_setRange(Anim anim, f32 from, f32 to)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetScalarRange(anim, from, to);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setColorRange(Anim anim, u32 fromRGBA, u32 toRGBA)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetColorRangeFields(anim, fromRGBA, toRGBA);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setVec2Range(Anim anim, vec2f from, vec2f to)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetVecRangeFields(anim,
                        vec3f(vec2f_x(from), vec2f_y(from), 0.0f),
                        vec3f(vec2f_x(to), vec2f_y(to), 0.0f));
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setVec3Range(Anim anim, vec3f from, vec3f to)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetVecRangeFields(anim, from, to);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setDuration(Anim anim, f32 durationSec)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetDurationField(anim, durationSec > 0.001f ? durationSec : 0.001f);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setDelay(Anim anim, f32 delaySec)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetDelayField(anim, delaySec > 0.0f ? delaySec : 0.0f);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setCurve(Anim anim, CurveKind kind, CurveDir dir)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetCurveFields(anim, kind, dir, false);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setSpring(Anim anim, f32 stiffness, f32 damping)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetCurveFields(anim, anCurveKind(anim), anCurveDir(anim), true);
    anSetSpringParams(anim, stiffness > 1.0f ? stiffness : 1.0f,
                      damping > 0.1f ? damping : 0.1f);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setLoop(Anim anim, bool loop)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetLoopEnabled(anim, loop);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_setPingPong(Anim anim, bool pingPong)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetPingPongFlag(anim, pingPong);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_start(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetElapsed(anim, 0.0f);
    anSetReversed(anim, false);
    anSetSpringState(anim, 0.0f, 0.0f);
    anSetState(anim, ANIM_STATE_RUNNING);
    publishLocked(anim, 0.0f, 0.0f, 0.0f);
    pthread_mutex_unlock(anLock(anim));
    wakeIfAttached(anim);
}

fn Anim_restart(Anim anim)
{
    Anim_start(anim);
}

fn Anim_pause(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    if (anState(anim) == ANIM_STATE_RUNNING) {
        anSetState(anim, ANIM_STATE_PAUSED);
        AnimSnapshot s = anSnap(anim);
        snapSetAll(&s, snapElapsed(&s), snapProgress(&s), snapValue(&s),
                   0.0f, snapVec(&s), snapColor(&s), ANIM_STATE_PAUSED);
        anSetSnap(anim, s);
    }
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_resume(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    if (anState(anim) == ANIM_STATE_PAUSED)
        anSetState(anim, ANIM_STATE_RUNNING);
    pthread_mutex_unlock(anLock(anim));
    wakeIfAttached(anim);
}

fn Anim_stop(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetState(anim, ANIM_STATE_IDLE);
    anSetElapsed(anim, 0.0f);
    anSetSpringState(anim, 0.0f, 0.0f);
    publishLocked(anim, 0.0f, 0.0f, 0.0f);
    pthread_mutex_unlock(anLock(anim));
}

fn Anim_reverse(Anim anim)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    bool nextRev = !anReversed(anim);
    anSetReversed(anim, nextRev);
    if (anState(anim) == ANIM_STATE_FINISHED || anState(anim) == ANIM_STATE_IDLE) {
        anSetElapsed(anim, anDelay(anim));
        anSetSpringState(anim, nextRev ? 1.0f : 0.0f, 0.0f);
    } else {
        f32 dur = anDuration(anim);
        f32 local = anElapsed(anim) - anDelay(anim);
        if (local < 0.0f)
            local = 0.0f;
        if (local > dur)
            local = dur;
        anSetElapsed(anim, anDelay(anim) + (dur - local));
    }
    anSetState(anim, ANIM_STATE_RUNNING);
    pthread_mutex_unlock(anLock(anim));
    wakeIfAttached(anim);
}

fn Anim_seek(Anim anim, f32 timeSec)
{
    if (!anim.pointer || anim.pointer == FREED)
        return;

    pthread_mutex_lock(anLock(anim));
    f32 clamped = (f32_isNan(timeSec) || timeSec < 0.0f) ? 0.0f : timeSec;
    f32 delay = anDelay(anim);
    f32 dur = anDuration(anim);
    anSetElapsed(anim, clamped);

    f32 local = clamped - delay;
    if (local <= 0.0f) {
        f32 p = anReversed(anim) ? 1.0f : 0.0f;
        publishLocked(anim, p, p, 0.0f);
        pthread_mutex_unlock(anLock(anim));
        return;
    }

    f32 rawT = local / dur;
    if (rawT > 1.0f)
        rawT = 1.0f;
    f32 p = anReversed(anim) ? (1.0f - rawT) : rawT;
    f32 eased = Curve_eval(anCurveKind(anim), anCurveDir(anim), p);
    f32 velNorm = Curve_vel(anCurveKind(anim), anCurveDir(anim), p);
    if (anReversed(anim))
        velNorm = -velNorm;
    publishLocked(anim, p, eased, velNorm);
    pthread_mutex_unlock(anLock(anim));
}

bool Anim_step(Anim anim, f32 dtSeconds)
{
    if (!anim.pointer || anim.pointer == FREED)
        return false;

    pthread_mutex_lock(anLock(anim));
    if (anState(anim) != ANIM_STATE_RUNNING) {
        pthread_mutex_unlock(anLock(anim));
        return false;
    }

    f32 dt = f32_clamp(dtSeconds, 0.0f, 0.1f);

    f32 elapsed = anElapsed(anim) + dt;
    anSetElapsed(anim, elapsed);

    f32 delay = anDelay(anim);
    if (elapsed < delay) {
        f32 p0 = anReversed(anim) ? 1.0f : 0.0f;
        publishLocked(anim, p0, p0, 0.0f);
        pthread_mutex_unlock(anLock(anim));
        return true;
    }

    if (anUseSpring(anim)) {
        f32 target = anReversed(anim) ? 0.0f : 1.0f;
        f32 pos = anSpringPos(anim);
        f32 vel = anSpringVel(anim);
        f32 k = anSpringK(anim);
        f32 c = anSpringC(anim);

        f32 subDt = dt * 0.5f;
        for (u32 s = 0u; s < 2u; s++) {
            f32 acc = -k * (pos - target) - c * vel;
            vel += acc * subDt;
            pos += vel * subDt;
        }
        anSetSpringState(anim, pos, vel);

        f32 dist = pos - target;
        if (dist < 0.0f)
            dist = -dist;
        f32 spd = vel < 0.0f ? -vel : vel;
        if (dist < 0.001f && spd < 0.005f) {
            anSetSpringState(anim, target, 0.0f);
            if (anPingPong(anim) || anLoopEnabled(anim)) {
                if (anPingPong(anim))
                    anSetReversed(anim, !anReversed(anim));
                else
                    anSetSpringState(anim, anReversed(anim) ? 1.0f : 0.0f, 0.0f);
                publishLocked(anim, target, target, 0.0f);
                pthread_mutex_unlock(anLock(anim));
                return true;
            }
            anSetState(anim, ANIM_STATE_FINISHED);
            publishLocked(anim, target, target, 0.0f);
            pthread_mutex_unlock(anLock(anim));
            return false;
        }

        publishLocked(anim, pos, pos, vel * anDuration(anim));
        pthread_mutex_unlock(anLock(anim));
        return true;
    }

    f32 dur = anDuration(anim);
    f32 local = elapsed - delay;
    f32 rawT = local / dur;
    bool done = false;

    if (rawT >= 1.0f) {
        if (anPingPong(anim)) {
            rawT = fmodf(local, dur) / dur;
            anSetReversed(anim, !anReversed(anim));
            anSetElapsed(anim, delay + rawT * dur);
        } else if (anLoopEnabled(anim)) {
            rawT = fmodf(local, dur) / dur;
            anSetElapsed(anim, delay + rawT * dur);
        } else {
            rawT = 1.0f;
            done = true;
        }
    }

    f32 p = anReversed(anim) ? (1.0f - rawT) : rawT;
    f32 eased = Curve_eval(anCurveKind(anim), anCurveDir(anim), p);
    f32 velNorm = done ? 0.0f : Curve_vel(anCurveKind(anim), anCurveDir(anim), p);
    if (anReversed(anim))
        velNorm = -velNorm;

    if (done)
        anSetState(anim, ANIM_STATE_FINISHED);

    publishLocked(anim, p, eased, velNorm);
    pthread_mutex_unlock(anLock(anim));
    return !done;
}

AnimSnapshot Anim_readSnapshot(Anim anim)
{
    AnimSnapshot out;
    memset(&out, 0, sizeof(AnimSnapshot));
    if (!anim.pointer || anim.pointer == FREED)
        return out;

    pthread_mutex_lock(anLock(anim));
    out = anSnap(anim);
    pthread_mutex_unlock(anLock(anim));
    return out;
}

fn Anim_restoreSnapshot(Anim anim, const AnimSnapshot *snap)
{
    if (!anim.pointer || anim.pointer == FREED || !snap)
        return;

    pthread_mutex_lock(anLock(anim));
    anSetElapsed(anim, snapElapsed(snap));
    anSetState(anim, snapState(snap));
    anSetSnap(anim, *snap);
    pthread_mutex_unlock(anLock(anim));
}

AnimState Anim_state(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapState(&s);
}

bool Anim_isRunning(Anim anim)
{
    return Anim_state(anim) == ANIM_STATE_RUNNING;
}

f32 Anim_progress(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapProgress(&s);
}

f32 Anim_value(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapValue(&s);
}

f32 Anim_velocity(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapVelocity(&s);
}

u32 Anim_colorValue(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapColor(&s);
}

vec2f Anim_vec2Value(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    vec3f v = snapVec(&s);
    return vec2f(vec3f_x(v), vec3f_y(v));
}

vec3f Anim_vec3Value(Anim anim)
{
    AnimSnapshot s = Anim_readSnapshot(anim);
    return snapVec(&s);
}

CurveKind Anim_curveKind(Anim anim)
{
    return anCurveKind(anim);
}

CurveDir Anim_curveDir(Anim anim)
{
    return anCurveDir(anim);
}

f32 Anim_duration(Anim anim)
{
    return anDuration(anim);
}
