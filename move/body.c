#include "vex.h"
#include "move/body_internal.h"
#include "nio/ramon_memory.h"

#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: Body (graphvex/ramon/move/body.c)
 * ============================================================================
 * 2D/3D rigid body supporting STATIC, KINEMATIC, and DYNAMIC motion modes,
 * semi-implicit Euler integration, impulse response, automatic sleep at rest,
 * and thread-safe BodySnapshot publishing for UI and 3D renderers.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: Body (ramon/move/body.c)
 * ============================================================================
 * Arena-allocated physics body with mutex-guarded state and immutable
 * BodySnapshot reads.
 *
 * --CONSTRUCTORS-------------------------
 * public   Body_static(...)          immovable body (invMass = 0)
 * public   Body_kinematic(...)       animation-driven body (invMass = 0)
 * public   Body_dynamic(...)         force/gravity-driven body
 *
 * --FUNCTIONS----------------------------
 * public   Body_destroy(...)         destroys mutex and frees Body
 * public   Body_applyForce(...)      accumulates force for next step
 * public   Body_applyImpulse(...)    applies instantaneous velocity delta
 * public   Body_wake(...)            wakes sleeping body
 * public   Body_readSnapshot(...)    thread-safe snapshot copy
 * ============================================================================
 */

static const f32 BODY_SLEEP_SPEED_SQ = 16.0f;
static const f32 BODY_SLEEP_DELAY_SEC = 0.40f;

;;GETTER
static pthread_mutex_t *bdLock(Body *b)
{
    return b ? &(*b).lock : nullptr;
}

;;GETTER
static BodyKind bdKind(const Body *b)
{
    return b ? (*b).kind : BODY_STATIC;
}

;;GETTER
static Bound bdBound(const Body *b)
{
    Bound empty;
    memset(&empty, 0, sizeof(Bound));
    return b ? (*b).bound : empty;
}

;;SETTER
static fn bdSetBound(Body *b, Bound bnd)
{
    if (b)
        (*b).bound = bnd;
}

;;GETTER
static vec3f bdPos(const Body *b)
{
    return b ? (*b).position : vec3f(0.0f, 0.0f, 0.0f);
}

;;SETTER
static fn bdSetPos(Body *b, vec3f pos)
{
    if (b)
        (*b).position = pos;
}

;;GETTER
static vec3f bdVel(const Body *b)
{
    return b ? (*b).velocity : vec3f(0.0f, 0.0f, 0.0f);
}

;;SETTER
static fn bdSetVel(Body *b, vec3f vel)
{
    if (b)
        (*b).velocity = vel;
}

;;GETTER
static vec3f bdForce(const Body *b)
{
    return b ? (*b).forceAccum : vec3f(0.0f, 0.0f, 0.0f);
}

;;SETTER
static fn bdSetForce(Body *b, vec3f f)
{
    if (b)
        (*b).forceAccum = f;
}

;;GETTER
static f32 bdMass(const Body *b)
{
    return b ? (*b).mass : 0.0f;
}

;;GETTER
static f32 bdInvMass(const Body *b)
{
    return b ? (*b).invMass : 0.0f;
}

;;GETTER
static f32 bdRestitution(const Body *b)
{
    return b ? (*b).restitution : 0.0f;
}

;;SETTER
static fn bdSetRestitutionField(Body *b, f32 r)
{
    if (b)
        (*b).restitution = r;
}

;;GETTER
static f32 bdFriction(const Body *b)
{
    return b ? (*b).friction : 0.0f;
}

;;SETTER
static fn bdSetFrictionField(Body *b, f32 f)
{
    if (b)
        (*b).friction = f;
}

;;GETTER
static f32 bdSleepTimer(const Body *b)
{
    return b ? (*b).sleepTimer : 0.0f;
}

;;SETTER
static fn bdSetSleepState(Body *b, bool sleeping, f32 timer)
{
    if (!b)
        return;

    (*b).sleeping = sleeping;
    (*b).sleepTimer = timer;
}

;;GETTER
static bool bdSleeping(const Body *b)
{
    return b ? (*b).sleeping : true;
}

;;GETTER
static bool bdIs2D(const Body *b)
{
    return b ? (*b).is2D : false;
}

;;SETTER
static fn bdSetIs2D(Body *b, bool is2D)
{
    if (b)
        (*b).is2D = is2D;
}

;;GETTER
static BodySnapshot bdSnap(const Body *b)
{
    BodySnapshot empty;
    memset(&empty, 0, sizeof(BodySnapshot));
    return b ? (*b).snap : empty;
}

;;SETTER
static fn bdSetSnap(Body *b, BodySnapshot s)
{
    if (b)
        (*b).snap = s;
}

;;SETTER
static fn bdInitCore(Body *b, BodyKind kind, vec3f pos, f32 mass, Bound bound)
{
    if (!b)
        return;

    (*b).kind = kind;
    (*b).position = pos;
    (*b).velocity = vec3f(0.0f, 0.0f, 0.0f);
    (*b).forceAccum = vec3f(0.0f, 0.0f, 0.0f);
    (*b).bound = bound;
    f32 m = kind == BODY_DYNAMIC ? (mass > 0.001f ? mass : 1.0f) : 0.0f;
    (*b).mass = m;
    (*b).invMass = m > 0.0f ? (1.0f / m) : 0.0f;
    (*b).restitution = 0.55f;
    (*b).friction = 0.15f;
    (*b).sleepTimer = 0.0f;
    (*b).is2D = (Bound_kind(bound) == BOUND_CIRCLE || Bound_kind(bound) == BOUND_AABB2D);
    (*b).sleeping = (kind == BODY_STATIC);
}

;;SETTER
static fn snapSet(BodySnapshot *s, vec3f pos, vec3f vel, bool sleeping)
{
    if (!s)
        return;

    (*s).position = pos;
    (*s).velocity = vel;
    (*s).sleeping = sleeping;
}

;;GETTER
static vec3f snapPos(const BodySnapshot *s)
{
    return s ? (*s).position : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static vec3f snapVel(const BodySnapshot *s)
{
    return s ? (*s).velocity : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
static bool snapSleeping(const BodySnapshot *s)
{
    return s ? (*s).sleeping : true;
}

static fn publishLocked(Body *b)
{
    BodySnapshot s;
    memset(&s, 0, sizeof(BodySnapshot));
    snapSet(&s, bdPos(b), bdVel(b), bdSleeping(b));
    bdSetSnap(b, s);
}

static Body *bodyAlloc(BodyKind kind, vec3f pos, f32 mass, Bound bound)
{
    Body *b = (Body*) MemoryArena_alloc(Ramon_arena(), 0, sizeof(Body));
    if (!b)
        return nullptr;

    memset(b, 0, sizeof(Body));
    pthread_mutex_init(bdLock(b), nullptr);
    bdInitCore(b, kind, pos, mass, bound);
    publishLocked(b);
    return b;
}

Body *Body_static(vec3f position, Bound bound)
{
    return bodyAlloc(BODY_STATIC, position, 0.0f, bound);
}

Body *Body_kinematic(vec3f position, Bound bound)
{
    return bodyAlloc(BODY_KINEMATIC, position, 0.0f, bound);
}

Body *Body_dynamic(vec3f position, f32 mass, Bound bound)
{
    return bodyAlloc(BODY_DYNAMIC, position, mass, bound);
}

;;DECONSTRUCT
fn Body_destroy(Body *body)
{
    if (!body)
        return;

    pthread_mutex_destroy(bdLock(body));
    MemoryArena_free(Ramon_arena(), body);
}

fn Body_set2D(Body *body, bool is2D)
{
    if (!body)
        return;

    pthread_mutex_lock(bdLock(body));
    bdSetIs2D(body, is2D);
    if (is2D) {
        vec3f p = bdPos(body);
        vec3f v = bdVel(body);
        vec3f_setZ(&p, 0.0f);
        vec3f_setZ(&v, 0.0f);
        bdSetPos(body, p);
        bdSetVel(body, v);
        publishLocked(body);
    }
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setPosition(Body *body, vec3f position)
{
    if (!body)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&position, 0.0f);
    bdSetPos(body, position);
    if (bdKind(body) != BODY_STATIC)
        bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setVelocity(Body *body, vec3f velocity)
{
    if (!body || bdKind(body) == BODY_STATIC)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&velocity, 0.0f);
    bdSetVel(body, velocity);
    bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_applyForce(Body *body, vec3f force)
{
    if (!body || bdKind(body) != BODY_DYNAMIC)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&force, 0.0f);
    bdSetForce(body, vec3f_add(bdForce(body), force));
    bdSetSleepState(body, false, 0.0f);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_applyImpulse(Body *body, vec3f impulse)
{
    if (!body || bdKind(body) != BODY_DYNAMIC)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&impulse, 0.0f);
    vec3f dv = vec3f_scale(impulse, bdInvMass(body));
    bdSetVel(body, vec3f_add(bdVel(body), dv));
    bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setRestitution(Body *body, f32 restitution)
{
    if (!body)
        return;

    f32 r = restitution < 0.0f ? 0.0f : (restitution > 1.0f ? 1.0f : restitution);
    pthread_mutex_lock(bdLock(body));
    bdSetRestitutionField(body, r);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setFriction(Body *body, f32 friction)
{
    if (!body)
        return;

    f32 f = friction < 0.0f ? 0.0f : (friction > 1.0f ? 1.0f : friction);
    pthread_mutex_lock(bdLock(body));
    bdSetFrictionField(body, f);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setBound(Body *body, Bound bound)
{
    if (!body)
        return;

    pthread_mutex_lock(bdLock(body));
    bdSetBound(body, bound);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_wake(Body *body)
{
    if (!body || bdKind(body) == BODY_STATIC)
        return;

    pthread_mutex_lock(bdLock(body));
    bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_internalStepPrep(Body *b, vec3f fieldAccel, f32 dt)
{
    if (!b || bdKind(b) == BODY_STATIC || bdSleeping(b))
        return;

    pthread_mutex_lock(bdLock(b));
    if (bdKind(b) == BODY_DYNAMIC) {
        vec3f extAccel = vec3f_scale(bdForce(b), bdInvMass(b));
        vec3f totalAccel = vec3f_add(fieldAccel, extAccel);
        if (bdIs2D(b))
            vec3f_setZ(&totalAccel, 0.0f);
        vec3f vel = vec3f_add(bdVel(b), vec3f_scale(totalAccel, dt));
        vec3f pos = vec3f_add(bdPos(b), vec3f_scale(vel, dt));
        if (bdIs2D(b)) {
            vec3f_setZ(&vel, 0.0f);
            vec3f_setZ(&pos, 0.0f);
        }
        bdSetVel(b, vel);
        bdSetPos(b, pos);
        bdSetForce(b, vec3f(0.0f, 0.0f, 0.0f));
    } else if (bdKind(b) == BODY_KINEMATIC) {
        vec3f pos = vec3f_add(bdPos(b), vec3f_scale(bdVel(b), dt));
        if (bdIs2D(b))
            vec3f_setZ(&pos, 0.0f);
        bdSetPos(b, pos);
    }
    pthread_mutex_unlock(bdLock(b));
}

fn Body_internalApplyCorrection(Body *b, vec3f posDelta, vec3f velDelta)
{
    if (!b || bdKind(b) != BODY_DYNAMIC)
        return;

    pthread_mutex_lock(bdLock(b));
    vec3f pos = vec3f_add(bdPos(b), posDelta);
    vec3f vel = vec3f_add(bdVel(b), velDelta);
    if (bdIs2D(b)) {
        vec3f_setZ(&pos, 0.0f);
        vec3f_setZ(&vel, 0.0f);
    }
    bdSetPos(b, pos);
    bdSetVel(b, vel);
    pthread_mutex_unlock(bdLock(b));
}

fn Body_internalUpdateSleep(Body *b, f32 dt)
{
    if (!b || bdKind(b) != BODY_DYNAMIC)
        return;

    pthread_mutex_lock(bdLock(b));
    f32 spdSq = vec3f_lengthSquared(bdVel(b));
    if (spdSq < BODY_SLEEP_SPEED_SQ) {
        f32 t = bdSleepTimer(b) + dt;
        if (t >= BODY_SLEEP_DELAY_SEC) {
            bdSetVel(b, vec3f(0.0f, 0.0f, 0.0f));
            bdSetSleepState(b, true, t);
        } else {
            bdSetSleepState(b, false, t);
        }
    } else {
        bdSetSleepState(b, false, 0.0f);
    }
    pthread_mutex_unlock(bdLock(b));
}

fn Body_internalPublish(Body *b)
{
    if (!b)
        return;

    pthread_mutex_lock(bdLock(b));
    publishLocked(b);
    pthread_mutex_unlock(bdLock(b));
}

fn Body_internalRestore(Body *b, const BodySnapshot *snap)
{
    if (!b || !snap)
        return;

    pthread_mutex_lock(bdLock(b));
    bdSetPos(b, snapPos(snap));
    bdSetVel(b, snapVel(snap));
    bdSetSleepState(b, snapSleeping(snap), 0.0f);
    bdSetForce(b, vec3f(0.0f, 0.0f, 0.0f));
    publishLocked(b);
    pthread_mutex_unlock(bdLock(b));
}

BodySnapshot Body_readSnapshot(const Body *body)
{
    BodySnapshot out;
    memset(&out, 0, sizeof(BodySnapshot));
    if (!body)
        return out;

    Body *mut = (Body*) body;
    pthread_mutex_lock(bdLock(mut));
    out = bdSnap(body);
    pthread_mutex_unlock(bdLock(mut));
    return out;
}

vec3f Body_position(const Body *body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapPos(&s);
}

vec3f Body_velocity(const Body *body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapVel(&s);
}

bool Body_isSleeping(const Body *body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapSleeping(&s);
}

bool Body_is2D(const Body *body)
{
    return bdIs2D(body);
}

BodyKind Body_kind(const Body *body)
{
    return bdKind(body);
}

Bound Body_bound(const Body *body)
{
    return bdBound(body);
}

f32 Body_mass(const Body *body)
{
    return bdMass(body);
}

f32 Body_invMass(const Body *body)
{
    return bdInvMass(body);
}

f32 Body_restitution(const Body *body)
{
    return bdRestitution(body);
}

f32 Body_friction(const Body *body)
{
    return bdFriction(body);
}
