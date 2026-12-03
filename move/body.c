#include "vex.h"
#include "re/type/re_type.h"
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

private readonly f32 BODY_SLEEP_SPEED_SQ = 16.0f;
private readonly f32 BODY_SLEEP_DELAY_SEC = 0.40f;

;;GETTER
private pthread_mutex_t *bdLock(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return nullptr;

    return &(*d).lock;
}

;;GETTER
private BodyKind bdKind(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return BODY_STATIC;

    return (*d).kind;
}

;;GETTER
private Bound bdBound(Body b)
{
    Bound empty;
    memset(&empty, 0, sizeof(Bound));
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return empty;

    return (*d).bound;
}

;;SETTER
private fn bdSetBound(Body b, Bound bnd)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).bound = bnd;
}

;;GETTER
private vec3f bdPos(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).position;
}

;;SETTER
private fn bdSetPos(Body b, vec3f pos)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).position = pos;
}

;;GETTER
private vec3f bdVel(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).velocity;
}

;;SETTER
private fn bdSetVel(Body b, vec3f vel)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).velocity = vel;
}

;;GETTER
private vec3f bdForce(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return vec3f(0.0f, 0.0f, 0.0f);

    return (*d).forceAccum;
}

;;SETTER
private fn bdSetForce(Body b, vec3f f)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).forceAccum = f;
}

;;GETTER
private f32 bdMass(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).mass;
}

;;GETTER
private f32 bdInvMass(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).invMass;
}

;;GETTER
private f32 bdRestitution(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).restitution;
}

;;SETTER
private fn bdSetRestitutionField(Body b, f32 r)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).restitution = r;
}

;;GETTER
private f32 bdFriction(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).friction;
}

;;SETTER
private fn bdSetFrictionField(Body b, f32 f)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).friction = f;
}

;;GETTER
private f32 bdSleepTimer(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return 0.0f;

    return (*d).sleepTimer;
}

;;SETTER
private fn bdSetSleepState(Body b, bool sleeping, f32 timer)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).sleeping = sleeping;
    (*d).sleepTimer = timer;
}

;;GETTER
private bool bdSleeping(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return true;

    return (*d).sleeping;
}

;;GETTER
private bool bdIs2D(Body b)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return false;

    return (*d).is2D;
}

;;SETTER
private fn bdSetIs2D(Body b, bool is2D)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).is2D = is2D;
}

;;GETTER
private BodySnapshot bdSnap(Body b)
{
    BodySnapshot empty;
    memset(&empty, 0, sizeof(BodySnapshot));
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return empty;

    return (*d).snap;
}

;;SETTER
private fn bdSetSnap(Body b, BodySnapshot s)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).snap = s;
}

;;SETTER
private fn bdInitCore(Body b, BodyKind kind, vec3f pos, f32 mass, Bound bound)
{
    BodyData *d = b.pointer;
    if (!d || d == FREED)
        return;

    (*d).kind = kind;
    (*d).position = pos;
    (*d).velocity = vec3f(0.0f, 0.0f, 0.0f);
    (*d).forceAccum = vec3f(0.0f, 0.0f, 0.0f);
    (*d).bound = bound;
    f32 m = kind == BODY_DYNAMIC ? (mass > 0.001f ? mass : 1.0f) : 0.0f;
    (*d).mass = m;
    (*d).invMass = m > 0.0f ? (1.0f / m) : 0.0f;
    (*d).restitution = 0.55f;
    (*d).friction = 0.15f;
    (*d).sleepTimer = 0.0f;
    (*d).is2D = (Bound_kind(bound) == BOUND_CIRCLE || Bound_kind(bound) == BOUND_AABB2D);
    (*d).sleeping = (kind == BODY_STATIC);
}

;;SETTER
private fn snapSet(BodySnapshot *s, vec3f pos, vec3f vel, bool sleeping)
{
    if (!s)
        return;

    (*s).position = pos;
    (*s).velocity = vel;
    (*s).sleeping = sleeping;
}

;;GETTER
private vec3f snapPos(const BodySnapshot *s)
{
    return s ? (*s).position : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
private vec3f snapVel(const BodySnapshot *s)
{
    return s ? (*s).velocity : vec3f(0.0f, 0.0f, 0.0f);
}

;;GETTER
private bool snapSleeping(const BodySnapshot *s)
{
    return s ? (*s).sleeping : true;
}

private fn publishLocked(Body b)
{
    BodySnapshot s;
    memset(&s, 0, sizeof(BodySnapshot));
    snapSet(&s, bdPos(b), bdVel(b), bdSleeping(b));
    bdSetSnap(b, s);
}

private Body bodyAlloc(BodyKind kind, vec3f pos, f32 mass, Bound bound)
{
    BodyData *d = (BodyData*) MemoryArena_alloc(
        Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(BodyData));
    if (!d)
        return Body_zero();

    memset(d, 0, sizeof(BodyData));
    Body b = Body_zero();
    b.id = TYPE_BYTE_ARRAY;
    b.pointer = d;

    pthread_mutex_init(bdLock(b), nullptr);
    bdInitCore(b, kind, pos, mass, bound);
    publishLocked(b);
    return b;
}

Body Body_static(vec3f position, Bound bound)
{
    return bodyAlloc(BODY_STATIC, position, 0.0f, bound);
}

Body Body_kinematic(vec3f position, Bound bound)
{
    return bodyAlloc(BODY_KINEMATIC, position, 0.0f, bound);
}

Body Body_dynamic(vec3f position, f32 mass, Bound bound)
{
    return bodyAlloc(BODY_DYNAMIC, position, mass, bound);
}

;;DECONSTRUCT
fn Body_destroy(Body *body)
{
    if (!body)
        return;

    Body h = *body;
    if (!h.pointer || h.pointer == FREED)
        return;

    pthread_mutex_destroy(bdLock(*body));
    (discard) Object_free(*body);
}

fn Body_set2D(Body body, bool is2D)
{
    if (!body.pointer || body.pointer == FREED)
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

fn Body_setPosition(Body body, vec3f position)
{
    if (!body.pointer || body.pointer == FREED)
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

fn Body_setVelocity(Body body, vec3f velocity)
{
    if (!body.pointer || body.pointer == FREED || bdKind(body) == BODY_STATIC)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&velocity, 0.0f);
    bdSetVel(body, velocity);
    bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_applyForce(Body body, vec3f force)
{
    if (!body.pointer || body.pointer == FREED || bdKind(body) != BODY_DYNAMIC)
        return;

    pthread_mutex_lock(bdLock(body));
    if (bdIs2D(body))
        vec3f_setZ(&force, 0.0f);
    bdSetForce(body, vec3f_add(bdForce(body), force));
    bdSetSleepState(body, false, 0.0f);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_applyImpulse(Body body, vec3f impulse)
{
    if (!body.pointer || body.pointer == FREED || bdKind(body) != BODY_DYNAMIC)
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

fn Body_setRestitution(Body body, f32 restitution)
{
    if (!body.pointer || body.pointer == FREED)
        return;

    f32 r = restitution < 0.0f ? 0.0f : (restitution > 1.0f ? 1.0f : restitution);
    pthread_mutex_lock(bdLock(body));
    bdSetRestitutionField(body, r);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setFriction(Body body, f32 friction)
{
    if (!body.pointer || body.pointer == FREED)
        return;

    f32 f = friction < 0.0f ? 0.0f : (friction > 1.0f ? 1.0f : friction);
    pthread_mutex_lock(bdLock(body));
    bdSetFrictionField(body, f);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_setBound(Body body, Bound bound)
{
    if (!body.pointer || body.pointer == FREED)
        return;

    pthread_mutex_lock(bdLock(body));
    bdSetBound(body, bound);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_wake(Body body)
{
    if (!body.pointer || body.pointer == FREED || bdKind(body) == BODY_STATIC)
        return;

    pthread_mutex_lock(bdLock(body));
    bdSetSleepState(body, false, 0.0f);
    publishLocked(body);
    pthread_mutex_unlock(bdLock(body));
}

fn Body_internalStepPrep(Body b, vec3f fieldAccel, f32 dt)
{
    if (!b.pointer || b.pointer == FREED || bdKind(b) == BODY_STATIC || bdSleeping(b))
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

fn Body_internalApplyCorrection(Body b, vec3f posDelta, vec3f velDelta)
{
    if (!b.pointer || b.pointer == FREED || bdKind(b) != BODY_DYNAMIC)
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

fn Body_internalUpdateSleep(Body b, f32 dt)
{
    if (!b.pointer || b.pointer == FREED || bdKind(b) != BODY_DYNAMIC)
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

fn Body_internalPublish(Body b)
{
    if (!b.pointer || b.pointer == FREED)
        return;

    pthread_mutex_lock(bdLock(b));
    publishLocked(b);
    pthread_mutex_unlock(bdLock(b));
}

fn Body_internalRestore(Body b, const BodySnapshot *snap)
{
    if (!b.pointer || b.pointer == FREED || !snap)
        return;

    pthread_mutex_lock(bdLock(b));
    bdSetPos(b, snapPos(snap));
    bdSetVel(b, snapVel(snap));
    bdSetSleepState(b, snapSleeping(snap), 0.0f);
    bdSetForce(b, vec3f(0.0f, 0.0f, 0.0f));
    publishLocked(b);
    pthread_mutex_unlock(bdLock(b));
}

BodySnapshot Body_readSnapshot(Body body)
{
    BodySnapshot out;
    memset(&out, 0, sizeof(BodySnapshot));
    if (!body.pointer || body.pointer == FREED)
        return out;

    pthread_mutex_lock(bdLock(body));
    out = bdSnap(body);
    pthread_mutex_unlock(bdLock(body));
    return out;
}

vec3f Body_position(Body body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapPos(&s);
}

vec3f Body_velocity(Body body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapVel(&s);
}

bool Body_isSleeping(Body body)
{
    BodySnapshot s = Body_readSnapshot(body);
    return snapSleeping(&s);
}

bool Body_is2D(Body body)
{
    return bdIs2D(body);
}

BodyKind Body_kind(Body body)
{
    return bdKind(body);
}

Bound Body_bound(Body body)
{
    return bdBound(body);
}

f32 Body_mass(Body body)
{
    return bdMass(body);
}

f32 Body_invMass(Body body)
{
    return bdInvMass(body);
}

f32 Body_restitution(Body body)
{
    return bdRestitution(body);
}

f32 Body_friction(Body body)
{
    return bdFriction(body);
}
