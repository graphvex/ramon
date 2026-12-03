#include "vex.h"
#include "re/type/re_type.h"
#include "time/gpu_lane_internal.h"
#include "nio/ramon_memory.h"

#include <string.h>

;;DEFINITION
/**
 * ============================================================================
 * DEFINITION: RamonGpuLane (graphvex/ramon/time/gpu_lane.c)
 * ============================================================================
 * Dedicated VTHREAD_ROLE_RAMON CPU+GPU execution lane for GPU-accelerated
 * physics simulation and constraint solvers, completely detached from Thread 0.
 * ============================================================================
 */

;;OVERVIEW
/**
 * ============================================================================
 * CLASS: RamonGpuLane (time/gpu_lane.c)
 * ============================================================================
 * Thin wrapper around a VTHREAD_ROLE_RAMON vthread allocated in Ramon_arena().
 *
 * --CONSTRUCTORS-------------------------
 * public   RamonGpuLane_1             opens a VTHREAD_ROLE_RAMON lane
 *
 * --FUNCTIONS----------------------------
 * public   RamonGpuLane_destroy       tears down vthread and frees lane
 * public   RamonGpuLane_submit        queues a GPU physics pass
 * public   RamonGpuLane_signal        signals physics step fence
 * public   RamonGpuLane_flush         bounded drain wait
 *
 * --GETTERS------------------------------
 * public   RamonGpuLane_vthread       returns owned vthread handle
 * public   RamonGpuLane_fenceValue    reads latest physics fence value
 * ============================================================================
 */

private vthread zeroVThread()
{
    vthread vt;
    memset(&vt, 0, sizeof(vthread));
    return vt;
}

;;GETTER
private vthread ramonLaneWorker(RamonGpuLane lane)
{
    RamonGpuLaneData *d = lane.pointer;
    if (!d || d == FREED)
        return zeroVThread();

    return (*d).worker;
}

;;SETTER
private fn ramonLaneSetWorker(RamonGpuLane lane, vthread vt)
{
    RamonGpuLaneData *d = lane.pointer;
    if (!d || d == FREED)
        return;

    (*d).worker = vt;
}

;;CONSTRUCTOR
RamonGpuLane RamonGpuLane_1(Graphics g)
{
    RamonGpuLaneData *d = (RamonGpuLaneData*) MemoryArena_alloc(
        Ramon_arena(), TYPE_BYTE_ARRAY, sizeof(RamonGpuLaneData));
    if (!d)
        return RamonGpuLane_zero();

    memset(d, 0, sizeof(RamonGpuLaneData));
    vthread vt = vthread(g, VTHREAD_ROLE_RAMON, "ramon.physics");
    if (!vt.pointer) {
        MemoryArena_free(Ramon_arena(), d);
        return RamonGpuLane_zero();
    }

    RamonGpuLane lane = RamonGpuLane_zero();
    lane.id = TYPE_BYTE_ARRAY;
    lane.pointer = d;
    ramonLaneSetWorker(lane, vt);
    return lane;
}

;;DECONSTRUCT
fn RamonGpuLane_destroy(RamonGpuLane *lane)
{
    if (!lane)
        return;

    RamonGpuLane h = *lane;
    if (!h.pointer || h.pointer == FREED)
        return;

    vthread vt = ramonLaneWorker(*lane);
    ramonLaneSetWorker(*lane, zeroVThread());
    if (vt.pointer && vt.pointer != FREED)
        vthread_destroy(&vt);

    (discard) Object_free(*lane);
}

bool RamonGpuLane_submit(RamonGpuLane lane, VThreadTaskFn stepFn, any userdata)
{
    if (!lane.pointer || lane.pointer == FREED)
        return false;

    return vthread_submit(ramonLaneWorker(lane), stepFn, userdata);
}

u64 RamonGpuLane_signal(RamonGpuLane lane)
{
    if (!lane.pointer || lane.pointer == FREED)
        return 0u;

    return vthread_signal(ramonLaneWorker(lane));
}

bool RamonGpuLane_flush(RamonGpuLane lane, u32 timeoutMs)
{
    if (!lane.pointer || lane.pointer == FREED)
        return false;

    return vthread_flush(ramonLaneWorker(lane), timeoutMs);
}

;;GETTER
vthread RamonGpuLane_vthread(RamonGpuLane lane)
{
    if (!lane.pointer || lane.pointer == FREED)
        return zeroVThread();

    return ramonLaneWorker(lane);
}

;;GETTER
u64 RamonGpuLane_fenceValue(RamonGpuLane lane)
{
    if (!lane.pointer || lane.pointer == FREED)
        return 0u;

    return vthread_fenceValue(ramonLaneWorker(lane));
}
