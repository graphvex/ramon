#include "vex.h"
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

;;GETTER
static vthread ramonLaneWorker(const RamonGpuLane *lane)
{
    return (*lane).worker;
}

;;SETTER
static fn ramonLaneSetWorker(RamonGpuLane *lane, vthread vt)
{
    (*lane).worker = vt;
}

;;CONSTRUCTOR
RamonGpuLane *RamonGpuLane_1(Graphics *g)
{
    RamonGpuLane *lane = (RamonGpuLane*) MemoryArena_alloc(
        Ramon_arena(), 0u, sizeof(RamonGpuLane));
    if (!lane)
        return nullptr;

    memset(lane, 0, sizeof(RamonGpuLane));
    vthread vt = vthread(g, VTHREAD_ROLE_RAMON, "ramon.physics");
    if (!vt) {
        MemoryArena_free(Ramon_arena(), lane);
        return nullptr;
    }

    ramonLaneSetWorker(lane, vt);
    return lane;
}

;;DECONSTRUCT
fn RamonGpuLane_destroy(RamonGpuLane *lane)
{
    if (!lane)
        return;

    vthread vt = ramonLaneWorker(lane);
    ramonLaneSetWorker(lane, nullptr);
    if (vt)
        vthread_destroy(vt);

    MemoryArena_free(Ramon_arena(), lane);
}

bool RamonGpuLane_submit(RamonGpuLane *lane, VThreadTaskFn stepFn, any userdata)
{
    if (!lane)
        return false;

    return vthread_submit(ramonLaneWorker(lane), stepFn, userdata);
}

u64 RamonGpuLane_signal(RamonGpuLane *lane)
{
    if (!lane)
        return 0u;

    return vthread_signal(ramonLaneWorker(lane));
}

bool RamonGpuLane_flush(RamonGpuLane *lane, u32 timeoutMs)
{
    if (!lane)
        return false;

    return vthread_flush(ramonLaneWorker(lane), timeoutMs);
}

;;GETTER
vthread RamonGpuLane_vthread(const RamonGpuLane *lane)
{
    if (!lane)
        return nullptr;

    return ramonLaneWorker(lane);
}

;;GETTER
u64 RamonGpuLane_fenceValue(const RamonGpuLane *lane)
{
    if (!lane)
        return 0u;

    return vthread_fenceValue(ramonLaneWorker(lane));
}
