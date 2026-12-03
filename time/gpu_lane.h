#ifndef RAMON_TIME_GPU_LANE_H
#define RAMON_TIME_GPU_LANE_H

/**
 * time/gpu_lane.h -- optional VTHREAD_ROLE_RAMON GPU physics compute lane
 * for off-Thread-0 rigid-body and particle compute dispatches.
 */

#include "vex.h"
#include "graphvex.h"

;;CLASSNAME("RamonGpuLane")
CLASS(RamonGpuLane);

static inline RamonGpuLane RamonGpuLane_zero()
{
    RamonGpuLane out;
    out.id = 0;
    out.pointer = nullptr;
    return out;
}

RamonGpuLane RamonGpuLane_1(Graphics g);
#define RamonGpuLane(...) CONSTRUCTOR_DISPATCH(RamonGpuLane, __VA_ARGS__)
fn RamonGpuLane_destroy(RamonGpuLane *lane);

bool RamonGpuLane_submit(RamonGpuLane lane, VThreadTaskFn stepFn, any userdata);
u64 RamonGpuLane_signal(RamonGpuLane lane);
bool RamonGpuLane_flush(RamonGpuLane lane, u32 timeoutMs);

vthread RamonGpuLane_vthread(RamonGpuLane lane);
u64 RamonGpuLane_fenceValue(RamonGpuLane lane);

#endif
