#ifndef RAMON_TIME_GPU_LANE_INTERNAL_H
#define RAMON_TIME_GPU_LANE_INTERNAL_H

#include "time/gpu_lane.h"

/**
 * Internal state for ramon's GPU physics compute lane.
 *
 * vthread worker - owned VTHREAD_ROLE_RAMON CPU+GPU lane
 */
struct RamonGpuLaneData {
    vthread worker;
};

#endif
