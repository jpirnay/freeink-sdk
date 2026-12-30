/** @file
 * SQUID: how early the scan may start. Internal to the library (not a public header).
 *
 * A frame that is not queued in time is replaced by a hold frame, which makes
 * the update longer and leaves pixels undriven in the middle of it. Starting
 * only with every frame buffer full is the safest, but the update waits until
 * all of them are rendered. Many updates do not need that: one of their first
 * runs lasts several frames, and rendering is well ahead when the runs get
 * short. The engine works it out from the plan and from the time its first
 * runs took.
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * How long a run takes to render and queue while the scan runs, in percent of
 * the time it took before: both read the frame memory. Measured 120 to 140 on
 * an ESP32-S3 with everything in PSRAM.
 */
#define SQUID_RENDER_DURING_SCAN_PERCENT 150

/** What squid_scan_can_start() needs to know about the hardware. */
typedef struct {
    int buffer_count;      /**< frame buffers the engine rotates through */
    int32_t frame_us;      /**< scanning one frame */
    int32_t queue_lead_us; /**< a run must be queued this long before the one ahead of it ends */
    int64_t run_us;        /**< rendering and queueing one run while the scan runs, at most */
} squid_scan_pace_t;

/**
 * True when the scan can start now that the first `runs_ready` runs are
 * queued: every later run is then ready in time, or no later than after a
 * start with every buffer full.
 */
static inline bool squid_scan_can_start(const squid_frame_plan_t* plan, int runs_ready,
                                        const squid_scan_pace_t* pace) {
    /* All times count from the start of the scan. */
    int64_t playing_end_us = 0;   /* when the run before `run` ends */
    int64_t ready_us = 0;         /* when `run` is queued */
    int64_t ready_if_full_us = 0; /* the same, after a start with every buffer full */
    int64_t buffer_free_us = 0;   /* when the run that had the buffer of `run` ends */
    for (int run = 1; run < plan->run_count; run++) {
        playing_end_us += (int64_t)plan->runs[run - 1].frame_count * pace->frame_us;
        if (run < runs_ready) continue;
        if (run >= pace->buffer_count) {
            buffer_free_us += (int64_t)plan->runs[run - pace->buffer_count].frame_count * pace->frame_us;
            if (ready_if_full_us < buffer_free_us) ready_if_full_us = buffer_free_us;
            /* A later start would gain nothing. Past this line the buffer is
             * free when the run before is queued. */
            if (ready_us <= ready_if_full_us) return true;
            ready_if_full_us += pace->run_us;
        }
        ready_us += pace->run_us;
        if (ready_us > playing_end_us - pace->queue_lead_us) return false;
    }
    return true;
}

#ifdef __cplusplus
}
#endif
