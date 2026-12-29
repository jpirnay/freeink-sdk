/** @file
 * SQUID: how early the scan may start. Internal to the library (not a public header).
 *
 * A frame that is not ready when the one before it ends is replaced by a hold
 * frame, and grays come out lighter for it. Starting only with every frame
 * buffer full is safe, but costs the time to render them all. Many updates do not
 * need it: their first runs last several frames, and rendering is well ahead by
 * the time the frames get short.
 *
 * No hardware in here, so the host tests it (test/host).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "plan.h"

/** Render time while the scan runs, for one measured before it: both read PSRAM. Measured 1.2 to 1.4 times. */
static inline int32_t squid_render_us_during_scan(int32_t render_us) { return render_us + render_us / 2; }

/**
 * True when the scan can start with the first `runs_ready` runs rendered:
 * every later run is then ready in time, or no later than if the scan had
 * started with all `buffer_count` buffers full. `render_us` is the time one
 * run takes to render during the scan, at most.
 */
static inline bool squid_scan_can_start(const squid_frame_plan_t* plan, int runs_ready, int buffer_count,
                                        int32_t frame_us, int32_t render_us) {
    /* The scan chooses the next frame about 1.2 ms before the end of the one playing. */
    const int64_t margin_us = frame_us / 8;
    int64_t playing_end_us = 0;     /* when the run before `run` ends, from the start of the scan */
    int64_t buffer_free_us = 0;     /* when the buffer `run` is rendered into is free */
    int64_t ready_us = 0;           /* when `run` is rendered */
    int64_t ready_if_full_us = 0;   /* the same after a start with every buffer full */
    for (int run = 1; run < runs_ready; run++) playing_end_us += (int64_t)plan->runs[run - 1].frame_count * frame_us;
    for (int run = runs_ready; run < plan->run_count; run++) {
        playing_end_us += (int64_t)plan->runs[run - 1].frame_count * frame_us;
        if (run >= buffer_count) {
            buffer_free_us += (int64_t)plan->runs[run - buffer_count].frame_count * frame_us;
            if (ready_us < buffer_free_us) ready_us = buffer_free_us;
            if (ready_if_full_us < buffer_free_us) ready_if_full_us = buffer_free_us;
            if (ready_us <= ready_if_full_us) return true; /* the head start no longer matters */
            ready_if_full_us += render_us;
        }
        ready_us += render_us;
        if (ready_us > playing_end_us - margin_us) return false;
    }
    return true;
}
