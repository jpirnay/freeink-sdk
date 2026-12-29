/*
 * When the scan starts (src/core/scan_start.h): never so early that a frame comes late which would have been ready
 * after a start with every frame buffer full, and early where the plan allows it.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdlib.h>
#include <string.h>

#include "core/scan_start.h"
#include "squid/squid_ed047tc2_waveforms.h"
#include "squid/squid_engine.h"
#include "test_framework.h"

#define FRAME_US 11776
#define BUFFERS 3
#define DECISION_US 1200 /* the scan picks the next frame this long before the end of the one playing */
#define RENDER_TIMES 61
#define WIDTH 96
#define HEIGHT 24

/* Hold frames that replace late runs when the scan starts with `runs_ready` runs rendered. Run r takes
 * render_us[r % RENDER_TIMES] to render. */
static int late_frames(const squid_frame_plan_t* plan, int runs_ready, const int32_t* render_us) {
    int64_t run_end_us[SQUID_PLAN_MAX_PHASES];
    int64_t ready_us = 0;
    int late = 0;
    for (int run = 0; run < plan->run_count; run++) {
        int64_t start_us = run ? run_end_us[run - 1] : 0;
        if (run >= runs_ready) {
            if (run >= BUFFERS && ready_us < run_end_us[run - BUFFERS]) ready_us = run_end_us[run - BUFFERS];
            ready_us += render_us[run % RENDER_TIMES];
            for (; ready_us > start_us - DECISION_US; start_us += FRAME_US) late++;
        }
        run_end_us[run] = start_us + (int64_t)plan->runs[run].frame_count * FRAME_US;
    }
    return late;
}

static int runs_ahead(const squid_frame_plan_t* plan, int32_t render_us) {
    int ready = 1;
    while (ready < BUFFERS && !squid_scan_can_start(plan, ready, BUFFERS, FRAME_US, render_us)) ready++;
    return ready;
}

/* The rule is given the longest render time: first every run takes it, then each its own. */
static void check_plan(const squid_frame_plan_t* plan, int32_t render_us, int* early) {
    const int ready = runs_ahead(plan, render_us);
    int32_t times[RENDER_TIMES];
    for (int shortest = 100; shortest >= 20; shortest -= 40) {
        for (int run = 0; run < RENDER_TIMES; run++) {
            times[run] = render_us / 100 * (shortest + rand() % (101 - shortest));
        }
        CHECK(late_frames(plan, ready, times) <= late_frames(plan, BUFFERS, times));
    }
    *early += ready < BUFFERS;
}

/* Every table of the panel, with all transitions, those of black and white text with two grays, and random ones. */
static void test_never_later_than_full_buffers(void) {
    static squid_frame_plan_t plan;
    static const int modes[] = {SQUID_MODE_DU, SQUID_MODE_GC16, SQUID_MODE_GL16};
    static const uint8_t levels[] = {0, 5, 10, 15};
    int plans = 0, early = 0;
    for (int celsius = -5; celsius <= 55; celsius++) {
        for (size_t mode = 0; mode < sizeof(modes) / sizeof(modes[0]); mode++) {
            const squid_waveform_phases_t* phases =
                squid_waveform_find_phases(squid_waveform_ed047tc2(), modes[mode], celsius);
            for (int kind = 0; phases && kind < 12; kind++) {
                squid_transition_set_t some;
                memset(&some, 0, sizeof(some));
                for (int i = 0; i < 16; i++) {
                    squid_transition_set_add(&some, kind == 1 ? (uint8_t)(levels[i / 4] << 4 | levels[i % 4])
                                                              : (uint8_t)(rand() % 256));
                }
                CHECK_EQUAL_INT(SQUID_OK, squid_frame_plan_build(phases, kind ? &some : NULL,
                                                                 SQUID_PLAN_SKIP_IDLE_LEADING_PHASES, &plan));
                for (int32_t render_us = 1000; render_us <= 40000; render_us += 500, plans++) {
                    check_plan(&plan, render_us, &early);
                }
            }
        }
    }
    CHECK(plans > 10000 && early > plans / 10);
}

static void test_plans(void) {
    static squid_frame_plan_t plan;
    /* Single frames, rendered slower than they are scanned: every buffer is needed. */
    plan.run_count = 12;
    for (int run = 0; run < plan.run_count; run++) plan.runs[run].frame_count = 1;
    CHECK_EQUAL_INT(BUFFERS, runs_ahead(&plan, FRAME_US + 4000));
    /* A little slower: the lead of two lasts to the end of the plan. */
    CHECK_EQUAL_INT(2, runs_ahead(&plan, FRAME_US + 1000));
    /* Faster than they are scanned, but not by enough to have the second one ready. */
    CHECK_EQUAL_INT(2, runs_ahead(&plan, FRAME_US - 1000));
    CHECK_EQUAL_INT(1, runs_ahead(&plan, FRAME_US / 2));
    /* A long first run leaves the time to render the others. */
    plan.runs[0].frame_count = 4;
    CHECK_EQUAL_INT(1, runs_ahead(&plan, 16000));
    /* One frame, or nothing else to render. */
    plan.run_count = 1;
    CHECK_EQUAL_INT(1, runs_ahead(&plan, 40000));
}

/* ---- the engine with a scan that waits to be told ---- */

typedef struct {
    int queued;
    int started_with; /* calls queued when the scan started; 0: not yet */
    int start_calls;
} fake_scan_t;

static int64_t now_us;
static int64_t clock_step_us;
static int64_t ticking_clock(void) { return now_us += clock_step_us; }

static squid_err_t queue_call(void* context, const uint8_t* const* rows, int row_count, int repeat) {
    fake_scan_t* scan = context;
    (void)rows, (void)row_count, (void)repeat;
    scan->queued++;
    if (scan->queued >= BUFFERS && !scan->started_with) scan->started_with = scan->queued;
    return SQUID_OK;
}
static squid_err_t wait_calls(void* context, int pending) {
    (void)context, (void)pending;
    return SQUID_OK;
}
static squid_err_t finish_scan(void* context) {
    (void)context;
    return SQUID_OK;
}
static void start_scan(void* context) {
    fake_scan_t* scan = context;
    scan->start_calls++;
    if (!scan->started_with) scan->started_with = scan->queued;
}

/* Text on white; `render_us` is what the clock says each frame took to render. */
static fake_scan_t scan_text(int64_t render_us, bool with_clock, bool with_start, squid_update_stats_t* stats) {
    static uint8_t image[WIDTH / 2 * HEIGHT] __attribute__((aligned(16)));
    memset(image, 0xFF, sizeof(image));
    for (int row = 4; row < 20; row++) memset(image + row * WIDTH / 2 + 8, 0x05, 16);
    squid_engine_t* engine = NULL;
    const squid_engine_config_t config = {.width = WIDTH,
                                          .height = HEIGHT,
                                          .packing = SQUID_PACKING_FIRST_PIXEL_HIGH_BITS,
                                          .frame_buffer_count = BUFFERS,
                                          .clock_us = with_clock ? ticking_clock : NULL};
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_create(&config, &engine));
    fake_scan_t scan = {0};
    const squid_frame_sink_t sink = {.context = &scan,
                                     .scan_frame = queue_call,
                                     .wait_until_pending = wait_calls,
                                     .finish = finish_scan,
                                     .start = with_start ? start_scan : NULL,
                                     .frame_us = FRAME_US};
    const squid_update_request_t request = {.target_image = image,
                                            .waveform = squid_waveform_ed047tc2(),
                                            .mode = SQUID_MODE_GC16,
                                            .temperature_celsius = 24,
                                            .flags = SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE};
    clock_step_us = render_us;
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_update(engine, &request, &sink, stats));
    squid_engine_destroy(engine);
    return scan;
}

static void test_engine_starts_the_scan(void) {
    squid_update_stats_t stats;
    fake_scan_t scan = scan_text(1000, true, true, &stats);
    CHECK_EQUAL_INT(1, scan.start_calls);
    CHECK_EQUAL_INT(1, scan.started_with);
    CHECK_EQUAL_INT(1, stats.runs_ahead);
    CHECK(stats.frames_rendered > BUFFERS);

    /* Too slow for any head start to last: full buffers, and nothing for the engine to start. */
    scan = scan_text(200000, true, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);
    CHECK_EQUAL_INT(BUFFERS, scan.started_with);
    CHECK_EQUAL_INT(BUFFERS, stats.runs_ahead);

    /* Without a clock, or with a sink that starts by itself, as before. */
    scan = scan_text(1000, false, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);
    CHECK_EQUAL_INT(BUFFERS, stats.runs_ahead);
    scan = scan_text(1000, true, false, &stats);
    CHECK_EQUAL_INT(BUFFERS, scan.started_with);
}

int main(void) {
    RUN_TEST(test_never_later_than_full_buffers);
    RUN_TEST(test_plans);
    RUN_TEST(test_engine_starts_the_scan);
    return test_summary();
}
