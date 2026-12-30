/*
 * When the scan starts (src/core/scan_start.h): never so early that more
 * frames come late than after a start with every frame buffer full, and early
 * where the plan allows it.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdlib.h>
#include <string.h>

#include "scan_start.h"
#include "squid/squid_engine.h"
#include "squid/squid_epdiy_waveforms.h"
#include "squid/squid_metalio_waveforms.h"
#include "synthetic_waveforms.h"
#include "test_framework.h"

#define FRAME_US 11764
#define QUEUE_LEAD_US 1500
#define BUFFERS 3
#define PANEL_WIDTH 96
#define PANEL_HEIGHT 24
#define IMAGE_BYTES (PANEL_WIDTH / 2 * PANEL_HEIGHT)

/*
 * Plays a plan: hold frames that replace late runs when the scan starts with
 * `runs_ready` runs queued. Run r takes run_us[r] to render and queue.
 */
static int count_late_frames(const squid_frame_plan_t* plan, int buffers, int runs_ready, const int32_t* run_us) {
    int64_t run_end_us[SQUID_PLAN_MAX_PHASES];
    int64_t queued_us = 0;
    int late_frames = 0;
    for (int run = 0; run < plan->run_count; run++) {
        int64_t start_us = run ? run_end_us[run - 1] : 0;
        if (run >= runs_ready) {
            if (run >= buffers && queued_us < run_end_us[run - buffers]) queued_us = run_end_us[run - buffers];
            queued_us += run_us[run];
            for (; queued_us > start_us - QUEUE_LEAD_US; start_us += FRAME_US) late_frames++;
        }
        run_end_us[run] = start_us + (int64_t)plan->runs[run].frame_count * FRAME_US;
    }
    return late_frames;
}

static int runs_before_start(const squid_frame_plan_t* plan, int buffers, int32_t longest_run_us) {
    const squid_scan_pace_t pace = {
        .buffer_count = buffers, .frame_us = FRAME_US, .queue_lead_us = QUEUE_LEAD_US, .run_us = longest_run_us};
    int ready = 1;
    while (ready < buffers && !squid_scan_can_start(plan, ready, &pace)) ready++;
    return ready;
}

/* The rule knows the longest time a run takes. First every run takes it, then
 * each a time of its own up to that. */
static bool starts_early_without_harm(const squid_frame_plan_t* plan, int buffers, int32_t longest_run_us) {
    int32_t run_us[SQUID_PLAN_MAX_PHASES];
    int ready = runs_before_start(plan, buffers, longest_run_us);
    for (int shortest_percent = 100; shortest_percent >= 20; shortest_percent -= 40) {
        for (int run = 0; run < plan->run_count; run++) {
            run_us[run] = longest_run_us / 100 * (shortest_percent + rand() % (101 - shortest_percent));
        }
        CHECK(count_late_frames(plan, buffers, ready, run_us) <=
              count_late_frames(plan, buffers, buffers, run_us));
    }
    return ready < buffers;
}

/* Every table in the repository, at every temperature: all transitions, those
 * of black and white with two grays, and random ones. */
static void test_no_more_late_frames_than_with_full_buffers(void) {
    static squid_frame_plan_t plan;
    const squid_waveform_t* const waveforms[] = {
        squid_waveform_metalio(), squid_waveform_metalio_fast(), squid_waveform_metalio_short_du(),
        squid_waveform_metalio_gray8(), squid_waveform_epdiy_ED047TC1(), squid_waveform_epdiy_ED047TC2()};
    static const int modes[] = {SQUID_MODE_DU, SQUID_MODE_GC16, SQUID_MODE_GL16};
    static const uint8_t text_levels[] = {0, 5, 10, 15};
    int cases = 0;
    int early_starts = 0;
    for (size_t table = 0; table < sizeof(waveforms) / sizeof(waveforms[0]) * 3; table++) {
        for (int celsius = 0; celsius <= 50; celsius += 5) {
            const squid_waveform_phases_t* phases =
                squid_waveform_find_phases(waveforms[table / 3], modes[table % 3], celsius);
            for (int kind = 0; phases && kind < 6; kind++) {
                squid_transition_set_t transitions;
                memset(&transitions, 0, sizeof(transitions));
                for (int index = 0; index < 16; index++) {
                    int transition = kind == 1 ? text_levels[index / 4] << 4 | text_levels[index % 4] : rand() % 256;
                    squid_transition_set_add(&transitions, (uint8_t)transition);
                }
                CHECK_EQUAL_INT(SQUID_OK, squid_frame_plan_build(phases, kind ? &transitions : NULL,
                                                                 SQUID_PLAN_SKIP_IDLE_LEADING_PHASES, &plan));
                for (int32_t run_us = 1000; run_us <= 40000; run_us += 1000, cases++) {
                    early_starts += starts_early_without_harm(&plan, BUFFERS - cases % 2, run_us);
                }
            }
        }
    }
    CHECK(cases > 10000);
    CHECK(early_starts > cases / 10);
}

static void test_when_the_scan_can_start(void) {
    static squid_frame_plan_t plan;
    plan.run_count = 12;
    for (int run = 0; run < plan.run_count; run++) plan.runs[run].frame_count = 1;
    /* Rendered much slower than scanned: every buffer is needed. */
    CHECK_EQUAL_INT(BUFFERS, runs_before_start(&plan, BUFFERS, FRAME_US + 4000));
    /* As fast as the scan, but the second run would not be queued in time. */
    CHECK_EQUAL_INT(2, runs_before_start(&plan, BUFFERS, FRAME_US - 1000));
    CHECK_EQUAL_INT(1, runs_before_start(&plan, BUFFERS, FRAME_US - QUEUE_LEAD_US));
    CHECK_EQUAL_INT(2, runs_before_start(&plan, BUFFERS, FRAME_US - QUEUE_LEAD_US + 1));
    /* A long first run gives the time to render the others. */
    plan.runs[0].frame_count = 4;
    CHECK_EQUAL_INT(1, runs_before_start(&plan, BUFFERS, 14000));
    /* Nothing left to render. */
    plan.run_count = 1;
    CHECK_EQUAL_INT(1, runs_before_start(&plan, BUFFERS, 40000));
}

/* ---- the engine, with a scan that waits to be told ---- */

typedef struct {
    int calls_queued;
    int start_calls;
    int queued_at_start;
    bool runs_already;
    int64_t queue_call_us;       /* what every call takes to queue */
    int64_t first_queue_call_us; /* what the first takes on top */
} waiting_scan_t;

static int64_t simulated_now_us;
static int64_t clock_step_us;

/* The engine reads the clock before and after it renders and after it queues:
 * a run takes two steps, and what the sink adds. */
static int64_t ticking_clock(void) {
    simulated_now_us += clock_step_us;
    return simulated_now_us;
}

static squid_err_t waiting_scan_queue(void* context, const uint8_t* const* drive_rows, int row_count,
                                      int repeat_count) {
    waiting_scan_t* scan = context;
    (void)drive_rows;
    (void)row_count;
    (void)repeat_count;
    simulated_now_us += scan->queue_call_us;
    if (scan->calls_queued++ == 0) simulated_now_us += scan->first_queue_call_us;
    return SQUID_OK;
}

static squid_err_t waiting_scan_wait(void* context, int pending_calls_allowed) {
    (void)context;
    (void)pending_calls_allowed;
    return SQUID_OK;
}

static squid_err_t waiting_scan_finish(void* context) {
    (void)context;
    return SQUID_OK;
}

static bool waiting_scan_start(void* context) {
    waiting_scan_t* scan = context;
    scan->start_calls++;
    scan->queued_at_start = scan->calls_queued;
    return !scan->runs_already;
}

static squid_frame_sink_t waiting_scan_sink(waiting_scan_t* scan) {
    const squid_frame_sink_t sink = {.context = scan,
                                     .scan_frame = waiting_scan_queue,
                                     .wait_until_pending = waiting_scan_wait,
                                     .finish = waiting_scan_finish,
                                     .start = waiting_scan_start,
                                     .frame_us = FRAME_US,
                                     .queue_lead_us = QUEUE_LEAD_US};
    return sink;
}

/* One update of a white panel to `image`. */
static void update_white_panel(const uint8_t* image, const squid_waveform_t* waveform, bool with_clock,
                               const squid_frame_sink_t* sink, squid_update_stats_t* stats) {
    const squid_engine_config_t config = {.width = PANEL_WIDTH,
                                          .height = PANEL_HEIGHT,
                                          .packing = SQUID_PACKING_FIRST_PIXEL_HIGH_BITS,
                                          .frame_buffer_count = BUFFERS,
                                          .clock_us = with_clock ? ticking_clock : NULL};
    squid_engine_t* engine = NULL;
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_create(&config, &engine));
    const squid_update_request_t request = {
        .target_image = image, .waveform = waveform, .mode = SQUID_MODE_GC16, .temperature_celsius = 24};
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_update(engine, &request, sink, stats));
    CHECK(stats->frames_rendered > BUFFERS);
    squid_engine_destroy(engine);
}

/* A block of black and three grays on white: runs of 2, 2, 3, 10, 1, 1, 1, 2, 2 and 3 frames. */
static void scan_grays_on_white(waiting_scan_t* scan, bool with_clock, bool with_start, squid_update_stats_t* stats) {
    static uint8_t image[IMAGE_BYTES] __attribute__((aligned(16)));
    memset(image, 0xFF, sizeof(image));
    for (int row = 4; row < 20; row++) {
        for (int byte = 8; byte < 24; byte++) image[row * PANEL_WIDTH / 2 + byte] = byte % 2 ? 0x05 : 0xA3;
    }
    squid_frame_sink_t sink = waiting_scan_sink(scan);
    if (!with_start) sink.start = NULL;
    update_white_panel(image, squid_waveform_metalio(), with_clock, &sink, stats);
}

static void test_engine_starts_the_scan(void) {
    squid_update_stats_t stats;
    waiting_scan_t scan = {0};
    clock_step_us = 1000;
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(1, scan.start_calls);
    CHECK_EQUAL_INT(1, scan.queued_at_start);
    CHECK_EQUAL_INT(1, stats.runs_before_start);

    /* Slower: only with the second run queued. */
    clock_step_us = 8000;
    scan = (waiting_scan_t){0};
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(1, scan.start_calls);
    CHECK_EQUAL_INT(2, scan.queued_at_start);
    CHECK_EQUAL_INT(2, stats.runs_before_start);

    /* Too slow for a head start to last: left to the sink, which starts when it is full. */
    clock_step_us = 100000;
    scan = (waiting_scan_t){0};
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);
    CHECK_EQUAL_INT(0, stats.runs_before_start);

    /* The time to queue a frame counts like the time to render it. */
    clock_step_us = 1000;
    scan = (waiting_scan_t){.queue_call_us = 200000};
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);

    /* One slow run counts, also when the next is fast. */
    scan = (waiting_scan_t){.first_queue_call_us = 200000};
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);

    /* A sink that has started by itself: not the engine's doing. */
    scan = (waiting_scan_t){.runs_already = true};
    scan_grays_on_white(&scan, true, true, &stats);
    CHECK_EQUAL_INT(1, scan.start_calls);
    CHECK_EQUAL_INT(0, stats.runs_before_start);

    /* Without a clock, or with a sink that cannot be started. */
    scan = (waiting_scan_t){0};
    scan_grays_on_white(&scan, false, true, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);
    scan_grays_on_white(&scan, true, false, &stats);
    CHECK_EQUAL_INT(0, scan.start_calls);
}

/*
 * The first rows of a white panel turn dark gray, the others black, each kind
 * over its own number of bytes. Dark gray is driven first, by a run of five
 * frames, black by many runs of one. In between is a run that drives nothing.
 * Returns the runs queued when the engine started the scan.
 */
static int scan_two_kinds_of_rows(int gray_rows, int gray_bytes, int black_bytes) {
    enum { GRAY_PHASES = 5, PHASES = 16 };
    static test_waveform_t waveform;
    static uint8_t image[IMAGE_BYTES] __attribute__((aligned(16)));
    test_waveform_init(&waveform, SQUID_MODE_GC16, 1, PHASES);
    for (int phase = 0; phase < GRAY_PHASES; phase++) {
        test_waveform_set(&waveform, 0, phase, 15, 5, SQUID_DRIVE_TOWARD_BLACK);
    }
    for (int phase = GRAY_PHASES + 1; phase < PHASES; phase++) {
        test_waveform_set(&waveform, 0, phase, 15, 0,
                          phase % 2 ? SQUID_DRIVE_TOWARD_BLACK : SQUID_DRIVE_TOWARD_WHITE);
    }
    memset(image, 0xFF, sizeof(image));
    for (int row = 0; row < PANEL_HEIGHT; row++) {
        bool gray = row < gray_rows;
        memset(image + row * PANEL_WIDTH / 2, gray ? 0x55 : 0x00, (size_t)(gray ? gray_bytes : black_bytes));
    }
    waiting_scan_t scan = {0};
    squid_frame_sink_t sink = waiting_scan_sink(&scan);
    squid_update_stats_t stats;
    update_white_panel(image, test_waveform_get(&waveform), true, &sink, &stats);
    CHECK_EQUAL_INT(scan.queued_at_start, stats.runs_before_start);
    return scan.queued_at_start;
}

/* The first run may render little, the later ones much. */
static void test_engine_expects_every_dirty_row(void) {
    const int whole_row = PANEL_WIDTH / 2;
    clock_step_us = 4000;
    CHECK_EQUAL_INT(1, scan_two_kinds_of_rows(PANEL_HEIGHT / 2, whole_row, whole_row));
    /* Two rows of 24, all as wide: twelve times as much to come. */
    CHECK_EQUAL_INT(0, scan_two_kinds_of_rows(2, whole_row, whole_row));
    /* The same number of rows, now with little in the many: a row costs something by itself. */
    CHECK_EQUAL_INT(0, scan_two_kinds_of_rows(2, whole_row, 4));
    /* As many of either, but the first ones narrow. */
    CHECK_EQUAL_INT(0, scan_two_kinds_of_rows(PANEL_HEIGHT / 2, 4, whole_row));
}

int main(void) {
    squid_metalio_waveforms_init();
    RUN_TEST(test_no_more_late_frames_than_with_full_buffers);
    RUN_TEST(test_when_the_scan_can_start);
    RUN_TEST(test_engine_starts_the_scan);
    RUN_TEST(test_engine_expects_every_dirty_row);
    return test_summary();
}
