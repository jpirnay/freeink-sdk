/*
 * SQUID: updates that drive only changed pixels, many in a row on one engine,
 * against the rule pixel by pixel. The analysis writes transition bytes only
 * for the changed span of a row, so everything else in the buffer is spoiled
 * before each update: a pixel driven from a byte that was not written shows.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "squid/squid_ed047tc2_waveforms.h"
#include "squid/squid_engine.h"

#define WIDTH 160
#define HEIGHT 24
#define IMAGE_BYTES (WIDTH / 2 * HEIGHT)
#define MAX_FRAMES 64
#define UPDATES 400

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t rows[MAX_FRAMES][HEIGHT][WIDTH / 4];
    int count;
} capture_t;

static squid_err_t capture_frame(void* context, const uint8_t* const* rows, int row_count, int repeat) {
    capture_t* capture = context;
    for (; repeat > 0; repeat--) {
        CHECK(capture->count < MAX_FRAMES && row_count == HEIGHT);
        for (int row = 0; row < row_count; row++) memcpy(capture->rows[capture->count][row], rows[row], WIDTH / 4);
        capture->count++;
    }
    return SQUID_OK;
}

static int level_at(const uint8_t* image, int x, int y) { return image[y * (WIDTH / 2) + x / 2] >> (x % 2 * 4) & 0x0F; }

static void set_level(uint8_t* image, int x, int y, int level) {
    uint8_t* pair = &image[y * (WIDTH / 2) + x / 2];
    *pair = (uint8_t)(x % 2 ? (*pair & 0x0F) | level << 4 : (*pair & 0xF0) | level);
}

/* Changes nothing, one pixel, a few small boxes (rows with gaps, both edges of the panel), or everything. */
static void change_image(uint8_t* image, const int* levels, int level_count) {
    const int kind = rand() % 8;
    if (kind == 0) return;
    if (kind == 1) {
        set_level(image, rand() % WIDTH, rand() % HEIGHT, levels[rand() % level_count]);
        return;
    }
    for (int box = kind == 7 ? 200 : 1 + rand() % 4; box > 0; box--) {
        const int x0 = rand() % (WIDTH + 8) - 8, y0 = rand() % HEIGHT, width = 1 + rand() % 24, height = 1 + rand() % 6;
        const int level = levels[rand() % level_count];
        for (int y = y0; y < y0 + height && y < HEIGHT; y++) {
            for (int x = x0 < 0 ? 0 : x0; x < x0 + width && x < WIDTH; x++) set_level(image, x, y, level);
        }
    }
}

static int run_series(int mode, bool transition_buffer, const int* levels, int level_count) {
    static _Alignas(16) uint8_t transitions[WIDTH * HEIGHT];
    static _Alignas(16) uint8_t target[IMAGE_BYTES];
    static uint8_t glass[IMAGE_BYTES];
    static capture_t got;
    squid_engine_t* engine = NULL;
    const squid_engine_config_t config = {.width = WIDTH,
                                          .height = HEIGHT,
                                          .use_transition_buffer = transition_buffer,
                                          .transition_buffer = transition_buffer ? transitions : NULL};
    CHECK(squid_engine_create(&config, &engine) == SQUID_OK);
    memset(glass, 0xFF, sizeof(glass));
    memcpy(target, glass, sizeof(target));
    int driven_pixels = 0;
    for (int update = 0; update < UPDATES; update++) {
        const squid_rect_t part = {.left = rand() % 10 * 8,
                                   .top = rand() % 12,
                                   .width = 8 * (1 + rand() % 10),
                                   .height = 1 + rand() % 12};
        const squid_rect_t* area = rand() % 4 ? NULL : &part;
        change_image(target, levels, level_count);
        /* 5 -> 10, 10 -> 5 and the like: driven in every table with grays, and in DU
         * no pixel of this test makes them. */
        for (size_t i = 0; i < sizeof(transitions); i++) transitions[i] = i % 2 ? 0xA5 : 0x0F;
        const squid_update_request_t request = {.target_image = target,
                                                .waveform = squid_waveform_ed047tc2(),
                                                .mode = mode,
                                                .temperature_celsius = 24,
                                                .area = area,
                                                .flags = SQUID_UPDATE_NO_PLANNING};
        const squid_frame_sink_t sink = {.context = &got, .scan_frame = capture_frame};
        squid_update_stats_t stats;
        got.count = 0;
        CHECK(squid_engine_update(engine, &request, &sink, &stats) == SQUID_OK);

        const squid_waveform_phases_t* phases = squid_waveform_find_phases(request.waveform, mode, 24);
        int dirty_rows = 0;
        for (int y = 0; y < HEIGHT; y++) {
            bool dirty = false;
            for (int x = 0; x < WIDTH; x++) {
                const bool inside = !area || (y >= part.top && y < part.top + part.height && x >= part.left &&
                                              x < part.left + part.width);
                const int from = level_at(glass, x, y);
                const int to = inside ? level_at(target, x, y) : from;
                dirty |= from != to;
                driven_pixels += from != to;
                for (int frame = 0; frame < got.count; frame++) {
                    /* SQUID_PACKING_FIRST_PIXEL_LOW_BITS */
                    const int code = got.rows[frame][y][x / 4] >> (x % 4 * 2) & 3;
                    const int expected = from == to || frame >= squid_waveform_phase_count(phases)
                                             ? SQUID_DRIVE_HOLD
                                             : squid_waveform_drive_code(phases, frame, (uint8_t)from, (uint8_t)to);
                    CHECK(code == expected);
                }
                set_level(glass, x, y, to);
            }
            dirty_rows += dirty;
        }
        CHECK(stats.dirty_rows == dirty_rows);
        CHECK(dirty_rows == 0 || got.count == squid_waveform_phase_count(phases) + SQUID_ENGINE_DISCHARGE_FRAMES);
        CHECK(memcmp(squid_engine_glass_state(engine), glass, sizeof(glass)) == 0);
    }
    squid_engine_destroy(engine);
    return driven_pixels;
}

int main(void) {
    static const int black_white[] = {0, 15};
    static const int grays[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    int driven_pixels = 0;
    srand(5);
    for (int buffered = 0; buffered < 2; buffered++) {
        driven_pixels += run_series(SQUID_MODE_DU, buffered, black_white, 2);
        driven_pixels += run_series(SQUID_MODE_GC16, buffered, grays, 16);
    }
    CHECK(driven_pixels > 100000);
    printf("changes only: %d pixels driven in %d updates PASS\n", driven_pixels, 4 * UPDATES);
    return 0;
}
