/*
 * SQUID: frames rendered from one image (kernels.h, pixel pair kernels) against
 * the same update rendered pixel by pixel with the reference kernels of pixels.c.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "boards/common/display/epdiy/epd_internals.h"
#include "core/kernels.h"
#include "squid/squid_ed047tc2_waveforms.h"
#include "squid/squid_engine.h"
#include "squid/squid_pixels.h"

#define WIDTH 96
#define HEIGHT 24
#define MAX_FRAMES 128

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t frames[MAX_FRAMES][HEIGHT][WIDTH / 4];
    int count;
} capture_t;

static squid_err_t capture_frame(void* context, const uint8_t* const* rows, int row_count, int repeat) {
    capture_t* capture = context;
    for (; repeat > 0; repeat--) {
        CHECK(capture->count < MAX_FRAMES && row_count == HEIGHT);
        for (int row = 0; row < row_count; row++) memcpy(capture->frames[capture->count][row], rows[row], WIDTH / 4);
        capture->count++;
    }
    return SQUID_OK;
}

/* What every pixel should be driven with, phase by phase, without a plan. */
static void render_reference(const squid_waveform_phases_t* phases, const uint8_t* target, bool one_row,
                             const uint8_t* glass, const squid_rect_t* area, squid_code_packing_t packing,
                             capture_t* capture) {
    for (int phase = 0; phase < squid_waveform_phase_count(phases); phase++) {
        squid_phase_lookup_t lookup;
        squid_phase_lookup_build(&lookup, phases, phase);
        for (int row = 0; row < HEIGHT; row++) {
            uint8_t transitions[WIDTH];
            uint8_t* out = capture->frames[capture->count][row];
            squid_build_transition_row(target + (one_row ? 0 : row * WIDTH / 2), glass + row * WIDTH / 2, transitions,
                                     WIDTH);
            squid_render_drive_row(&lookup, transitions, out, WIDTH, packing, false);
            for (int x = 0; area && x < WIDTH / 4; x++) {
                const bool inside = row >= area->top && row < area->top + area->height && x * 4 >= area->left &&
                                    x * 4 < area->left + area->width;
                if (!inside) out[x] = 0;
            }
        }
        capture->count++;
    }
}

static void fill_random(uint8_t* image, size_t size) {
    for (size_t i = 0; i < size; i++) image[i] = (uint8_t)(rand() >> 7);
}

static int run_case(squid_code_packing_t packing, bool transition_buffer, int uniform_side, uint8_t level,
                    const squid_rect_t* area) {
    static _Alignas(16) uint8_t target[WIDTH / 2 * HEIGHT];
    static uint8_t glass[WIDTH / 2 * HEIGHT];
    static capture_t got;
    static capture_t expected;
    const uint8_t pair = (uint8_t)(level << 4 | level);
    const bool one_row = uniform_side == 1;
    got.count = expected.count = 0;
    fill_random(target, sizeof(target));
    fill_random(glass, sizeof(glass));
    if (uniform_side == 0) memset(glass, pair, sizeof(glass));
    if (uniform_side == 1) memset(target, pair, sizeof(target));

    squid_engine_t* engine = NULL;
    const squid_engine_config_t config = {
        .width = WIDTH,
        .height = HEIGHT,
        .packing = packing,
        .use_transition_buffer = transition_buffer,
        .frame_buffer_count = 1,
    };
    CHECK(squid_engine_create(&config, &engine) == SQUID_OK);
    memcpy(squid_engine_glass_state(engine), glass, sizeof(glass));
    const squid_frame_sink_t sink = {.context = &got, .scan_frame = capture_frame};
    const squid_update_request_t request = {
        .target_image = target,
        .waveform = squid_waveform_ed047tc2(),
        .mode = SQUID_MODE_GC16,
        .temperature_celsius = 24,
        .area = area,
        .flags = SQUID_UPDATE_DRIVE_ALL_PIXELS | SQUID_UPDATE_NO_PLANNING | (one_row ? SQUID_UPDATE_TARGET_IS_ONE_ROW : 0u),
    };
    squid_update_stats_t stats;
    CHECK(squid_engine_update(engine, &request, &sink, &stats) == SQUID_OK);
    render_reference(squid_waveform_find_phases(request.waveform, request.mode, request.temperature_celsius), target,
                     one_row, glass, area, packing, &expected);
    CHECK(got.count == expected.count + SQUID_ENGINE_DISCHARGE_FRAMES);
    CHECK(memcmp(got.frames, expected.frames, (size_t)expected.count * sizeof(got.frames[0])) == 0);
    squid_engine_destroy(engine);
    return expected.count;
}

/* The kernel alone, on every image byte in every position and with every split of a row. */
static void check_kernel(squid_code_packing_t packing) {
    squid_phase_lookup_t lookup;
    squid_pixel_pair_tables_t tables;
    _Alignas(16) uint8_t image[WIDTH / 2];
    _Alignas(16) uint8_t uniform[WIDTH / 2];
    _Alignas(16) uint8_t drive[WIDTH / 4];
    uint8_t transitions[WIDTH];
    uint8_t expected[WIDTH / 4];
    for (int i = 0; i < 256; i++) lookup.drive_code[i] = (uint8_t)(rand() >> 9 & 3);
    for (int side = 0; side < 2; side++) {
        for (int level = 0; level < 16; level++) {
            memset(uniform, level << 4 | level, sizeof(uniform));
            squid_pixel_pair_tables_build(&tables, &lookup, packing, (uint8_t)level, side == 1);
            for (int first = 0; first <= WIDTH; first += 8) {
                for (int end = first; end <= WIDTH; end += 8) {
                    fill_random(image, sizeof(image));
                    squid_build_transition_row(side ? uniform : image, side ? image : uniform, transitions, WIDTH);
                    squid_render_drive_row(&lookup, transitions, expected, WIDTH, packing, false);
                    memset(drive, 0xEE, sizeof(drive));
                    squid_render_pixel_pairs_span(&tables, image, drive, first, end);
                    for (int x = 0; x < WIDTH / 4; x++) {
                        CHECK(drive[x] == (x * 4 >= first && x * 4 < end ? expected[x] : 0xEE));
                    }
                }
            }
        }
    }
}

int main(void) {
    static const squid_rect_t part = {.left = 24, .top = 5, .width = 40, .height = 11};
    int frames = 0;
    srand(1);
    for (int packing = 0; packing < 2; packing++) {
        check_kernel((squid_code_packing_t)packing);
        for (int buffered = 0; buffered < 2; buffered++) {
            for (int level = 0; level < 16; level++) {
                /* From one level, to one level, and neither: that one must not be taken for either. */
                for (int side = 0; side < 3; side++) {
                    frames += run_case((squid_code_packing_t)packing, buffered, side, (uint8_t)level, NULL);
                    frames += run_case((squid_code_packing_t)packing, buffered, side, (uint8_t)level, &part);
                }
            }
        }
    }
    printf("squid pixel pairs PASS (%d frames)\n", frames);
    return 0;
}
