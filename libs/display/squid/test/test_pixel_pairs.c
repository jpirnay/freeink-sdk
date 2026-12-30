/*
 * Frames rendered from one image (kernels.h, the pixel pair kernels) against the
 * same frames rendered pixel by pixel with the reference kernels of pixels.c.
 * Built twice, like test_engine: with and without the vector kernels.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdbool.h>
#include <string.h>

#include "kernels.h"
#include "squid/squid_engine.h"
#include "squid/squid_metalio_waveforms.h"
#include "squid/squid_pixels.h"
#include "test_framework.h"

#define WIDTH 96
#define HEIGHT 24
#define ROW_IMAGE_BYTES (WIDTH / 2)
#define ROW_DRIVE_BYTES (WIDTH / 4)
#define MAX_FRAMES 128

/* ---- the kernels alone ---- */

static void fill_random(uint8_t* bytes, size_t size) {
    for (size_t index = 0; index < size; index++) bytes[index] = (uint8_t)test_random();
}

/* Every level on either side, and every span of a row: the span function has to
 * split it into a vector part and plain C ends. */
static void test_pair_kernels_match_reference(void) {
    static _Alignas(16) uint8_t image[ROW_IMAGE_BYTES];
    static _Alignas(16) uint8_t uniform[ROW_IMAGE_BYTES];
    static _Alignas(16) uint8_t transitions[WIDTH];
    static _Alignas(16) uint8_t drive_row[ROW_DRIVE_BYTES];
    uint8_t expected[ROW_DRIVE_BYTES];
    squid_phase_lookup_t lookup;
    squid_pixel_pair_tables_t tables;
    int mismatches = 0;
    for (int index = 0; index < 256; index++) lookup.drive_code[index] = (uint8_t)(test_random() % 4);
    for (int variant = 0; variant < 4 * SQUID_LEVEL_COUNT; variant++) {
        squid_code_packing_t packing =
            variant & 1 ? SQUID_PACKING_FIRST_PIXEL_HIGH_BITS : SQUID_PACKING_FIRST_PIXEL_LOW_BITS;
        bool level_is_target = (variant & 2) != 0;
        uint8_t level = (uint8_t)(variant / 4);
        memset(uniform, level * 0x11, sizeof(uniform));
        squid_pixel_pair_tables_build(&tables, &lookup, packing, level, level_is_target);
        for (int first = 0; first <= WIDTH; first += SQUID_RENDER_PIXEL_GROUP) {
            for (int end = first; end <= WIDTH; end += SQUID_RENDER_PIXEL_GROUP) {
                fill_random(image, sizeof(image));
                squid_build_transition_row(level_is_target ? uniform : image, level_is_target ? image : uniform,
                                           transitions, WIDTH);
                squid_render_drive_row(&lookup, transitions, expected, WIDTH, packing, false);
                memset(drive_row, 0xEE, sizeof(drive_row));
                squid_render_pixel_pairs_span(&tables, image, drive_row, first, end);
                for (int byte = 0; byte < ROW_DRIVE_BYTES; byte++) {
                    bool inside = byte * 4 >= first && byte * 4 < end;
                    if (drive_row[byte] != (inside ? expected[byte] : 0xEE)) mismatches++;
                }
            }
        }
    }
    CHECK_EQUAL_INT(0, mismatches);
}

/* ---- whole updates ---- */

typedef struct {
    uint8_t frames[MAX_FRAMES][HEIGHT][ROW_DRIVE_BYTES];
    int count;
} recorded_frames_t;

static squid_err_t record_frame(void* context, const uint8_t* const* rows, int row_count, int repeat_count) {
    recorded_frames_t* recorded = context;
    for (; repeat_count > 0 && recorded->count < MAX_FRAMES; repeat_count--) {
        for (int row = 0; row < row_count; row++) {
            memcpy(recorded->frames[recorded->count][row], rows[row], ROW_DRIVE_BYTES);
        }
        recorded->count++;
    }
    return SQUID_OK;
}

/* What every pixel should be driven with, phase by phase, without a plan. */
static void render_reference(const squid_waveform_phases_t* phases, const uint8_t* target, size_t target_stride,
                             const uint8_t* glass, const squid_rect_t* area, squid_code_packing_t packing,
                             recorded_frames_t* recorded) {
    for (recorded->count = 0; recorded->count < squid_waveform_phase_count(phases); recorded->count++) {
        squid_phase_lookup_t lookup;
        squid_phase_lookup_build(&lookup, phases, recorded->count);
        for (int row = 0; row < HEIGHT; row++) {
            uint8_t transitions[WIDTH];
            uint8_t* drive_row = recorded->frames[recorded->count][row];
            squid_build_transition_row(target + (size_t)row * target_stride, glass + row * ROW_IMAGE_BYTES,
                                       transitions, WIDTH);
            squid_render_drive_row(&lookup, transitions, drive_row, WIDTH, packing, false);
            for (int byte = 0; area && byte < ROW_DRIVE_BYTES; byte++) {
                bool inside = row >= area->top && row < area->top + area->height && byte * 4 >= area->left &&
                              byte * 4 < area->left + area->width;
                if (!inside) drive_row[byte] = 0;
            }
        }
    }
}

typedef enum {
    FROM_ONE_LEVEL,
    FROM_ONE_LEVEL_TO_ONE_ROW, /* the target is one row of many levels, the same for every row */
    TO_ONE_LEVEL,              /* likewise one row */
    FROM_MANY_TO_MANY
} content_t;

/* The engine takes targets aligned to 4 bytes, the vector kernels to 16. */
#define MAX_TARGET_OFFSET 4

static void check_update(squid_code_packing_t packing, bool use_transition_buffer, content_t content, uint8_t level,
                         const squid_rect_t* area, int target_offset) {
    static _Alignas(16) uint8_t target_memory[ROW_IMAGE_BYTES * HEIGHT + MAX_TARGET_OFFSET];
    uint8_t* target = target_memory + target_offset;
    static uint8_t glass[ROW_IMAGE_BYTES * HEIGHT];
    static recorded_frames_t recorded;
    static recorded_frames_t expected;
    bool target_is_one_row = content == TO_ONE_LEVEL || content == FROM_ONE_LEVEL_TO_ONE_ROW;
    fill_random(target_memory, sizeof(target_memory)); /* behind a target of one row too: not to be read */
    fill_random(glass, sizeof(glass));
    if (content == FROM_ONE_LEVEL || content == FROM_ONE_LEVEL_TO_ONE_ROW) memset(glass, level * 0x11, sizeof(glass));
    if (content == TO_ONE_LEVEL) memset(target, level * 0x11, ROW_IMAGE_BYTES);

    squid_engine_config_t config = {
        .width = WIDTH,
        .height = HEIGHT,
        .packing = packing,
        .use_transition_buffer = use_transition_buffer,
        .frame_buffer_count = 2,
    };
    squid_engine_t* engine = NULL;
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_create(&config, &engine));
    if (!engine) return;
    memcpy(squid_engine_glass_state(engine), glass, sizeof(glass));
    recorded.count = 0;
    squid_frame_sink_t sink = {.context = &recorded, .scan_frame = record_frame};
    squid_update_request_t request = {
        .target_image = target,
        .waveform = squid_waveform_metalio(),
        .mode = SQUID_MODE_GC16,
        .temperature_celsius = 25,
        .area = area,
        .flags = SQUID_UPDATE_DRIVE_ALL_PIXELS | SQUID_UPDATE_NO_PLANNING |
                 (target_is_one_row ? SQUID_UPDATE_TARGET_IS_ONE_ROW : 0u),
    };
    CHECK_EQUAL_INT(SQUID_OK, squid_engine_update(engine, &request, &sink, NULL));
    squid_engine_destroy(engine);

    render_reference(squid_waveform_find_phases(request.waveform, request.mode, request.temperature_celsius), target,
                     target_is_one_row ? 0 : ROW_IMAGE_BYTES, glass, area, packing, &expected);
    CHECK_EQUAL_INT(expected.count + SQUID_ENGINE_DISCHARGE_FRAMES, recorded.count);
    CHECK(memcmp(recorded.frames, expected.frames, (size_t)expected.count * sizeof(expected.frames[0])) == 0);
}

/* From one level, to one level, and neither, which must not be taken for either. */
static void test_updates_match_reference(void) {
    static const squid_rect_t part = {.left = 24, .top = 5, .width = 40, .height = 11};
    for (int variant = 0; variant < 8 * SQUID_LEVEL_COUNT; variant++) {
        squid_code_packing_t packing =
            variant & 1 ? SQUID_PACKING_FIRST_PIXEL_HIGH_BITS : SQUID_PACKING_FIRST_PIXEL_LOW_BITS;
        const squid_rect_t* area = variant & 2 ? &part : NULL;
        for (content_t content = FROM_ONE_LEVEL; content <= FROM_MANY_TO_MANY; content++) {
            for (int offset = 0; offset <= MAX_TARGET_OFFSET; offset += MAX_TARGET_OFFSET) {
                check_update(packing, (variant & 4) != 0, content, (uint8_t)(variant / 8), area, offset);
            }
        }
    }
}

int main(void) {
    printf("test_pixel_pairs (vector kernel: %s)\n", squid_pixel_pair_kernel_available() ? "yes" : "no");
    squid_metalio_waveforms_init();
    RUN_TEST(test_pair_kernels_match_reference);
    RUN_TEST(test_updates_match_reference);
    return test_summary();
}
