/*
 * SQUID: SQUID_UPDATE_DARKEN_ERASED_EDGES and SQUID_UPDATE_LIGHTEN_ERASED_EDGES
 * (squid_engine.h), every pixel of every frame against the rule worked out pixel
 * by pixel.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "boards/common/display/epdiy/epd_internals.h"
#include "squid/squid_ed047tc2_waveforms.h"
#include "squid/squid_engine.h"

#define WIDTH 192
#define HEIGHT 40
#define MAX_FRAMES 64

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t codes[MAX_FRAMES][HEIGHT][WIDTH];
    int count;
} capture_t;

static squid_err_t capture_frame(void* context, const uint8_t* const* rows, int row_count, int repeat) {
    capture_t* capture = context;
    for (; repeat > 0; repeat--) {
        CHECK(capture->count < MAX_FRAMES && row_count == HEIGHT);
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH; x++) {
                capture->codes[capture->count][y][x] = rows[y][x / 4] >> (x % 4 * 2) & 3; /* SQUID_PACKING_FIRST_PIXEL_LOW_BITS */
            }
        }
        capture->count++;
    }
    return SQUID_OK;
}

static uint8_t level_at(const uint8_t* image, int x, int y) {
    return image[y * (WIDTH / 2) + x / 2] >> (x % 2 * 4) & 0x0F;
}

static void set_level(uint8_t* image, int x, int y, int level) {
    uint8_t* pair = &image[y * (WIDTH / 2) + x / 2];
    *pair = (uint8_t)(x % 2 ? (*pair & 0x0F) | level << 4 : (*pair & 0xF0) | level);
}

/* The sequence of `from` -> `to`, started at once. Returns its length. */
static int sequence_of(const squid_waveform_phases_t* phases, int from, int to, uint8_t* codes) {
    int first = -1;
    int length = 0;
    memset(codes, 0, MAX_FRAMES);
    for (int phase = 0; phase < squid_waveform_phase_count(phases); phase++) {
        uint8_t code = (uint8_t)squid_waveform_drive_code(phases, phase, (uint8_t)from, (uint8_t)to);
        if (code == SQUID_DRIVE_HOLD) continue;
        if (first < 0) first = phase;
        codes[phase - first] = code;
        length = phase - first + 1;
    }
    return length;
}

static int background; /* SQUID_LEVEL_BLACK or SQUID_LEVEL_WHITE */
static int celsius;

/* Strokes and boxes, and a patch of dithered gray: every other pixel of every other row.
 * `levels` are those on black; on white they are turned round. */
static void random_text(uint8_t* image, const int* levels, int level_count, int strokes) {
    memset(image, background * 0x11, WIDTH / 2 * HEIGHT);
    for (int i = 0; i < strokes; i++) {
        int x = rand() % WIDTH, y = rand() % HEIGHT, w = 1 + rand() % 9, h = 1 + rand() % 5;
        int level = levels[rand() % level_count] ^ background;
        for (int dy = 0; dy < h && y + dy < HEIGHT; dy++) {
            for (int dx = 0; dx < w && x + dx < WIDTH; dx++) set_level(image, x + dx, y + dy, level);
        }
    }
    const int left = rand() % WIDTH, top = rand() % HEIGHT;
    for (int y = top; y < HEIGHT && y < top + 12; y += 2) {
        for (int x = left; x < WIDTH && x < left + 40; x += 2) set_level(image, x, y, background ^ 0xF);
    }
}

/* A new pixel with background left and right of it. */
static bool new_single_dot(const uint8_t* glass, const uint8_t* target, int x, int y) {
    return level_at(glass, x, y) == background && level_at(target, x, y) != background &&
           (x == 0 || level_at(target, x - 1, y) == background) &&
           (x == WIDTH - 1 || level_at(target, x + 1, y) == background);
}

/* One update of `engine`, checked pixel by pixel. Returns how many pixels the edges drove. */
static int check_update(squid_engine_t* engine, const uint8_t* target, int mode, const squid_rect_t* area,
                        bool uses_edge_index) {
    static uint8_t glass[WIDTH / 2 * HEIGHT];
    static capture_t got;
    memcpy(glass, squid_engine_glass_state(engine), sizeof(glass));
    got.count = 0;
    const squid_frame_sink_t sink = {.context = &got, .scan_frame = capture_frame};
    const squid_update_request_t request = {.target_image = target,
                                            .waveform = squid_waveform_ed047tc2(),
                                            .mode = mode,
                                            .temperature_celsius = celsius,
                                            .area = area,
                                            .flags = SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE |
                                                     (background ? SQUID_UPDATE_LIGHTEN_ERASED_EDGES
                                                                 : SQUID_UPDATE_DARKEN_ERASED_EDGES)};
    squid_update_stats_t stats;
    CHECK(squid_engine_update(engine, &request, &sink, &stats) == SQUID_OK);

    const squid_waveform_phases_t* phases = squid_waveform_find_phases(request.waveform, mode, celsius);
    uint8_t erase[MAX_FRAMES];
    const int erase_length = sequence_of(phases, background ^ 0xF, background, erase);
    int net_frames = 0; /* toward the background, less those away from it */
    for (int frame = 0; frame < erase_length; frame++) {
        net_frames += erase[frame] == (background ? SQUID_DRIVE_TOWARD_WHITE : SQUID_DRIVE_TOWARD_BLACK) ? 1 : -1;
    }
    CHECK(net_frames == 21);
    const int share = background ? (mode == SQUID_MODE_DU ? 8 : 4) : (mode == SQUID_MODE_DU ? 7 : 3);
    memset(erase, 0, (size_t)(erase_length - net_frames / share));
    int edge_pixels = 0;
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            const bool inside = !area || (y >= area->top && y < area->top + area->height && x >= area->left &&
                                          x < area->left + area->width);
            const int from = level_at(glass, x, y);
            const int to = inside ? level_at(target, x, y) : from;
            uint8_t expected[MAX_FRAMES] = {0};
            if (from != to) sequence_of(phases, from, to, expected);
            bool edge = false;
            for (int near_y = y - 2; near_y <= y + 2; near_y++) {
                for (int near_x = x - 2; near_x <= x + 2; near_x++) {
                    if (near_x < 0 || near_x >= WIDTH || near_y < 0 || near_y >= HEIGHT) continue;
                    if (area && (near_y < area->top || near_y >= area->top + area->height || near_x < area->left ||
                                 near_x >= area->left + area->width)) {
                        continue;
                    }
                    edge |= level_at(glass, near_x, near_y) != background &&
                            level_at(target, near_x, near_y) == background;
                    edge |= new_single_dot(glass, target, near_x, near_y);
                }
            }
            edge = edge && inside && from == background && to == background && !uses_edge_index;
            if (edge) memcpy(expected, erase, sizeof(expected));
            edge_pixels += edge;
            for (int frame = 0; frame < got.count; frame++) CHECK(got.codes[frame][y][x] == expected[frame]);
            for (int frame = got.count; frame < MAX_FRAMES; frame++) CHECK(expected[frame] == 0);
        }
    }
    CHECK(memcmp(squid_engine_glass_state(engine), target, sizeof(glass)) == 0 || area);
    return edge_pixels;
}

/* Two updates on one engine: the second must not see the edges of the first. */
static int run_case(int mode, const int* levels, int level_count, int strokes, const squid_rect_t* area,
                    bool uses_edge_index) {
    static _Alignas(16) uint8_t target[WIDTH / 2 * HEIGHT];
    static _Alignas(16) uint8_t transitions[WIDTH * HEIGHT];
    squid_engine_t* engine = NULL;
    const squid_engine_config_t config = {
        .width = WIDTH, .height = HEIGHT, .use_transition_buffer = true, .transition_buffer = transitions};
    CHECK(squid_engine_create(&config, &engine) == SQUID_OK);
    random_text(squid_engine_glass_state(engine), levels, level_count, strokes);
    int edge_pixels = 0;
    for (int update = 0; update < 2; update++) {
        memset(transitions, 0xF0, sizeof(transitions)); /* what is not written must not be driven */
        random_text(target, levels, level_count, strokes);
        if (uses_edge_index) {
            set_level(squid_engine_glass_state(engine), 50, 20, 14 ^ background);
            set_level(target, 50, 20, 1 ^ background);
        }
        edge_pixels += check_update(engine, target, mode, area, uses_edge_index);
    }
    squid_engine_destroy(engine);
    return edge_pixels;
}

int main(void) {
    static const int black_white[] = {0, 15, 15};
    static const int text[] = {0, 5, 12, 15, 15};
    static const squid_rect_t part = {.left = 24, .top = 7, .width = 48, .height = 21};
    static const squid_rect_t words = {.left = 32, .top = 7, .width = 32, .height = 21}; /* whole 32-bit words */
    int edges = 0;
    srand(3);
    for (int round = 0; round < 80; round++) {
        background = round % 2 ? SQUID_LEVEL_WHITE : SQUID_LEVEL_BLACK;
        celsius = round % 4 < 2 ? 24 : 22; /* at 22, black -> white begins toward black */
        const int strokes = 1 + round / 2 * 2;
        edges += run_case(SQUID_MODE_DU, black_white, 3, strokes, NULL, false);
        edges += run_case(SQUID_MODE_GC16, text, 5, strokes, NULL, false);
        edges += run_case(SQUID_MODE_GC16, text, 5, strokes, &part, false);
        edges += run_case(SQUID_MODE_GC16, text, 5, strokes, &words, false);
        /* An image that makes the transition the edges borrow goes out right, without them. */
        CHECK(run_case(SQUID_MODE_GC16, text, 5, strokes, NULL, true) == 0);
    }
    CHECK(edges > 1000);
    printf("erased edges: %d edge pixels PASS\n", edges);
    return 0;
}
