/*
 * SQUID: update engine (see squid_engine.h).
 *
 * One update runs in three passes:
 *   analyze_rows()     per row: the span of 8-pixel groups that need driving
 *                      and the set of transitions in it
 *   plan_frames()      merge phases into runs (plan.h)
 *   render_and_scan()  render each run's frame once, hand it to the sink
 * and finally the glass state is updated to the target inside the area.
 *
 * CPU cost is kept low by doing as little per frame as possible:
 *   - rows with nothing to drive are never rendered (shared all-hold row)
 *   - in each frame, a row is skipped when none of its transitions is driven
 *     in that phase (common in GC16, where phases drive one level at a time)
 *   - a rendered row covers only its changed span; the rest of the row is
 *     zeroed when an update first renders the row into a frame buffer
 *   - the kernel works on 8 pixels per step (render_fast.c)
 *   - when every pixel starts from one level, or goes to one, a frame is
 *     rendered from the other image alone (find_pair_image)
 *
 * SPDX-License-Identifier: MIT
 */
#include "squid/squid_engine.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <malloc.h>
#endif
#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

#include "boards/common/display/epdiy/epd_internals.h"
#include "kernels.h"
#include "plan.h"
#include "scan_start.h"

/* Bytes of 4-bit image and of drive codes per 8-pixel group. */
#define GROUP_IMAGE_BYTES (SQUID_RENDER_PIXEL_GROUP / 2)
#define GROUP_DRIVE_BYTES (SQUID_RENDER_PIXEL_GROUP / 4)

/* SQUID_UPDATE_DARKEN_ERASED_EDGES and SQUID_UPDATE_LIGHTEN_ERASED_EDGES: how far
 * from an erased pixel, in rows and columns, and how many rows are in reach of
 * one row. */
#define EDGE_PIXELS 2
#define EDGE_ROWS (2 * EDGE_PIXELS + 1)
/* An edge gets the end of the drive an erased pixel gets: 1/n of its net frames,
 * those toward the background less those away from it. (Below 24 C, black ->
 * white in GC16 begins toward black.) Measured on an ED047TC2 at 24 C: on white fewer
 * frames do as well as on black, and leave less behind in the panel. */
#define EDGE_SHARE_GC16_ON_BLACK 3
#define EDGE_SHARE_DU_ON_BLACK 7
#define EDGE_SHARE_GC16_ON_WHITE 4
#define EDGE_SHARE_DU_ON_WHITE 8
/* What turns the transition of a background pixel that stays (0 for black, 0xFF
 * for white) into the index that stands for "next to an erased pixel" in such an
 * update: 14 -> 1 on black, 1 -> 14 on white, which text does not make. An update
 * that does make it is analyzed again without the edges. */
#define EDGE_TRANSITION_BITS 0x1E

/* Per-row result of the analysis pass. Groups are 8-pixel groups. */
typedef struct {
    uint16_t first_group; /* first group that needs driving */
    uint16_t end_group;   /* one past the last; first_group == end_group means clean */
} row_span_t;

/* One band of rows to render in a frame: rows [first_row, first_row + row_count)
 * are copied together; only those that need it are rendered. */
typedef struct {
    int first_row;
    int row_count;
} band_job_t;

/* Words [first, end) of a row of bits, 32 pixels each; empty when both are equal. */
typedef struct {
    int first;
    int end;
} word_range_t;

struct squid_engine {
    int width;
    int height;
    squid_code_packing_t packing;
    int image_row_bytes; /* width / 2: bytes per row of a 4-bit image */
    /* Bytes between target rows in the update running: image_row_bytes, or 0
     * when the target is one row for all (SQUID_UPDATE_TARGET_IS_ONE_ROW). */
    size_t target_row_stride;
    int drive_row_bytes; /* width / 4: bytes per row of packed drive codes */

    uint8_t* glass_state;  /* the 4-bit image the panel is believed to show */
    /* Rendered frames of drive codes, used in turn (see frame_buffer_count). */
    uint8_t* frame_buffers[SQUID_ENGINE_MAX_FRAME_BUFFERS];
    int frame_buffer_count;
    /* Per row, a bit for every frame buffer in which this update has zeroed the
     * row outside its span; and the bit of the buffer being rendered into. */
    uint8_t* margins_zeroed;
    uint8_t frame_buffer_bit;
    uint8_t* transition_buffer; /* NULL unless config.use_transition_buffer */
    bool engine_owns_glass_state;
    bool engine_owns_frame_buffer;
    bool engine_owns_transition_buffer;

    const uint8_t** frame_row_table;       /* one pointer per row, handed to the sink */
    uint8_t* all_hold_row;                 /* shared row of zeros for rows that drive nothing */
    row_span_t* row_spans;                 /* per row, from the analysis pass */
    squid_transition_set_t* row_transitions; /* per row: transitions in its span */
    int groups_rendered;                     /* 8-pixel groups rendered for the run being queued */
    /* Kept here rather than on the stack: ESP32 task stacks are small. */
    squid_frame_plan_t plan;      /* about 1 KB */
    squid_phase_lookup_t lookup;  /* 256 bytes */
    squid_phase_tables_t tables;  /* about 5 KB */

    /* The update running drives every pixel from or to `pair_level`: frames are
     * rendered from the rows of pair_image alone (find_pair_image). Else NULL. */
    const uint8_t* pair_image;
    size_t pair_row_stride;
    uint8_t pair_level;
    bool pair_level_is_target;
    squid_pixel_pair_tables_t pair_tables; /* 2 KB */

    /* The table rebuilt for SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE: 64 bytes
     * per phase, grown when a longer table needs it. */
    uint8_t* rescheduled_luts;
    int rescheduled_capacity_phases;
    EpdWaveformPhases rescheduled_phases;

    int64_t (*clock_us)(void); /* optional, for the *_us stats */

    /* Banded rendering (config.row_copier): the copier, the ring of bands in
     * fast memory, and per frame the list of bands that need rendering. */
    const squid_row_copier_t* row_copier;
    uint8_t* band_buffer;
    int band_rows;
    int band_slots;
    band_job_t* band_jobs; /* at most one per band of the panel */

    /* With a transition buffer, one bit per pixel each: the last EDGE_ROWS rows
     * compared, set within EDGE_PIXELS columns of an erased pixel, and the
     * pixels of the row being finished within reach of one. Only the words
     * in the ranges beside them are filled. */
    uint32_t* edge_rows;
    word_range_t edge_row_words[EDGE_ROWS];
    uint32_t edge_background; /* the level edges belong to, in all 8 pixels of an image word */
    uint32_t* edge_pixels;
    word_range_t edge_pixel_words;

    /* Analysis scratch, 1 for an index seen in the current row and all 0
     * between rows (collect_row_transitions). */
    _Alignas(4) uint8_t transition_seen[256];
};

_Static_assert(SQUID_ENGINE_MAX_FRAME_BUFFERS <= 8, "margins_zeroed has a bit for every frame buffer");

/* The update area after clamping, in 8-pixel groups horizontally. */
typedef struct {
    int first_group;
    int end_group; /* exclusive */
    int top;
    int bottom; /* exclusive */
} group_area_t;

/* True when `pointer` is a multiple of `alignment` (a power of two). */
static bool is_aligned(const void* pointer, uintptr_t alignment) {
    return ((uintptr_t)pointer & (alignment - 1)) == 0;
}

/*
 * Zeroed memory for the small tables read on every frame: the engine itself
 * (its lookup and gather tables), the per-row analysis and the row table. On
 * ESP-IDF they go to internal RAM when it has room, since malloc may use
 * PSRAM, where they compete in the data cache with the image data. The vector
 * kernels read them, so never RTC RAM. free() releases either.
 */
static void* allocate_fast(size_t size) {
#if defined(ESP_PLATFORM)
    void* memory = heap_caps_calloc(1, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_SIMD);
    return memory ? memory : heap_caps_calloc(1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return calloc(1, size);
#endif
}

/* 16-byte aligned memory (vector loads need it), for free_aligned(). */
static void* allocate_aligned(size_t size) {
#if defined(_WIN32)
    return _aligned_malloc(size, 16);
#else
    /* It wants the size to be a multiple of the alignment. */
    return aligned_alloc(16, (size + 15) / 16 * 16);
#endif
}

static void free_aligned(void* memory) {
#if defined(_WIN32)
    _aligned_free(memory);
#else
    free(memory);
#endif
}

squid_err_t squid_engine_create(const squid_engine_config_t* config, squid_engine_t** engine_out) {
    if (!config || !engine_out) return SQUID_ERR_ARG;
    if (config->width <= 0 || config->height <= 0) return SQUID_ERR_ARG;
    if (config->width % SQUID_RENDER_PIXEL_GROUP != 0) return SQUID_ERR_ARG;
    if (config->width / SQUID_RENDER_PIXEL_GROUP > UINT16_MAX) return SQUID_ERR_ARG;
    if (config->glass_state_buffer && !is_aligned(config->glass_state_buffer, 4)) return SQUID_ERR_ARG;
    if (config->frame_buffer && !is_aligned(config->frame_buffer, 16)) return SQUID_ERR_ARG;
    if (config->frame_buffer_count < 0 || config->frame_buffer_count > SQUID_ENGINE_MAX_FRAME_BUFFERS) {
        return SQUID_ERR_ARG;
    }
    /* A caller's buffer of several frames: each frame must stay 16-byte aligned. */
    if (config->frame_buffer && config->frame_buffer_count > 1 &&
        ((size_t)config->width / 4 * (size_t)config->height) % 16 != 0) {
        return SQUID_ERR_ARG;
    }
    if (config->row_copier) {
        const squid_row_copier_t* copier = config->row_copier;
        if (!config->use_transition_buffer) return SQUID_ERR_ARG;
        if (!copier->begin_frame || !copier->start_copy || !copier->wait_copies) return SQUID_ERR_ARG;
        if (!config->band_buffer || !is_aligned(config->band_buffer, 16)) return SQUID_ERR_ARG;
        if (config->band_rows < 1 || config->band_slots < 2) return SQUID_ERR_ARG;
    }
    if (config->use_transition_buffer) {
        if (config->width % SQUID_VECTOR_PIXEL_BLOCK != 0) return SQUID_ERR_ARG;
        if (config->transition_buffer && !is_aligned(config->transition_buffer, 16)) {
            return SQUID_ERR_ARG;
        }
    }

    squid_engine_t* engine = allocate_fast(sizeof(*engine));
    if (!engine) return SQUID_ERR_NO_MEM;
    engine->width = config->width;
    engine->height = config->height;
    engine->packing = config->packing;
    engine->image_row_bytes = config->width / 2;
    engine->drive_row_bytes = config->width / 4;
    engine->clock_us = config->clock_us;

    size_t glass_state_size = (size_t)engine->image_row_bytes * config->height;
    size_t frame_buffer_size = (size_t)engine->drive_row_bytes * config->height;

    engine->glass_state = config->glass_state_buffer;
    if (!engine->glass_state) {
        engine->glass_state = allocate_aligned(glass_state_size); /* vector analysis */
        engine->engine_owns_glass_state = true;
    }
    /* Frames sit back to back. Each must start 16-byte aligned; the size is
     * rounded up for the engine's own buffer (a caller's was checked above). */
    engine->frame_buffer_count = config->frame_buffer_count ? config->frame_buffer_count : 1;
    size_t frame_stride = (frame_buffer_size + 15) / 16 * 16;
    uint8_t* frames = config->frame_buffer;
    if (!frames) {
        frames = allocate_aligned(frame_stride * (size_t)engine->frame_buffer_count);
        engine->engine_owns_frame_buffer = true;
    }
    for (int index = 0; frames && index < engine->frame_buffer_count; index++) {
        engine->frame_buffers[index] = frames + frame_stride * (size_t)index;
    }
    if (config->use_transition_buffer) {
        engine->transition_buffer = config->transition_buffer;
        if (!engine->transition_buffer) {
            engine->transition_buffer = allocate_aligned((size_t)config->width * config->height);
            engine->engine_owns_transition_buffer = true;
        }
        /* width is a multiple of 32 here */
        engine->edge_rows = allocate_fast((size_t)EDGE_ROWS * (size_t)config->width / 8);
        engine->edge_pixels = allocate_fast((size_t)config->width / 8);
    }
    engine->frame_row_table = allocate_fast(sizeof(*engine->frame_row_table) * (size_t)config->height);
    engine->all_hold_row = allocate_fast((size_t)engine->drive_row_bytes);
    engine->row_spans = allocate_fast(sizeof(*engine->row_spans) * (size_t)config->height);
    engine->row_transitions = allocate_fast(sizeof(*engine->row_transitions) * (size_t)config->height);
    engine->margins_zeroed = allocate_fast((size_t)config->height);
    if (config->row_copier) {
        engine->row_copier = config->row_copier;
        engine->band_buffer = config->band_buffer;
        engine->band_rows = config->band_rows;
        engine->band_slots = config->band_slots;
        int band_count = (config->height + config->band_rows - 1) / config->band_rows;
        engine->band_jobs = malloc(sizeof(*engine->band_jobs) * (size_t)band_count);
    }

    bool allocation_failed = !engine->glass_state || !engine->frame_buffers[0] ||
                             (config->use_transition_buffer &&
                              (!engine->transition_buffer || !engine->edge_rows || !engine->edge_pixels)) ||
                             !engine->frame_row_table || !engine->all_hold_row ||
                             !engine->row_spans || !engine->row_transitions || !engine->margins_zeroed ||
                             (config->row_copier && !engine->band_jobs);
    if (allocation_failed) {
        squid_engine_destroy(engine);
        return SQUID_ERR_NO_MEM;
    }
    squid_engine_fill_glass_state(engine, SQUID_LEVEL_WHITE);
    *engine_out = engine;
    return SQUID_OK;
}

void squid_engine_destroy(squid_engine_t* engine) {
    if (!engine) return;
    if (engine->engine_owns_glass_state) free_aligned(engine->glass_state);
    if (engine->engine_owns_frame_buffer) free_aligned(engine->frame_buffers[0]);
    if (engine->engine_owns_transition_buffer) free_aligned(engine->transition_buffer);
    free(engine->frame_row_table);
    free(engine->all_hold_row);
    free(engine->row_spans);
    free(engine->row_transitions);
    free(engine->margins_zeroed);
    free(engine->edge_rows);
    free(engine->edge_pixels);
    free(engine->rescheduled_luts);
    free(engine->band_jobs);
    free(engine);
}

uint8_t* squid_engine_glass_state(squid_engine_t* engine) {
    return engine->glass_state;
}

void squid_engine_fill_glass_state(squid_engine_t* engine, uint8_t level) {
    uint8_t pixel_pair = (uint8_t)((level & 0x0F) | ((level & 0x0F) << 4));
    memset(engine->glass_state, pixel_pair, (size_t)engine->image_row_bytes * engine->height);
}

/*
 * Clamp the requested area to the panel and widen it horizontally to whole
 * 8-pixel groups. Returns false if the area is empty.
 */
static bool resolve_area(const squid_engine_t* engine, const squid_rect_t* requested,
                         group_area_t* area) {
    int left = 0;
    int top = 0;
    int right = engine->width;
    int bottom = engine->height;
    if (requested) {
        left = requested->left;
        top = requested->top;
        right = requested->left + requested->width;
        bottom = requested->top + requested->height;
        if (left < 0) left = 0;
        if (top < 0) top = 0;
        if (right > engine->width) right = engine->width;
        if (bottom > engine->height) bottom = engine->height;
        if (right <= left || bottom <= top) return false;
    }
    area->first_group = left / SQUID_RENDER_PIXEL_GROUP;
    area->end_group = (right + SQUID_RENDER_PIXEL_GROUP - 1) / SQUID_RENDER_PIXEL_GROUP;
    area->top = top;
    area->bottom = bottom;
    return true;
}

/* Row `row` of a full 4-bit image (target or glass state). */
static const uint8_t* image_row(const squid_engine_t* engine, const uint8_t* image, int row) {
    return image + (size_t)row * engine->image_row_bytes;
}

/* A row of the update's target (the same row for every row with a one-row target). */
static const uint8_t* target_image_row(const squid_engine_t* engine, const uint8_t* target_image, int row) {
    return target_image + (size_t)row * engine->target_row_stride;
}

/* Loads or stores 4 bytes the caller knows are 4-byte aligned. The builtin by its
 * name: Arduino compiles for the ESP32-S3 with -fno-builtin-memcpy, which makes
 * a plain memcpy() of 4 bytes a function call. */
static inline uint32_t load_word(const uint8_t* aligned_bytes) {
    uint32_t value;
    __builtin_memcpy(&value, __builtin_assume_aligned(aligned_bytes, 4), sizeof(value));
    return value;
}
static inline void store_word(uint8_t* aligned_bytes, uint32_t value) {
    __builtin_memcpy(__builtin_assume_aligned(aligned_bytes, 4), &value, sizeof(value));
}

/*
 * Remove the 16 "unchanged" transitions (level n -> level n, indices 0x00,
 * 0x11, ... 0xFF). In a differential update a changed pixel can never produce
 * one, so adding every pixel of a changed group and then removing these gives
 * exactly the set of transitions made by changed pixels.
 */
static void remove_unchanged_transitions(squid_transition_set_t* transitions) {
    for (int level = 0; level < SQUID_LEVEL_COUNT; level++) {
        uint8_t unchanged_index = squid_transition_index((uint8_t)level, (uint8_t)level);
        transitions->bits[unchanged_index >> 5] &= ~(1u << (unchanged_index & 31));
    }
}

/* Adds the transitions in `added` to `transitions`. */
static void add_transitions(squid_transition_set_t* transitions, const squid_transition_set_t* added) {
    for (int word_index = 0; word_index < 8; word_index++) transitions->bits[word_index] |= added->bits[word_index];
}

/* Spreads the two low bytes of `value` to bytes 0 and 2 of the result. */
static uint32_t spread_low_bytes(uint32_t value) {
    value &= 0xFFFFu;
    return (value | (value << 8)) & 0x00FF00FFu;
}

/*
 * The transition bytes of one 8-pixel group, in pixel order, as two words
 * (little-endian: the first pixel's byte is the low byte of `first_four`).
 * `even_transitions` holds pixels 0, 2, 4, 6 in bytes 0..3, `odd_transitions`
 * pixels 1, 3, 5, 7.
 */
static void store_group_transitions(uint8_t* group_output, uint32_t even_transitions,
                                    uint32_t odd_transitions) {
    uint32_t first_four = spread_low_bytes(even_transitions) | (spread_low_bytes(odd_transitions) << 8);
    uint32_t last_four =
        spread_low_bytes(even_transitions >> 16) | (spread_low_bytes(odd_transitions >> 16) << 8);
    store_word(group_output, first_four);
    store_word(group_output + 4, last_four);
}

/* Transition indices of the even pixels (0, 2, 4, 6) of a group, one per byte. */
static uint32_t even_pixel_transitions(uint32_t target_word, uint32_t glass_word) {
    return ((target_word & 0x0F0F0F0Fu) << 4) | (glass_word & 0x0F0F0F0Fu);
}

/* Transition indices of the odd pixels (1, 3, 5, 7) of a group, one per byte. */
static uint32_t odd_pixel_transitions(uint32_t target_word, uint32_t glass_word) {
    return (target_word & 0xF0F0F0F0u) | ((glass_word >> 4) & 0x0F0F0F0Fu);
}

/*
 * Analysis of one row without a transition buffer: one pass over the groups
 * of the area finds the dirty span and adds the transitions of every changed
 * pixel pair to the row's set. Returns the span (empty if clean).
 */
static row_span_t analyze_row_direct(squid_engine_t* engine, const uint8_t* target_image, int row,
                                     const group_area_t* area, bool drive_all_pixels,
                                     squid_transition_set_t* row_transitions) {
    const uint8_t* target_row = target_image_row(engine, target_image, row);
    const uint8_t* glass_row = image_row(engine, engine->glass_state, row);
    row_span_t span = {0, 0};
    squid_transition_set_clear(row_transitions);
    int first_group = -1;
    int last_group = -1;
    /* Neighbouring groups are often identical (margins, flat areas): their
     * transitions are already in the set. */
    bool have_previous_group = false;
    uint32_t previous_target_word = 0;
    uint32_t previous_glass_word = 0;

    for (int group = area->first_group; group < area->end_group; group++) {
        uint32_t target_word = load_word(target_row + group * GROUP_IMAGE_BYTES);
        uint32_t glass_word = load_word(glass_row + group * GROUP_IMAGE_BYTES);
        if (!drive_all_pixels && target_word == glass_word) continue;
        if (first_group < 0) first_group = group;
        last_group = group;
        bool same_as_previous = have_previous_group && target_word == previous_target_word &&
                                glass_word == previous_glass_word;
        if (same_as_previous) continue;
        uint32_t even_transitions = even_pixel_transitions(target_word, glass_word);
        uint32_t odd_transitions = odd_pixel_transitions(target_word, glass_word);
        /* Each image byte is a pixel pair; in a changed group most pairs of a
         * text page are still unchanged (background). */
        uint32_t differing_bits = target_word ^ glass_word;
        for (int byte_shift = 0; byte_shift < 32; byte_shift += 8) {
            if (!drive_all_pixels && ((differing_bits >> byte_shift) & 0xFFu) == 0) continue;
            squid_transition_set_add(row_transitions, (uint8_t)(even_transitions >> byte_shift));
            squid_transition_set_add(row_transitions, (uint8_t)(odd_transitions >> byte_shift));
        }
        have_previous_group = true;
        previous_target_word = target_word;
        previous_glass_word = glass_word;
    }
    if (first_group >= 0) {
        span.first_group = (uint16_t)first_group;
        span.end_group = (uint16_t)(last_group + 1);
    }
    return span;
}

/* Writes the transition bytes of groups [first_group, end_group) of one row. */
static void write_row_transitions(const uint8_t* target_row, const uint8_t* glass_row,
                                  uint8_t* transition_row, int first_group, int end_group) {
    for (int group = first_group; group < end_group; group++) {
        uint32_t target_word = load_word(target_row + group * GROUP_IMAGE_BYTES);
        uint32_t glass_word = load_word(glass_row + group * GROUP_IMAGE_BYTES);
        store_group_transitions(transition_row + group * SQUID_RENDER_PIXEL_GROUP,
                                even_pixel_transitions(target_word, glass_word),
                                odd_pixel_transitions(target_word, glass_word));
    }
}

/*
 * The set of transition indices in pixels [first_pixel, end_pixel) of a
 * transition row. Four pixels at a time, and four like the four before them
 * add nothing: most of a text page. The others mark their indices in
 * transition_seen, a byte store each. The marks become set bits once per row,
 * four at a time as well, since few of the 256 are set.
 */
static void collect_row_transitions(squid_engine_t* engine, const uint8_t* transition_row,
                                    int first_pixel, int end_pixel,
                                    squid_transition_set_t* row_transitions) {
    uint8_t* seen = engine->transition_seen;
    uint32_t previous_four = ~load_word(transition_row + first_pixel);
    for (int pixel_index = first_pixel; pixel_index < end_pixel; pixel_index += 4) {
        uint32_t four = load_word(transition_row + pixel_index);
        if (four == previous_four) continue;
        previous_four = four;
        seen[four & 0xFFu] = 1;
        seen[four >> 8 & 0xFFu] = 1;
        seen[four >> 16 & 0xFFu] = 1;
        seen[four >> 24] = 1;
    }
    for (int word_index = 0; word_index < 8; word_index++) {
        uint32_t bits = 0;
        for (int first_bit = 0; first_bit < 32; first_bit += 4, seen += 4) {
            uint32_t marks = load_word(seen);
            if (!marks) continue;
            store_word(seen, 0);
            /* The product puts the mark in byte n at bit 28 + n. */
            bits |= (marks * 0x10204080u) >> 28 << first_bit;
        }
        row_transitions->bits[word_index] = bits;
    }
}

/* What differs in one 8-pixel group of two image rows: 0 when nothing does. */
static uint32_t group_difference(const uint8_t* target_row, const uint8_t* glass_row, int group) {
    return load_word(target_row + group * GROUP_IMAGE_BYTES) ^ load_word(glass_row + group * GROUP_IMAGE_BYTES);
}

/*
 * The span from the first changed group of [first_group, end_group) to the
 * last, empty when there is none. From both ends, four groups a step: a small
 * change leaves most of every row to skip.
 */
static row_span_t find_changed_span(const uint8_t* target_row, const uint8_t* glass_row, int first_group,
                                    int end_group) {
    while (end_group - first_group >= 4 &&
           !(group_difference(target_row, glass_row, first_group) |
             group_difference(target_row, glass_row, first_group + 1) |
             group_difference(target_row, glass_row, first_group + 2) |
             group_difference(target_row, glass_row, first_group + 3))) {
        first_group += 4;
    }
    while (first_group < end_group && !group_difference(target_row, glass_row, first_group)) first_group++;
    while (end_group - first_group >= 4 &&
           !(group_difference(target_row, glass_row, end_group - 1) |
             group_difference(target_row, glass_row, end_group - 2) |
             group_difference(target_row, glass_row, end_group - 3) |
             group_difference(target_row, glass_row, end_group - 4))) {
        end_group -= 4;
    }
    while (end_group > first_group && !group_difference(target_row, glass_row, end_group - 1)) end_group--;
    row_span_t span = {(uint16_t)first_group, (uint16_t)end_group};
    return span;
}

/*
 * Writes the transition bytes of the span of `row`, unchanged groups inside it
 * included: what the renderer reads. The rest of the row keeps the bytes of
 * earlier updates. The buffer is in PSRAM, twice the size of an image, and
 * writing it is most of the time an analysis takes.
 *
 * The vector kernel writes whole 32-pixel blocks when it can access both
 * images (their rows are then 16-byte aligned too: a transition buffer needs a
 * width that is a multiple of 32, so image rows are multiples of 16 bytes).
 */
static void build_row_transitions(squid_engine_t* engine, const uint8_t* target_image, int row) {
    const row_span_t* span = &engine->row_spans[row];
    const uint8_t* target_row = target_image_row(engine, target_image, row);
    const uint8_t* glass_row = image_row(engine, engine->glass_state, row);
    uint8_t* transition_row = engine->transition_buffer + (size_t)row * engine->width;
    if (squid_vector_kernel_can_access(target_image) && squid_vector_kernel_can_access(engine->glass_state)) {
        const int groups_per_block = SQUID_VECTOR_PIXEL_BLOCK / SQUID_RENDER_PIXEL_GROUP;
        int first_block = span->first_group / groups_per_block;
        int end_block = (span->end_group + groups_per_block - 1) / groups_per_block;
        size_t block_image_offset = (size_t)first_block * (SQUID_VECTOR_PIXEL_BLOCK / 2);
        squid_transitions_from_images_vector(target_row + block_image_offset,
                                           glass_row + block_image_offset,
                                           transition_row + (size_t)first_block * SQUID_VECTOR_PIXEL_BLOCK,
                                           end_block - first_block);
    } else {
        write_row_transitions(target_row, glass_row, transition_row, span->first_group, span->end_group);
    }
}

/* True when the analysis found a pixel to drive in `row`. */
static bool row_is_dirty(const squid_engine_t* engine, int row) {
    return engine->row_spans[row].end_group > engine->row_spans[row].first_group;
}

static uint8_t edge_transition(const squid_engine_t* engine) {
    return (uint8_t)engine->edge_background ^ EDGE_TRANSITION_BITS;
}

/* The lowest bit of each pixel of an 8-pixel group, set where the pixel is not 0. */
static uint32_t pixels_not_zero(uint32_t pixels) {
    uint32_t bits = pixels | (pixels >> 2);
    return (bits | (bits >> 1)) & 0x11111111u;
}

/* The lowest bit of each 4-bit pixel, packed: the left pixel in bit 0. */
static uint32_t one_bit_per_pixel(uint32_t bits) {
    bits = (bits | (bits >> 3)) & 0x03030303u;
    bits = (bits | (bits >> 6)) & 0x000F000Fu;
    return (bits | (bits >> 12)) & 0xFFu;
}

/* The pixels of `drawn` in a group of the target row (without its background) that
 * have background left and right of them: the dots of a dithered gray. Text and
 * lines have none but where they are one pixel wide. */
static uint32_t single_dots(const squid_engine_t* engine, const uint8_t* target_row, int group, uint32_t drawn) {
    uint32_t here = pixels_not_zero(load_word(target_row + group * GROUP_IMAGE_BYTES) ^ engine->edge_background);
    uint32_t beside = here << 4 | here >> 4;
    if (group > 0) {
        beside |= pixels_not_zero(load_word(target_row + (group - 1) * GROUP_IMAGE_BYTES) ^ engine->edge_background) >> 28;
    }
    if (group + 1 < engine->width / SQUID_RENDER_PIXEL_GROUP) {
        beside |= pixels_not_zero(load_word(target_row + (group + 1) * GROUP_IMAGE_BYTES) ^ engine->edge_background) << 28;
    }
    return drawn & ~beside;
}

/* Fills the place of `row` in edge_rows: a bit per pixel, set within
 * EDGE_PIXELS columns of a pixel of the row that turns into background, or of a
 * new single dot. */
static void find_erased_edges(squid_engine_t* engine, const uint8_t* target_image, int row) {
    word_range_t* words = &engine->edge_row_words[row % EDGE_ROWS];
    words->first = words->end = 0;
    if (!row_is_dirty(engine, row)) return;
    const int word_count = engine->width / 32;
    const row_span_t* span = &engine->row_spans[row];
    uint32_t* edges = engine->edge_rows + row % EDGE_ROWS * word_count;
    /* The edges reach into the groups beside the span, no further. */
    const int first_word = span->first_group > 0 ? (span->first_group - 1) / 4 : 0;
    const int end_word = span->end_group / 4 + 1 < word_count ? span->end_group / 4 + 1 : word_count;
    memset(edges + first_word, 0, (size_t)(end_word - first_word) * sizeof(*edges));
    const uint8_t* target_row = target_image_row(engine, target_image, row);
    const uint8_t* glass_row = image_row(engine, engine->glass_state, row);
    const uint32_t background = engine->edge_background; /* background pixels become 0 */
    bool any = false;
    for (int group = span->first_group; group < span->end_group; group++) {
        uint32_t glass_word = load_word(glass_row + group * GROUP_IMAGE_BYTES) ^ background;
        uint32_t target_word = load_word(target_row + group * GROUP_IMAGE_BYTES) ^ background;
        if (target_word == glass_word) continue;
        uint32_t before_pixels = pixels_not_zero(glass_word);
        uint32_t after_pixels = pixels_not_zero(target_word);
        uint32_t sources = before_pixels & ~after_pixels;
        uint32_t drawn = after_pixels & ~before_pixels;
        if (drawn) sources |= single_dots(engine, target_row, group, drawn);
        if (!sources) continue;
        edges[group / 4] |= one_bit_per_pixel(sources) << (group % 4 * 8);
        any = true;
    }
    if (!any) return;
    words->first = first_word;
    words->end = end_word;
    /* Widen, also into the words beside: `before` and `here` are as they were. */
    uint32_t before = 0;
    uint32_t here = edges[first_word];
    for (int word = first_word; word < end_word; word++) {
        uint32_t after = word + 1 < end_word ? edges[word + 1] : 0;
        uint32_t near = here;
        for (int distance = 1; distance <= EDGE_PIXELS; distance++) {
            near |= here << distance | here >> distance | before >> (32 - distance) | after << (32 - distance);
        }
        edges[word] = near;
        before = here;
        here = after;
    }
}

/*
 * Sets edge_pixels to the pixels of `row` within reach of an erased one, when
 * edge_rows has all rows in reach, and widens the row's span to them. Returns
 * false when there are none.
 */
static bool find_edge_pixels(squid_engine_t* engine, const group_area_t* area, int row) {
    word_range_t words = {0, 0};
    for (int near_row = 0; near_row < EDGE_ROWS; near_row++) {
        const word_range_t* near = &engine->edge_row_words[near_row];
        if (near->first == near->end) continue;
        if (words.first == words.end || near->first < words.first) words.first = near->first;
        if (near->end > words.end) words.end = near->end;
    }
    if (words.first == words.end) return false;
    memset(engine->edge_pixels + words.first, 0, (size_t)(words.end - words.first) * sizeof(*engine->edge_pixels));
    for (int near_row = 0; near_row < EDGE_ROWS; near_row++) {
        const uint32_t* edges = engine->edge_rows + near_row * (engine->width / 32);
        const word_range_t* near = &engine->edge_row_words[near_row];
        for (int word = near->first; word < near->end; word++) engine->edge_pixels[word] |= edges[word];
    }

    /* Only inside the area, whose ends can be within a word. */
    if (words.first < area->first_group / 4) words.first = area->first_group / 4;
    if (words.end > (area->end_group + 3) / 4) words.end = (area->end_group + 3) / 4;
    if (words.first >= words.end) return false;
    if (words.first == area->first_group / 4) engine->edge_pixels[words.first] &= ~0u << (area->first_group % 4 * 8);
    if (area->end_group % 4 && words.end - 1 == area->end_group / 4) {
        engine->edge_pixels[words.end - 1] &= ~(~0u << (area->end_group % 4 * 8));
    }
    while (words.first < words.end && !engine->edge_pixels[words.first]) words.first++;
    while (words.first < words.end && !engine->edge_pixels[words.end - 1]) words.end--;
    engine->edge_pixel_words = words;
    if (words.first == words.end) return false;
    int first_group = words.first * 4 + __builtin_ctz(engine->edge_pixels[words.first]) / 8;
    int end_group = words.end * 4 - __builtin_clz(engine->edge_pixels[words.end - 1]) / 8;
    row_span_t* span = &engine->row_spans[row];
    if (!row_is_dirty(engine, row)) {
        *span = (row_span_t){(uint16_t)first_group, (uint16_t)end_group};
        return true;
    }
    if (first_group < span->first_group) span->first_group = (uint16_t)first_group;
    if (end_group > span->end_group) span->end_group = (uint16_t)end_group;
    return true;
}

/* Gives those pixels of edge_pixels edge_transition() that are background and stay
 * it: their transition is 0 on black, 0xFF on white. Returns false when none are. */
static bool mark_edge_pixels(squid_engine_t* engine, int row) {
    uint8_t* transition_row = engine->transition_buffer + (size_t)row * engine->width;
    const uint32_t background = engine->edge_background;
    uint32_t any = 0;
    for (int word = engine->edge_pixel_words.first; word < engine->edge_pixel_words.end; word++) {
        uint8_t* four_pixels = transition_row + word * 32;
        for (uint32_t pixels = engine->edge_pixels[word]; pixels; pixels >>= 4, four_pixels += 4) {
            if (!(pixels & 0xFu)) continue;
            uint32_t transitions = load_word(four_pixels);
            uint32_t others = transitions ^ background; /* a byte of 0: a background pixel that stays */
            uint32_t staying = ~(((others & 0x7F7F7F7Fu) + 0x7F7F7F7Fu) | others) >> 7;
            /* The product puts bit n of the four at bit 8 * n. */
            uint32_t marks = (pixels & 0xFu) * 0x00204081u & staying & 0x01010101u;
            any |= marks;
            store_word(four_pixels, transitions ^ marks * EDGE_TRANSITION_BITS);
        }
    }
    return any != 0;
}

/*
 * The second half of a row's analysis with a transition buffer, once its
 * changed span is known, and with `erased_edges` those of the rows in reach:
 * the transition bytes of the span and the set of those in it.
 */
static void finish_row(squid_engine_t* engine, const uint8_t* target_image, const group_area_t* area, int row,
                       bool drive_all_pixels, squid_transition_set_t* transitions_present, bool* erased_edges) {
    const row_span_t changed = engine->row_spans[row];
    const bool has_edges = erased_edges && find_edge_pixels(engine, area, row);
    if (!row_is_dirty(engine, row)) return;
    build_row_transitions(engine, target_image, row);

    squid_transition_set_t* row_transitions = &engine->row_transitions[row];
    if (changed.first_group < changed.end_group) {
        /* Unchanged pixels inside the span add only n -> n transitions. */
        collect_row_transitions(engine, engine->transition_buffer + (size_t)row * engine->width,
                                changed.first_group * SQUID_RENDER_PIXEL_GROUP,
                                changed.end_group * SQUID_RENDER_PIXEL_GROUP, row_transitions);
        if (!drive_all_pixels) remove_unchanged_transitions(row_transitions);
        add_transitions(transitions_present, row_transitions);
    } else {
        squid_transition_set_clear(row_transitions);
    }
    if (!has_edges) return;
    if (!mark_edge_pixels(engine, row)) {
        engine->row_spans[row] = changed;
        return;
    }
    squid_transition_set_add(row_transitions, edge_transition(engine));
    *erased_edges = true;
}

/*
 * Pass 1: for every row in the area, find the span of groups that need
 * driving and the transitions in it; union them into `transitions_present`.
 * Rows outside the area get an empty span. Returns the dirty-row count.
 *
 * `erased_edges` (NULL: not wanted) also marks the pixels of
 * SQUID_UPDATE_DARKEN_ERASED_EDGES or SQUID_UPDATE_LIGHTEN_ERASED_EDGES: each
 * row is finished as soon as the rows below it that are in reach are compared,
 * while it is still in the cache.
 * It receives whether there are any; edge_transition() is in
 * `transitions_present` only when a pixel of the image makes it.
 */
static int analyze_rows(squid_engine_t* engine, const uint8_t* target_image,
                        const group_area_t* area, bool drive_all_pixels,
                        squid_transition_set_t* transitions_present, bool* erased_edges) {
    squid_transition_set_clear(transitions_present);
    memset(engine->row_spans, 0, sizeof(*engine->row_spans) * (size_t)engine->height);
    if (erased_edges) *erased_edges = false;
    memset(engine->edge_row_words, 0, sizeof(engine->edge_row_words)); /* the rows above have no edges */

    for (int row = area->top; row < area->bottom; row++) {
        if (!engine->transition_buffer) {
            squid_transition_set_t* row_transitions = &engine->row_transitions[row];
            engine->row_spans[row] =
                analyze_row_direct(engine, target_image, row, area, drive_all_pixels, row_transitions);
            if (!row_is_dirty(engine, row)) continue;
            if (!drive_all_pixels) remove_unchanged_transitions(row_transitions);
            add_transitions(transitions_present, row_transitions);
            continue;
        }
        const row_span_t whole_area = {(uint16_t)area->first_group, (uint16_t)area->end_group};
        engine->row_spans[row] =
            drive_all_pixels ? whole_area
                             : find_changed_span(target_image_row(engine, target_image, row),
                                                 image_row(engine, engine->glass_state, row), area->first_group,
                                                 area->end_group);
        if (!erased_edges) {
            finish_row(engine, target_image, area, row, drive_all_pixels, transitions_present, NULL);
            continue;
        }
        find_erased_edges(engine, target_image, row);
        if (row - EDGE_PIXELS >= area->top) {
            finish_row(engine, target_image, area, row - EDGE_PIXELS, drive_all_pixels, transitions_present,
                       erased_edges);
        }
    }
    /* The last rows have none below them. */
    for (int row = area->bottom; erased_edges && row < area->bottom + EDGE_PIXELS; row++) {
        engine->edge_row_words[row % EDGE_ROWS] = (word_range_t){0, 0};
        if (row - EDGE_PIXELS < area->top) continue;
        finish_row(engine, target_image, area, row - EDGE_PIXELS, drive_all_pixels, transitions_present,
                   erased_edges);
    }
    int dirty_row_count = 0;
    for (int row = area->top; row < area->bottom; row++) dirty_row_count += row_is_dirty(engine, row);
    return dirty_row_count;
}

/* Room for a rescheduled table of `phase_count` phases; false when there is no memory. */
static bool reserve_rescheduled_phases(squid_engine_t* engine, int phase_count) {
    if (phase_count <= engine->rescheduled_capacity_phases) return true;
    uint8_t* grown = realloc(engine->rescheduled_luts, (size_t)phase_count * 64);
    if (!grown) return false;
    engine->rescheduled_luts = grown;
    engine->rescheduled_capacity_phases = phase_count;
    return true;
}

/*
 * For SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE: a copy of `source` in which
 * every transition in `present` starts at phase 0. Each keeps its own
 * sequence from its first push to its last, idle gaps inside it included;
 * trailing hold phases after the latest last push are omitted because
 * render_and_scan() appends SQUID_ENGINE_DISCHARGE_FRAMES (0 V) at the end of
 * every update. Transitions not present are all hold.
 * With `edge_share` (0: no erased edges), edge_transition() gets the end of the
 * drive from the other of black and white to the background, 1/edge_share of its
 * net frames, at the time an erased pixel gets them.
 * Returns `source` unchanged when it has per-phase times, nothing in
 * `present` is driven, or the table cannot be allocated.
 */
static const squid_waveform_phases_t* reschedule_to_start_at_once(squid_engine_t* engine,
                                                                const EpdWaveformPhases* source,
                                                                const squid_transition_set_t* present,
                                                                int edge_share) {
    if (source->phase_times) return source; /* refused before this; kept for safety */
    const int phase_count = source->phases;
    const uint8_t background = (uint8_t)(engine->edge_background & 0xFu);
    int first_push[256];
    int erase_length = 0;
    int edge_length = 0;
    int sequence_length_max = 0;
    for (int transition = 0; transition < 256; transition++) {
        first_push[transition] = -1;
        const bool edge = edge_share && transition == edge_transition(engine);
        if (!edge && !squid_transition_set_contains(present, (uint8_t)transition)) continue;
        uint8_t target_level = edge ? background : squid_transition_target((uint8_t)transition);
        uint8_t current_level = edge ? background ^ 0xFu : squid_transition_current((uint8_t)transition);
        int last_push = -1;
        int net_frames_toward_white = 0;
        for (int phase = 0; phase < phase_count; phase++) {
            const uint8_t code = squid_waveform_drive_code(source, phase, current_level, target_level);
            if (code == SQUID_DRIVE_HOLD) continue;
            if (first_push[transition] < 0) first_push[transition] = phase;
            last_push = phase;
            net_frames_toward_white += code == SQUID_DRIVE_TOWARD_WHITE ? 1 : -1;
        }
        if (last_push < 0) continue;
        int sequence_length = last_push - first_push[transition] + 1;
        if (edge) {
            erase_length = sequence_length;
            edge_length = abs(net_frames_toward_white) / edge_share;
        }
        if (sequence_length > sequence_length_max) sequence_length_max = sequence_length;
    }
    if (sequence_length_max == 0) return source;
    const int new_phase_count = sequence_length_max;

    if (!reserve_rescheduled_phases(engine, new_phase_count)) return source;
    uint8_t* luts = engine->rescheduled_luts;
    memset(luts, 0, (size_t)new_phase_count * 64);
    for (int transition = 0; transition < 256; transition++) {
        if (first_push[transition] < 0) continue;
        uint8_t target_level = squid_transition_target((uint8_t)transition);
        uint8_t current_level = squid_transition_current((uint8_t)transition);
        int shift = 6 - 2 * (current_level % 4);
        const bool edge = edge_share && transition == edge_transition(engine);
        const int first_new_phase = edge ? erase_length - edge_length : 0;
        for (int phase = first_push[transition] + first_new_phase; phase < phase_count; phase++) {
            int new_phase = phase - first_push[transition];
            if (new_phase >= new_phase_count) break;
            uint8_t code = squid_waveform_drive_code(source, phase, edge ? background ^ 0xFu : current_level,
                                                     edge ? background : target_level);
            luts[(size_t)new_phase * 64 + target_level * 4 + current_level / 4] |= (uint8_t)(code << shift);
        }
    }
    engine->rescheduled_phases.phases = new_phase_count;
    engine->rescheduled_phases.luts = luts;
    engine->rescheduled_phases.phase_times = NULL;
    return &engine->rescheduled_phases;
}

/* True when `phases` pushes a pixel going from `current_level` to `target_level` in any phase. */
static bool transition_is_driven(const squid_waveform_phases_t* phases, uint8_t current_level,
                                 uint8_t target_level) {
    int phase_count = squid_waveform_phase_count(phases);
    for (int phase = 0; phase < phase_count; phase++) {
        if (squid_waveform_drive_code(phases, phase, current_level, target_level) != SQUID_DRIVE_HOLD) return true;
    }
    return false;
}

/*
 * True when the table can bring every transition in `present` to its target
 * level. Two cases cannot be: a change the table never drives (the pixel would
 * keep its old level), and a gray target in DU or A2, modes for black and
 * white targets only (the pixel would stay as it is or go to black or white).
 * Scanning them would leave the glass state wrong, and with it every later
 * differential update of those pixels. An unchanged pixel the table leaves
 * alone is fine in any mode.
 */
static bool transitions_reach_targets(const squid_waveform_phases_t* phases, int mode,
                                      const squid_transition_set_t* present) {
    bool black_and_white_mode = mode == SQUID_MODE_DU || mode == SQUID_MODE_A2;
    for (int transition = 0; transition < 256; transition++) {
        if (!squid_transition_set_contains(present, (uint8_t)transition)) continue;
        uint8_t target_level = squid_transition_target((uint8_t)transition);
        uint8_t current_level = squid_transition_current((uint8_t)transition);
        bool changed = target_level != current_level;
        bool driven = transition_is_driven(phases, current_level, target_level);
        if (changed && !driven) return false;
        bool gray_target = target_level != SQUID_LEVEL_BLACK && target_level != SQUID_LEVEL_WHITE;
        if (black_and_white_mode && gray_target && driven) return false;
    }
    return true;
}

/* Pass 2: build engine->plan from the update flags. */
static squid_err_t plan_frames(squid_engine_t* engine, const squid_waveform_phases_t* phases,
                             const squid_transition_set_t* transitions_present,
                             unsigned update_flags) {
    unsigned plan_flags = 0;
    if (update_flags & SQUID_UPDATE_NO_PLANNING) {
        plan_flags = SQUID_PLAN_NO_MERGING;
    } else if (!(update_flags & SQUID_UPDATE_KEEP_IDLE_LEADING_PHASES)) {
        plan_flags = SQUID_PLAN_SKIP_IDLE_LEADING_PHASES;
    }
    return squid_frame_plan_build(phases, transitions_present, plan_flags, &engine->plan);
}

/*
 * The row of the frame buffer being rendered into, ready for its span: what is
 * outside the span is zero. A row's span is the same in every frame of an
 * update, so this has to be done once per buffer. Not before the first frame
 * for all rows at once: most of a page is then zeroed only to be rendered over.
 */
static uint8_t* get_row_to_render(squid_engine_t* engine, int row, uint8_t* frame_buffer) {
    uint8_t* drive_row = frame_buffer + (size_t)row * engine->drive_row_bytes;
    if (engine->margins_zeroed[row] & engine->frame_buffer_bit) return drive_row;
    engine->margins_zeroed[row] |= engine->frame_buffer_bit;
    size_t span_start = (size_t)engine->row_spans[row].first_group * GROUP_DRIVE_BYTES;
    size_t span_end = (size_t)engine->row_spans[row].end_group * GROUP_DRIVE_BYTES;
    memset(drive_row, 0, span_start);
    memset(drive_row + span_end, 0, (size_t)engine->drive_row_bytes - span_end);
    return drive_row;
}

/* Microseconds from the engine's clock, or 0 without one. */
static int64_t engine_now_us(const squid_engine_t* engine) {
    return engine->clock_us ? engine->clock_us() : 0;
}

/* Whether `row` has a pixel driven in the phase of `tables`. */
static bool row_drives_in_phase(const squid_engine_t* engine, const squid_phase_tables_t* tables,
                                int row) {
    return row_is_dirty(engine, row) &&
           squid_transition_sets_intersect(&engine->row_transitions[row], &tables->driven_transitions);
}

/*
 * Whether `row` is rendered in the frame whose tables are `tables`. Rows that
 * are not point at the shared all-hold row; the counts go to `stats`.
 */
static bool row_needs_render(squid_engine_t* engine, const squid_phase_tables_t* tables, int row,
                             squid_update_stats_t* stats) {
    engine->frame_row_table[row] = engine->all_hold_row;
    if (!row_is_dirty(engine, row)) {
        stats->rows_sent_as_zero++;
        return false;
    }
    if (!squid_transition_sets_intersect(&engine->row_transitions[row], &tables->driven_transitions)) {
        stats->rows_sent_as_zero++;
        stats->rows_skipped_idle_in_phase++;
        return false;
    }
    return true;
}

static void count_rendered_row(squid_engine_t* engine, const row_span_t* span, squid_update_stats_t* stats) {
    engine->groups_rendered += span->end_group - span->first_group;
    stats->rows_rendered++;
}

/* Renders the dirty span of `row` from its transition row (in the transition
 * buffer or in a band copy). The row's transitions intersect this phase's
 * driven set, so at least one code in the span is not HOLD. */
static void render_row_from_transitions(squid_engine_t* engine, const squid_phase_tables_t* tables,
                                        int row, const uint8_t* transition_row,
                                        uint8_t* frame_buffer, squid_update_stats_t* stats) {
    const row_span_t* span = &engine->row_spans[row];
    uint8_t* drive_row = get_row_to_render(engine, row, frame_buffer);
    squid_render_transitions_span(tables, transition_row, drive_row,
                                span->first_group * SQUID_RENDER_PIXEL_GROUP,
                                span->end_group * SQUID_RENDER_PIXEL_GROUP);
    engine->frame_row_table[row] = drive_row;
    count_rendered_row(engine, span, stats);
}

/* Starts copying band job `job_index` into its slot of the band ring. */
static squid_err_t start_band_copy(squid_engine_t* engine, int job_index) {
    const band_job_t* job = &engine->band_jobs[job_index];
    size_t band_bytes = (size_t)engine->band_rows * engine->width;
    uint8_t* slot = engine->band_buffer + (size_t)(job_index % engine->band_slots) * band_bytes;
    const uint8_t* source = engine->transition_buffer + (size_t)job->first_row * engine->width;
    return engine->row_copier->start_copy(engine->row_copier->context, slot, source,
                                          (size_t)job->row_count * engine->width);
}

/*
 * Banded rendering (config.row_copier). The panel is cut into bands of
 * band_rows rows; a band with rows to render becomes a job, trimmed to its
 * first and last such row. Jobs are copied into the ring band_slots - 1 ahead
 * of the one being rendered; a slot is refilled only after its job is
 * rendered. On a copier error every copy started is waited for, so none is
 * still writing into the ring when the update returns.
 */
static squid_err_t render_frame_banded(squid_engine_t* engine, const squid_phase_tables_t* tables,
                                     uint8_t* frame_buffer, squid_update_stats_t* stats) {
    int job_count = 0;
    for (int band_start = 0; band_start < engine->height; band_start += engine->band_rows) {
        int band_end = band_start + engine->band_rows;
        if (band_end > engine->height) band_end = engine->height;
        int first_row = -1;
        int last_row = -1;
        for (int row = band_start; row < band_end; row++) {
            if (!row_needs_render(engine, tables, row, stats)) continue;
            if (first_row < 0) first_row = row;
            last_row = row;
        }
        if (first_row < 0) continue;
        engine->band_jobs[job_count].first_row = first_row;
        engine->band_jobs[job_count].row_count = last_row - first_row + 1;
        job_count++;
    }
    if (job_count == 0) return SQUID_OK;

    const squid_row_copier_t* copier = engine->row_copier;
    copier->begin_frame(copier->context);
    int copies_started = 0;
    squid_err_t result = SQUID_OK;
    while (copies_started < job_count && copies_started < engine->band_slots) {
        result = start_band_copy(engine, copies_started);
        if (result != SQUID_OK) break;
        copies_started++;
    }
    size_t band_bytes = (size_t)engine->band_rows * engine->width;
    for (int job_index = 0; result == SQUID_OK && job_index < job_count; job_index++) {
        int64_t wait_start_us = engine_now_us(engine);
        result = copier->wait_copies(copier->context, (uint32_t)(job_index + 1));
        stats->copy_wait_total_us += (int32_t)(engine_now_us(engine) - wait_start_us);
        if (result != SQUID_OK) break;
        stats->band_copies++;

        const band_job_t* job = &engine->band_jobs[job_index];
        const uint8_t* slot = engine->band_buffer + (size_t)(job_index % engine->band_slots) * band_bytes;
        for (int row = job->first_row; row < job->first_row + job->row_count; row++) {
            /* Rows inside the job that drive nothing keep the all-hold row
             * that row_needs_render gave them. */
            if (!row_drives_in_phase(engine, tables, row)) continue;
            render_row_from_transitions(engine, tables, row,
                                        slot + (size_t)(row - job->first_row) * engine->width,
                                        frame_buffer, stats);
        }
        /* This job's slot is free: refill it with the next job that maps to it. */
        if (copies_started < job_count) {
            result = start_band_copy(engine, copies_started);
            if (result == SQUID_OK) copies_started++;
        }
    }
    if (result != SQUID_OK) {
        copier->wait_copies(copier->context, (uint32_t)copies_started);
        return SQUID_ERR_IO;
    }
    return SQUID_OK;
}

/* The only level in `levels` (a bit per level), or -1 when it has several. */
static int get_only_level(uint32_t levels) {
    for (int level = 0; level < SQUID_LEVEL_COUNT; level++) {
        if (levels == 1u << level) return level;
    }
    return -1;
}

/*
 * Sets pair_image when every transition of the update has the same current level
 * or the same target level, and rendering from the other image is the faster
 * way: always without a transition buffer, else only with the assembly kernel,
 * which must be able to read the image.
 * An update that leaves unchanged pixels alone never qualifies: its transitions
 * say nothing about those, and they lie among the changed ones.
 */
static void find_pair_image(squid_engine_t* engine, const uint8_t* target_image, bool drive_all_pixels,
                            const squid_transition_set_t* transitions_present) {
    engine->pair_image = NULL;
    if (!drive_all_pixels) return;
    uint32_t target_levels = 0;
    uint32_t current_levels = 0;
    for (int transition = 0; transition < 256; transition++) {
        if (!squid_transition_set_contains(transitions_present, (uint8_t)transition)) continue;
        target_levels |= 1u << squid_transition_target((uint8_t)transition);
        current_levels |= 1u << squid_transition_current((uint8_t)transition);
    }
    int level = get_only_level(current_levels);
    bool level_is_target = level < 0;
    if (level_is_target) level = get_only_level(target_levels);
    if (level < 0) return;
    const uint8_t* image = level_is_target ? engine->glass_state : target_image;
    if (engine->transition_buffer &&
        !(squid_pixel_pair_kernel_available() && squid_vector_kernel_can_access(image))) {
        return;
    }
    engine->pair_image = image;
    engine->pair_row_stride = level_is_target ? (size_t)engine->image_row_bytes : engine->target_row_stride;
    engine->pair_level = (uint8_t)level;
    engine->pair_level_is_target = level_is_target;
}

/* Renders the dirty span of `row` from pair_image. */
static void render_row_from_pairs(squid_engine_t* engine, int row, uint8_t* frame_buffer,
                                  squid_update_stats_t* stats) {
    const row_span_t* span = &engine->row_spans[row];
    uint8_t* drive_row = get_row_to_render(engine, row, frame_buffer);
    squid_render_pixel_pairs_span(&engine->pair_tables,
                                  engine->pair_image + (size_t)row * engine->pair_row_stride, drive_row,
                                  span->first_group * SQUID_RENDER_PIXEL_GROUP,
                                  span->end_group * SQUID_RENDER_PIXEL_GROUP);
    engine->frame_row_table[row] = drive_row;
    count_rendered_row(engine, span, stats);
}

/*
 * Renders one frame into `frame_buffer` and points frame_row_table at its
 * rows. Rows that drive nothing in this phase point at the shared all-hold
 * row instead and are not rendered at all.
 */
static squid_err_t render_frame(squid_engine_t* engine, const squid_phase_tables_t* tables,
                              const uint8_t* target_image, uint8_t* frame_buffer,
                              squid_update_stats_t* stats) {
    if (engine->row_copier && !engine->pair_image) {
        return render_frame_banded(engine, tables, frame_buffer, stats);
    }
    for (int row = 0; row < engine->height; row++) {
        if (!row_needs_render(engine, tables, row, stats)) continue;
        if (engine->pair_image) {
            render_row_from_pairs(engine, row, frame_buffer, stats);
            continue;
        }
        if (engine->transition_buffer) {
            render_row_from_transitions(engine, tables, row,
                                        engine->transition_buffer + (size_t)row * engine->width,
                                        frame_buffer, stats);
            continue;
        }
        const row_span_t* span = &engine->row_spans[row];
        int span_pixels = (span->end_group - span->first_group) * SQUID_RENDER_PIXEL_GROUP;
        uint8_t* drive_row = get_row_to_render(engine, row, frame_buffer);
        count_rendered_row(engine, span, stats);
        bool row_drives_something = squid_render_drive_row_fast(
            tables, target_image_row(engine, target_image, row) + span->first_group * GROUP_IMAGE_BYTES,
            image_row(engine, engine->glass_state, row) + span->first_group * GROUP_IMAGE_BYTES,
            drive_row + span->first_group * GROUP_DRIVE_BYTES, span_pixels);
        if (row_drives_something) {
            engine->frame_row_table[row] = drive_row;
        } else {
            stats->rows_sent_as_zero++;
        }
    }
    return SQUID_OK;
}

/* A queueing sink (see squid_frame_sink_t) has both stream functions. */
static bool sink_queues_frames(const squid_frame_sink_t* sink) {
    return sink->wait_until_pending && sink->finish;
}

static int count_dirty_groups(const squid_engine_t* engine) {
    int groups = 0;
    for (int row = 0; row < engine->height; row++) {
        groups += engine->row_spans[row].end_group - engine->row_spans[row].first_group;
    }
    return groups;
}

/*
 * The longest time to render a run of this update, going by one that rendered
 * `rows` with `groups` in `render_us`. A later run may have to render every
 * dirty row. A row costs something, and so does a group, so that takes no more
 * times as long as there are more rows or more groups, whichever is more.
 */
static int64_t longest_render_us(int32_t render_us, int rows, int groups, int dirty_rows, int dirty_groups) {
    int64_t by_rows = (int64_t)render_us * dirty_rows / rows;
    int64_t by_groups = (int64_t)render_us * dirty_groups / groups;
    return by_rows > by_groups ? by_rows : by_groups;
}

/*
 * Starts the scan when rendering will keep ahead of it. `render_us` and
 * `queue_us` are what the run just queued took; it rendered `rows` with
 * `groups`. Returns true once the scan runs.
 */
static bool start_scan_if_ahead(squid_engine_t* engine, const squid_frame_sink_t* sink, int32_t render_us,
                                int32_t queue_us, int rows, int groups, int64_t* slowest_run_us,
                                squid_update_stats_t* stats) {
    if (rows == 0) return false; /* says nothing about the runs to come */
    int64_t run_us =
        longest_render_us(render_us, rows, groups, stats->dirty_rows, count_dirty_groups(engine)) + queue_us;
    if (run_us > *slowest_run_us) *slowest_run_us = run_us;
    const squid_scan_pace_t pace = {
        .buffer_count = engine->frame_buffer_count,
        .frame_us = (int32_t)sink->frame_us,
        .queue_lead_us = (int32_t)sink->queue_lead_us,
        .run_us = *slowest_run_us * SQUID_RENDER_DURING_SCAN_PERCENT / 100,
    };
    if (!squid_scan_can_start(&engine->plan, stats->frames_rendered, &pace)) return false;
    if (sink->start(sink->context)) stats->runs_before_start = stats->frames_rendered;
    return true;
}

/* Render each planned run once and hand it to the sink (see render_and_scan). */
static squid_err_t queue_frames(squid_engine_t* engine, const squid_waveform_phases_t* phases,
                              const uint8_t* target_image, bool drive_all_pixels,
                              const squid_frame_sink_t* sink, squid_update_stats_t* stats) {
    bool queueing = sink_queues_frames(sink);
    memset(engine->margins_zeroed, 0, (size_t)engine->height);
    bool may_start_scan = queueing && sink->start && sink->frame_us > 0 && engine->clock_us;
    int64_t slowest_run_us = 0;
    for (int run_index = 0; run_index < engine->plan.run_count; run_index++) {
        const squid_phase_run_t* run = &engine->plan.runs[run_index];
        int buffer_index = run_index % engine->frame_buffer_count;
        /* The buffer was last used by run (run_index - count): with at most
         * count - 1 calls unscanned, that one is done. */
        if (queueing && run_index >= engine->frame_buffer_count) {
            int64_t wait_start_us = engine_now_us(engine);
            squid_err_t wait_result =
                sink->wait_until_pending(sink->context, engine->frame_buffer_count - 1);
            stats->sink_wait_total_us += (int32_t)(engine_now_us(engine) - wait_start_us);
            if (wait_result != SQUID_OK) return SQUID_ERR_SINK;
        }
        int rows_before = stats->rows_rendered;
        engine->groups_rendered = 0;
        int64_t render_start_us = engine_now_us(engine);
        squid_phase_lookup_build(&engine->lookup, phases, run->phase_index);
        squid_phase_tables_build(&engine->tables, &engine->lookup, engine->packing, !drive_all_pixels);
        if (engine->pair_image) {
            squid_pixel_pair_tables_build(&engine->pair_tables, &engine->lookup, engine->packing,
                                          engine->pair_level, engine->pair_level_is_target);
        }
        engine->frame_buffer_bit = (uint8_t)(1u << buffer_index);
        squid_err_t render_result = render_frame(engine, &engine->tables, target_image,
                                               engine->frame_buffers[buffer_index], stats);
        if (render_result != SQUID_OK) return render_result;
        int32_t render_us = (int32_t)(engine_now_us(engine) - render_start_us);
        if (run_index == 0) stats->first_frame_render_us = render_us;
        stats->render_total_us += render_us;
        if (render_us > stats->render_max_us) stats->render_max_us = render_us;

        squid_err_t sink_result = sink->scan_frame(sink->context, engine->frame_row_table,
                                                 engine->height, run->frame_count);
        if (sink_result != SQUID_OK) return SQUID_ERR_SINK;
        stats->frames_rendered++;
        stats->frames_scanned += run->frame_count;

        /* With every buffer queued the sink has started, or does when the engine waits for it. */
        if (stats->frames_rendered >= engine->frame_buffer_count) may_start_scan = false;
        if (may_start_scan) {
            int32_t queue_us = (int32_t)(engine_now_us(engine) - render_start_us) - render_us;
            may_start_scan = !start_scan_if_ahead(engine, sink, render_us, queue_us,
                                                  stats->rows_rendered - rows_before, engine->groups_rendered,
                                                  &slowest_run_us, stats);
        }
    }

    return SQUID_OK;
}

/* Queues `frame_count` frames in which no pixel is driven. */
static squid_err_t queue_hold_frames(squid_engine_t* engine, const squid_frame_sink_t* sink, int frame_count) {
    for (int row = 0; row < engine->height; row++) {
        engine->frame_row_table[row] = engine->all_hold_row;
    }
    return sink->scan_frame(sink->context, engine->frame_row_table, engine->height, frame_count);
}

/*
 * End with all-hold frames so every pixel is rewritten to 0 V: a pixel keeps
 * the voltage of the last frame written to it, so without this the last push
 * of a table that ends on a drive phase would keep acting after the update
 * (until the charge leaks away or the panel powers down). These rows all
 * point at the shared all-hold row: no buffer is needed.
 */
static squid_err_t queue_discharge_frames(squid_engine_t* engine, const squid_frame_sink_t* sink,
                                          squid_update_stats_t* stats) {
    if (queue_hold_frames(engine, sink, SQUID_ENGINE_DISCHARGE_FRAMES) != SQUID_OK) return SQUID_ERR_SINK;
    stats->frames_scanned += SQUID_ENGINE_DISCHARGE_FRAMES;
    stats->discharge_frames = SQUID_ENGINE_DISCHARGE_FRAMES;
    return SQUID_OK;
}

/*
 * Pass 3: queue every frame, then the discharge frames, then, for a queueing
 * sink, end the stream. After an error the discharge frames are still queued
 * (if any drive frame was) and the stream still ended, so the hardware never
 * keeps scanning and never stops on a drive frame.
 */
static squid_err_t render_and_scan(squid_engine_t* engine, const squid_waveform_phases_t* phases,
                                 const uint8_t* target_image, bool drive_all_pixels,
                                 const squid_frame_sink_t* sink, squid_update_stats_t* stats) {
    squid_err_t result = queue_frames(engine, phases, target_image, drive_all_pixels, sink, stats);
    /* After an error too, once any drive frame went out: a frame cut short
     * must not leave its pixels at drive voltage. */
    if (stats->frames_rendered > 0) {
        squid_err_t discharge_result = queue_discharge_frames(engine, sink, stats);
        if (result == SQUID_OK) result = discharge_result;
    }
    if (sink_queues_frames(sink)) {
        squid_err_t finish_result = sink->finish(sink->context);
        if (result == SQUID_OK && finish_result != SQUID_OK) result = SQUID_ERR_SINK;
    }
    return result;
}

/* Record that the glass now shows the target: only the spans, the images are equal elsewhere in the area. */
static void commit_glass_state(squid_engine_t* engine, const uint8_t* target_image,
                               const group_area_t* area) {
    for (int row = area->top; row < area->bottom; row++) {
        if (!row_is_dirty(engine, row)) continue;
        const row_span_t* span = &engine->row_spans[row];
        size_t first_byte = (size_t)span->first_group * GROUP_IMAGE_BYTES;
        uint8_t* glass_row = engine->glass_state + (size_t)row * engine->image_row_bytes;
        memcpy(glass_row + first_byte, target_image_row(engine, target_image, row) + first_byte,
               (size_t)(span->end_group - span->first_group) * GROUP_IMAGE_BYTES);
    }
}

squid_err_t squid_engine_update(squid_engine_t* engine, const squid_update_request_t* request,
                            const squid_frame_sink_t* sink, squid_update_stats_t* stats_out) {
    if (!engine || !request || !request->target_image || !request->waveform) return SQUID_ERR_ARG;
    if (!is_aligned(request->target_image, 4)) return SQUID_ERR_ARG;
    if (!sink || !sink->scan_frame) return SQUID_ERR_ARG;

    squid_update_stats_t stats;
    memset(&stats, 0, sizeof(stats));

    const squid_waveform_phases_t* phases = squid_waveform_find_phases(
        request->waveform, request->mode, request->temperature_celsius);
    if (!phases) return SQUID_ERR_NOT_FOUND;
    /* Every frame takes the panel's one frame period: per-phase times would
     * be dropped, changing each push's length and the table's DC balance. */
    if (phases->phase_times) return SQUID_ERR_ARG;
    stats.waveform_phases = squid_waveform_phase_count(phases);

    group_area_t area;
    if (!resolve_area(engine, request->area, &area)) {
        if (stats_out) *stats_out = stats;
        return SQUID_OK; /* the area is empty: nothing to do */
    }
    bool drive_all_pixels = (request->flags & SQUID_UPDATE_DRIVE_ALL_PIXELS) != 0;
    engine->target_row_stride = (request->flags & SQUID_UPDATE_TARGET_IS_ONE_ROW)
                                    ? 0
                                    : (size_t)engine->image_row_bytes;

    squid_transition_set_t transitions_present;
    int64_t analysis_start_us = engine_now_us(engine);
    /* Edges need the rescheduled table, which is this update's own; its memory
     * comes first, for the table in flash cannot replace it once edges are marked. */
    const unsigned edge_flags = SQUID_UPDATE_DARKEN_ERASED_EDGES | SQUID_UPDATE_LIGHTEN_ERASED_EDGES;
    engine->edge_background = request->flags & SQUID_UPDATE_LIGHTEN_ERASED_EDGES ? 0xFFFFFFFFu : 0;
    const uint8_t background = (uint8_t)(engine->edge_background & 0xFu);
    const bool want_edges = (request->flags & edge_flags) &&
                            (request->flags & SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE) && !drive_all_pixels &&
                            engine->transition_buffer &&
                            transition_is_driven(phases, background ^ 0xFu, background) &&
                            reserve_rescheduled_phases(engine, stats.waveform_phases);
    bool erased_edges = false;
    stats.dirty_rows = analyze_rows(engine, request->target_image, &area, drive_all_pixels,
                                    &transitions_present, want_edges ? &erased_edges : NULL);
    if (erased_edges && squid_transition_set_contains(&transitions_present, edge_transition(engine))) {
        erased_edges = false;
        stats.dirty_rows = analyze_rows(engine, request->target_image, &area, drive_all_pixels,
                                        &transitions_present, NULL);
    }
    int64_t planning_start_us = engine_now_us(engine);
    stats.analysis_us = (int32_t)(planning_start_us - analysis_start_us);

    if (stats.dirty_rows > 0) {
        if (!transitions_reach_targets(phases, request->mode, &transitions_present)) {
            if (stats_out) *stats_out = stats; /* nothing was scanned */
            return SQUID_ERR_NOT_FOUND;
        }
        if (request->flags & SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE) {
            const bool du = request->mode == SQUID_MODE_DU;
            const int edge_share = background ? (du ? EDGE_SHARE_DU_ON_WHITE : EDGE_SHARE_GC16_ON_WHITE)
                                              : (du ? EDGE_SHARE_DU_ON_BLACK : EDGE_SHARE_GC16_ON_BLACK);
            phases = reschedule_to_start_at_once(engine, phases, &transitions_present, erased_edges ? edge_share : 0);
            if (phases == &engine->rescheduled_phases) stats.rescheduled_phases = phases->phases;
        }
        if (erased_edges) squid_transition_set_add(&transitions_present, edge_transition(engine));
        squid_err_t plan_result = plan_frames(engine, phases, &transitions_present, request->flags);
        if (plan_result != SQUID_OK) {
            if (stats_out) *stats_out = stats; /* nothing was scanned */
            return plan_result;
        }
        stats.skipped_phases = engine->plan.skipped_leading_phases;
        find_pair_image(engine, request->target_image, drive_all_pixels, &transitions_present);
        stats.planning_us = (int32_t)(engine_now_us(engine) - planning_start_us);

        stats.erased_edges_driven = erased_edges;
        squid_err_t scan_result = render_and_scan(engine, phases, request->target_image,
                                                drive_all_pixels, sink, &stats);
        if (scan_result != SQUID_OK) {
            /* Glass state left unchanged; frames_scanned says how far the panel was driven. */
            if (stats_out) *stats_out = stats;
            return scan_result;
        }
    }

    int64_t commit_start_us = engine_now_us(engine);
    commit_glass_state(engine, request->target_image, &area);
    stats.glass_commit_us = (int32_t)(engine_now_us(engine) - commit_start_us);
    if (stats_out) *stats_out = stats;
    return SQUID_OK;
}

squid_err_t squid_engine_hold(squid_engine_t* engine, const squid_frame_sink_t* sink, int frame_count) {
    if (!engine || !sink || !sink->scan_frame || frame_count <= 0) return SQUID_ERR_ARG;
    squid_err_t result = queue_hold_frames(engine, sink, frame_count);
    if (sink_queues_frames(sink)) {
        squid_err_t finish_result = sink->finish(sink->context);
        if (result == SQUID_OK) result = finish_result;
    }
    return result == SQUID_OK ? SQUID_OK : SQUID_ERR_SINK;
}
