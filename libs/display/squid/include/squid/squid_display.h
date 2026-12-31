/** @file
 * SQUID: a complete display from one board description (ESP-IDF only).
 *
 * Describe the board once, as constant data and a few functions
 * (squid_board_t), create the display, and update it:
 *
 *   static const squid_board_t board = {...};
 *
 *   squid_display_config_t config = {.board = &board, .power_hold_ms = 30000};
 *   squid_display_t* display;
 *   squid_display_create(&config, &display);
 *   squid_display_update(display, image, SQUID_REFRESH_FULL, NULL);
 *
 * The display owns the scan, the engine, their buffers and the panel power. It
 * powers the panel up for each update, checks for power faults, and drives
 * every pixel again when the glass state is unknown (after creation, a failure
 * or a VCOM calibration).
 *
 * For anything it does not cover, use the parts directly: squid_engine.h,
 * squid_scan.h and squid_power.h.
 *
 * One task at a time may use a display.
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include "squid_board.h"
#include "squid_engine.h"
#include "squid_scan.h"
#include "squid_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Display options. Zero-initialise, then set `board`. */
typedef struct {
    const squid_board_t* board; /**< must outlive the display */
    /** The panel's VCOM magnitude; 0: the board's default. */
    int vcom_millivolts;
    /** How long the rails stay up after an update, with VCOM off, so the next
     * one starts sooner. 0: off after each update, as without
     * squid_power_ops_t.set_vcom_enabled. */
    uint32_t power_hold_ms;
    int frame_buffer_count; /**< frames rendered ahead (squid_engine_config_t); 0: 3 */
} squid_display_config_t;

/** What an update drives. */
typedef enum {
    SQUID_REFRESH_FAST,    /**< changed pixels, DU: black and white targets only */
    SQUID_REFRESH_PARTIAL, /**< changed pixels, GC16 */
    SQUID_REFRESH_FULL,    /**< every pixel, GC16 */
    SQUID_REFRESH_CLEAR,   /**< every pixel to black, or to white when the glass state is unknown, then to
                                the image */
} squid_refresh_t;

/** What one update did. */
typedef struct {
    squid_refresh_t refresh;     /**< as done: may be more than was asked for */
    squid_update_stats_t update; /**< the engine's, of the last pass. For a CLEAR, frames_scanned,
                                  * frames_rendered and render_max_us cover both. */
    uint32_t power_on_us;        /**< part of duration_us spent powering up */
    uint32_t duration_us;        /**< the whole call */
    uint32_t scan_start_us;      /**< from the call to the first frame on its way to the panel; 0: none was */
    uint32_t temperature_us;     /**< part of it spent reading the temperature; 0 when it was not due */
    uint32_t filler_frames;      /**< see squid_scan_stats_t.late_frames */
    uint32_t repeated_frames;    /**< see squid_scan_stats_t.repeated_frames */
    uint32_t missed_decisions;   /**< see squid_scan_stats_t.missed_decisions */
    uint32_t late_decisions;     /**< see squid_scan_stats_t.late_decisions */
    uint32_t longest_refill_gap_us; /**< of the last pass, see squid_scan_stats_t */
    uint32_t shortest_frame_us;  /**< of the last pass */
    uint32_t longest_frame_us;   /**< of the last pass */
    uint32_t average_frame_us;   /**< of the last pass */
    int temperature_celsius;     /**< the waveform tables were chosen for this */
} squid_display_stats_t;

/** The display. */
typedef struct squid_display squid_display_t;

/**
 * Prepares the board and creates everything the display needs. Image-sized
 * buffers go to PSRAM. The panel stays unpowered, and the first update is a
 * SQUID_REFRESH_CLEAR unless squid_display_set_glass() says what it shows.
 * After an error, a panel left powered by a crash may still be on: try again.
 */
squid_err_t squid_display_create(const squid_display_config_t* config, squid_display_t** display_out);

/** Powers off and frees everything. NULL is allowed. Not from a timer callback. */
void squid_display_destroy(squid_display_t* display);

/**
 * Shows `image` and returns when it is on the glass. `image` is the whole panel,
 * 4 bits per pixel (width / 2 * height bytes, even pixel in the low nibble,
 * 0 = black, 15 = white), 4-byte aligned.
 *
 * When the glass state is unknown, FAST and PARTIAL become FULL or CLEAR.
 * After an error the glass state is unknown. When it came after the power-up,
 * the panel may show neither image, and the next update is a CLEAR. FAST
 * returns SQUID_ERR_NOT_FOUND when a changed pixel's target is a gray level.
 * A panel that cannot be powered up returns SQUID_ERR_POWER, _TIMING or _IO, a
 * scan that failed SQUID_ERR_SINK. `stats_out` may be NULL.
 */
squid_err_t squid_display_update(squid_display_t* display, const uint8_t* image, squid_refresh_t refresh,
                                 squid_display_stats_t* stats_out);

/**
 * What most of the screen shows: white (the default), or black for white text
 * on black. FAST and PARTIAL also drive the background around what they erase
 * (SQUID_UPDATE_LIGHTEN_ERASED_EDGES, on black SQUID_UPDATE_DARKEN_ERASED_EDGES).
 * Call it from the task that updates.
 *
 * That goes one way only, so the panel needs a rest after it. Call
 * squid_display_rest() after each update, or after a few updates the edges are
 * left alone.
 */
void squid_display_set_background(squid_display_t* display, bool black);

/** False ends squid_display_rest() early. */
typedef bool (*squid_keep_going_t)(void* context);

/**
 * Rests the panel after driven edges: about half a second of frames at 0 V,
 * with VCOM on. The image stays. Does nothing when no edge was driven since the
 * last whole rest, or when the panel is off already: it needs a hold
 * (squid_display_config_t.power_hold_ms) and never powers up.
 *
 * `keep_going` (NULL: always) is asked every few frames, so that an update that
 * comes meanwhile need not wait. A rest that was cut short starts over at the
 * next call. After too many updates without a whole one, the edges are left
 * alone until one gets through.
 *
 * Returns true when no rest is due any more.
 */
bool squid_display_rest(squid_display_t* display, squid_keep_going_t keep_going, void* context);

/** Tells the display what the glass shows (same format as an update's image),
 * for example an image left from before a reboot. */
squid_err_t squid_display_set_glass(squid_display_t* display, const uint8_t* image);

/**
 * Powers the panel up for an update that is about to come, so that the update
 * does not wait for it: call it while the image is still being drawn, from a
 * task that may wait for the power-up. It also reads the temperature when that is
 * due, then starts the hold, or starts it anew when the rails are up already. When
 * no update follows, the hold ends as after one. Without a hold
 * (squid_display_config_t.power_hold_ms, and a power supply that can switch VCOM
 * off) it does nothing. After an error the panel is powered off again, and the
 * update powers it up itself.
 */
squid_err_t squid_display_power_on(squid_display_t* display);

/**
 * Ends the hold and powers the panel off, trying for up to 1 s. Returns
 * SQUID_ERR_POWER if the rails may still be up. Call it before deep sleep, a
 * light sleep the application starts itself, or a restart: no timer can switch
 * the panel off then.
 */
squid_err_t squid_display_power_off(squid_display_t* display);

/**
 * Measures the panel's VCOM and drives it from now on. `millivolts_out`
 * receives the magnitude: store it and pass it to squid_display_create() at the
 * next start. On an error the old VCOM is kept. Takes several seconds and can
 * fade the image, so the next update is a SQUID_REFRESH_CLEAR.
 * SQUID_ERR_UNSUPPORTED when the board's power functions cannot measure it.
 */
squid_err_t squid_display_calibrate_vcom(squid_display_t* display, int* millivolts_out);

/** The scan timing in use. */
const squid_scan_timing_t* squid_display_timing(const squid_display_t* display);

#ifdef __cplusplus
}
#endif
