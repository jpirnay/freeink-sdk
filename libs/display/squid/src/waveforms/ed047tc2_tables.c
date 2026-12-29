/*
 * SQUID: 960 x 540 ED047TC2 waveform tables (15..38 C, constant 85 Hz period).
 *
 * Compiles only epdiy_ED047TC2.h (avoiding the other eight large epdiy_*.h
 * headers), maps ranges 5..11 to their true 15..38 C intervals, and clears the
 * stray phase_times pointer on range 2_11, whose 57 phases are already a
 * 1-frame-per-phase 85 Hz impulse table. DU and GC16 only: the file's GL16
 * (19.7 KB) leaves the white background alone, and with it what is left there
 * of erased text; SQUID_REFRESH_CLEAN takes GC16 in its place. One transition of
 * one table is used 4 frames later than the file has it: see
 * delay_black_to_gray5().
 *
 * This file is SQUID's own code (MIT); the tables it includes are not: epdiy's
 * epdiy_ED047TC2.h, as modified by Metalio, is LGPL-3.0, see LICENSE.epdiy and
 * PROVENANCE.md in third_party/epdiy_waveforms. A firmware that links this file
 * contains them (about 29 KB).
 *
 * SPDX-License-Identifier: MIT
 */
#include "squid/squid_ed047tc2_waveforms.h"

#include <string.h>

#include "boards/common/display/epdiy/epd_internals.h"

#include "../../third_party/epdiy_waveforms/src/epdiy_ED047TC2.h"

#define ED047TC2_FIRST_RANGE 5
#define ED047TC2_RANGE_COUNT 7

static const EpdWaveformPhases ed047tc2_gc16_range11_85hz = {
    .phases = 57,
    .phase_times = NULL,
    .luts = (const uint8_t*)&epd_wp_ED047TC2_2_11_data[0],
};

/*
 * GC16 at 24 to 27 C, with black -> level 5 GRAY5_DELAY frames later. A picture
 * is driven from black, and its in-between tones are fine mixes of two
 * neighboring levels. In the file's table the pushes to level 5 end 3 to 6
 * frames before those to levels 4 and 6, so for 10 and 8 frames pixels side by
 * side are pushed in opposite directions, and the mix comes out darker than
 * either level: a dark ring in smooth shading. Measured on the panel at 24 C, a
 * 1:1 mix of levels 5 and 6 was 8.8 % of black to white too dark and is 1.2 %
 * with the delay, one of 4 and 5 went from 5.5 to 2.5 %.
 * The pushes and their balance stay the same, and the table does not get longer.
 * Updates that start every transition at once drop the wait again.
 *
 * Other tables have such pairs at other levels. They need the panel at their
 * temperature: counting the opposed frames does not predict every result.
 */
#define GRAY5_LEVEL 5
#define GRAY5_DELAY 4
#define GRAY5_PHASES 38

static uint8_t gray5_delayed_luts[GRAY5_PHASES][16][4]; /* filled by squid_waveform_ed047tc2() */
_Static_assert(sizeof(gray5_delayed_luts) == sizeof(epd_wp_ED047TC2_2_8_data), "size of table 2_8");

static const EpdWaveformPhases ed047tc2_gc16_range8_gray5_delayed = {
    .phases = GRAY5_PHASES,
    .phase_times = NULL,
    .luts = &gray5_delayed_luts[0][0][0],
};

/* Current level 0 is the top two bits of a target level's first byte (squid_waveform.h). */
#define FROM_BLACK_BITS 0xC0

static void delay_black_to_gray5(void) {
    static bool done;
    if (done) return;
    memcpy(gray5_delayed_luts, epd_wp_ED047TC2_2_8_data, sizeof(gray5_delayed_luts));
    for (int phase = 0; phase < GRAY5_PHASES; phase++) {
        const uint8_t from_black =
            phase < GRAY5_DELAY ? 0 : epd_wp_ED047TC2_2_8_data[phase - GRAY5_DELAY][GRAY5_LEVEL][0] & FROM_BLACK_BITS;
        uint8_t* entry = &gray5_delayed_luts[phase][GRAY5_LEVEL][0];
        *entry = (uint8_t)((*entry & ~FROM_BLACK_BITS) | from_black);
    }
    done = true;
}

static const EpdWaveformPhases* const ed047tc2_gc16_ranges[ED047TC2_RANGE_COUNT] = {
    &epd_wp_ED047TC2_2_5,
    &epd_wp_ED047TC2_2_6,
    &epd_wp_ED047TC2_2_7,
    &ed047tc2_gc16_range8_gray5_delayed,
    &epd_wp_ED047TC2_2_9,
    &epd_wp_ED047TC2_2_10,
    &ed047tc2_gc16_range11_85hz,
};

static const EpdWaveformMode ed047tc2_gc16_mode = {
    .type = 2,
    .temp_ranges = ED047TC2_RANGE_COUNT,
    .range_data = (const EpdWaveformPhases**)&ed047tc2_gc16_ranges[0],
};

static const EpdWaveformMode* const ed047tc2_modes_85hz[2] = {
    &epd_wm_ed047tc2_1,
    &ed047tc2_gc16_mode,
};

static const EpdWaveform ed047tc2_waveform_85hz = {
    .num_modes = 2,
    .num_temp_ranges = ED047TC2_RANGE_COUNT,
    .mode_data = (const EpdWaveformMode**)&ed047tc2_modes_85hz[0],
    .temp_intervals = &ed047tc2_intervals[ED047TC2_FIRST_RANGE],
};

const squid_waveform_t* squid_waveform_ed047tc2(void) {
    delay_black_to_gray5();
    return &ed047tc2_waveform_85hz;
}
