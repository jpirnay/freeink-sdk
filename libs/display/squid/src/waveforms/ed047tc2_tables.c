/*
 * SQUID: 960 x 540 ED047TC2 waveform tables (15..38 C, constant 85 Hz period).
 *
 * Compiles only epdiy_ED047TC2.h (avoiding the other eight large epdiy_*.h
 * headers), maps ranges 5..11 to their true 15..38 C intervals, and clears the
 * stray phase_times pointer on range 2_11, whose 57 phases are already a
 * 1-frame-per-phase 85 Hz impulse table. DU and GC16 only: the file's GL16
 * (19.7 KB) leaves the white background alone, and with it what is left there
 * of erased text; SQUID_REFRESH_CLEAN takes GC16 in its place.
 *
 * This file is SQUID's own code (MIT); the tables it includes are not: epdiy's
 * epdiy_ED047TC2.h, as modified by Metalio, is LGPL-3.0, see LICENSE.epdiy and
 * PROVENANCE.md in third_party/epdiy_waveforms. A firmware that links this file
 * contains them (about 29 KB).
 *
 * SPDX-License-Identifier: MIT
 */
#include "squid/squid_ed047tc2_waveforms.h"

#include "boards/common/display/epdiy/epd_internals.h"

#include "../../third_party/epdiy_waveforms/src/epdiy_ED047TC2.h"

#define ED047TC2_FIRST_RANGE 5
#define ED047TC2_RANGE_COUNT 7

static const EpdWaveformPhases ed047tc2_gc16_range11_85hz = {
    .phases = 57,
    .phase_times = NULL,
    .luts = (const uint8_t*)&epd_wp_ED047TC2_2_11_data[0],
};

static const EpdWaveformPhases* const ed047tc2_gc16_ranges[ED047TC2_RANGE_COUNT] = {
    &epd_wp_ED047TC2_2_5,
    &epd_wp_ED047TC2_2_6,
    &epd_wp_ED047TC2_2_7,
    &epd_wp_ED047TC2_2_8,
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

const squid_waveform_t* squid_waveform_ed047tc2(void) { return &ed047tc2_waveform_85hz; }
