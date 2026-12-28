/*
 * SQUID: 960 x 540 ED047TC2 waveform tables (15..38 C, constant 85 Hz period).
 *
 * Compiles only epdiy_ED047TC2.h (avoiding the other eight large epdiy_*.h
 * headers), maps ranges 5..11 to their true 15..38 C intervals, and clears the
 * two stray phase_times pointers on ranges 2_11 and 5_8 whose phase counts
 * (57 and 38) are already 1-frame-per-phase 85 Hz impulse tables.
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

static const EpdWaveformPhases ed047tc2_gl16_range8_85hz = {
    .phases = 38,
    .phase_times = NULL,
    .luts = (const uint8_t*)&epd_wp_ED047TC2_5_8_data[0],
};

static const EpdWaveformPhases* const ed047tc2_gl16_ranges[ED047TC2_RANGE_COUNT] = {
    &epd_wp_ED047TC2_5_5,
    &epd_wp_ED047TC2_5_6,
    &epd_wp_ED047TC2_5_7,
    &ed047tc2_gl16_range8_85hz,
    &epd_wp_ED047TC2_5_9,
    &epd_wp_ED047TC2_5_10,
    &epd_wp_ED047TC2_5_11,
};

static const EpdWaveformMode ed047tc2_gl16_mode = {
    .type = 5,
    .temp_ranges = ED047TC2_RANGE_COUNT,
    .range_data = (const EpdWaveformPhases**)&ed047tc2_gl16_ranges[0],
};

static const EpdWaveformMode* const ed047tc2_modes_85hz[3] = {
    &epd_wm_ed047tc2_1,
    &ed047tc2_gc16_mode,
    &ed047tc2_gl16_mode,
};

static const EpdWaveform ed047tc2_waveform_85hz = {
    .num_modes = 3,
    .num_temp_ranges = ED047TC2_RANGE_COUNT,
    .mode_data = (const EpdWaveformMode**)&ed047tc2_modes_85hz[0],
    .temp_intervals = &ed047tc2_intervals[ED047TC2_FIRST_RANGE],
};

const squid_waveform_t* squid_waveform_ed047tc2(void) { return &ed047tc2_waveform_85hz; }
