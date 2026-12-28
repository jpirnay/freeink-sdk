/** @file
 * SQUID: ED047TC2 (960 x 540, 16-gray) waveform table accessor.
 *
 * Wraps the vendored epdiy ED047TC2 tables across ranges 5..11 (15..38 C) with
 * constant 85 Hz phase periods (phase_times = NULL across all ranges).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include "squid_waveform.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Full 7-range (15..38 C) DU + GC16 + GL16 waveform set for 960 x 540 ED047TC2. */
const squid_waveform_t* squid_waveform_ed047tc2(void);

#ifdef __cplusplus
}
#endif
