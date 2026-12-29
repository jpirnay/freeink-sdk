/** @file
 * SQUID: ED047TC2 (960 x 540, 16-gray) waveform table accessor.
 *
 * Wraps the vendored epdiy ED047TC2 tables across ranges 5..11 (15..38 C) with
 * constant 85 Hz phase periods (phase_times = NULL across all ranges). GC16 at
 * 24 to 27 C drives black -> level 5 four frames later than epdiy's table; why:
 * src/waveforms/ed047tc2_tables.c.
 *
 * A program that uses this accessor contains those tables, which are LGPL-3.0
 * (third_party/epdiy_waveforms/PROVENANCE.md).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include "squid_waveform.h"

#ifdef __cplusplus
extern "C" {
#endif

/** DU and GC16 for the 960 x 540 ED047TC2, in 7 ranges from 15 to 38 C. The
 * first call copies one table to RAM (2.4 KB): make it from one task. */
const squid_waveform_t* squid_waveform_ed047tc2(void);

#ifdef __cplusplus
}
#endif
