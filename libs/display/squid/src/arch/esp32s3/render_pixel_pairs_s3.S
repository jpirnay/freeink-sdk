/*
 * SQUID: pixel pair kernel for the ESP32-S3. Contract: src/core/simd.h.
 * SPDX-License-Identifier: MIT
 */
#include "../../core/simd.h"

#if SQUID_USE_SIMD && defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_IDF_TARGET_ESP32S3
    .text
    .align 4
    .global squid_simd_render_pixel_pairs
    .type squid_simd_render_pixel_pairs, @function

// index: 16-bit table indices of 8 pixel pairs. Output byte j holds pairs 2j
// and 2j+1: one lookup in each table, ORed. Leaves it in the low byte of
// 32-bit lane j of result. second is overwritten.
.macro gather_8_pairs index, result, second
    ee.ldxq.32 \result, \index, a2, 0, 0
    ee.ldxq.32 \second, \index, a6, 0, 1
    ee.ldxq.32 \result, \index, a2, 1, 2
    ee.ldxq.32 \second, \index, a6, 1, 3
    ee.ldxq.32 \result, \index, a2, 2, 4
    ee.ldxq.32 \second, \index, a6, 2, 5
    ee.ldxq.32 \result, \index, a2, 3, 6
    ee.ldxq.32 \second, \index, a6, 3, 7
    ee.orq \result, \result, \second
.endm

// a2: pair tables, a3: 4-bit image row, a4: drive row, a5: blocks of 32 pixels.
// a2, a6: the tables for the first and the second pair of an output byte.
squid_simd_render_pixel_pairs:
    entry a1, 16
    addmi a6, a2, 1024
    loopnez a5, .Lsquid_pairs_end
    // Widen 16 image bytes to 16-bit table indices.
    ee.vld.128.ip q0, a3, 16
    ee.zero.q q1
    ee.vzip.8 q0, q1      // q0: pairs 0..7, q1: pairs 8..15
    gather_8_pairs q0, q4, q5
    gather_8_pairs q1, q5, q6
    // The low byte of every lane of q4, then q5, into the low half of q4.
    ee.vunzip.8 q4, q5
    ee.vunzip.8 q4, q6
    ee.vst.l.64.ip q4, a4, 8
.Lsquid_pairs_end:
    retw.n
    .size squid_simd_render_pixel_pairs, .-squid_simd_render_pixel_pairs
#endif
