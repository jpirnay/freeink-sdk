/*
 * SQUID: which parts of a frame one pass over the panel drives.
 *
 * Rows live in PSRAM, which cannot be read while a flash write or erase has
 * the cache switched off. The scan cannot wait for that: a part (the rows of
 * one bounce slot) that cannot be read holds in this pass (0 V), and the frame
 * is scanned again for the parts left out. Every row is driven once for every
 * frame queued, however often the flash gets in the way; the update takes
 * longer. On the glass the pauses do nothing to text, but dark and middle grays
 * come out lighter, as after any hold frames between drive frames: by 12 to 16 %
 * of black to white after 80 to 90 extra passes on an ED047TC2.
 *
 * No hardware in here, so the host tests it (test/host).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SQUID_FRAME_PASS_WORDS 8
#define SQUID_FRAME_PASS_MAX_PARTS (SQUID_FRAME_PASS_WORDS * 32)

typedef struct {
  uint32_t driven[SQUID_FRAME_PASS_WORDS]; /* a bit per part, over all passes of this frame */
  bool part_left_out;                      /* in this pass */
} squid_frame_pass_t;

/* In an interrupt that runs while the cache is off: always inlined into it. */
#define SQUID_FRAME_PASS_INLINE static inline __attribute__((always_inline))

/* The first pass over a new frame. */
SQUID_FRAME_PASS_INLINE void squid_frame_pass_begin(squid_frame_pass_t* pass) {
  for (int word = 0; word < SQUID_FRAME_PASS_WORDS; word++) pass->driven[word] = 0;
  pass->part_left_out = false;
}

/* Whether to drive `part` now; it holds otherwise. `readable`: its rows can be read. */
SQUID_FRAME_PASS_INLINE bool squid_frame_pass_drives(squid_frame_pass_t* pass, int part, bool readable) {
  uint32_t* word = &pass->driven[part / 32];
  const uint32_t bit = 1u << (part % 32);
  if (*word & bit) return false;
  if (!readable) {
    pass->part_left_out = true;
    return false;
  }
  *word |= bit;
  return true;
}

/* At the end of a pass: true when the same frame needs another one, which is then set up. */
SQUID_FRAME_PASS_INLINE bool squid_frame_pass_again(squid_frame_pass_t* pass) {
  const bool again = pass->part_left_out;
  pass->part_left_out = false;
  return again;
}
