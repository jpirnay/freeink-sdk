/*
 * SQUID: which slots of the bounce ring ended since the last interrupt.
 *
 * The DMA goes round a ring of slots in internal RAM; an interrupt at the end
 * of a slot refills it while the DMA reads the others. Interrupts can be held
 * up, and two slot ends inside one delay arrive as one interrupt. Counting
 * interrupts would then leave the refills a slot behind the DMA for the rest
 * of the stream, with nothing to show for it. So the interrupt asks the DMA
 * which slot it finished last, and this works out how many ended since: the
 * slot number tells it up to whole rounds, the time since the last interrupt
 * tells the rounds.
 *
 * A slot has to be refilled before the DMA is round again, which is
 * slot_count - 1 slots after it ended. Later than that the panel got old rows.
 *
 * No hardware in here, so the host tests it (test/host).
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdint.h>

typedef struct {
  int slot_count;
  uint32_t slot_us; /* how long the panel takes over a slot */
  int next_slot;    /* the slot that ends next */
  uint32_t last_us; /* when the ends were last looked at; wraps */
} squid_bounce_ring_t;

/* In an interrupt that runs while the cache is off: always inlined into it. */
#define SQUID_BOUNCE_RING_INLINE static inline __attribute__((always_inline))

/* At the start of a stream, every slot filled and slot 0 playing. */
SQUID_BOUNCE_RING_INLINE void squid_bounce_ring_start(squid_bounce_ring_t* ring, uint32_t now_us) {
  ring->next_slot = 0;
  ring->last_us = now_us;
}

/*
 * How many slots ended since squid_bounce_ring_advance(), from the one that
 * ended last (`last_ended`). 0: none, the interrupt was for one already seen.
 * The last look came less than a slot after an end, so the true count is
 * within one of the time passed in slots; of the counts that fit last_ended,
 * a whole round apart, only the nearest one is.
 */
SQUID_BOUNCE_RING_INLINE int squid_bounce_ring_ended(const squid_bounce_ring_t* ring, int last_ended, uint32_t now_us) {
  int ended = last_ended - ring->next_slot + 1;
  if (ended < 0) ended += ring->slot_count;
  if (ended >= ring->slot_count) ended -= ring->slot_count;
  const uint32_t elapsed_us = now_us - ring->last_us;
  const uint32_t half_round_us = ring->slot_us * (uint32_t)ring->slot_count / 2u;
  while ((uint32_t)ended * ring->slot_us + half_round_us < elapsed_us) ended += ring->slot_count;
  return ended;
}

/* Whether the DMA has started on a slot before it was refilled: the one `index` places after next_slot, once `ended`
 * slots have ended since the last squid_bounce_ring_advance(). */
SQUID_BOUNCE_RING_INLINE int squid_bounce_ring_overtaken(const squid_bounce_ring_t* ring, int index, int ended) {
  return ended >= ring->slot_count + index;
}

/* After the `ended` slots from next_slot on were refilled. now_us: the time given to squid_bounce_ring_ended(). */
SQUID_BOUNCE_RING_INLINE void squid_bounce_ring_advance(squid_bounce_ring_t* ring, int ended, uint32_t now_us) {
  ring->next_slot = (ring->next_slot + ended) % ring->slot_count;
  ring->last_us = now_us;
}
