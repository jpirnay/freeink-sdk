/*
 * The bounce ring (src/esp32/bounce_ring.h) against a model of the DMA: interrupts held up for any length of time, slot
 * ends that arrive as one interrupt, slots of slightly different length. Either the panel gets every slot in order, or
 * the stream is reported as damaged. Never damage without a report, never a report without damage.
 *
 * SPDX-License-Identifier: MIT
 */
#include "esp32/bounce_ring.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define SLOTS 3
#define SLOT_US 346
#define ENDS 4000

static int failures = 0;
#define CHECK(condition, ...)               \
  do {                                      \
    if (!(condition)) {                     \
      if (failures++ < 10) {                \
        printf("FAIL %s: ", #condition);    \
        printf(__VA_ARGS__);                \
        printf("\n");                       \
      }                                     \
    }                                       \
  } while (0)

typedef struct {
  bool damaged;     /* the panel got a slot that had not been refilled */
  bool reported;
  int caught_up;    /* interrupts that found two ends */
} outcome_t;

/* end_us[n]: when the n-th slot played (from 0) ends. */
static uint32_t end_us[ENDS + 1];

static int ended_by(uint32_t now) { /* slots ended at `now` */
  static int hint = 0;
  if (hint > 0 && end_us[hint - 1] > now) hint = 0;
  while (hint < ENDS && end_us[hint] <= now) hint++;
  return hint;
}

/* latency(n): how long the interrupt for the n-th end is held up. fill_us: what one refill takes. */
static outcome_t play(uint32_t (*latency)(int end), uint32_t fill_us, uint32_t start_us) {
  outcome_t outcome = {false, false, 0};
  int content[SLOTS]; /* which part of the stream each slot holds */
  for (int slot = 0; slot < SLOTS; slot++) content[slot] = slot;
  int next_part = SLOTS;
  int checked = 0; /* parts the DMA has started on, checked against content */
  squid_bounce_ring_t ring = {.slot_count = SLOTS, .slot_us = SLOT_US};
  squid_bounce_ring_start(&ring, start_us);
  uint32_t free_at = 0; /* the interrupt runs one at a time */
  int seen = 0;         /* ends whose interrupt has been taken */
  while (seen < ENDS - 8) {
    uint32_t now = end_us[seen] + latency(seen);
    if (now < free_at) now = free_at;
    seen = ended_by(now); /* one interrupt for every end up to now */
    const int ended = squid_bounce_ring_ended(&ring, (seen - 1) % SLOTS, start_us + now);
    /* Parts the DMA started on before this refill. */
    for (; checked <= seen; checked++) {
      if (content[checked % SLOTS] != checked) outcome.damaged = true;
    }
    if (squid_bounce_ring_overtaken(&ring, 0, ended)) {
      outcome.reported = true;
      return outcome;
    }
    if (ended == 2) outcome.caught_up++;
    for (int i = 0; i < ended; i++) {
      now += fill_us;
      for (; checked <= ended_by(now); checked++) {
        if (content[checked % SLOTS] != checked) outcome.damaged = true;
      }
      content[(ring.next_slot + i) % SLOTS] = next_part++;
      const int ended_now = squid_bounce_ring_ended(&ring, (ended_by(now) - 1) % SLOTS, start_us + now);
      if (squid_bounce_ring_overtaken(&ring, i, ended_now)) {
        outcome.reported = true;
        return outcome;
      }
    }
    squid_bounce_ring_advance(&ring, ended, start_us + now - fill_us * (uint32_t)ended);
    free_at = now;
    if (outcome.damaged) return outcome;
  }
  return outcome;
}

static uint32_t none(int end) { (void)end; return 5; }
static uint32_t hold_at, hold_us;
static uint32_t once(int end) { return end == (int)hold_at ? hold_us : 5; }
static uint32_t twice(int end) { return end == (int)hold_at || end == (int)hold_at + 2 ? hold_us : 5; }
static uint32_t random_latency(int end) {
  (void)end;
  const int kind = rand() % 100;
  return (uint32_t)(kind < 80 ? rand() % 40 : kind < 97 ? rand() % 400 : rand() % (int)hold_us);
}

static void set_ends(bool uneven) {
  uint32_t at = 0;
  for (int n = 0; n <= ENDS; n++) {
    at += SLOT_US;
    if (uneven && n % 34 == 33) at -= 40; /* the last slot of a frame is shorter ... */
    if (uneven && n % 34 == 0) at += 45;  /* ... and the blanking follows it */
    end_us[n] = at;
  }
}

static void check(const outcome_t* outcome, const char* name, uint32_t us) {
  CHECK(outcome->damaged == outcome->reported, "%s, held up %u us: damaged %d, reported %d", name, (unsigned)us,
        outcome->damaged, outcome->reported);
}

int main(void) {
  srand(7);
  int damaged = 0, caught_up = 0, clean = 0;
  for (int uneven = 0; uneven < 2; uneven++) {
    set_ends(uneven);
    outcome_t calm = play(none, 60, 0xFFFFF000u); /* the clock wraps on the way */
    CHECK(!calm.damaged && !calm.reported && !calm.caught_up, "calm stream");
    for (hold_at = 0; hold_at < 70; hold_at++) {
      for (hold_us = 0; hold_us < 2600; hold_us += 7) {
        outcome_t one = play(once, 60, 0);
        check(&one, "one delay", hold_us);
        if (hold_us < 500) CHECK(!one.reported, "a delay of %u us does no harm", (unsigned)hold_us);
        if (hold_us > 800) CHECK(one.reported, "a delay of %u us does harm", (unsigned)hold_us);
        outcome_t two = play(twice, 60, 0);
        check(&two, "two delays", hold_us);
        damaged += one.damaged + two.damaged;
        caught_up += one.caught_up + two.caught_up;
        clean += !one.damaged + !two.damaged;
      }
    }
    for (int run = 0; run < 3000; run++) {
      hold_us = (uint32_t)(400 + rand() % 1500);
      outcome_t any = play(random_latency, (uint32_t)(20 + rand() % 120), (uint32_t)rand());
      check(&any, "random delays", hold_us);
      damaged += any.damaged;
      caught_up += any.caught_up;
      clean += !any.damaged;
    }
  }
  CHECK(damaged > 100 && clean > 100 && caught_up > 100, "all outcomes seen: %d %d %d", damaged, clean, caught_up);
  if (failures) return 1;
  printf("squid bounce ring PASS (%d streams clean, %d damaged and reported, %d double ends caught up)\n", clean, damaged,
         caught_up);
  return 0;
}
