/*
 * The scan's bookkeeping while flash writes keep it from reading rows (src/esp32/frame_pass.h): whatever the flash
 * does, every part of every frame is driven once, in frame order.
 *
 * SPDX-License-Identifier: MIT
 */
#include "esp32/frame_pass.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PARTS 34 /* 540 rows and the lines around them, 16 to a slot */
#define FRAMES 26

static int failures = 0;
#define CHECK(condition, ...)               \
  do {                                      \
    if (!(condition)) {                     \
      failures++;                           \
      printf("FAIL %s: ", #condition);      \
      printf(__VA_ARGS__);                  \
      printf("\n");                         \
    }                                       \
  } while (0)

/* Scans FRAMES frames as the interrupt does, part by part; readable(moment) says whether the rows can be read while
 * that part is filled. Returns the passes it took. */
static int scan(bool (*readable)(int moment), const char* name) {
  static int driven[FRAMES][PARTS];
  memset(driven, 0, sizeof(driven));
  squid_frame_pass_t pass;
  squid_frame_pass_begin(&pass);
  int frame = 0;
  int passes = 0;
  int moment = 0;
  while (frame < FRAMES && passes < 10000) {
    for (int part = 0; part < PARTS; part++, moment++) {
      const bool can_read = readable(moment);
      if (!squid_frame_pass_drives(&pass, part, can_read)) continue;
      CHECK(can_read, "%s: part %d read while it cannot be", name, part);
      driven[frame][part]++;
    }
    passes++;
    if (squid_frame_pass_again(&pass)) continue;
    squid_frame_pass_begin(&pass);
    frame++;
  }
  CHECK(frame == FRAMES, "%s: stuck in frame %d", name, frame);
  for (int f = 0; f < frame; f++) {
    for (int part = 0; part < PARTS; part++) {
      CHECK(driven[f][part] == 1, "%s: frame %d part %d driven %d times", name, f, part, driven[f][part]);
    }
  }
  return passes;
}

static bool always(int moment) {
  (void)moment;
  return true;
}
static bool one_page_write(int moment) { return moment != 100; }
/* About 45 ms, four frames. */
static bool one_sector_erase(int moment) { return moment < 100 || moment >= 100 + 4 * PARTS; }
static bool busy_at_the_start(int moment) { return moment >= 3; }
/* Page writes one after the other, readable only between them. */
static bool page_writes(int moment) { return moment % 3 == 0; }
/* A firmware update: sector after sector, a third of a frame between them. */
static bool sector_after_sector(int moment) { return moment % 160 < 12; }
static bool at_random(int moment) {
  (void)moment;
  return rand() % 10 != 0;
}

int main(void) {
  CHECK(scan(always, "always") == FRAMES, "a pass per frame when nothing gets in the way");
  CHECK(scan(one_page_write, "one page write") == FRAMES + 1, "one more pass");
  const int erase = scan(one_sector_erase, "one sector erase");
  CHECK(erase == FRAMES + 4, "%d passes", erase);
  CHECK(scan(busy_at_the_start, "busy at the start") == FRAMES + 1, "one more pass");
  /* Each readable moment drives a part that is still owed, so a frame is through after a few passes. */
  const int writes = scan(page_writes, "page writes");
  CHECK(writes <= FRAMES * 4, "%d passes", writes);
  const int update = scan(sector_after_sector, "sector after sector");
  CHECK(update <= FRAMES * 30, "%d passes", update);
  for (unsigned seed = 0; seed < 50; seed++) {
    srand(seed);
    scan(at_random, "at random");
  }
  if (failures) return 1;
  printf("passes for %d frames: page writes %d, sector after sector %d\n", FRAMES, writes, update);
  printf("squid frame passes PASS\n");
  return 0;
}
