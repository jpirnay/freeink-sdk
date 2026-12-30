/*
 * SQUID: the T5S3's waveform tables against the vendored ones
 * (src/waveforms/ed047tc2_tables.c). Black -> level 5 of GC16 at 24 to 27 C comes
 * 4 frames later and loses no push; every other entry is epdiy's.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>

#include "../src/waveforms/ed047tc2_tables.c" /* for the vendored tables, which must be compiled once */

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(1);                                                         \
        }                                                                    \
        checks++;                                                            \
    } while (0)

static int checks;

static int code_at(const squid_waveform_phases_t* phases, int phase, int from, int to) {
    if (phase < 0 || phase >= squid_waveform_phase_count(phases)) return SQUID_DRIVE_HOLD;
    return squid_waveform_drive_code(phases, phase, (uint8_t)from, (uint8_t)to);
}

/* Frames in which pixels going from black to `level` and to the next level are pushed in opposite directions. */
static int opposed_frames(const squid_waveform_phases_t* phases, int level) {
    int count = 0;
    for (int phase = 0; phase < squid_waveform_phase_count(phases); phase++) {
        const int a = code_at(phases, phase, 0, level), b = code_at(phases, phase, 0, level + 1);
        count += (a == SQUID_DRIVE_TOWARD_BLACK && b == SQUID_DRIVE_TOWARD_WHITE) ||
                 (a == SQUID_DRIVE_TOWARD_WHITE && b == SQUID_DRIVE_TOWARD_BLACK);
    }
    return count;
}

int main(void) {
    for (int call = 0; call < 2; call++) {
        const squid_waveform_t* waveform = squid_waveform_ed047tc2();
        for (int celsius = 15; celsius <= 38; celsius++) {
            const bool delayed_range = celsius >= 24 && celsius < 27;
            const int range = celsius < 33 ? (celsius - 15) / 3 : 6;
            for (int mode = SQUID_MODE_DU; mode <= SQUID_MODE_GC16; mode++) {
                const squid_waveform_phases_t* used = squid_waveform_find_phases(waveform, mode, celsius);
                const squid_waveform_phases_t* epdiys = ed047tc2_modes[mode - 1]->range_data[range];
                CHECK(ed047tc2_modes[mode - 1]->type == mode);
                CHECK(squid_waveform_phase_count(used) == squid_waveform_phase_count(epdiys));
                for (int transition = 0; transition < 256; transition++) {
                    const int from = transition & 15, to = transition >> 4;
                    const int delay = mode == SQUID_MODE_GC16 && delayed_range && from == 0 && to == 5 ? 4 : 0;
                    /* Past the end too: a push that no longer fits must not get lost. */
                    for (int phase = 0; phase < squid_waveform_phase_count(epdiys) + delay; phase++) {
                        CHECK(code_at(used, phase, from, to) == code_at(epdiys, phase - delay, from, to));
                    }
                }
            }
        }
        const squid_waveform_phases_t* used = squid_waveform_find_phases(waveform, SQUID_MODE_GC16, 24);
        CHECK(opposed_frames(&epd_wp_ED047TC2_2_8, 4) == 10 && opposed_frames(&epd_wp_ED047TC2_2_8, 5) == 8);
        CHECK(opposed_frames(used, 4) == 3 && opposed_frames(used, 5) == 1);
    }
    printf("ed047tc2_tables_test: %d checks\n", checks);
    return 0;
}
