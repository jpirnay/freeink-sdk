// SquidDriver's grays: what SquidTone.h makes of the 256 bytes of a canvas, with and without the measured table.
#include <SquidTone.h>

#include <cstdio>
#include <initializer_list>

namespace tone = freeink::squid_tone;

static int failures = 0;
#define CHECK(condition, ...)             \
  do {                                    \
    if (!(condition)) {                   \
      printf("FAIL line %d: ", __LINE__); \
      printf(__VA_ARGS__);                \
      printf("\n");                       \
      ++failures;                         \
    }                                     \
  } while (0)

int main() {
  // The bytes a text page puts into a canvas come out as one code each, whatever the dither adds: a dot of a
  // neighbouring code in a letter's edge would show.
  constexpr struct {
    uint8_t byte, code;
  } kText[] = {{0, 0}, {119, 7}, {221, 13}, {255, 15}};
  for (const bool measured : {false, true}) {
    for (const auto& t : kText) {
      for (int bayer = 0; bayer < 16; ++bayer) {
        const int code = tone::code(tone::position(t.byte, measured), static_cast<uint8_t>(bayer));
        CHECK(code == t.code, "byte %d with bayer %d is code %d, not %d (measured %d)", t.byte, bayer, code, t.code,
              measured);
      }
    }
    // A lighter byte is never drawn darker, and no byte leaves the 16 codes.
    for (int v = 0; v < 256; ++v) {
      const int here = tone::position(static_cast<uint8_t>(v), measured);
      CHECK(here <= 240, "byte %d lies at %d (measured %d)", v, here, measured);
      if (v > 0) {
        const int before = tone::position(static_cast<uint8_t>(v - 1), measured);
        CHECK(here >= before, "byte %d is darker than %d (measured %d)", v, v - 1, measured);
      }
    }
  }
  // Without a measurement a byte of 17 * code is that code.
  for (int code = 0; code < 16; ++code) {
    CHECK(tone::position(static_cast<uint8_t>(17 * code), false) == 16 * code, "code %d is not kept", code);
  }
  // The table corrects tones by less than one code; a slip in one entry would be larger.
  for (int v = 0; v < 256; ++v) {
    const int off = tone::position(static_cast<uint8_t>(v), true) - tone::position(static_cast<uint8_t>(v), false);
    CHECK(off > -16 && off < 16, "byte %d is moved by %d sixteenths", v, off);
  }
  // Only for the waveform tables it was measured with, and never for a temperature nobody has read.
  CHECK(!tone::isMeasuredAt(tone::kUnknownCelsius), "an unknown temperature takes the table");
  CHECK(!tone::isMeasuredAt(23) && tone::isMeasuredAt(24) && tone::isMeasuredAt(26) && !tone::isMeasuredAt(27),
        "the table is not for 24 to 26 C alone");

  if (failures) {
    printf("squid tone: %d failures\n", failures);
    return 1;
  }
  printf("squid tone passed\n");
  return 0;
}
