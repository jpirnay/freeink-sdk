#pragma once

// Which of the panel's 16 tone codes an 8-bit gray becomes, for SquidDriver::displayGray8Canvas(). Pure tables and
// arithmetic, so the host tests can check them.

#include <cstdint>

namespace freeink::squid_tone {

// A gray's place between the codes in 16ths: 16 * code is exactly that code, 16 * code + n mixes n of 16 pixels of the
// next one in.
constexpr uint8_t evenPosition(uint8_t v) { return static_cast<uint8_t>(v - (v >> 4)); }

// The same for an ED047TC2 driven with its tables for 24 to 27 C. The codes do not lie evenly there (0 and 1 are one
// black, 5 and 6 are far from their neighbours), and a mix of two codes is not as bright as its parts, so an even
// mapping draws rings into smooth shading. This one was read from four photos of a dithered ramp at 24 C (2026-12-31):
// each gray gets the mix that lands on a smooth curve through the tones of the even mapping. Photographed in one
// session, two each, the steps on the ramp went from 0.83 and 0.85 to 0.38 and 0.41 L* rms, on three shaded balls from
// 0.78 and 0.82 to 0.63. The bytes of text and its anti-aliasing (0, 119, 221, 255) must stay on codes 0, 7, 13 and 15,
// or text gets dots.
inline constexpr uint8_t kPosition24To27C[256] = {
    0,   2,   3,   15,  15,  16,  16,  16,  17,  17,  17,  18,  18,  18,  19,  19,  19,  20,  20,  20,  21,  21,
    21,  22,  22,  23,  23,  24,  24,  25,  26,  26,  27,  28,  29,  29,  30,  31,  32,  34,  36,  38,  39,  40,
    41,  41,  42,  43,  43,  44,  45,  45,  46,  47,  48,  49,  51,  53,  55,  56,  58,  59,  61,  62,  64,  65,
    66,  67,  68,  69,  69,  70,  71,  72,  72,  73,  74,  74,  75,  76,  76,  77,  78,  78,  79,  80,  81,  82,
    82,  83,  84,  85,  86,  87,  88,  89,  90,  91,  91,  92,  93,  94,  95,  96,  97,  99,  100, 101, 102, 103,
    104, 105, 107, 107, 108, 109, 110, 111, 111, 112, 113, 113, 114, 115, 116, 117, 117, 118, 119, 120, 121, 122,
    122, 123, 124, 125, 126, 127, 128, 132, 134, 136, 137, 137, 138, 139, 140, 140, 141, 142, 142, 143, 144, 144,
    145, 146, 147, 148, 149, 150, 151, 152, 152, 153, 154, 154, 155, 156, 156, 157, 157, 158, 159, 160, 162, 166,
    168, 169, 170, 171, 171, 172, 172, 173, 173, 174, 174, 175, 175, 176, 176, 177, 177, 178, 179, 180, 181, 182,
    183, 184, 185, 186, 187, 187, 188, 189, 190, 191, 192, 193, 194, 196, 197, 198, 199, 201, 202, 204, 205, 206,
    207, 208, 209, 210, 210, 211, 212, 213, 213, 214, 215, 215, 216, 217, 218, 219, 220, 220, 221, 222, 223, 224,
    224, 225, 225, 226, 226, 227, 228, 228, 229, 230, 232, 234, 237, 240,
};
inline constexpr int kMinCelsius = 24;  // the range of the waveform tables the photos were taken with
inline constexpr int kMaxCelsius = 27;  // exclusive
inline constexpr int kUnknownCelsius = -128;

// The mapping for the waveform tables of this temperature: other ranges have other grays, and those are not measured.
constexpr bool isMeasuredAt(int celsius) { return celsius >= kMinCelsius && celsius < kMaxCelsius; }
constexpr uint8_t position(uint8_t v, bool measured) { return measured ? kPosition24To27C[v] : evenPosition(v); }

// `bayer` (0..15) dithers between the two neighbouring codes.
constexpr uint8_t code(uint8_t position, uint8_t bayer) { return static_cast<uint8_t>((position + bayer) >> 4); }

}  // namespace freeink::squid_tone
