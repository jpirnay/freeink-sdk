#pragma once

#include <cstdint>

// A host-painted 8-bit canvas (sRGB gray, 0 = black .. 255 = white) dithered onto a panel's 16 calibrated levels,
// for the drivers that answer PanelDriver::borrowGray8Canvas() with a 16-level image (SSD2677 Picco, UC8179 X4 Pro).
//
// Integer only: the canvas value goes to CIE L* through a table, is stretched onto the L* the panel spans (its
// black and white level), and a 4x4 Bayer matrix mixes the two levels around it by the share of the way between them. A
// panel that maps grays onto its span in its own way passes a table of the L* each gray aims at instead.
//
// Bayer and not error diffusion (Floyd-Steinberg until 2026-12-31): photographed on a 16-level panel (LilyGo T5S3) the
// two leave the same steps in smooth shading on the same tones, and on measured levels Bayer leaves fewer. A gray also
// always gets the same pattern, so what a panel makes of the mixes can be measured and put into a target table; and it
// takes no error rows from the heap.
namespace freeink::gray16 {

// CIE L* of each sRGB gray value, in hundredths (0 .. 10000). test_gray16_canvas recomputes every entry from the
// sRGB and CIE formulas.
inline constexpr uint16_t kLightnessCenti[256] = {
    0,    27,   55,   82,   110,  137,  165,  192,  219,   247,  274,  302,  332,  364,  397,  432,  468,  506,  546,
    588,  632,  677,  725,  774,  825,  876,  926,  977,   1027, 1077, 1126, 1176, 1225, 1274, 1323, 1371, 1420, 1468,
    1516, 1564, 1611, 1659, 1706, 1753, 1800, 1847, 1894,  1940, 1987, 2033, 2079, 2125, 2170, 2216, 2262, 2307, 2352,
    2397, 2442, 2487, 2532, 2576, 2621, 2665, 2709, 2753,  2797, 2841, 2885, 2929, 2972, 3016, 3059, 3103, 3146, 3189,
    3232, 3275, 3318, 3360, 3403, 3445, 3488, 3530, 3572,  3615, 3657, 3699, 3741, 3782, 3824, 3866, 3907, 3949, 3990,
    4032, 4073, 4114, 4155, 4196, 4237, 4278, 4319, 4360,  4401, 4441, 4482, 4522, 4563, 4603, 4644, 4684, 4724, 4764,
    4804, 4844, 4884, 4924, 4964, 5003, 5043, 5083, 5122,  5162, 5201, 5241, 5280, 5319, 5359, 5398, 5437, 5476, 5515,
    5554, 5593, 5632, 5670, 5709, 5748, 5786, 5825, 5864,  5902, 5940, 5979, 6017, 6056, 6094, 6132, 6170, 6208, 6246,
    6284, 6322, 6360, 6398, 6436, 6474, 6511, 6549, 6587,  6624, 6662, 6699, 6737, 6774, 6812, 6849, 6887, 6924, 6961,
    6998, 7035, 7072, 7110, 7147, 7184, 7221, 7257, 7294,  7331, 7368, 7405, 7442, 7478, 7515, 7551, 7588, 7625, 7661,
    7698, 7734, 7770, 7807, 7843, 7879, 7916, 7952, 7988,  8024, 8060, 8097, 8133, 8169, 8205, 8241, 8276, 8312, 8348,
    8384, 8420, 8456, 8491, 8527, 8563, 8598, 8634, 8670,  8705, 8741, 8776, 8812, 8847, 8882, 8918, 8953, 8988, 9024,
    9059, 9094, 9129, 9164, 9200, 9235, 9270, 9305, 9340,  9375, 9410, 9445, 9480, 9515, 9549, 9584, 9619, 9654, 9688,
    9723, 9758, 9793, 9827, 9862, 9896, 9931, 9965, 10000,
};

// Whether a level table falls strictly from white (level 0) to black (level 15), as canvasToLevels() needs: it divides
// by the step between two neighbours, and a gray lies between one pair of them only then. Each table it is given asserts
// this where it is defined.
constexpr bool strictlyFalling(const uint16_t (&levelTenths)[16]) {
  for (int l = 0; l < 15; ++l) {
    if (levelTenths[l] <= levelTenths[l + 1]) return false;
  }
  return true;
}

namespace detail {
// 4x4 Bayer matrix, each of 0 .. 15 once.
inline constexpr uint8_t kBayer4[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};

// Where an L* (tenths) lies on the way from level 0 (0) to level 15 (240), in 16ths of the step between the two levels
// around it. Beyond the ends it is the end.
inline uint8_t levelPosition(const int32_t target, const uint16_t (&levelTenths)[16]) {
  if (target >= levelTenths[0]) return 0;
  uint8_t level = 0;
  while (level < 15 && target <= levelTenths[level + 1]) ++level;
  if (level == 15) return 240;
  // levelTenths[level] >= target > levelTenths[level + 1]
  const int32_t step = levelTenths[level] - levelTenths[level + 1];
  return static_cast<uint8_t>(level * 16 + ((levelTenths[level] - target) * 16 + step / 2) / step);
}

// canvasToLevels() below; `targetTenths` (256 entries) or, when null, the even stretch onto black..white.
inline void ditherOntoLevels(uint8_t* canvas, const uint16_t width, const uint16_t height,
                             const uint16_t (&levelTenths)[16], const uint16_t* targetTenths) {
  const int32_t white = levelTenths[0];
  const int32_t black = levelTenths[15];
  uint8_t position[256];
  for (int gray = 0; gray < 256; ++gray) {
    // The panel's own target, or the gray's L* stretched onto black..white, in tenths: kLightnessCenti / 10000 of the
    // span, rounded.
    const int32_t target = targetTenths ? static_cast<int32_t>(targetTenths[gray])
                                        : black + ((white - black) * kLightnessCenti[gray] + 5000) / 10000;
    position[gray] = levelPosition(target, levelTenths);
  }
  for (uint32_t y = 0; y < height; ++y) {
    const uint32_t row = y * width;
    const uint8_t* threshold = kBayer4[y & 3];
    for (uint32_t x = 0; x < width; ++x) {
      // The darker level of the two in as many of the 16 cells as the position has 16ths; at most 240 + 15.
      const uint8_t level = static_cast<uint8_t>((position[canvas[row + x]] + threshold[x & 3]) >> 4);
      // In place: byte (row + x) / 2 lies before every canvas byte still to be read.
      uint8_t& out = canvas[(row + x) / 2];
      out = (x & 1) ? static_cast<uint8_t>((out & 0xF0) | level) : static_cast<uint8_t>(level << 4);
    }
  }
}
}  // namespace detail

// `canvas` (width x height, one byte per pixel, rows of `width`) dithered onto the levels whose L* (x10) is
// `levelTenths`, level 0 the lightest and level 15 the darkest, strictly falling. The result is written in place,
// 4 bits per pixel, two pixels a byte (high nibble = the left pixel): the layout displayGray16Image() takes. Each gray
// aims at its L* stretched evenly onto the panel's black..white.
inline void canvasToLevels(uint8_t* canvas, const uint16_t width, const uint16_t height,
                           const uint16_t (&levelTenths)[16]) {
  detail::ditherOntoLevels(canvas, width, height, levelTenths, nullptr);
}

// As above, each gray aiming at `targetTenths[gray]` (L* x10), the panel's own mapping onto its black..white.
inline void canvasToLevels(uint8_t* canvas, const uint16_t width, const uint16_t height,
                           const uint16_t (&levelTenths)[16], const uint16_t (&targetTenths)[256]) {
  detail::ditherOntoLevels(canvas, width, height, levelTenths, targetTenths);
}

}  // namespace freeink::gray16
