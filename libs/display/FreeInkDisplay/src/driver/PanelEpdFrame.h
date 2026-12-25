#pragma once

#include <cstdint>

// The host's 1-bpp frame (bit set = white) and its two gray selector planes, written straight into the 4-bpp buffer
// lgfx::Panel_EPD refreshes from: rotation 0, two pixels a byte, the left one in the high nibble, 0 black .. 15 white.
//
// The way through an 8-bit canvas and pushSprite() quantises pixel by pixel. For a black-and-white frame the outcome
// is fixed, both rails surviving every Bayer cell in every mode, so a table gives eight pixels at a time. On the T5S3
// that is 34 ms before a page's waveform starts instead of 194. Converting whole bytes by table is what
// Free-Ink/freeink-sdk#242 (gkaindl) does for the SSD2677. Apart from the driver so the host can test it.
namespace freeink::panelepd {

// Panel_EPD quantises a gray by the epd mode it is written under: epd_fast and epd_fastest dither it to the two rails,
// the others keep 16 levels.
enum class GrayRule : uint8_t { Levels, Dithered };

struct RailTable {
  uint32_t entry[256];  // four panel bytes, the leftmost lowest
  constexpr RailTable() : entry{} {
    for (uint32_t bits = 0; bits < 256; ++bits) {
      uint32_t v = 0;
      for (uint32_t px = 0; px < 8; ++px) {
        if (bits & (0x80u >> px)) v |= 0xFu << ((px >> 1) * 8 + ((px & 1) ? 0 : 4));
      }
      entry[bits] = v;
    }
  }
};
inline constexpr RailTable kRails{};

// Panel_EPD::_draw_pixels() for one pixel (M5GFX 0.2.20).
constexpr uint8_t grayNibble(const uint8_t gray, const uint32_t x, const uint32_t y, const GrayRule rule) {
  constexpr uint8_t bayer[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  const int cell = bayer[((y & 3) << 2) + (x & 3)];
  if (rule == GrayRule::Dithered) return gray + (cell << 4) < 248 ? 0x0 : 0xF;
  const int level = (gray + cell - 8) >> 4;
  return static_cast<uint8_t>(level < 0 ? 0 : level > 15 ? 15 : level);
}

// `out`: 4-byte aligned, widthBytes * 4 bytes a row.
inline void writeFrame(uint8_t* out, const uint8_t* fb, const uint32_t widthBytes, const uint32_t height) {
  auto* dst = reinterpret_cast<uint32_t*>(out);
  for (uint32_t n = widthBytes * height; n != 0; --n) *dst++ = kRails.entry[*fb++];
}

// The gray pixels over a frame already in `out`: the LSB plane selects moreInk, the MSB plane alone lessInk.
inline void overlayGray(uint8_t* out, const uint8_t* lsb, const uint8_t* msb, const uint32_t widthBytes,
                        const uint32_t height, const uint8_t moreInk, const uint8_t lessInk, const GrayRule rule) {
  for (uint32_t y = 0; y < height; ++y) {
    uint8_t more[4], less[4];
    for (uint32_t x = 0; x < 4; ++x) {
      more[x] = grayNibble(moreInk, x, y, rule);
      less[x] = grayNibble(lessInk, x, y, rule);
    }
    for (uint32_t bx = 0; bx < widthBytes; ++bx, ++lsb, ++msb, out += 4) {
      const uint8_t l = *lsb, selected = l | *msb;
      if (selected == 0) continue;
      for (uint32_t px = 0; px < 8; ++px) {
        const uint8_t bit = 0x80u >> px;
        if ((selected & bit) == 0) continue;
        const uint8_t v = (l & bit) ? more[px & 3] : less[px & 3];
        uint8_t& pair = out[px >> 1];
        pair = static_cast<uint8_t>((px & 1) ? (pair & 0xF0) | v : (pair & 0x0F) | (v << 4));
      }
    }
  }
}

}  // namespace freeink::panelepd
