// PanelEpdFrame.h against the way it replaces: the frame as 8-bit gray, quantised pixel by pixel by
// lgfx::Panel_EPD::_draw_pixels() (M5GFX 0.2.20, Panel_EPD.cpp:467-532), restated here.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "PanelEpdFrame.h"

using freeink::panelepd::GrayRule;
using Bytes = std::vector<uint8_t>;

namespace {

int failures = 0;

void check(bool ok, const char* what) {
  if (ok) return;
  std::printf("FAIL: %s\n", what);
  ++failures;
}

struct Frame {
  int widthBytes, height;
  Bytes bw, lsb, msb;
  Frame(int wb, int h, std::mt19937& rng) : widthBytes(wb), height(h), bw(size_t(wb) * h), lsb(bw), msb(bw) {
    for (auto& b : bw) b = uint8_t(rng());
    // Most bytes of a page hold no glyph edge.
    for (auto& b : lsb) b = (rng() & 3) ? 0 : uint8_t(rng());
    for (auto& b : msb) b = (rng() & 3) ? 0 : uint8_t(rng());
  }
};

// The 8-bit gray canvas, then Panel_EPD's quantiser. `gray` false: the planes are left out.
Bytes throughCanvas(const Frame& f, bool gray, uint8_t moreInk, uint8_t lessInk, GrayRule rule) {
  static const uint8_t bayer[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  Bytes out(size_t(f.widthBytes) * 4 * f.height);
  for (int y = 0; y < f.height; ++y)
    for (int x = 0; x < f.widthBytes * 8; ++x) {
      const size_t i = size_t(y) * f.widthBytes + x / 8;
      const uint8_t bit = uint8_t(0x80 >> (x % 8));
      int v = (f.bw[i] & bit) ? 255 : 0;
      if (gray && (f.lsb[i] & bit)) {
        v = moreInk;
      } else if (gray && (f.msb[i] & bit)) {
        v = lessInk;
      }
      const int b = bayer[(y & 3) * 4 + (x & 3)];
      const int level =
          rule == GrayRule::Dithered ? (v + b * 16 < 248 ? 0 : 15) : std::min(15, std::max(0, (v + b - 8) >> 4));
      out[size_t(y) * f.widthBytes * 4 + x / 2] |= uint8_t(x % 2 ? level : level << 4);
    }
  return out;
}

// The panel's buffer, 4-byte aligned, with a guard behind it.
struct PanelBuffer {
  static constexpr uint32_t kGuard = 0xA5C3A5C3;
  std::vector<uint32_t> words;
  size_t bytes;
  explicit PanelBuffer(const Frame& f)
      : words(size_t(f.widthBytes) * f.height + 1, kGuard), bytes(size_t(f.widthBytes) * f.height * 4) {}
  uint8_t* data() { return reinterpret_cast<uint8_t*>(words.data()); }
  bool holds(const Bytes& want) {
    return want.size() == bytes && !std::memcmp(data(), want.data(), bytes) && words.back() == kGuard;
  }
};

void blackAndWhite(std::mt19937& rng) {
  for (int round = 0; round < 8; ++round) {
    const Frame f(120, 540, rng);
    PanelBuffer panel(f);
    freeink::panelepd::writeFrame(panel.data(), f.bw.data(), f.widthBytes, f.height);
    // Black and white come out the same whichever way the panel library quantises.
    check(panel.holds(throughCanvas(f, false, 0, 0, GrayRule::Levels)), "black and white, 16 levels");
    check(panel.holds(throughCanvas(f, false, 0, 0, GrayRule::Dithered)), "black and white, dithered");
  }
}

void grayOverFrame(std::mt19937& rng) {
  // Every gray value, so also those between two levels, where the Bayer cell decides.
  for (int v = 0; v < 256; ++v)
    for (const GrayRule rule : {GrayRule::Levels, GrayRule::Dithered}) {
      const Frame f(6, 9, rng);
      PanelBuffer panel(f);
      const uint8_t moreInk = uint8_t(v), lessInk = uint8_t(255 - v);
      freeink::panelepd::writeFrame(panel.data(), f.bw.data(), f.widthBytes, f.height);
      freeink::panelepd::overlayGray(panel.data(), f.lsb.data(), f.msb.data(), f.widthBytes, f.height, moreInk, lessInk,
                                     rule);
      check(panel.holds(throughCanvas(f, true, moreInk, lessInk, rule)),
            rule == GrayRule::Levels ? "gray, 16 levels" : "gray, dithered");
    }
}

void emptyPlanesLeaveTheFrame(std::mt19937& rng) {
  Frame f(120, 540, rng);
  std::fill(f.lsb.begin(), f.lsb.end(), uint8_t(0));
  std::fill(f.msb.begin(), f.msb.end(), uint8_t(0));
  PanelBuffer panel(f);
  freeink::panelepd::writeFrame(panel.data(), f.bw.data(), f.widthBytes, f.height);
  freeink::panelepd::overlayGray(panel.data(), f.lsb.data(), f.msb.data(), f.widthBytes, f.height, 0x38, 0xC8,
                                 GrayRule::Levels);
  check(panel.holds(throughCanvas(f, false, 0, 0, GrayRule::Levels)), "empty planes change nothing");
}

}  // namespace

int main() {
  std::mt19937 rng(20261225);
  blackAndWhite(rng);
  grayOverFrame(rng);
  emptyPlanesLeaveTheFrame(rng);
  if (failures) return 1;
  std::puts("PASS: frames written straight into Panel_EPD's buffer match its own quantiser");
  return 0;
}
