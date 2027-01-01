// Panel model for the LilyGo T5S3 driven by SQUID (ED047TC1/TC2, 960x540, 16 levels). Evidence and assumptions:
// sim/models/T5S3Squid.md.
//
// There is no controller and no bus traffic. squid's engine keeps its own record of what the panel shows and drives
// each pixel from that to the new image; the stand-in (stubs/lilygo/SquidStandIn.cpp) reports every pass before it
// runs, and this model applies it to a panel of its own, so a record that is wrong shows.
//
// How 16 levels map onto the harness's 1 bpp glass:
//  - 0 = black, 15 = white: glass bit clear / set, grayMask clear.
//  - Any level between is a tone: grayMask set, and the glass bit says which rail is nearer.
//  - squid's image has the left pixel in the low nibble and no rotation, so pixel x of a row is host bit
//    0x80 >> (x % 8) of byte x / 8.
//
// How a pass maps onto RefreshEvent kinds:
//  - Clean         every pixel driven: SQUID_REFRESH_FULL is one, SQUID_REFRESH_CLEAR two (white or black, then the
//                  image). costs.txt so shows a FULL that became a CLEAR.
//  - Differential  only what differs from the record. baselineMismatch counts pixels whose record is not what the panel
//                  shows, grays included; leftWrong those left alone although they are not the new image's level.
//  - Gray          added in front when the pass left pixels on a tone, as in LgfxEpdModel.h.
// A pass with nothing to drive scans nothing and is no event.
#pragma once
#include <cstdio>
#include <string>
#include <vector>

#include "Model.h"
#include "stubs/lilygo/SimRtos.h"
#include "stubs/lilygo/SquidStandIn.h"

namespace sim {

class SquidModel : public PanelModel, public ChipDriven {
 public:
  SquidModel() : _levels(simsquid::kImageBytes, 0xFF) { init(simsquid::kWidth, simsquid::kHeight); }
  ~SquidModel() override { detach(); }
  const char* name() const override { return "SQUID (its own record), ED047TC1"; }
  ChipDriven* chipDriven() override { return this; }

  void attach() {
    simsquid::onPass = [this](const simsquid::Pass& p) { onPass(p); };
  }
  void detach() { simsquid::onPass = nullptr; }

  void step() override {
    simrtos::timePasses(0);  // the timers that are due by now
    simrtos::stepTask();
  }
  void finish() override { simrtos::finishTask(); }
  void timePasses(unsigned long ms) override { simrtos::timePasses(ms); }
  bool working() const override { return !simrtos::taskIdle(); }
  bool powered() const override { return simsquid::power.rails; }
  int edges() const override { return _edges; }
  void fail(Fault what, int times) override {
    (what == Fault::Scan       ? simsquid::failingScans
     : what == Fault::PowerOff ? simsquid::failingPowerOffs
                               : simsquid::failingStarts) = times;
  }
  std::vector<std::string> takeBreaches() override {
    std::vector<std::string> all;
    all.swap(simsquid::breaches);
    all.insert(all.end(), simrtos::breaches.begin(), simrtos::breaches.end());
    simrtos::breaches.clear();
    return all;
  }

  // Self-tests: a pixel at rest moves to the other rail, here as in the harness's copy.
  void corruptGlass(size_t from, size_t n) override {
    PanelModel::corruptGlass(from, n);
    for (size_t i = from * 4; i < (from + n) * 4 && i < _levels.size(); ++i)
      for (int shift : {0, 4}) {
        const int level = (_levels[i] >> shift) & 0x0F;
        if (level == 0 || level == 15) _levels[i] ^= uint8_t(0x0F << shift);
      }
  }

 private:
  static bool isRail(int level) { return level == 0 || level == 15; }

  void onPass(const simsquid::Pass& p) {
    const size_t rowBytes = size_t(width) / 2;
    // A scan that breaks off leaves the pixels it was driving somewhere on their way: here the upper half, mid-gray.
    const size_t end = p.breaksOff ? _levels.size() / 2 : _levels.size();
    int mismatch = 0, leftWrong = 0, toned = 0, driven = 0;
    for (size_t i = 0; i < end; ++i) {
      const uint8_t target = p.target[p.oneRow ? i % rowBytes : i], record = p.record[i], shows = _levels[i];
      if (!p.everyPixel && target == record && record == shows) continue;
      uint8_t after = shows;
      for (int shift : {0, 4}) {
        const int t = (target >> shift) & 0x0F, r = (record >> shift) & 0x0F, g = (shows >> shift) & 0x0F;
        mismatch += r != g;
        if (!p.everyPixel && t == r) {
          leftWrong += g != t;
          continue;
        }
        ++driven;
        toned += !isRail(t);
        after = uint8_t((after & ~(0x0F << shift)) | (p.breaksOff ? 7 : t) << shift);
      }
      if (after == shows) continue;
      _levels[i] = after;
      const int pair = int(i % 4) * 2;  // 4 bits a pixel to 1: width is a multiple of 8, so rows fall together
      for (int k = 0; k < 2; ++k) {
        const int level = (after >> (4 * k)) & 0x0F;
        const uint8_t bit = uint8_t(0x80 >> (pair + k));
        uint8_t &white = glass[i / 4], &tone = grayMask[i / 4];
        white = level >= 8 ? uint8_t(white | bit) : uint8_t(white & ~bit);
        tone = isRail(level) ? uint8_t(tone & ~bit) : uint8_t(tone | bit);
      }
    }
    ++planeWrites;
    _edges = p.edges < 0 ? -1 : p.edges ? 0 : 1;
    // The first pass of a CLEAR may start from anything: that is what it is for. Every other pass picks each pixel's
    // drive by the level it starts from, so a FULL from a wrong record misses its levels as a differential pass does.
    const bool startsAnywhere = p.oneRow;
    if (p.everyPixel && !startsAnywhere && mismatch)
      simsquid::breaches.push_back("a FULL from a picture the panel does not show: " + std::to_string(mismatch) +
                                   " px wrong in squid's record");

    char note[120];
    std::snprintf(note, sizeof note, "%s%s: %d px driven, %d toned", p.gray ? "GC16" : "DU",
                  p.breaksOff ? ", broke off"
                  : p.oneRow  ? ", to one level"
                              : "",
                  driven, toned);
    if (p.breaksOff) {
      other(note);
      return;
    }
    if (toned) {
      RefreshEvent g;
      g.kind = RefreshEvent::Kind::Gray;
      g.note = note;
      events.push_back(std::move(g));
    }
    RefreshEvent e;
    e.kind = p.everyPixel ? RefreshEvent::Kind::Clean : RefreshEvent::Kind::Differential;
    e.baselineMismatch = mismatch;
    e.leftWrong = leftWrong;
    e.note = note;
    events.push_back(std::move(e));
  }

  Bytes _levels;  // the panel, 4 bits a pixel as squid's images
  int _edges = -1;
};

}  // namespace sim
