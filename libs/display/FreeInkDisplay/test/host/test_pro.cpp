#include <algorithm>
#include <cassert>
#include <utility>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <vector>
// Inspect private state without adding test-only methods to the SDK API.
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Ssd1677Driver.h"
#include "src/driver/Uc8179Driver.h"
#include "src/driver/Uc8279X4Driver.h"
#include "src/lut/Ssd1677Luts.h"
#include "src/lut/X4ProTextAaLuts.h"
#include "src/lut/X4ProImageLuts.h"
#include "src/lut/Uc8179Gray16Luts.h"
#include "src/driver/Gray16Canvas.h"
#undef private

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static uint8_t lastRegister(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command && !i->bytes.empty()) return i->bytes[0];
  assert(false);
  return 0;
}

static const Bytes& lastPlane(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return i->bytes;
  assert(false);
  static const Bytes empty;
  return empty;
}

static Bytes frame(unsigned seed) {
  Bytes b(48000);
  for (size_t i = 0; i < b.size(); ++i) b[i] = uint8_t((i * 37 + i / 100 * 11 + seed) ^ (i >> 8));
  return b;
}

template <class Driver>
static void testStream(bool reverse, unsigned gateOffset) {
  Driver d;
  EpdBus bus;
  const auto a = frame(3), b = frame(89);
  for (bool invert : {false, true}) {
    bus.clear();
    d.streamPlane(bus, 0x13, a.data(), invert);
    assert(bus.writes.size() == 1);
    const auto& w = bus.writes.front();
    assert(w.transactions == 1 && w.bytes.size() == 60000);
    for (unsigned y = 0; y < 600; ++y)
      for (unsigned x = 0; x < 100; ++x) {
        uint8_t expected = 0xff;
        if (y >= gateOffset && y < gateOffset + 480) {
          unsigned row = y - gateOffset;
          if (reverse) row = 479 - row;
          expected = a[row * 100 + x];
          if (invert) expected = uint8_t(~expected);
        }
        assert(w.bytes[y * 100 + x] == expected);
      }
  }
  bus.clear();
  d.streamPlaneXor(bus, 0x13, a.data(), b.data());
  assert(bus.writes.size() == 1 && bus.writes[0].transactions == 1);
  assert(bus.writes[0].bytes.size() == 60000);
  for (unsigned y = 0; y < 600; ++y)
    for (unsigned x = 0; x < 100; ++x) {
      uint8_t expected = 0xff;
      if (y >= gateOffset && y < gateOffset + 480) {
        unsigned row = y - gateOffset;
        if (reverse) row = 479 - row;
        expected = a[row * 100 + x] ^ b[row * 100 + x];
      }
      assert(bus.writes[0].bytes[y * 100 + x] == expected);
    }
  d._grayRefreshedOnce = true;
  d._oldPlaneValid = true;
  d._needFullClear = false;
  bus.clear();
  d.displayGrayscaleBase(bus, a.data(), RefreshMode::Full, false);
  assert(lastRegister(bus, 0xe5) == 0x1e);  // honor Full even after an AA page
  for (const auto& w : bus.writes)
    if (w.command == 0x10 || w.command == 0x13) assert(w.transactions == 1);
}

static void testSsd() {
  const auto b = frame(33);
  for (auto mode : {RefreshMode::Full, RefreshMode::Half, RefreshMode::Fast}) {
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    bus.clear();
    d.display(bus, b.data(), nullptr, mode, false);
    assert(lastRegister(bus, 0x22) == (mode == RefreshMode::Full ? 0xf7 : 0xd7));
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(lastRegister(bus, 0x22) == 0xfc);
  }
  // The first-paint-after-boot/wake promotion must survive turnOff. A caller that powers
  // the panel down on every refresh (CrossPoint's sunlight fading fix) otherwise never
  // consumes the one-shot, and its differential FAST cannot clear the sleep screen.
  {
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    // The activation value is not the LAST 0x22 write here: 0xfc does not self-power-off,
    // so the driver follows it with the separate 0x22=0x03 power-down sequence.
    const auto activated = [&bus](uint8_t seq) {
      for (const auto& w : bus.writes)
        if (w.command == 0x22 && !w.bytes.empty() && w.bytes[0] == seq) return true;
      return false;
    };
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(activated(0xd7) && !activated(0xfc));
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(activated(0xfc) && !activated(0xd7));
  }
  EpdBus bus;
  Ssd1677Driver d;
  d.begin(bus);
  bus.clear();
  d.displayGray(bus, b.data(), false, nullptr, false);
  assert(lastRegister(bus, 0x22) == 0xcc && d._isScreenOn);
  d.deepSleep(bus);
  assert(lastRegister(bus, 0x22) == 3 && !d._isScreenOn);
  bus.clear();
  d.displayGray(bus, b.data(), true, nullptr, false);
  assert(lastRegister(bus, 0x22) == 0xcf && !d._isScreenOn);
}

static unsigned countWrites(const EpdBus& bus, uint8_t command, int value = -1) {
  unsigned n = 0;
  for (const auto& w : bus.writes)
    if (w.command == command && (value < 0 || (!w.bytes.empty() && w.bytes[0] == value))) ++n;
  return n;
}

// The page turn's early power-on (beginPowerOn) under the sunlight fading fix, and the power-off after each
// refresh, left running (cmdNoWait). The refresh after an early power-on sends no power-on of its own; on the
// SSD1677 the X4's vendor sequence runs without its CLOCK_ON|ANALOG_ON, as the Picco's stock sequences do on
// powered rails.
static void testEarlyPowerOn() {
  const auto b = frame(5);
  {
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);  // the first paint's clean refresh
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(countWrites(bus, 0x22, 0xfc) == 1 && countWrites(bus, 0x22, 0x03) == 1 && bus.noWaits == 1);
    assert(!d._isScreenOn);
    bus.clear();
    d.beginPowerOn(bus);
    assert(countWrites(bus, 0x22, 0xc0) == 1 && bus.noWaits == 1 && d._isScreenOn && d._earlyPowerOn);
    const size_t started = bus.writes.size();
    d.beginPowerOn(bus);  // already up: nothing
    assert(bus.writes.size() == started);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(countWrites(bus, 0x22, 0x3c) == 1 && countWrites(bus, 0x22, 0xfc) == 0);
    assert(countWrites(bus, 0x22, 0x03) == 1 && !d._isScreenOn && !d._earlyPowerOn);
    // Without the fading fix the rails stay up: nothing to start, and the sequence keeps its enable bits.
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    bus.clear();
    d.beginPowerOn(bus);
    assert(bus.writes.empty());
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(countWrites(bus, 0x22, 0xfc) == 1 && countWrites(bus, 0x22, 0x3c) == 0);
  }
  {
    EpdBus bus;
    Uc8279X4Driver d;
    d.begin(bus);
    d.display(bus, b.data(), nullptr, RefreshMode::Full, true);
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(countWrites(bus, 0x04) == 1 && countWrites(bus, 0x02) == 1 && bus.noWaits == 1);
    bus.clear();
    d.beginPowerOn(bus);
    assert(countWrites(bus, 0x04) == 1 && bus.noWaits == 1);
    d.beginPowerOn(bus);  // already up: nothing
    assert(countWrites(bus, 0x04) == 1);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(countWrites(bus, 0x04) == 1 && countWrites(bus, 0x02) == 1 && bus.noWaits == 2);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    bus.clear();
    d.beginPowerOn(bus);
    assert(bus.writes.empty());
  }
}

// The idle power-off between frames (the host's powersPanelOffWhenIdle): the rails go down once, the page turn's
// early power-on raises them without waiting, and the page after it is still a FAST: the 90 C range and the
// whole-panel partial, not the clean refresh.
static void testUc8179IdlePowerOff() {
  const auto b = frame(6);
  EpdBus bus;
  Uc8179Driver d;
  d.begin(bus);
  d.display(bus, b.data(), nullptr, RefreshMode::Full, false);
  d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
  assert(d._isScreenOn);
  bus.clear();
  d.powerOffBetweenFrames(bus);
  assert(countWrites(bus, 0x02) == 1 && bus.waits == 1 && !d._isScreenOn);
  bus.clear();
  d.powerOffBetweenFrames(bus);  // already down: nothing
  assert(bus.writes.empty());
  d.beginPowerOn(bus);
  assert(countWrites(bus, 0x04) == 1 && bus.noWaits == 1 && d._isScreenOn);
  d.beginPowerOn(bus);  // already up: nothing
  assert(countWrites(bus, 0x04) == 1);
  bus.clear();
  d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
  assert(countWrites(bus, 0x04) == 0 && lastRegister(bus, 0xE5) == 0x5A && countWrites(bus, 0x91) == 1);
  // Without the early power-on the page raises the rails itself, and is still a FAST.
  d.powerOffBetweenFrames(bus);
  bus.clear();
  d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
  assert(countWrites(bus, 0x04) == 1 && lastRegister(bus, 0xE5) == 0x5A && countWrites(bus, 0x91) == 1);
  // A refresh in flight keeps its rails, and needs no power-on.
  assert(d.displayStart(bus, b.data(), nullptr, RefreshMode::Fast, false));
  bus.clear();
  d.powerOffBetweenFrames(bus);
  d.beginPowerOn(bus);
  assert(bus.writes.empty());
  d.displayFinish(bus, b.data());
}

// VCOM_DC goes out before every refresh, after the power-on, on the X4 Pro and the X4 Classic: stock's 0x14, and 0x04
// for a one-pass text page. Another board with this controller keeps its panel's own value.
static void testUc8179VcomDc() {
  const auto board = BoardConfig::ACTIVE.board;
  const auto b = frame(8);
  const Bytes none(48000, 0);
  for (auto it : {BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic, BoardConfig::Board::XteinkX4}) {
    BoardConfig::ACTIVE.board = it;
    const bool written = it != BoardConfig::Board::XteinkX4;
    EpdBus bus;
    Uc8179Driver d;
    d.begin(bus);
    bus.clear();
    // The value each refresh since the last look ran with, 0x100 for one that was sent none since the one before it.
    const auto values = [&] {
      std::vector<unsigned> seen;
      unsigned value = 0x100;
      for (const auto& w : bus.writes) {
        if (w.command == 0x82) value = w.bytes.at(0);
        if (w.command == 0x04) value = 0x100;  // a power-on may reload the controller's default
        if (w.command == 0x12) seen.push_back(value), value = 0x100;
      }
      bus.clear();
      return seen;
    };
    const unsigned page = written ? 0x14 : 0x100;
    for (auto mode : {RefreshMode::Full, RefreshMode::Half, RefreshMode::Fast}) {
      d.display(bus, b.data(), nullptr, mode, false);
      assert(values() == std::vector<unsigned>{page});
    }
    d.powerOffBetweenFrames(bus);
    d.beginPowerOn(bus);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(values() == std::vector<unsigned>{page});
    // Two-pass gray, then the fast page after it, which runs the vendor's transition table.
    d.copyGrayscaleLsb(bus, none.data());
    d.copyGrayscaleMsb(bus, none.data());
    d.displayGray(bus, b.data(), false, nullptr, false);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    const auto gray = values();
    assert(gray.size() == 2 && gray[0] == page && gray[1] == page);
    if (!written) continue;
    d.setOnePassText(true);
    const auto text = [&](RefreshMode mode) {
      d.copyGrayscaleLsb(bus, none.data());
      d.copyGrayscaleMsb(bus, none.data());
      d.displayGrayFrame(bus, b.data(), mode, false);
      return values();
    };
    assert(text(RefreshMode::Fast) == std::vector<unsigned>{0x04});
    assert((text(RefreshMode::Half) == std::vector<unsigned>{0x14, 0x04}));  // the clean page, then its gray
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(values() == std::vector<unsigned>{0x14});
  }
  BoardConfig::ACTIVE.board = board;
}

// The SSD1677's power-off between frames on the C3 X4 and the X4 Pro: 0x22 = 0x03, and the next FAST's own sequence
// (0xFC) brings clock and analog back up. It stays a FAST, not the HALF (0xD7).
static void testSsd1677IdlePowerOff() {
  const auto board = BoardConfig::ACTIVE.board;
  const auto b = frame(7);
  for (auto x4 : {BoardConfig::Board::XteinkX4, BoardConfig::Board::XteinkX4Pro}) {
    BoardConfig::ACTIVE.board = x4;
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);  // the first paint's clean refresh
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    bus.clear();
    d.powerOffBetweenFrames(bus);
    assert(countWrites(bus, 0x22, 0x03) == 1 && !d._isScreenOn);
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(countWrites(bus, 0x22, 0xfc) == 1 && countWrites(bus, 0x22, 0xd7) == 0);
  }
  BoardConfig::ACTIVE.board = board;
}

template <class Driver>
static void testAsyncFrame() {
  Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  const auto submitted = frame(27), redrawn = frame(94);
  std::memcpy(display.getFrameBuffer(), submitted.data(), submitted.size());
  display.displayBufferAsync(FreeInkDisplay::FAST_REFRESH);
  assert(display.isRefreshPending());
  std::memcpy(display.getFrameBuffer(), redrawn.data(), redrawn.size());
  display.completeDisplay();
  // Finish must sync the frame actually submitted, even after the caller draws.
  const auto& old = display._bus.writes.back();
  assert(old.command == 0x10 && old.bytes.size() == 60000);
  for (unsigned y = 0; y < 480; ++y) {
    unsigned dst;
    if constexpr (std::is_same<Driver, Uc8179Driver>::value)
      dst = 479 - y;
    else
      dst = 120 + y;
    assert(std::equal(submitted.begin() + y * 100, submitted.begin() + (y + 1) * 100, old.bytes.begin() + dst * 100));
  }
  assert(!display.isRefreshPending());
  // Shadow-free entry points require the live frame to survive until finish.
  std::memcpy(display.getFrameBuffer(), redrawn.data(), redrawn.size());
  display.triggerDisplay(FreeInkDisplay::FAST_REFRESH, false);
  display.completeDisplay();
  const auto& next = display._bus.writes.back();
  unsigned firstRow = std::is_same<Driver, Uc8179Driver>::value ? 479 : 0;
  unsigned offset = std::is_same<Driver, Uc8179Driver>::value ? 0 : 12000;
  assert(std::equal(redrawn.begin() + firstRow * 100, redrawn.begin() + (firstRow + 1) * 100,
                    next.bytes.begin() + offset));
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  std::memcpy(display.getFrameBuffer(), submitted.data(), submitted.size());
  display.displayAsyncImpl(FreeInkDisplay::FAST_REFRESH, false, true);
  display.completeDisplay();
  const auto& noShadow = display._bus.writes.back();
  assert(std::equal(submitted.begin() + firstRow * 100, submitted.begin() + (firstRow + 1) * 100,
                    noShadow.bytes.begin() + offset));
#endif
  display.releaseBuffers();
  free(driver._grayBase);
}

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// cleanupGrayscaleWithPreviousBuffer() only ever runs at the tail (or abort point) of a
// grayscale plane pass, and those passes use the write framebuffer as plane scratch. So
// frameBufferActive is the only thing that can be the displayed B/W frame: with the secondary
// away the driver must be told there is no baseline, never handed the plane. Handing it over
// rebases the controller's previous-frame RAM from the page's own glyph plane.
static void testGrayCleanupBaseline() {
  const auto page = frame(51), planeScratch = frame(77);

  // Secondary resident: the displayed frame is the baseline, and the write buffer is restored
  // from it so the next B/W draw starts from a real frame rather than plane bytes.
  {
    Uc8279X4Driver driver;
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);  // swaps: frameBufferActive == page
    std::memcpy(display.getFrameBuffer(), planeScratch.data(), planeScratch.size());
    display._bus.clear();
    display.cleanupGrayscaleWithPreviousBuffer();
    assert(std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x10; }) == 1);
    assert(driver._oldPlaneValid);
    assert(std::equal(page.begin(), page.end(), display.getFrameBuffer()));
    display.releaseBuffers();
    free(driver._grayBase);
  }

  // Secondary released, then lent: in both cases no copy of the displayed frame exists, so
  // nothing may be streamed into controller RAM and the driver must fall back to a clean sync.
  for (bool lend : {false, true}) {
    Uc8279X4Driver driver;
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    assert(driver._oldPlaneValid);
    if (lend)
      assert(display.borrowSecondaryBuffer(nullptr) != nullptr);
    else
      assert(display.releaseSecondaryBuffer());
    std::memcpy(display.getFrameBuffer(), planeScratch.data(), planeScratch.size());
    display._bus.clear();
    display.cleanupGrayscaleWithPreviousBuffer();
    for (const auto& w : display._bus.writes) assert(w.command != 0x10 && w.command != 0x13);
    assert(driver._needFullClear && !driver._oldPlaneValid);
    if (lend) assert(display.returnSecondaryBuffer());
    display.releaseBuffers();
    free(driver._grayBase);
  }
}
#endif

// The frame on the panel as the host drew it, which a host weighs its next FAST against. Unlike
// secondaryHoldsFrameOnScreen() it holds while the output is inverted: the host buffers keep the logical
// frame, and only the bytes sent to the controller are inverted.
static void testDisplayedFrame() {
  Uc8279X4Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  assert(display.displayedFrame() == nullptr);  // nothing of ours on the glass yet
  Bytes shown(48000, 0xFF);
  shown[0] = 0x0F;
  std::memcpy(display.getFrameBuffer(), shown.data(), shown.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(display.displayedFrame() == nullptr);  // no second buffer to keep it in
#else
  assert(display.displayedFrame() == display.frameBufferActive);
  assert(std::equal(shown.begin(), shown.end(), display.displayedFrame()));
  display.setInverted(true);
  assert(display.displayedFrame() == nullptr);  // the glass still shows the old polarity
  std::memcpy(display.getFrameBuffer(), shown.data(), shown.size());
  display.displayBuffer(FreeInkDisplay::HALF_REFRESH);
  assert(!display.secondaryHoldsFrameOnScreen());  // the glass shows the inverse
  assert(display.displayedFrame() == display.frameBufferActive);
  assert(std::equal(shown.begin(), shown.end(), display.displayedFrame()));  // as drawn, not inverted
  assert(display.borrowSecondaryBuffer(nullptr) != nullptr);
  assert(display.displayedFrame() == nullptr);
  assert(display.returnSecondaryBuffer());
  assert(display.displayedFrame() == nullptr);  // seeded from the write buffer, not the glass
#endif
  display.releaseBuffers();
}

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// The composed one-pass (the X3): the frame on screen becomes the old plane, white before and after,
// the host draws the page's gray into it, and the page becomes the frame on screen. Only a frame a
// display just put there may be used: after a lend nothing is known until the next display.
class ComposingDriver : public Uc8279X4Driver {
 public:
  bool composesOnePassText() const override { return true; }
  bool displayOnePassStart(EpdBus&, const uint8_t* oldPlane, const uint8_t* page, RefreshMode, bool) override {
    old.assign(oldPlane, oldPlane + 48000);
    shown.assign(page, page + 48000);
    ++frames;
    return false;
  }
  Bytes old, shown;
  unsigned frames = 0;
};

// The X4 family's composed one-pass: page in BW, the old plane in RED, the exchanged X4 Pro table, one 0xCC
// activation, then both planes become the page. A HALF keeps the B/W path.
// A lab's frame (development builds): both planes and the LUT exactly as given, one 0xCC activation, and the
// next display starts clean.
static void testSsdLabFrame() {
  Ssd1677Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes page(48000, 0xF0), red(48000, 0x3C), lut(110, 0x00);
  lut[0] = 0x15;
  lut[1] = 0x54;
  d.display(bus, page.data(), nullptr, RefreshMode::Full, false);
  bus.clear();
  assert(d.displayLabFrame(bus, page.data(), red.data(), lut.data()));
  assert(lastPlane(bus, 0x24) == page && lastPlane(bus, 0x26) == red);
  const Bytes& sent = lastPlane(bus, 0x32);
  assert(sent.size() == 105 && sent[0] == 0x15 && sent[1] == 0x54);
  assert(lastRegister(bus, 0x3C) == 0xC0);  // border parked for the external LUT
  assert(lastRegister(bus, 0x22) == 0xCC);
}

// Witch Reader: the X4's AA gray pass keeps the VCOM the panel's OTP waveform loaded; the X4 Pro, on the same
// default config and table, still writes the table's.
static void testX4GrayKeepsPanelVcom() {
  const auto board = BoardConfig::ACTIVE.board;
  assert(ssd1677DefaultConfig().grayLut == lut_grayscale);
  const auto page = frame(61);
  for (const bool x4 : {true, false}) {
    BoardConfig::ACTIVE.board = x4 ? BoardConfig::Board::XteinkX4 : BoardConfig::Board::XteinkX4Pro;
    Ssd1677Driver d;
    EpdBus bus;
    d.begin(bus);
    d.display(bus, page.data(), nullptr, RefreshMode::Full, false);
    bus.clear();
    d.displayGray(bus, page.data(), false, nullptr, false);
    assert(lastPlane(bus, 0x32) == Bytes(lut_grayscale, lut_grayscale + 105));
    assert(lastRegister(bus, 0x04) == lut_grayscale[106]);  // the voltage tail is still written
    assert(lastRegister(bus, 0x22) == 0xCC);
    const bool vcomWritten =
        std::any_of(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x2C; });
    assert(vcomWritten == !x4);
    if (!x4) assert(lastRegister(bus, 0x2C) == lut_grayscale[109]);
    // The absolute four-tone path keeps writing its table's VCOM on the X4 too.
    bus.clear();
    d.displayGray(bus, page.data(), false, nullptr, true);
    assert(lastRegister(bus, 0x2C) == lut_factory_quality[109]);
  }
  BoardConfig::ACTIVE.board = board;
}

static void testSsdComposedOnePass() {
  const auto board = BoardConfig::ACTIVE.board;
  // The X4 Pro and the X4 Classic carry the same controller, config and panel class as the X4: the same frame.
  for (const auto xteink :
       {BoardConfig::Board::XteinkX4, BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = xteink;
    Ssd1677Driver d;
    EpdBus bus;
    d.begin(bus);
    Bytes page(48000, 0xF0), mask(48000, 0x3C);
    d.display(bus, page.data(), nullptr, RefreshMode::Full, false);
    assert(d.supportsOnePassText() && d.composesOnePassText());
    assert(!d.supportsGrayFrame());  // composed by the host, not a single push
    // The reader's hint is on around every book page; it must not send the frame to upstream's combined base.
    d.setReaderRefresh(true);
    bus.clear();
    assert(d.displayOnePassStart(bus, mask.data(), page.data(), RefreshMode::Fast, false));
    assert(lastPlane(bus, 0x24) == page && lastPlane(bus, 0x26) == mask);
    const Bytes& lut = lastPlane(bus, 0x32);
    assert(lut.size() == 105 && lut[0] == 0x15 && lut[10] == 0x0A && lut[11] == 0xAA && lut[30] == 0x00 &&
           lut[31] == 0x80);
    assert(lastRegister(bus, 0x3C) == 0xC0);  // border parked for the external LUT
    assert(lastRegister(bus, 0x22) == 0xCC);
    d.displayFinish(bus, page.data());
    assert(lastPlane(bus, 0x24) == page && lastPlane(bus, 0x26) == page);
    // Leaving the reader: the next B/W frame is the FAST the host asked for, against that page. Only upstream's
    // combined frame, which leaves its selectors in RED, turns it into a clean one.
    d.setReaderRefresh(false);
    const Bytes home(48000, 0x0F);
    bus.clear();
    d.display(bus, home.data(), page.data(), RefreshMode::Fast, false);
    assert(lastRegister(bus, 0x21) == 0x00);  // RED compared, not bypassed
    bus.clear();
    d.displayOnePassStart(bus, mask.data(), page.data(), RefreshMode::Half, false);
    d.displayFinish(bus, page.data());
    for (const auto& w : bus.writes) assert(w.command != 0x32);  // no one-pass table on a clean refresh
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::Sticky;  // the controller alone does not offer it
  Ssd1677Driver sticky;
  assert(!sticky.supportsOnePassText() && !sticky.composesOnePassText());
  BoardConfig::ACTIVE.board = board;
}

static void testComposedOnePass() {
  ComposingDriver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  assert(display.composesOnePassText());
  assert(display.beginOnePassMask() == nullptr);  // nothing of ours on the glass yet
  assert(!display.secondaryHoldsFrameOnScreen());
  Bytes before(48000, 0xFF), page(48000, 0xFF);
  before[0] = 0x0F;  // left half black on screen
  page[0] = 0xF0;    // right half black on the new page
  page[1] = 0x00;
  std::memcpy(display.getFrameBuffer(), before.data(), before.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  assert(display.secondaryHoldsFrameOnScreen());  // the swap left the frame shown there
  std::memcpy(display.getFrameBuffer(), page.data(), page.size());
  uint8_t* mask = display.beginOnePassMask();
  assert(mask && mask == display.getFrameBuffer());
  assert(!display.secondaryHoldsFrameOnScreen());  // the mask is beside the page now
  assert(mask[0] == 0x00 && mask[1] == 0x00 && mask[2] == 0xFF);  // only white before and after rests
  mask[1] = 0x01;                                                  // the host's gray
  display.displayOnePassFrame(FreeInkDisplay::FAST_REFRESH);
  assert(driver.frames == 1 && driver.shown == page);
  assert(driver.old[0] == 0x00 && driver.old[1] == 0x01 && driver.old[2] == 0xFF);
  assert(std::equal(page.begin(), page.end(), display.getFrameBuffer()));     // the write buffer keeps the page
  assert(std::equal(page.begin(), page.end(), display.frameBufferActive));    // and it is the frame on screen
  assert(display.secondaryHoldsFrameOnScreen());
  assert(display.beginOnePassMask() != nullptr);                              // so the next page may use it
  display.displayOnePassFrame(FreeInkDisplay::FAST_REFRESH);
  assert(driver.frames == 2);

  assert(display.borrowSecondaryBuffer(nullptr) != nullptr);
  assert(!display.secondaryHoldsFrameOnScreen());
  assert(display.beginOnePassMask() == nullptr);
  assert(display.returnSecondaryBuffer());
  assert(!display.secondaryHoldsFrameOnScreen());  // seeded from the write buffer, not the glass
  assert(display.beginOnePassMask() == nullptr);  // the borrower wrote over it
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  assert(display.secondaryHoldsFrameOnScreen());
  assert(display.beginOnePassMask() != nullptr);
  display.displayOnePassFrame(FreeInkDisplay::FAST_REFRESH);
  assert(driver.frames == 3);
  display.releaseBuffers();
  free(driver._grayBase);
}

// A mask the host does not see through to displayOnePassFrame(): whatever it does instead, the panel gets a frame the
// host drew, the two buffers stay in place, and the next page may be composed again.
static void testAbandonedOnePassMask() {
  ComposingDriver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  constexpr auto fast = FreeInkDisplay::FAST_REFRESH;
  const Bytes before(48000, 0x0F), page(48000, 0x3C), other(48000, 0x5A);
  const auto draw = [&](const Bytes& frame) { std::memcpy(display.getFrameBuffer(), frame.data(), frame.size()); };
  const auto writeBufferIs = [&](const Bytes& f) { return std::equal(f.begin(), f.end(), display.getFrameBuffer()); };
  const auto shown = [&](const Bytes& f) {
    return display.displayedFrame() && std::equal(f.begin(), f.end(), display.displayedFrame());
  };
  // `before` on the glass, `page` drawn and set aside, its mask out.
  const auto maskOut = [&] {
    draw(before);
    display.displayBuffer(fast);
    draw(page);
    uint8_t* const mask = display.beginOnePassMask();
    assert(mask);
    return mask;
  };
  const auto composesAgain = [&](const Bytes& onGlass) {
    assert(shown(onGlass));
    draw(page);
    const auto frames = driver.frames;
    uint8_t* const mask = display.beginOnePassMask();
    assert(mask && mask[0] == uint8_t(onGlass[0] & page[0]));
    display.displayOnePassFrame(fast);
    assert(driver.frames == frames + 1 && driver.shown == page && shown(page));
  };

  // Another frame goes up instead, by any way there is to push one.
  const std::function<void()> pushes[] = {
      [&] { display.displayBuffer(fast); },
      [&] { display.displayBufferAsync(fast); },
      [&] { display.triggerDisplay(fast); },
      [&] { display.displayGrayscaleFrame(fast); },
  };
  for (const auto& push : pushes) {
    maskOut();
    draw(other);
    const auto frames = driver.frames;
    push();
    display.waitRefreshComplete();
    assert(driver.frames == frames);
    composesAgain(other);
  }
  // A two-pass page instead: its base ends the mask, and its cleanup finds no frame to restore from.
  maskOut();
  draw(other);
  display.displayGrayscaleBase(fast);
  assert(display.displayedFrame() == nullptr && display.beginOnePassMask() == nullptr);
  display.displayBuffer(FreeInkDisplay::HALF_REFRESH);
  composesAgain(other);

  // Neither buffer is free while the mask is out, and the pass goes on where a lend was refused.
  {
    uint8_t* const mask = maskOut();
    uint8_t* const pageBuffer = display.frameBufferActive;
    size_t size = 1;
    assert(!display.borrowSecondaryBuffer(&size) && !display.borrowSecondaryBufferDuringRefresh(&size));
    assert(!display.lendScratch(FreeInkDisplay::LendKeeps::DisplayedFrame, &size));
    assert(!display.lendScratch(FreeInkDisplay::LendKeeps::WriteBuffer, &size));
    assert(!display.releaseSecondaryBuffer() && display.hasSecondaryBuffer());
    assert(display.getFrameBuffer() == mask && display.frameBufferActive == pageBuffer);
    const auto frames = driver.frames;
    display.displayOnePassFrame(fast);
    assert(driver.frames == frames + 1 && driver.shown == page && shown(page));
    assert(display.borrowSecondaryBuffer(nullptr) != nullptr && display.returnSecondaryBuffer());
  }

  // What brings the page back, and what forbids a gray: the page then goes up as a plain one.
  const auto plainPage = [&](const std::function<void()>& giveUp) {
    uint8_t* const mask = maskOut();
    giveUp();
    assert(display.getFrameBuffer() == mask && writeBufferIs(page));  // no pointer of the host's moved
    const auto frames = driver.frames;
    display.displayOnePassFrame(fast);
    display.waitRefreshComplete();
    assert(driver.frames == frames && display.hasSecondaryBuffer() && shown(page));
  };
  plainPage([&] { display.syncWriteBufferFromActive(); });
  composesAgain(page);
  plainPage([&] { display.cleanupGrayscaleWithPreviousBuffer(); });
  composesAgain(page);
  plainPage([&] { display.setInverted(true); });
  display.setInverted(false);
  // Our firmware's release: the page back first, then the block to the heap.
  maskOut();
  display.syncWriteBufferFromActive();
  assert(display.releaseSecondaryBuffer() && writeBufferIs(page));
  display.displayOnePassFrame(fast);
  assert(writeBufferIs(page) && display.reallocSecondaryBuffer());

  // A swap of the host's own makes no frame of the mask.
  display.displayBuffer(FreeInkDisplay::HALF_REFRESH);
  maskOut();
  display.swapBuffers();
  assert(display.displayedFrame() == nullptr && writeBufferIs(page) && display.beginOnePassMask() == nullptr);

  // All the storage gone with a mask out.
  maskOut();
  display.releaseBuffers();
  assert(display.reallocBuffers() && display.beginOnePassMask() == nullptr);
  assert(display.getFrameBuffer() == display.frameBuffer0 && display.frameBufferActive == display.frameBuffer1);
  maskOut();
  display.displayOnePassFrame(fast);
  composesAgain(page);
  display.releaseBuffers();
  free(driver._grayBase);
}
#endif

// A driver with no grayscale implementation must never advertise support.
class BwOnlyDriver : public PanelDriver {
 public:
  uint32_t spiHz() const override { return 10000000; }
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveHigh; }
  PanelGeometry geometry() const override { return {800, 480, 100, 48000}; }
  void begin(EpdBus&) override {}
  void deepSleep(EpdBus&) override {}
  void display(EpdBus&, const uint8_t*, const uint8_t*, RefreshMode, bool) override {}
};

class CombinedGrayDriver : public BwOnlyDriver {
 public:
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined, true, false, true};
  }
};

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// Accepts every gray window, overlay and 16-level image, so the facade's state after one can be checked.
class GrayEntriesDriver : public BwOnlyDriver {
 public:
  bool canUpdateGrayscaleWindow() const override { return true; }
  bool displayGrayscaleWindow(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) override {
    return true;
  }
  bool displayRetainedGrayscaleOverlay(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) override {
    return true;
  }
  bool supportsGray16Image() const override { return true; }
  bool displayGray16Image(EpdBus&, const uint8_t*, RefreshMode, bool) override { return true; }
};

// After a gray base, window, overlay, calibration, revert or 16-level picture the glass shows what came from the
// write buffer, the planes or the picture, not the secondary's frame: displayedFrame() must not name it, or a host
// seeds RED from (and weighs its next FAST against) a frame the panel no longer shows. A gray pass that shades the
// frame a display put there keeps it.
static void testGrayEntriesReplaceDisplayedFrame() {
  const auto page = frame(71), next = frame(72), lsb = frame(73), msb = frame(74);
  Ssd1677Driver ssd;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &ssd;
  display.begin();
  const auto show = [&display](const Bytes& f) {
    std::memcpy(display.getFrameBuffer(), f.data(), f.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    assert(display.displayedFrame() && std::equal(f.begin(), f.end(), display.displayedFrame()));
  };
  show(page);
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer();
  display.cleanupGrayscaleWithPreviousBuffer();
  assert(display.displayedFrame() && display.secondaryHoldsFrameOnScreen());
  for (const GrayscaleMode mode : {GrayscaleMode::Overlay, GrayscaleMode::Absolute}) {
    show(page);
    std::memcpy(display.getFrameBuffer(), next.data(), next.size());
    assert(display.displayGrayscaleBase(mode, FreeInkDisplay::FAST_REFRESH));
    assert(!display.displayedFrame() && !display.secondaryHoldsFrameOnScreen());
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    display.displayGrayBuffer();
    display.cleanupGrayscaleBuffers(next.data());
    assert(!display.displayedFrame());
  }
  show(page);
  display.displayGrayscaleBase(FreeInkDisplay::FAST_REFRESH);
  assert(!display.displayedFrame());
  display.releaseBuffers();

  GrayEntriesDriver entries;
  FreeInkDisplay other(12, 11, 13, 18, 14, 6);
  other._driver = &entries;
  other.begin();
  const Bytes levels(800 * 480, 0x80);
  for (int step = 0; step < 5; ++step) {
    std::memcpy(other.getFrameBuffer(), page.data(), page.size());
    other.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    assert(other.displayedFrame());
    if (step == 0) assert(other.displayGrayscaleWindow(0, 0, 8, 8));
    if (step == 1) assert(other.displayRetainedGrayscaleOverlay(0, 0, 8, 8));
    if (step == 2) other.displayGrayCalibration(0, 0, 8, 8);
    if (step == 3) other.grayscaleRevert();
    if (step == 4) assert(other.displayGray16Image(levels.data()));
    assert(!other.displayedFrame());
  }
  other.releaseBuffers();
}
#endif

static void testCapabilities() {
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  assert(!display.grayscaleCapabilities().supported());
  BwOnlyDriver bw;
  display._driver = &bw;
  assert(!display.grayscaleCapabilities().supported());
  assert(!display.supportsStripGrayscale());

  Ssd1677Driver ssd;
  display._driver = &ssd;
  auto caps = display.grayscaleCapabilities();
  assert(caps.supported() && caps.encoding == GrayscaleEncoding::OverlayMasks);
  assert(caps.stripUploads && caps.asyncBase && !caps.stagingWhileBusy);
  assert(caps.base == GrayscaleBase::Separate);
  assert(display.supportsStripGrayscale() == caps.stripUploads);
  assert(display.supportsAsyncGrayscaleBase() == caps.asyncBase);
  assert(display.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(!display.grayscaleCapabilities(static_cast<GrayscaleMode>(255)).supported());
  display._inversionDirty = true;
  assert(!display.grayscaleCapabilities().asyncBase);
  assert(display.grayscaleCapabilities().stripUploads);
  assert(!display.supportsAsyncGrayscaleBase());
  display._inversionDirty = false;

  CombinedGrayDriver combined;
  display._driver = &combined;
  assert(display.combinesGrayscaleBase());
  assert(display.supportsBusyGrayscaleStaging());
  assert(!display.supportsAsyncGrayscaleBase());
  display._inverted = true;
  caps = display.grayscaleCapabilities();
  assert(!caps.supported() && !caps.stripUploads && !caps.asyncBase && !caps.stagingWhileBusy);
  assert(!display.combinesGrayscaleBase() && !display.supportsBusyGrayscaleStaging());
  assert(!display.supportsStripGrayscale());
  display._inverted = false;

  Uc8179Driver uc8179;
  Uc8279X4Driver uc8279;
  for (PanelDriver* driver : {static_cast<PanelDriver*>(&uc8179), static_cast<PanelDriver*>(&uc8279)}) {
    display._driver = driver;
    caps = display.grayscaleCapabilities();
    assert(caps.supported() && !caps.stripUploads && !caps.asyncBase && !caps.stagingWhileBusy);
    assert(display.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
    assert(!display.grayscaleCapabilities(GrayscaleMode::Absolute).stripUploads);
  }
  // Queries must neither start a refresh nor write the panel bus.
  assert(display._bus.writes.empty() && !display.isRefreshPending());
}

// What a driver's FAST diffs against (PanelDriver::fastBaseline()), which decides the facade's baseline for it.
static void testFastBaselineModel() {
  using Model = PanelDriver::FastBaseline;
  Ssd1677Driver plain;
  assert(plain.fastBaseline() == Model::OldPlane);
  // Picco's waveforms keep their own copy of the old frame and leave RED unsynced after a FAST without one.
  Ssd1677Config piccoConfig = ssd1677DefaultConfig();
  piccoConfig.piccoWaveforms = true;
  Ssd1677Driver picco(piccoConfig);
  assert(picco.fastBaseline() == Model::Unstated);
  // Ping-pong read back on: the controller keeps RED, and the driver says so unless a host turns the trust off.
  plain._ramPingPong = true;
  assert(plain.fastBaseline() == Model::OldPlaneKept);
  plain.setTrustRamPingPong(false);
  assert(plain.fastBaseline() == Model::OldPlane);
  plain.setTrustRamPingPong(true);
  assert(plain.fastBaseline() == Model::OldPlaneKept);
  picco._ramPingPong = true;  // never set on the Picco; its waveforms would not read RED as the old frame anyway
  assert(picco.fastBaseline() == Model::Unstated);
  Uc8179Driver uc8179;
  Uc8279X4Driver uc8279;
  BwOnlyDriver bw;
  assert(uc8179.fastBaseline() == Model::Unstated && uc8279.fastBaseline() == Model::Unstated);
  assert(bw.fastBaseline() == Model::Unstated);
  for (PanelDriver* other : {static_cast<PanelDriver*>(&uc8179), static_cast<PanelDriver*>(&uc8279),
                             static_cast<PanelDriver*>(&bw)}) {
    other->setTrustRamPingPong(true);  // nothing to trust there
    assert(other->fastBaseline() == Model::Unstated);
  }
}

static void testAbsolutePipeline() {
  Ssd1677Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(33), lsb = frame(14), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  const auto absolute = GrayscaleMode::Absolute;
  assert(display.grayscaleCapabilities(absolute).base == GrayscaleBase::Combined);
  for (bool strips : {false, true}) {
    display._bus.clear();
    assert(display.displayGrayscaleBase(absolute));
    assert(display._bus.writes.empty());
    if (strips) {
      for (unsigned y = 0; y < 480; y += 80) {
        display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data() + y * 100, y, 80);
        display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_MSB, msb.data() + y * 100, y, 80);
      }
    } else
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
    Bytes plane0, plane1;
    for (const auto& w : display._bus.writes) {
      if (w.command == 0x24) plane0.insert(plane0.end(), w.bytes.begin(), w.bytes.end());
      if (w.command == 0x26) plane1.insert(plane1.end(), w.bytes.begin(), w.bytes.end());
    }
    assert(plane0.size() == lsb.size() && plane1.size() == msb.size());
    for (size_t i = 0; i < lsb.size(); ++i) {
      assert(plane0[i] == uint8_t(~lsb[i]) && plane1[i] == uint8_t(~msb[i]));
    }
    for (const auto& w : display._bus.writes) assert(w.command != 0x20);
    display.displayGrayBuffer(false);
    assert(std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x20; }) == 1);
    assert(lastRegister(display._bus, 0x22) == 0xCC);
    assert(driver._isScreenOn && driver._needsGrayClear);
    display.cleanupGrayscaleBuffers(bw.data());
    assert(driver._needsGrayClear);
    display._bus.clear();
    display.displayBufferAsync(FreeInkDisplay::FAST_REFRESH);
    assert(lastRegister(display._bus, 0x22) == 0xD7);
    display.waitRefreshComplete();
    assert(!driver._needsGrayClear);
  }
  // Explicit shutdown must use its own activation after the gray refresh wait.
  assert(display.displayGrayscaleBase(absolute));
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display._bus.clear();
  display.displayGrayBuffer(true);
  std::vector<uint8_t> activations;
  for (const auto& w : display._bus.writes) {
    if (w.command == 0x22) activations.push_back(w.bytes.at(0));
  }
  assert((activations == std::vector<uint8_t>{0xCC, 0x03}));
  assert(!driver._isScreenOn && driver._needsGrayClear);
  for (unsigned failure = 0; failure < 6; ++failure) {
    assert(display.displayGrayscaleBase(absolute));
    display._bus.clear();
    if (failure == 0) display.copyGrayscaleLsbBuffers(lsb.data());  // missing MSB
    if (failure == 1) display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data(), 80, 80);
    if (failure == 2) display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data(), 0, 481);
    if (failure == 3) display.copyGrayscaleLsbBuffers(nullptr);
    if (failure == 4) {
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
      display.copyGrayscaleLsbBuffers(lsb.data());  // duplicate plane
    }
    if (failure == 5) {
      display.copyGrayscaleMsbBuffers(msb.data());
      display.copyGrayscaleLsbBuffers(lsb.data());
    }
    display.displayGrayBuffer();
    for (const auto& w : display._bus.writes) assert(w.command != 0x20);
    display.cleanupGrayscaleBuffers(nullptr);
    display._bus.clear();
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, true);
    assert(lastRegister(display._bus, 0x22) == 0xD7);
  }
  assert(display.displayGrayscaleBase(absolute));
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.setInverted(true);
  assert(display._grayscaleMode == GrayscaleMode::Overlay);
  assert(!display.displayGrayscaleBase(absolute));
  display.setInverted(false);
  display._bus.clear();
  assert(display.displayGrayscaleBase(absolute));
  assert(display._bus.writes.empty() && display._inversionDirty);
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer();
  assert(!display._inversionDirty);
  assert(display.displayGrayscaleBase(absolute));
  display.deepSleep();
  assert(display._grayscaleMode == GrayscaleMode::Overlay);
  display.releaseBuffers();

  Ssd1677Config unsupported = ssd1677DefaultConfig();
  unsupported.absoluteGrayscale = false;
  Ssd1677Driver other(unsupported);
  FreeInkDisplay noAbsolute(1, 2, 3, 4, 5, 6);
  noAbsolute._driver = &other;
  assert(!noAbsolute.displayGrayscaleBase(absolute));
  assert(noAbsolute._bus.writes.empty());
}

template <class Driver>
static void testUltraChipAbsolute(bool reverse, unsigned gateOffset, bool inverted) {
  for (bool snapshot : {false, true})
    for (bool turnOff : {false, true}) {
      Driver driver;
      FreeInkDisplay display(1, 2, 3, 4, 5, 6);
      display._driver = &driver;
      display.begin();
      if (!snapshot) {
        free(driver._grayBase);
        driver._grayBase = nullptr;
      }
      const auto bw = frame(91), lsb = frame(13), msb = frame(29);
      memcpy(display.getFrameBuffer(), bw.data(), bw.size());
      assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
      display._bus.clear();
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
      for (unsigned p = 0; p < 2; ++p) {
        const auto& input = p ? msb : lsb;
        const auto command = p ? 0x13 : 0x10;
        const auto it = std::find_if(display._bus.writes.begin(), display._bus.writes.end(),
                                     [command](const auto& w) { return w.command == command; });
        assert(it != display._bus.writes.end() && it->bytes.size() == 60000);
        for (unsigned y = 0; y < 600; ++y)
          for (unsigned x = 0; x < 100; ++x) {
            uint8_t expected = 0xff;
            if (y >= gateOffset && y < gateOffset + 480) {
              unsigned row = y - gateOffset;
              if (reverse) row = 479 - row;
              expected = input[row * 100 + x];
              if (inverted) expected = uint8_t(~expected);
            }
            assert(it->bytes[y * 100 + x] == expected);
          }
      }
      if (snapshot) assert(memcmp(driver._grayBase, bw.data(), bw.size()) == 0);
      display.displayGrayBuffer(turnOff);
      assert(driver._isScreenOn == !turnOff);
      assert(driver._needFullClear && !driver._absoluteInput);
      display.cleanupGrayscaleBuffers(bw.data());
      assert(driver._needFullClear);
      display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
      assert(!driver._needFullClear);
      // Incomplete uploads are canceled without a gray activation and still force a clean.
      assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
      display.copyGrayscaleLsbBuffers(lsb.data());
      display._bus.clear();
      display.displayGrayBuffer();
      for (const auto& w : display._bus.writes) assert(w.command != 0x12);
      display.cleanupGrayscaleBuffers(bw.data());
      assert(driver._needFullClear && !driver._absoluteInput);
      display.displayGrayscaleBase(FreeInkDisplay::HALF_REFRESH);
      assert(!driver._absoluteInput);
      display.releaseBuffers();
      free(driver._grayBase);
      driver._grayBase = nullptr;
    }
}

// Dark Mode, then a screen that keeps normal polarity (the sleep cover, the BMP viewer): the polarity switches back
// before that screen draws, and it asks for an absolute pass over the image it drew. On a panel that pushes its B/W
// base separately, the pending inversion change once went out through displayBuffer(): that showed the image, swapped
// the buffers, and beginGrayscale() then pushed the frame from two refreshes ago, the Dark Mode page, as the base the
// gray planes land on. The base must be the image, pushed once and never FAST (the polarity flips every pixel, as
// displayBuffer() knows), and the caller's write buffer must stay the one it drew into.
template <class Driver>
static void testSeparateBaseAfterInversion() {
  const auto darkPage = frame(51), image = frame(77);
  for (const auto fallback : {FreeInkDisplay::FAST_REFRESH, FreeInkDisplay::HALF_REFRESH}) {
    Driver driver;
    FreeInkDisplay display(1, 2, 3, 4, 5, 6);
    display._driver = &driver;
    display.begin();
    assert(display.grayscaleCapabilities(GrayscaleMode::Absolute).base == GrayscaleBase::Separate);
    display.setInverted(true);
    std::memcpy(display.getFrameBuffer(), darkPage.data(), darkPage.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    display.setInverted(false);
    uint8_t* const write = display.getFrameBuffer();
    std::memcpy(write, image.data(), image.size());
    EpdBus expected;
    driver.streamPlane(expected, 0x13, image.data());
    driver.streamPlane(expected, 0x10, image.data(), /*invert=*/true);
    display._bus.clear();
    assert(display.displayGrayscaleBase(GrayscaleMode::Absolute, fallback));
    const auto& writes = display._bus.writes;
    assert(std::count_if(writes.begin(), writes.end(), [](const auto& w) { return w.command == 0x12; }) == 1);
    for (const auto& w : writes)
      if (w.command == 0x13) assert(w.bytes == expected.writes[0].bytes);
    // The clearing scrub (OLD = the image's complement) shows the base went out HALF, not FAST.
    assert(std::any_of(writes.begin(), writes.end(),
                       [&](const auto& w) { return w.command == 0x10 && w.bytes == expected.writes[1].bytes; }));
    assert(!display._inversionDirty);
    assert(display.getFrameBuffer() == write && std::equal(image.begin(), image.end(), write));
    // The pass completes over the image as on any other screen.
    const auto lsb = frame(13), msb = frame(29);
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    display._bus.clear();
    display.displayGrayBuffer(false);
    assert(std::count_if(writes.begin(), writes.end(), [](const auto& w) { return w.command == 0x12; }) == 1);
    assert(driver._needFullClear && !driver._absoluteInput);
    display.releaseBuffers();
    free(driver._grayBase);
    driver._grayBase = nullptr;
  }
}

// The B/W page comes back out of the gray planes exactly where every gray lies on black, and unfold() says which it is.
static void testGrayBaseFold() {
  const auto page = frame(37), r1 = frame(61), r2 = frame(83);
  for (int kind = 0; kind < 4; ++kind) {  // 0 gray on ink alone; 1 one light, 2 one dark pixel on white; 3 a dither
    Bytes msb(page.size()), lsb(page.size());
    for (size_t i = 0; i < page.size(); ++i) {
      msb[i] = kind == 3 ? r1[i] : uint8_t(r1[i] & ~page[i]);
      lsb[i] = uint8_t(msb[i] & r2[i]);
    }
    if (kind == 1 || kind == 2) {
      const size_t at = size_t(std::find_if(page.begin(), page.end(), [](uint8_t b) { return b != 0; }) - page.begin());
      const uint8_t white = uint8_t(page[at] & -page[at]);
      msb[at] |= white;
      if (kind == 2) lsb[at] |= white;
    }
    Bytes base = page;
    freeink::GrayBaseFold fold;
    fold.fold(base.data(), lsb.data(), base.size());
    for (size_t i = 0; i < page.size(); ++i) assert(base[i] == uint8_t(page[i] | lsb[i]));
    const bool whole = fold.unfold(base.data(), msb.data(), base.size());
    assert(whole == (kind == 0));
    assert((base == page) == whole);
  }
}

// What goes out around a gray pass: text's page is restored by displayGray(), a picture's by the cleanup, each once,
// and both planes hold the host's page afterwards.
template <class Driver>
static void testGrayBaseRestore() {
  const auto page = frame(37), r1 = frame(61), r2 = frame(83);
  for (const bool picture : {false, true}) {
    Driver driver;
    EpdBus bus;
    driver.begin(bus);
    Bytes msb(page.size()), lsb(page.size());
    for (size_t i = 0; i < page.size(); ++i) {
      msb[i] = picture ? r1[i] : uint8_t(r1[i] & ~page[i]);
      lsb[i] = uint8_t(msb[i] & r2[i]);
    }
    driver.display(bus, page.data(), nullptr, RefreshMode::Half, false);
    const Bytes synced = lastPlane(bus, 0x10);  // the page as displayFinish() streams it
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    const auto planes = [&] {
      return std::count_if(bus.writes.begin(), bus.writes.end(),
                           [](const auto& w) { return w.command == 0x10 || w.command == 0x13; });
    };
    bus.clear();
    driver.displayGray(bus, msb.data(), false, nullptr, false);
    assert(planes() == (picture ? 0 : 2));
    assert(driver._oldPlaneValid == !picture);  // a host that leaves the cleanup out gets a clean refresh
    driver.cleanupGrayscaleBuffers(bus, page.data());
    assert(lastPlane(bus, 0x10) == synced);
    if (std::is_same_v<Driver, Uc8179Driver>) {
      assert(planes() == 2);
      assert(lastPlane(bus, 0x13) == synced);
    }
    assert(driver._oldPlaneValid && !driver._needFullClear);
    free(driver._grayBase);
  }
}

static void testUc8179GrayShadeSplit() {
  Uc8179Driver driver;
  freeink::EpdBus bus;
  driver.begin(bus);
  const auto bw = frame(91), lsb = frame(13), msb = frame(29);
  for (auto mode : {GrayscaleMode::Absolute, GrayscaleMode::Overlay}) {
    driver.beginGrayscale(bus, bw.data(), mode, RefreshMode::Half, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    bus.clear();
    driver.displayGray(bus, bw.data(), false, nullptr, mode == GrayscaleMode::Absolute);
    const auto light =
        std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x22; });
    const auto dark =
        std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x23; });
    assert(light != bus.writes.end() && dark != bus.writes.end());
    assert(light->bytes.size() == 42 && dark->bytes.size() == 42);
    assert(light->bytes[0] == 0x20 && light->bytes[1] == 2 && light->bytes[2] == 2);
    auto expected = light->bytes;
    expected[2] = 1;
    expected[3] = 2;
    assert(dark->bytes == expected);
    std::vector<size_t> pllWrites;
    size_t refresh = bus.writes.size();
    for (size_t i = 0; i < bus.writes.size(); ++i) {
      if (bus.writes[i].command == 0x30 && bus.writes[i].bytes.size() == 1) pllWrites.push_back(i);
      if (bus.writes[i].command == 0x12) refresh = i;
    }
    if (mode == GrayscaleMode::Absolute) {
      assert(pllWrites.size() == 2);
      assert(bus.writes[pllWrites[0]].bytes[0] == 0x05 && bus.writes[pllWrites[1]].bytes[0] == 0x06);
      assert(pllWrites[0] < refresh && refresh < pllWrites[1]);
    } else {
      assert(pllWrites.empty());
    }
  }
  free(driver._grayBase);
}

template <class Driver>
static void testDirectSleep() {
  Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(11), lsb = frame(17), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  const auto activations = [&]() {
    return std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x12; });
  };
  assert(display.grayscaleCapabilities(GrayscaleMode::Direct).base == GrayscaleBase::Combined);
  for (auto fallback : {FreeInkDisplay::HALF_REFRESH, FreeInkDisplay::FAST_REFRESH}) {
    driver.setReaderRefresh(true);
    assert(display.displayGrayscaleBase(GrayscaleMode::Overlay));
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    display.displayGrayBuffer(false);
    display.cleanupGrayscaleBuffers(bw.data());
    display._bus.clear();
    assert(display.displayGrayscaleBase(GrayscaleMode::Direct, fallback));
    assert(activations() == 0);
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    assert(activations() == 0);
    if constexpr (std::is_same_v<Driver, Uc8279X4Driver>) {
      for (unsigned p = 0; p < 2; ++p) {
        const auto& source = p ? msb : lsb;
        const auto uploaded = lastPlane(display._bus, p ? 0x13 : 0x10);
        assert(uploaded.size() == 60000);
        for (unsigned i = 0; i < source.size(); ++i)
          assert(uploaded[12000 + i] == uint8_t(~source[i]));
      }
    }
    display.displayGrayBuffer(false);
    assert(activations() == 1);
    display.cleanupGrayscaleBuffers(bw.data());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(activations() > 1);
  }
  display._bus.clear();
  assert(display.displayGrayscaleBase(GrayscaleMode::Direct));
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.displayGrayBuffer(false);
  assert(activations() == 0);
  display.deepSleep();
  free(driver._grayBase);
}

static void testUc8279X4WaveformSelection() {
  Uc8279X4Driver driver;
  EpdBus bus;
  driver.begin(bus);
  const auto bw = frame(11);
  Bytes lsb(48000, 0), msb(48000, 0);
  const auto bank = [&]() {
    std::vector<Bytes> rows(5);
    for (const auto& w : bus.writes)
      if (w.command >= 0x20 && w.command <= 0x24 && w.bytes.size() == 49) rows[w.command - 0x20] = w.bytes;
    for (const auto& row : rows) assert(row.size() == 49);
    return rows;
  };
  const auto render = [&](GrayscaleMode mode, uint8_t mask, bool factory) {
    std::fill(msb.begin(), msb.end(), mask);
    driver.beginGrayscale(bus, bw.data(), mode, RefreshMode::Half, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    bus.clear();
    driver.displayGray(bus, bw.data(), false, nullptr, factory);
    unsigned panelSettings = 0;
    for (const auto& w : bus.writes) {
      if (w.command == 0x00) {
        assert(w.bytes == Bytes({driver._cfg.psr0, driver._cfg.psr1}));
        ++panelSettings;
      }
    }
    assert(panelSettings == 2);
    return bank();
  };
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;  // a ZHX panel with a quality packet
  const auto quality = render(GrayscaleMode::Direct, 0, false);
  assert(quality[2] != quality[3]);
  assert(render(GrayscaleMode::Absolute, 0, false) == quality);
  for (uint8_t variant : {0x02, 0x03, 0x67, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    assert(driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
    const auto quality = render(GrayscaleMode::Direct, 0, false);
    const auto* packet = kX4ProImage;
    constexpr unsigned packetRow[5] = {0, 1, 3, 2, 4};
    for (unsigned reg = 0; reg < 5; ++reg) {
      const unsigned row = packetRow[reg];
      assert(quality[reg] == Bytes(packet + 9 + row * 49, packet + 9 + (row + 1) * 49));
    }
    // Dark gray selects 0x22 and light gray 0x23, so 0x22 must end darker: fewer frames
    // towards white (rail 2) after the last frame towards black (rail 1).
    const auto whiteTail = [](const Bytes& lut) {
      int frames = 0;
      for (unsigned group = 0; group < 7; ++group)
        for (unsigned phase = 1; phase <= 4; ++phase) {
          const uint8_t cell = lut[group * 7 + phase];
          if ((cell >> 6) == 1) frames = 0;
          if ((cell >> 6) == 2) frames += cell & 0x3F;
        }
      return frames;
    };
    assert(whiteTail(quality[2]) < whiteTail(quality[3]));
    assert(lastPlane(bus, 0x01) == Bytes({0x17, 0, 0x78, 0x78, 0x14}));
    assert(lastPlane(bus, 0x2A) == Bytes({0, 0, 0}));
    assert(lastRegister(bus, 0x82) == 0x24);
    assert(lastRegister(bus, 0x30) == driver._cfg.pll);
    assert(lastRegister(bus, 0x03) == driver._cfg.pfs);
    assert(lastRegister(bus, 0xe1) == driver._cfg.gateScan);
    unsigned paints = 0;
    for (const auto& w : bus.writes) paints += w.command == 0x12;
    assert(paints == 1);
    for (uint8_t mask : {0x00, 0x01, 0x03}) {
      const auto text = render(GrayscaleMode::Overlay, mask, false);
      assert(text != quality);
      assert(text[2] == text[3]);
      const uint8_t timing = variant < 0x67 ? 2 : 3;
      for (unsigned t = 0; t < 5; ++t) {
        Bytes expected = {1, 2, timing, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1};
        expected.resize(49, 0);
        if (t == 1) expected[3] |= 0x40;
        if (t == 2 || t == 3) expected[2] |= 0x80;
        if (t == 4) expected[3] |= 0x80;
        assert(text[t] == expected);
      }
    }
    assert(render(GrayscaleMode::Overlay, 0x07, false) == quality);
    assert(render(GrayscaleMode::Overlay, 0, true) == quality);
    // An image pass must not leave the next sparse page on the quality bank.
    assert(render(GrayscaleMode::Overlay, 0x01, false) != quality);
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  const auto legacy = render(GrayscaleMode::Direct, 0, false);
  assert(legacy != quality);
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Classic;
  for (uint8_t variant : {0x02, 0x03, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    const auto classic = render(GrayscaleMode::Direct, 0, false);
    assert(classic == legacy);
    for (const auto& w : bus.writes)
      assert(w.command != 0x01 && w.command != 0x2A && w.command != 0x82);
    unsigned paints = 0;
    for (const auto& w : bus.writes) paints += w.command == 0x12;
    assert(paints == 1);
    assert(render(GrayscaleMode::Absolute, 0, false) == classic);
    assert(render(GrayscaleMode::Overlay, 0x07, false) == classic);
    assert(render(GrayscaleMode::Overlay, 0, true) == classic);
    assert(render(GrayscaleMode::Overlay, 0x01, false) != classic);
  }
  BoardConfig::ACTIVE.displayControllerVariant = 0x67;
  assert(!driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  assert(render(GrayscaleMode::Direct, 0, false) == legacy);
  BoardConfig::ACTIVE.displayControllerVariant = 0x67;
  assert(!driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayControllerVariant = 0xff;
  assert(render(GrayscaleMode::Direct, 0, false) == legacy);
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  free(driver._grayBase);
}

static void testStickyAbsolute() {
  BoardConfig::ACTIVE.board = BoardConfig::Board::Sticky;
  auto& driver = static_cast<Ssd1677Driver&>(ssd1677Driver());
  assert(driver._cfg.grayPowerUpFirst);
  assert(driver._cfg.fullSeqOverride == 0xF7);
  assert(driver.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(33), lsb = frame(14), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  display._bus.clear();
  assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
  assert(display._bus.writes.empty());
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer(false);
  assert(lastRegister(display._bus, 0x22) == 0xCC);
  assert(driver._isScreenOn);
  display.cleanupGrayscaleBuffers(bw.data());
  display._bus.clear();
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  assert(lastRegister(display._bus, 0x22) == 0xF7);
  display.releaseBuffers();
}

static void testMetalio() {
  BoardConfig::ACTIVE.board = BoardConfig::Board::MetalioEInk4;
  auto& driver = static_cast<Ssd1677Driver&>(ssd1677Driver());
  EpdBus bus;
  driver.begin(bus);
  assert(lastRegister(bus, 0x3C) == 0x01);
  assert(driver.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(driver.grayscaleCapabilities().supported());
  const auto bw = frame(42);
  bus.clear();
  // Cold FAST uses the demo's two-partial black pulse, never OTP D7. Both
  // phases run the vendor B/W fast LUT (0xCC activation, no OTP 0xFC).
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xCC);
  unsigned activations = 0;
  std::vector<Bytes> oldPlanes;
  for (const auto& w : bus.writes) {
    if (w.command == 0x20) ++activations;
    if (w.command == 0x26) oldPlanes.push_back(w.bytes);
    if (w.command == 0x22) assert(w.bytes == Bytes({0xCC}));
    if (w.command == 0x32) assert(w.bytes == Bytes(lut_fast_metalio, lut_fast_metalio + 105));
    assert(w.command != 0x1A);
  }
  assert(activations == 2 && bus.waits == 2);
  assert(oldPlanes.size() == 3);
  assert(oldPlanes[0] == Bytes(bw.size(), 0xFF));
  assert(oldPlanes[1] == Bytes(bw.size(), 0x00));
  assert(oldPlanes[2] == bw);
  assert(!driver._customLutActive);
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xCC);
  assert(lastRegister(bus, 0x18) == 0x80);
  assert(lastRegister(bus, 0x3C) == 0x80);
  assert(lastRegister(bus, 0x2C) == 0x10);
  for (const auto& w : bus.writes)
    if (w.command == 0x21) assert(w.bytes == Bytes({0, 0}));
  assert(driver._isScreenOn);
  bus.clear();
  driver.displayGray(bus, bw.data(), false, nullptr, false);
  // X4 external-LUT AA path: LUT + voltage tail written, border parked at 0xC0,
  // absolute 0xCC activation.
  assert(lastRegister(bus, 0x22) == 0xCC);
  assert(lastRegister(bus, 0x3C) == 0xC0);
  bool lutWritten = false;
  for (const auto& w : bus.writes)
    if (w.command == 0x32) lutWritten = true;
  assert(lutWritten);
  // Exit grayscale the way the facade does so the next FAST isn't promoted.
  driver.cleanupGrayscaleBuffers(bus, bw.data());
  bus.clear();
  driver.displayStart(bus, bw.data(), bw.data(), RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0xCF);  // LUT paint, then analog/clock off
  driver.displayFinish(bus, bw.data());
  assert(lastRegister(bus, 0x22) == 0xCF);
  assert(!driver._isScreenOn);
  // Deferred FAST must resync both planes from the frame retained by the facade.
  assert(lastPlane(bus, 0x24) == bw && lastPlane(bus, 0x26) == bw);
  bus.clear();
  driver.displayStart(bus, bw.data(), nullptr, RefreshMode::Half, true);
  assert(bus.waits == 1);  // black pulse done; target waveform still pending
  unsigned pulses = 0;
  for (const auto& w : bus.writes)
    if (w.command == 0x20) ++pulses;
  assert(pulses == 2);
  assert(lastPlane(bus, 0x26) == Bytes(bw.size(), 0));
  driver.displayFinish(bus, bw.data());
  assert(lastPlane(bus, 0x26) == bw && lastPlane(bus, 0x24) == bw);
  assert(lastRegister(bus, 0x22) == 0xCF);
  // FULL keeps RED's old frame (no RED write before activation) and drives
  // with CTRL1 normal, so the OTP waveform sees each pixel's real transition.
  const auto dark = frame(77);
  bus.clear();
  driver.display(bus, dark.data(), nullptr, RefreshMode::Full, false);
  bool activated = false, redBeforeActivation = false;
  for (const auto& w : bus.writes) {
    if (w.command == 0x20) activated = true;
    if (w.command == 0x26 && !activated) redBeforeActivation = true;
    if (w.command == 0x21 && !activated) assert(w.bytes == Bytes({0x00, 0x00}));
    if (w.command == 0x22 && !activated) assert(w.bytes == Bytes({0xF7}));
  }
  assert(activated && !redBeforeActivation);
  assert(lastPlane(bus, 0x26) == dark);  // post-refresh sync for the next frame
  // Right after grayscale RED holds the MSB plane: FULL falls back to the bypass.
  driver.displayGray(bus, bw.data(), false, nullptr, false);
  bus.clear();
  driver.display(bus, dark.data(), nullptr, RefreshMode::Full, false);
  for (const auto& w : bus.writes)
    if (w.command == 0x21) {
      assert(w.bytes == Bytes({0x40, 0x00}));
      break;
    }
  driver.deepSleep(bus);
  assert(lastRegister(bus, 0x10) == 0x03);
}

// Charge tests ported from Free-Ink/freeink-sdk fix-display-updates (Justin Mitchell); upstream's dose test is
// testTextWaveforms below.
static void testTextAaCharge() {
  X4ProTextAa aa;
  aa.allocate(true, 100, 480);
  assert(aa.ready());
  Bytes base(48000, 0xff), zero(48000, 0);
  base[0] = 0x7f;
  auto compose = [&] {
    aa.begin(base.data());
    aa.stage(0, zero.data(), 0, 480);
    aa.stage(1, zero.data(), 0, 480);
    assert(aa.compose());
  };
  compose();
  assert(aa.high()[0] == 0x7f && aa.low()[0] == 0x7f);
  aa.finish(17, -2, -2, -24);
  assert(aa._median == -24);
  compose();
  assert(aa.high()[1] == 0xff && aa.low()[1] == 0);  // unchanged white holds
  aa.finish(17, -2, -2, -24);
  base[0] = 0xff;
  compose();
  assert(aa.low()[0] == 0x80);  // old black must receive the white drive
  aa.finish(17, -2, -2, -24);
  compose();
  assert(aa.low()[0] == 0x80);  // accumulated positive charge needs another pulse
  aa.finish(17, -2, -2, -24);
  for (int i = 0; i < 200; ++i) {
    compose();
    aa.finish(17, -2, -2, -24);
  }
  assert(aa.low()[0] == 0);  // white eventually settles back to hold
  aa.begin(base.data());
  aa.stage(0, zero.data(), 80, 80);
  assert(!aa.compose());
  aa.invalidate();
  assert(!aa.onPanel() && !aa._chargeValid);

  // Planes staged ahead of their frame outlive what a B/W refresh drops.
  aa.stage(0, zero.data(), 0, 480);
  aa.stage(1, zero.data(), 0, 480);
  aa.dropHistory();
  aa.beginStaged(base.data());
  assert(aa.compose());

  fakeHeapCapsFail = true;
  X4ProTextAa failed;
  failed.allocate(true, 100, 480);
  assert(!failed.ready());
  fakeHeapCapsFail = false;
  // Hold-gray (EEGO-style) codes: (high, low) 00 black, 01 gray, 10 hold, 11 white.
  {
    X4ProTextAa g;
    g.allocate(true, 1, 1);
    g.setHoldGray(true);
    const uint8_t page = 0x0f, grayA = 0x30, none = 0;
    auto show = [&](uint8_t bw, uint8_t gray) {
      g.begin(&bw);
      g.stage(0, &gray, 0, 1);
      g.stage(1, &none, 0, 1);
      assert(g.compose());
      const uint8_t hi = g.high()[0], lo = g.low()[0];
      g.finish(0, 0, 0, 0);
      assert(g.high()[0] == static_cast<uint8_t>(bw & ~gray));  // shown page's white mask
      return std::make_pair(hi, lo);
    };
    auto first = show(page, grayA);  // no history: gray drawn, white driven
    assert(first.first == 0x0f && first.second == 0x3f);
    auto same = show(page, grayA);   // same page: gray and white hold, black re-driven
    assert(same.first == 0x3f && same.second == 0x00);
    // Gray moves into white paper: the new gray is drawn, the old gray turns white
    // and is driven white, white that stays white holds.
    auto moved = show(0x3f, 0x0c);
    assert(moved.first == 0x33 && moved.second == 0x3c);
    assert(g.beginWindow(&page, 0, 0, 8, 1));  // a B/W window forgets the gray it covers
    g.finish(0, 0, 0, 0);
    auto after = show(page, grayA);  // gray is drawn again, not held
    assert(after.first == 0x0f && after.second == 0x30);
  }
  // Sized to the panel: a 768x552 page stages in strips and composes whole.
  X4ProTextAa other;
  other.allocate(true, 96, 552);
  Bytes page(96 * 552, 0xff), mask(96 * 552, 0);
  page.back() = 0xfe;
  mask.back() = 0x02;
  other.begin(page.data());
  for (unsigned y = 0; y < 552; y += 184)
    for (unsigned plane = 0; plane < 2; ++plane) other.stage(plane, mask.data() + y * 96, y, 184);
  assert(other.planeComplete(0) && other.planeComplete(1) && other.compose());
  assert(other.high()[96 * 552 - 1] == 0xfc && other.low()[96 * 552 - 1] == 0xfe);
  other.stage(0, mask.data(), 552, 1);  // past the last row
  assert(!other.planeComplete(0));
}

static unsigned writesOf(const EpdBus& bus, uint8_t command) {
  unsigned count = 0;
  for (const auto& w : bus.writes) count += w.command == command;
  return count;
}

#if FREEINK_UC8179_TEXT_REST
// The rest pass: a pixel the glass already holds at its target rests (high 1, low 0); the others go to
// white (1, 1), gray (0, 1) or black (0, 0), in one activation of the 18-frame table.
static void testRestTextFrame() {
  Uc8179Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x0f;  // pixels 7..4 black, 6 and 5 of them gray
  lsb[0] = 0x40;
  msb[0] = 0x20;
  const auto stage = [&] {
    d.copyGrayscaleLsb(bus, lsb.data());
    d.copyGrayscaleMsb(bus, msb.data());
  };
  const auto codesAt = [&](size_t fbByte) {
    return std::make_pair(lastPlane(bus, 0x13)[479 * 100 + fbByte], lastPlane(bus, 0x10)[479 * 100 + fbByte]);
  };
  d.setOnePassText(true);

  // Opening the book: the clean refresh puts the page up in B/W, so only its gray moves.
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Half, false));
  d.displayFinish(bus, base.data());
  // The finish ends by writing the B/W baseline into both planes: drop that, to read what the gray pass was given.
  while (bus.writes.back().command != 0x12) bus.writes.pop_back();
  assert(codesAt(0) == std::make_pair(uint8_t(0x9f), uint8_t(0x60)) && codesAt(1) == std::make_pair(uint8_t(0xff), uint8_t(0)));
  // Net drive per code, frames times polarity: to white -16, rest 0, gray -6 (white 8, black 4, white 2), to
  // black +12; 18 frames in every row.
  auto polarity = [](unsigned level) { return level == 1 ? 1 : level == 2 ? -1 : 0; };
  const int dose[] = {-16, 0, -6, 12};
  for (unsigned row = 1; row <= 4; ++row) {
    const Bytes& table = lastPlane(bus, uint8_t(0x20 + row));
    assert(table.size() == 42);
    int net = 0, frames = 0;
    for (unsigned group = 0; group < 7; ++group)
      for (unsigned phase = 0; phase < 4; ++phase) {
        const int n = table[group * 6 + 1 + phase] * table[group * 6 + 5];
        net += polarity((table[group * 6] >> (6 - phase * 2)) & 3) * n;
        frames += n;
      }
    assert(net == dose[row - 1] && frames == 18);
  }

  // The same page again: every pixel rests, its gray too.
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  // The visible rows; the stub also records the controller's padding rows after them.
  const auto visibleIs = [&](uint8_t command, uint8_t value) {
    const Bytes& plane = lastPlane(bus, command);
    return plane.size() >= 48000 && std::all_of(plane.begin(), plane.begin() + 48000, [&](uint8_t b) { return b == value; });
  };
  assert(visibleIs(0x13, 0xff) && visibleIs(0x10, 0));
  d.displayFinish(bus, base.data());

  // The next page: 7 turns white, gray 6 turns black, gray 5 stays, 3 turns black.
  base[0] = 0x87;
  lsb[0] = 0;
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(codesAt(0) == std::make_pair(uint8_t(0xb7), uint8_t(0x80)) && codesAt(1) == std::make_pair(uint8_t(0xff), uint8_t(0)));
  d.displayFinish(bus, base.data());

  // After a B/W frame the glass is not known: every pixel is driven to its target.
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, false);
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(codesAt(0) == std::make_pair(uint8_t(0x87), uint8_t(0xa7)) && codesAt(1) == std::make_pair(uint8_t(0xff), uint8_t(0xff)));
  d.displayFinish(bus, base.data());
}
#endif

// A lab frame (development builds): both planes and all five tables as given, one blocking refresh, and the
// next B/W frame is a full one.
static void testUc8179LabFrame() {
  Uc8179Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), red(48000, 0x0f), lut(210);
  for (size_t i = 0; i < lut.size(); ++i) lut[i] = static_cast<uint8_t>(i);
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  bus.clear();
  assert(d.displayLabFrame(bus, base.data(), red.data(), lut.data()));
  for (unsigned t = 0; t < 5; ++t) {
    bool sent = false;
    for (const auto& w : bus.writes)
      if (w.command == 0x20 + t) sent = w.bytes == Bytes(lut.begin() + t * 42, lut.begin() + (t + 1) * 42);
    assert(sent);
  }
  assert(writesOf(bus, 0x12) == 1 && d._needFullClear && !d._oldPlaneValid);

  // Lab registers: sent after the tables and before the refresh, then the controller is set up again (PSR after
  // the refresh); cleared, a frame sends none. Records that run past their end are refused.
  const uint8_t regs[] = {0x30, 1, 0x07, 0x01, 5, 0x17, 0x07, 0x3F, 0x1E, 0x0D};
  assert(d.setLabRegisters(regs, sizeof(regs)));
  bus.clear();
  assert(d.displayLabFrame(bus, base.data(), red.data(), lut.data()));
  size_t lastLut = 0, pll = 0, pwr = 0, drf = 0, psrAfter = 0;
  for (size_t i = 0; i < bus.writes.size(); ++i) {
    const auto& w = bus.writes[i];
    if (w.command >= 0x20 && w.command <= 0x24) lastLut = i;
    if (w.command == 0x30 && w.bytes == Bytes{0x07}) pll = i;
    if (w.command == 0x01 && w.bytes == Bytes(regs + 5, regs + 10)) pwr = i;
    if (w.command == 0x12) drf = i;
    if (w.command == 0x00 && drf && i > drf) psrAfter = i;
  }
  assert(pll > lastLut && pwr > pll && drf > pwr && psrAfter > drf);
  assert(d.setLabRegisters(nullptr, 0));
  bus.clear();
  assert(d.displayLabFrame(bus, base.data(), red.data(), lut.data()));
  assert(writesOf(bus, 0x30) == 0 && writesOf(bus, 0x01) == 0);
  const uint8_t bad[] = {0x30, 3, 0x07};
  assert(!d.setLabRegisters(bad, sizeof(bad)));
}

// 16-level images on the X4 Pro: a canvas lent from PSRAM, dithered onto the measured levels, then a full-refresh
// base and two table passes carrying lut/Uc8179Gray16Luts.h's tables and registers byte for byte. A uniform canvas
// makes every pixel take one path, so each plane is uniform too.
static std::vector<size_t> writesAt(const EpdBus& bus, uint8_t command) {
  std::vector<size_t> at;
  for (size_t i = 0; i < bus.writes.size(); ++i)
    if (bus.writes[i].command == command) at.push_back(i);
  return at;
}
static bool visibleRowsAre(const Bytes& plane, uint8_t value) {
  if (plane.size() < 48000) return false;
  for (size_t i = 0; i < 48000; ++i)
    if (plane[i] != value) return false;
  return true;
}
static void testUc8179Gray16Image() {
  namespace g = freeink::uc8179_gray16;
  Uc8179Driver d;
  EpdBus bus;
  d.begin(bus);
  assert(d.supportsGray16Image() && d.grayLevels() == 16);
  uint16_t stride = 0;
  uint8_t* canvas = d.borrowGray8Canvas(&stride);
  assert(canvas && stride == 800);
  struct Case {
    uint8_t gray;
    uint8_t level;
  };
  for (const Case c : {Case{255, 0}, Case{0, 15}}) {
    memset(canvas, c.gray, 800 * 480);
    bus.clear();
    assert(d.displayGray8Canvas(bus, RefreshMode::Half, true));
    const g::Path& path = g::kPaths[c.level];
    // The base: one full refresh of the base plane.
    const auto dtm2 = writesAt(bus, 0x13);
    assert(dtm2.size() == 3);
    assert(visibleRowsAre(bus.writes[dtm2[0]].bytes, path.whiteBase ? 0xFF : 0x00));
    // Two passes: DTM1 = code bit 1, DTM2 = code bit 0, then the pass's tables and registers.
    const auto tables = writesAt(bus, 0x21);
    assert(tables.size() == 2);
    const auto dtm1 = writesAt(bus, 0x10);
    for (int pass = 0; pass < 2; ++pass) {
      const uint8_t code = pass == 0 ? path.pass1 : path.pass2;
      const uint8_t* want = pass == 0 ? g::kPass1Tables : g::kPass2Tables;
      size_t red = 0, bw = 0;
      for (size_t i : dtm1)
        if (i < tables[pass] && (pass == 0 || i > tables[0])) red = i;
      for (size_t i : dtm2)
        if (i < tables[pass] && (pass == 0 || i > tables[0])) bw = i;
      assert(red && bw);
      assert(visibleRowsAre(bus.writes[red].bytes, (code & 2) ? 0xFF : 0x00));
      assert(visibleRowsAre(bus.writes[bw].bytes, (code & 1) ? 0xFF : 0x00));
      for (unsigned t = 0; t < 5; ++t) {
        bool sent = false;
        for (size_t i = tables[pass] - 1; i < bus.writes.size() && i < tables[pass] + 6; ++i)
          if (bus.writes[i].command == 0x20 + t)
            sent = bus.writes[i].bytes == Bytes(want + t * g::kTableLen, want + (t + 1) * g::kTableLen);
        assert(sent);
      }
    }
    // Pass 1 at 200 Hz on the controller's voltages; pass 2 at 200 Hz with VDL lowered to 8.4 V.
    assert(writesOf(bus, 0x30) == 2 && writesOf(bus, 0x01) >= 1);
    assert(lastRegister(bus, 0x30) == 0x0F);
    bool lowered = false;
    for (const auto& w : bus.writes)
      if (w.command == 0x01 && w.bytes == Bytes{0x07, 0x17, 0x3A, 0x1E, 0x03}) lowered = true;
    assert(lowered);
    assert(d._needFullClear && !d._oldPlaneValid);
  }

  // No PSRAM for the planes: refused before anything reaches the panel, and the host is told so.
  memset(canvas, 0x80, 800 * 480);
  bus.clear();
  fakeHeapCapsFail = true;
  assert(!d.displayGray8Canvas(bus, RefreshMode::Half, true));
  fakeHeapCapsFail = false;
  assert(bus.writes.empty());

  // The shared dither: the L* table follows the CIE formula, and a flat gray's levels average out to its target.
  for (int v = 0; v < 256; ++v) {
    const double c = v / 255.0;
    const double y = c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
    const double l = y > 216.0 / 24389.0 ? 116.0 * std::cbrt(y) - 16.0 : 24389.0 / 27.0 * y;
    assert(freeink::gray16::kLightnessCenti[v] == static_cast<uint16_t>(std::lround(l * 100.0)));
  }
  for (const uint8_t gray : {32, 64, 119, 160, 200, 230}) {
    std::vector<uint8_t> flat(64 * 64, gray);
    freeink::gray16::canvasToLevels(flat.data(), 64, 64, g::kLevelTenths);
    long sum = 0;
    for (size_t p = 0; p < 64 * 64; ++p) sum += g::kLevelTenths[(p & 1) ? (flat[p / 2] & 0x0F) : (flat[p / 2] >> 4)];
    const long white = g::kLevelTenths[0], black = g::kLevelTenths[15];
    const long target = black + ((white - black) * freeink::gray16::kLightnessCenti[gray] + 5000) / 10000;
    assert(std::labs(sum / (64 * 64) - target) <= 5);  // half a unit of L*
  }

  // Every gray: its own 4x4 tile repeated, made of the two levels around its target, never darker than the gray below
  // it, and with no heap at all (the error rows of the Floyd-Steinberg before it left a picture undithered then).
  fakeHeapCapsFail = true;
  long lastSum = -1;
  for (int gray = 0; gray < 256; ++gray) {
    std::vector<uint8_t> flat(16 * 16, static_cast<uint8_t>(gray));
    freeink::gray16::canvasToLevels(flat.data(), 16, 16, g::kLevelTenths);
    const auto at = [&](int x, int y) { return (flat[(y * 16 + x) / 2] >> ((x & 1) ? 0 : 4)) & 0x0F; };
    const long white = g::kLevelTenths[0], black = g::kLevelTenths[15];
    const long target = black + ((white - black) * freeink::gray16::kLightnessCenti[gray] + 5000) / 10000;
    int lightest = 15, darkest = 0;
    long sum = 0;
    for (int y = 0; y < 16; ++y) {
      for (int x = 0; x < 16; ++x) {
        assert(at(x, y) == at(x & 3, y & 3));
        lightest = std::min(lightest, at(x, y));
        darkest = std::max(darkest, at(x, y));
        sum += g::kLevelTenths[at(x, y)];
      }
    }
    assert(darkest - lightest <= 1);
    // The share is rounded to 16ths of a step, so a gray may sit on one level just beside its target.
    assert(g::kLevelTenths[lightest] >= target - 5 && g::kLevelTenths[darkest] <= target + 5);
    assert(std::labs(sum - target * 256) <= 5 * 256 && sum >= lastSum);
    lastSum = sum;
  }
  fakeHeapCapsFail = false;
}

static void testOnePassFrame() {
  Uc8179Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  msb[0] = 0x20;
  const auto stage = [&] {
    d.copyGrayscaleLsb(bus, lsb.data());
    d.copyGrayscaleMsb(bus, msb.data());
  };
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  assert(d.supportsOnePassText());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Classic;
  assert(d.supportsOnePassText() && d.supportsGray16Image());  // the same panel
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  assert(!d.supportsOnePassText() && !d.supportsGray16Image());  // another one, whatever its controller
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  assert(!d.supportsGrayFrame() && !d._textAa.ready());  // no block until a host asks
  d.setOnePassText(true);
  assert(d.supportsGrayFrame());

  bus.clear();
  stage();
  assert(bus.writes.empty());  // staged for the frame, not uploaded
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(writesOf(bus, 0x12) == 1 && bus.writes.back().command == 0x12);  // one waveform, left running
  assert(d._pendingRefresh && d._textAa.onPanel() && !d._textAa.active());
  assert(d._textAa.high()[0] == 0x1f && (d._textAa.low()[0] & 0xe0) == 0x60);  // black + both gray masks
  assert(lastPlane(bus, 0x10)[479 * 100] == d._textAa.low()[0]);
  assert(lastPlane(bus, 0x13)[479 * 100] == d._textAa.high()[0]);

  bus.clear();
  d.displayFinish(bus, base.data());
  assert(!d._pendingRefresh && writesOf(bus, 0x12) == 0);
  assert(lastPlane(bus, 0x10) == lastPlane(bus, 0x13));  // the next diff starts from the B/W frame
  assert(lastPlane(bus, 0x10)[479 * 100] == d._textAa.high()[0]);
  assert(d._oldPlaneValid && !d._needFullClear && d._redriveAfterGray);

  stage();
  d.displayGrayFrame(bus, base.data(), RefreshMode::Fast, false);
  assert(!d._pendingRefresh);
  assert(d._textAa.high()[1] == 0xff && d._textAa.low()[1] == 0);  // unchanged white holds

  // A B/W frame between staging and the page turn ends the history, not the planes.
  stage();
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, false);
  assert(!d._textAa.onPanel());
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  d.displayFinish(bus, base.data());

  // A clean refresh goes first and keeps the planes too.
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Half, false));
  assert(writesOf(bus, 0x12) == 1 && bus.writes.back().command == 0x12);  // the clean waveform, left running
  const Bytes reused(48000, 0x55);  // the host draws over its frame meanwhile
  d.displayFinish(bus, reused.data());
  assert(writesOf(bus, 0x12) == 2 && !d._pendingRefresh);  // the gray went out with the finish
  assert(lastPlane(bus, 0x13)[479 * 100] == 0x1f && lastPlane(bus, 0x13)[479 * 100 + 1] == 0xff);  // from the page
  bus.clear();
  d.displayFinish(bus, base.data());
  assert(bus.writes.empty());  // once

  // Planes that never completed still get the page up, in B/W.
  d.copyGrayscaleLsb(bus, lsb.data());
  bus.clear();
  assert(!d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(writesOf(bus, 0x12) == 1 && !d._pendingRefresh);

  // Outside a book page the planes go to the controller as they always did.
  d.setOnePassText(false);
  assert(!d.supportsGrayFrame());
  bus.clear();
  d.copyGrayscaleLsb(bus, lsb.data());
  assert(writesOf(bus, 0x10) == 1);

  fakeHeapCapsFail = true;
  Uc8179Driver noMemory;
  noMemory.begin(bus);
  noMemory.setOnePassText(true);
  assert(!noMemory.supportsGrayFrame());
  fakeHeapCapsFail = false;
}

// The UC8279 X4 through the same single push: the frame displayGray() sends for the combined base (stock's text
// tables, X4ProTextAa's compose), entered with staged planes and finished in displayFinish().
static void testUc8279X4OnePassFrame() {
  const auto board = BoardConfig::ACTIVE.board;
  const uint8_t variant = BoardConfig::ACTIVE.displayControllerVariant;
  const bool qy = variant == 2 || variant == 3;
  Uc8279X4Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  msb[0] = 0x20;
  const auto stage = [&] {
    d.copyGrayscaleLsb(bus, lsb.data());
    d.copyGrayscaleMsb(bus, msb.data());
  };
  constexpr unsigned kRow = 120;  // the first visible gate
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  assert(d.supportsOnePassText());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  assert(!d.supportsOnePassText());  // the C3 X4 has no block for it
  BoardConfig::ACTIVE.board = board;
  assert(d._textAa.ready() && !d.supportsGrayFrame());  // begin() holds the block; the host switches it on
  d.setOnePassText(true);
  assert(d.supportsGrayFrame());

  bus.clear();
  stage();
  assert(bus.writes.empty());  // staged for the frame, not uploaded
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(writesOf(bus, 0x12) == 1 && bus.writes.back().command == 0x12);  // one waveform, left running
  assert(d._pendingRefresh && d._textAa.onPanel() && !d._textAa.active());
  assert(d._textAa.high()[0] == 0x1f && (d._textAa.low()[0] & 0xe0) == 0x60);  // black + both gray masks
  assert(lastPlane(bus, 0x10)[kRow * 100] == d._textAa.low()[0]);
  assert(lastPlane(bus, 0x13)[kRow * 100] == d._textAa.high()[0]);
  const auto* bank = qy ? kX4ProTextUc8279 : kX4ProTextUc8279Zhx;
  for (unsigned r = 0; r < 5; ++r) assert(lastPlane(bus, 0x20 + r) == Bytes(bank + r * 49, bank + r * 49 + 49));
  assert(writesOf(bus, 0x01) == (qy ? 1u : 0u));  // the text voltage block, once

  bus.clear();
  d.displayFinish(bus, base.data());
  assert(!d._pendingRefresh && writesOf(bus, 0x12) == 0);
  assert(lastPlane(bus, 0x10) == lastPlane(bus, 0x13));  // the next diff starts from the B/W frame
  assert(lastPlane(bus, 0x10)[kRow * 100] == d._textAa.high()[0]);
  assert(lastRegister(bus, 0x30) == d._cfg.pll);
  assert(d._oldPlaneValid && !d._needFullClear && d._redriveAfterGray && d._grayRefreshedOnce);

  stage();
  bus.clear();
  d.displayGrayFrame(bus, base.data(), RefreshMode::Fast, true);
  assert(!d._pendingRefresh && !d._isScreenOn && writesOf(bus, 0x01) == 0);
  assert(d._textAa.high()[1] == 0xff && d._textAa.low()[1] == 0);  // unchanged white holds

  // A B/W frame between staging and the page turn ends the history, not the planes: in a book page's
  // non-flashing transition, and in the Half that leaves the reader.
  for (const bool reader : {true, false}) {
    d.setReaderRefresh(reader);
    stage();
    d.display(bus, base.data(), nullptr, RefreshMode::Fast, false);
    assert(!d._textAa.onPanel());
    assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
    d.displayFinish(bus, base.data());
    assert(d._textAa.onPanel());
  }
  d.setReaderRefresh(false);

  // A clean refresh goes first and keeps the planes too.
  stage();
  bus.clear();
  assert(d.displayGrayFrameStart(bus, base.data(), RefreshMode::Half, false));
  assert(writesOf(bus, 0x12) == 2);
  d.displayFinish(bus, base.data());

  // Planes that never completed still get the page up, in B/W.
  d.copyGrayscaleLsb(bus, lsb.data());
  bus.clear();
  assert(!d.displayGrayFrameStart(bus, base.data(), RefreshMode::Fast, false));
  assert(writesOf(bus, 0x12) == 1 && !d._pendingRefresh && !d._textAa.onPanel());

  // Outside a book page the planes go to the controller as they always did.
  d.setOnePassText(false);
  assert(!d.supportsGrayFrame());
  bus.clear();
  d.copyGrayscaleLsb(bus, lsb.data());
  assert(writesOf(bus, 0x10) == 1);
  free(d._grayBase);
}

// The recorded writes replayed into a model of the SSD1677: its two RAM planes and the glass.
//  - A display update (a CTRL1 write, then the activation) drives a pixel to its BW bit where it bypasses RED (HALF,
//    FULL) or where the two planes differ (FAST); where they agree, the glass keeps what it shows. Activations with
//    no CTRL1 write before them (the power sequences) leave the glass alone.
//  - A custom-LUT gray update (CTRL2 0xCC, 0xCF with power-off) adds tones and leaves the B/W glass as it was. Tones
//    are not modelled, so this replay cannot judge a composed one-pass frame, whose 0xCC also paints the page.
//  - RAM ping-pong (0x37 byte F bit 6, P 32/47 of the SSD1677 sheet), when the panel has it on, swaps BW and RED
//    after every display-mode-2 update (CTRL2 bit 3: the X4's FAST 0xFC and the gray 0xCC; HALF 0xD7 and FULL 0xF7
//    are mode 1): RED then holds the frame just shown, and BW the frame before. A swap, not a copy: read back on a
//    Witch Reader X4 (2026-12-11), BW held the frame before after 16 of 16 FASTs, and after a 0xCC refresh too. The
//    host cannot see the bit in these tests, so the replay takes it as a parameter.
// `untrusted` counts the invariant every caller of the facade relies on, and Witch Reader #1067 broke: a differential
// update reads RED as the frame on the glass, so RED has to be that frame when the update starts.
struct Ssd1677Replay {
  Bytes glass, red;
  Bytes sent;              // BW at the last B/W update: the frame the panel was last told to show
  unsigned untrusted = 0;  // FASTs that started with RED not the frame on the glass
  bool lastDifferential = false;
};

// A power-down on its own (powerOffController()'s 0x22=0x03) puts the planes back in their first order. Read back on a
// Witch Reader X4 (2026-12-15, #1115): after 1, 3 or 5 FASTs BW and RED changed places at the power-off, after 2 or 4
// they did not. A HALF, which powers down in its own sequence, restarts the count (a FULL is taken to do the same; both
// write the planes alike), and a FAST that does (0xFF) kept its swap. The sheet says nothing about any of it.
static Ssd1677Replay replaySsd1677(const EpdBus& bus, bool pingPong) {
  Ssd1677Replay r;
  Bytes bw(48000, 0xFF);
  r.red.assign(48000, 0xFF);
  r.glass.assign(48000, 0xFF);
  r.sent.assign(48000, 0xFF);
  int ctrl1 = -1, ctrl2 = -1;
  bool swapped = false;  // an odd number of swaps since the last power-down
  const auto powerDown = [&] {
    if (swapped) std::swap(r.red, bw);
    swapped = false;
  };
  for (const auto& w : bus.writes) {
    if ((w.command == 0x24 || w.command == 0x26) && w.bytes.size() == r.glass.size()) {
      (w.command == 0x24 ? bw : r.red) = w.bytes;
    } else if (w.command == 0x21 && !w.bytes.empty()) {
      ctrl1 = w.bytes[0];
    } else if (w.command == 0x22 && !w.bytes.empty()) {
      ctrl2 = w.bytes[0];
    } else if (w.command == 0x20 && ctrl1 >= 0) {
      if (ctrl2 != 0xCC && ctrl2 != 0xCF) {
        const bool readsRed = (ctrl1 & 0x40) == 0;
        if (readsRed && r.red != r.glass) ++r.untrusted;
        for (size_t i = 0; i < r.glass.size(); ++i) {
          const uint8_t driven = readsRed ? uint8_t(bw[i] ^ r.red[i]) : uint8_t(0xFF);
          r.glass[i] = uint8_t((r.glass[i] & ~driven) | (bw[i] & driven));
        }
        r.lastDifferential = readsRed;
        r.sent = bw;
      }
      if (pingPong && ctrl2 >= 0 && (ctrl2 & 0x08)) {
        std::swap(r.red, bw);
        swapped = !swapped;
      } else if (ctrl2 >= 0 && (ctrl2 & 0x03)) {
        powerDown();
      }
      ctrl1 = -1;
    } else if (w.command == 0x20 && ctrl2 >= 0 && (ctrl2 & 0x03)) {
      powerDown();  // powerOffController()'s 0x22=0x03
    }
  }
  return r;
}

// The glass after the recorded writes, on a panel without ping-pong. `differential` says whether the last B/W update
// read RED.
static Bytes glassAfter(const EpdBus& bus, bool* differential = nullptr) {
  const Ssd1677Replay r = replaySsd1677(bus, false);
  if (differential) *differential = r.lastDifferential;
  return r.glass;
}

// The X4 (C3) as Witch Reader drives it: the SSD1677 profile, both buffers or one, and the host's frames.
// `pingPong` is the panel's RAM ping-pong, which the replay models and the driver is told as its read-back would have
// told it (enableRamPingPong() is not built for the host). `trust` leaves RED to the controller where ping-pong reads
// on (FastBaseline::OldPlaneKept), as a device does unless a host turns it off; off, the rig drives the host's RED
// writes, which the cases before the trust were written for.
struct X4Rig {
  BoardConfig::Board savedBoard = BoardConfig::ACTIVE.board;
  Ssd1677Driver driver;
  FreeInkDisplay display{12, 11, 13, 18, 14, 6};
  bool pingPong;
  explicit X4Rig(bool pp = false, bool trust = false) : pingPong(pp) {
    BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
    display._driver = &driver;
    display.begin();
    driver._ramPingPong = pp;
    driver.setTrustRamPingPong(trust);
    assert(display.fastRefreshNeedsHostFrame() == !(pp && trust));
  }
  ~X4Rig() {
    display.releaseBuffers();
    BoardConfig::ACTIVE.board = savedBoard;
  }
  void draw(const Bytes& page) { std::memcpy(display.getFrameBuffer(), page.data(), page.size()); }
  void clear() { std::memset(display.getFrameBuffer(), 0xFF, 48000); }
  void push(const Bytes& page, FreeInkDisplay::RefreshMode mode, bool turnOff = false) {
    draw(page);
    display.displayBuffer(mode, turnOff);
  }
  void pushAsync(const Bytes& page, bool turnOff = false) {
    draw(page);
    display.triggerDisplayAsync(FreeInkDisplay::FAST_REFRESH, turnOff);
    display.completeDisplay();
  }
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // A text-AA pass over `page` that completes, as GfxRenderer runs it: the planes drawn in the write buffer, then the
  // cleanup.
  void grayPass(const Bytes& page, bool turnOff = false) {
    uint8_t* fb = display.getFrameBuffer();
    for (size_t i = 0; i < page.size(); ++i) fb[i] = uint8_t(~page[i] & 0x55);
    display.copyGrayscaleLsbBuffers(fb);
    for (size_t i = 0; i < page.size(); ++i) fb[i] = uint8_t(~page[i] & 0xAA);
    display.copyGrayscaleMsbBuffers(fb);
    display.displayGrayBuffer(turnOff);
    display.cleanupGrayscaleWithPreviousBuffer();
  }
#endif
  Ssd1677Replay replay() const { return replaySsd1677(display._bus, pingPong); }
  // The facade's claim, checked against the model: where it says the plane holds the frame on the glass, RED is the
  // frame the panel was last sent (which is the glass, until a FAST breaks the baseline).
  bool oldPlaneCurrent() const {
    const bool current = display.oldPlaneCurrent();
    assert(display.isRedRamSynced() == current);
    if (current) {
      const auto r = replay();
      assert(r.red == r.sent);
    }
    return current;
  }
};

// `broken`: one FAST started on a RED that was not the glass, and `page` is not what the glass shows. Otherwise the
// baseline held throughout and the glass shows `page`.
static void expectBaseline(const Ssd1677Replay& r, const Bytes& page, bool broken) {
  if (broken)
    assert(r.untrusted == 1 && r.glass != page);
  else
    assert(r.untrusted == 0 && r.glass == page);
}

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// A deferred refresh whose finish re-reads the frame it painted (the X3's DTM1 sync, the X4's UltraChip panels): a host
// can take the other buffer while the panel paints, and the finish still gets the painted frame.
class DeferredDriver : public BwOnlyDriver {
 public:
  bool supportsAsyncDisplay() const override { return true; }
  bool displayStart(EpdBus&, const uint8_t* fb, const uint8_t*, RefreshMode, bool) override {
    started.assign(fb, fb + 48000);
    return true;
  }
  void displayFinish(EpdBus&, const uint8_t* fb) override {
    finished.assign(fb, fb + 48000);
    ++finishes;
  }
  Bytes started, finished;
  int finishes = 0;
};

static void testLendDuringRefresh() {
  DeferredDriver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  display._panelSel = FreeInkDisplay::PanelSel::X3;
  const auto popup = frame(5);
  std::memcpy(display.getFrameBuffer(), popup.data(), popup.size());
  display.triggerDisplay(FreeInkDisplay::FAST_REFRESH, false);
  assert(display.isRefreshPending());
  uint8_t* const shown = display.frameBufferActive;
  size_t size = 0;
  uint8_t* const lent = display.borrowSecondaryBufferDuringRefresh(&size);
  assert(lent != nullptr && lent != shown && size == 48000);
  assert(display.isRefreshPending() && driver.finishes == 0);  // nothing waited for the waveform
  assert(display.getFrameBuffer() == shown && !display.hasSecondaryBuffer());
  assert(display.borrowSecondaryBufferDuringRefresh(nullptr) == nullptr);  // one borrower at a time
  std::memset(lent, 0x55, size);  // the borrower writes its arena
  display.finishDisplayAsync();
  assert(driver.finishes == 1 && driver.finished == popup);  // the finish synced the painted frame
  assert(std::equal(popup.begin(), popup.end(), display.getFrameBuffer()));
  assert(display.returnSecondaryBuffer());
  assert(std::equal(popup.begin(), popup.end(), display.frameBufferActive));  // seeded from the live frame
  // The X4's panels the same: the start has taken the previous frame, the finish reads the painted one, if anything.
  display._panelSel = FreeInkDisplay::PanelSel::X4;
  const auto page = frame(9);
  std::memcpy(display.getFrameBuffer(), page.data(), page.size());
  display.triggerDisplayAsync(FreeInkDisplay::FAST_REFRESH, false);
  assert(display.isRefreshPending() && driver.started == page);
  uint8_t* const painted = display.frameBufferActive;
  uint8_t* const lent4 = display.borrowSecondaryBufferDuringRefresh(&size);
  assert(lent4 != nullptr && lent4 != painted && size == 48000);
  assert(display.isRefreshPending() && driver.finishes == 1);  // nothing waited for the waveform
  assert(display.getFrameBuffer() == painted && !display.hasSecondaryBuffer());
  std::memset(lent4, 0xAA, size);
  display.finishDisplayAsync();
  assert(driver.finishes == 2 && driver.finished == page);
  assert(display.returnSecondaryBuffer());
  assert(std::equal(page.begin(), page.end(), display.frameBufferActive));
  // With nothing pending it is borrowSecondaryBuffer().
  assert(!display.isRefreshPending());
  uint8_t* const idle = display.borrowSecondaryBufferDuringRefresh(nullptr);
  assert(idle == display._secondaryLent && display.getFrameBuffer() != idle && driver.finishes == 2);
  assert(display.returnSecondaryBuffer());
  display.releaseBuffers();
}

// The X4's build-through (Witch Reader): near a chapter's end the host lends the secondary to a background build,
// after seeding RED with the frame on screen, and the pages that follow go out as deferred FASTs against the
// controller's RED (single-buffer fast differential). Each has to diff against the page before it, so each has to
// leave its own page in RED. Witch Reader #1067 showed the pages of a build-through stacked on its last page: every
// pixel a page left behind, never driven, until the next HALF. The first FAST after the return reads RED as well.
static void testLentFastKeepsBaseline() {
  const auto board = BoardConfig::ACTIVE.board;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  Ssd1677Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  assert(display.fastRefreshNeedsHostFrame());
  const Bytes pages[] = {frame(11), frame(22), frame(33), frame(44), frame(55), frame(66)};
  const auto show = [&](const Bytes& page, FreeInkDisplay::RefreshMode mode) {
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    display.triggerDisplay(mode, false);
    display.completeDisplay();
    bool differential = false;
    assert(glassAfter(display._bus, &differential) == page);
    assert(differential == (mode == FreeInkDisplay::FAST_REFRESH));  // not promoted to a clean refresh
  };
  show(pages[0], FreeInkDisplay::HALF_REFRESH);
  display.syncRedRamFromFrameBuffer();
  assert(display.borrowSecondaryBuffer(nullptr) != nullptr);
  display.setSingleBufferFastDiff(true);
  for (int i = 1; i <= 3; ++i) show(pages[i], FreeInkDisplay::FAST_REFRESH);
  assert(display.returnSecondaryBuffer());
  display.setSingleBufferFastDiff(false);
  show(pages[4], FreeInkDisplay::FAST_REFRESH);
  show(pages[5], FreeInkDisplay::FAST_REFRESH);
  for (bool pingPong : {false, true}) assert(replaySsd1677(display._bus, pingPong).untrusted == 0);
  display.releaseBuffers();
  BoardConfig::ACTIVE.board = board;
}

// What the facade's legacy lends do to the X4's baseline, replayed as Witch Reader called them (its #1067 review,
// cases L1 to L4), with and without the host's workaround. The gray cleanup no longer writes a returned secondary
// into RED, so L1 holds by itself. The baseline resolver takes no FAST off a RED it does not know to be the glass, a
// borrow or a release first seeds RED from a secondary that holds the glass, and the host's seed no longer writes one
// that does not: L3 and L4 hold by themselves, as FASTs. A HALF remains where nothing could make RED current (a lend
// during a refresh, ping-pong off). L2's draw base still differs from the glass without the workaround: that case
// records today's result, not the contract.
static uint8_t* borrowScratch(FreeInkDisplay& display, uint8_t scribble) {
  size_t size = 0;
  uint8_t* lent = display.borrowSecondaryBuffer(&size);
  assert(lent != nullptr && size == 48000);
  std::memset(lent, scribble, size);  // the borrower's data
  return lent;
}

// L1 (#1067): a chapter build kept its last page on the glass (it went out dual-buffered after a popup). A glyph lend
// for the page's text AA returns the buffer seeded from the write buffer, which holds the popup frame. The pass's
// cleanup used to write that into RED, and the next FAST left the kept page's ink under the new one, ping-pong or not.
// It now takes no baseline from a secondary the facade cannot vouch for: the driver drops its claim and the next push
// is a clean one. The host's workaround (RED seeded and the write buffer made the frame on glass before the lend) no
// longer changes the result.
static void testKeptPageGrayLend() {
  const auto before = frame(101), shown = frame(102), popup = frame(103), kept = frame(104), next = frame(105);
  for (bool pingPong : {false, true}) {
    for (bool workaround : {false, true}) {
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      assert(x4.oldPlaneCurrent());
      x4.push(shown, FreeInkDisplay::FAST_REFRESH);
      assert(x4.oldPlaneCurrent() == pingPong);  // RED was loaded from `prev`
      x4.grayPass(shown);
      assert(x4.oldPlaneCurrent());  // the cleanup restored RED from the displayed secondary
      x4.display.syncWriteBufferFromActive();  // the popup is drawn over the frame on glass
      x4.pushAsync(popup);
      x4.push(kept, FreeInkDisplay::FAST_REFRESH);
      if (workaround) {
        assert(x4.display.displayedFrame() != nullptr);
        x4.display.syncRedRamFromFrameBuffer();
        assert(x4.oldPlaneCurrent());
        x4.display.syncWriteBufferFromActive();
      }
      borrowScratch(x4.display, 0x5A);
      assert(x4.display.returnSecondaryBuffer());
      x4.grayPass(kept);
      // No baseline from the returned secondary, workaround or not.
      assert(!x4.oldPlaneCurrent());
      x4.clear();
      x4.pushAsync(next);
      assert(x4.oldPlaneCurrent());
      expectBaseline(x4.replay(), next, false);
    }
  }
}

// L2 and L3 (Book Search): the list is on the glass and a chapter parse borrows the secondary with nothing synced. The
// return seeds it from the write buffer, a frame older than the glass, so a draw over what is shown starts from that
// frame (L2). The list's redraw then lends for a glyph miss, seeding RED from that buffer first; the FAST diffs the
// new list against the old frame (L3). The host's workaround is L1's, before the parse's lend. Now the parse's borrow
// seeds RED from the list, the glyph lend's seed leaves that plane alone, and the redraw is a FAST against the list.
static void testSearchParseLend() {
  const auto before = frame(111), list = frame(112), redrawn = frame(113);
  for (bool pingPong : {false, true}) {
    for (bool workaround : {false, true}) {
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      x4.push(list, FreeInkDisplay::FAST_REFRESH);
      if (workaround) {
        x4.display.syncRedRamFromFrameBuffer();
        assert(x4.oldPlaneCurrent());
        x4.display.syncWriteBufferFromActive();
      }
      borrowScratch(x4.display, 0x11);
      assert(x4.display.returnSecondaryBuffer());
      assert(x4.oldPlaneCurrent());  // the parse's lend seeded RED where it was behind
      x4.display.syncWriteBufferFromActive();  // an overlay's base
      const bool baseIsGlass = std::equal(list.begin(), list.end(), x4.display.getFrameBuffer());
      x4.clear();
      const unsigned red = writesOf(x4.display._bus, 0x26);
      x4.display.syncRedRamFromFrameBuffer();  // the glyph lend, mid-render
      assert(writesOf(x4.display._bus, 0x26) == red && x4.oldPlaneCurrent());  // the plane already holds the glass
      borrowScratch(x4.display, 0x22);
      x4.display.setSingleBufferFastDiff(true);
      x4.draw(redrawn);
      assert(x4.display.returnSecondaryBuffer());
      x4.display.setSingleBufferFastDiff(false);
      x4.display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
      assert(x4.oldPlaneCurrent());
      assert(baseIsGlass == workaround);
      const auto r = x4.replay();
      assert(r.lastDifferential);
      expectBaseline(r, redrawn, false);
    }
  }
}

// L4: a page went out dual-buffered (a pre-rendered page), then the next page's render lends the secondary before it
// draws (a glyph prewarm). A FAST left RED one frame behind unless ping-pong copied the frame in, and the return
// leaves no host copy of the glass: the lend seeds RED from the secondary first where RED is behind, so the next FAST
// diffs against the glass either way.
static void testLendAfterDualFast() {
  const auto before = frame(121), shown = frame(122), next = frame(123);
  for (bool pingPong : {false, true}) {
    X4Rig x4(pingPong);
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(shown, FreeInkDisplay::FAST_REFRESH);
    x4.clear();
    const unsigned red = writesOf(x4.display._bus, 0x26);
    borrowScratch(x4.display, 0x33);
    assert(writesOf(x4.display._bus, 0x26) - red == (pingPong ? 0u : 1u));
    assert(x4.display.returnSecondaryBuffer());
    assert(x4.oldPlaneCurrent());
    x4.pushAsync(next);
    assert(x4.oldPlaneCurrent());
    const auto r = x4.replay();
    assert(r.lastDifferential);
    expectBaseline(r, next, false);
  }
}

// The facade's tracking of the previous-frame plane through the operations the cases above do not reach.
static void testOldPlaneTracking() {
  const auto first = frame(141), second = frame(142);
  X4Rig x4;
  assert(!x4.oldPlaneCurrent());  // nothing of ours on the panel yet
  x4.push(first, FreeInkDisplay::HALF_REFRESH);
  x4.push(second, FreeInkDisplay::FAST_REFRESH);
  assert(!x4.oldPlaneCurrent());
  x4.display.syncRedRamFromFrameBuffer();  // seeded from the displayed secondary
  assert(x4.oldPlaneCurrent());
  // Released, a seed from the write buffer is the caller's word; a realloc leaves controller RAM alone.
  x4.push(first, FreeInkDisplay::FAST_REFRESH);
  x4.display.syncWriteBufferFromActive();
  assert(x4.display.releaseSecondaryBuffer());
  x4.display.syncRedRamFromFrameBuffer();
  assert(x4.oldPlaneCurrent());
  assert(x4.display.reallocSecondaryBuffer());
  assert(x4.oldPlaneCurrent());
  x4.push(second, FreeInkDisplay::FAST_REFRESH);  // the realloc's one-shot: no host frame, the driver syncs RED
  assert(x4.oldPlaneCurrent());
  x4.display.displayWindow(0, 0, 64, 8, false);  // not followed through a window
  assert(!x4.oldPlaneCurrent());
  x4.push(first, FreeInkDisplay::HALF_REFRESH);
  x4.display.setInverted(true);  // the next refresh crosses the polarity
  assert(!x4.oldPlaneCurrent());
  x4.push(second, FreeInkDisplay::FAST_REFRESH);  // taken as a HALF
  assert(x4.oldPlaneCurrent());
  x4.display.setInverted(false);
  x4.push(first, FreeInkDisplay::HALF_REFRESH);
  x4.display.deepSleep();
  assert(!x4.oldPlaneCurrent());
}

// Records what the facade hands the driver for a full-frame refresh, for a driver that says `model`.
class ModelDriver : public BwOnlyDriver {
 public:
  explicit ModelDriver(FastBaseline model) : _model(model) {}
  FastBaseline fastBaseline() const override { return _model; }
  void display(EpdBus&, const uint8_t*, const uint8_t* prevFrame, RefreshMode refreshMode, bool) override {
    mode = refreshMode;
    prev = prevFrame;
  }
  void seedPreviousFrame(EpdBus&, const uint8_t*) override { ++seeds; }
  RefreshMode mode = RefreshMode::Full;
  const uint8_t* prev = nullptr;
  unsigned seeds = 0;

 private:
  FastBaseline _model;
};

// One baseline decision per FAST, for a driver that says what it diffs against: the secondary while it is the frame on
// the glass, else (OldPlane) the controller's plane while that is, else a HALF. The fast-diff opt-in and the one-shot
// after a return no longer decide; a driver that says nothing keeps them.
static void testBaselineResolver() {
  const auto before = frame(211), shown = frame(212), next = frame(213);
  for (bool pingPong : {false, true}) {
    {  // Released after a seed: a FAST without the opt-in.
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      x4.push(shown, FreeInkDisplay::FAST_REFRESH);
      const unsigned red = writesOf(x4.display._bus, 0x26);
      x4.display.syncRedRamFromFrameBuffer();
      assert(writesOf(x4.display._bus, 0x26) - red == (pingPong ? 0u : 1u));
      x4.display.syncWriteBufferFromActive();
      assert(x4.display.releaseSecondaryBuffer());
      x4.push(next, FreeInkDisplay::FAST_REFRESH);
      const auto r = x4.replay();
      assert(r.lastDifferential);
      expectBaseline(r, next, false);
    }
    {  // Released straight after a FAST: the release seeds RED where it is behind, and FAST goes on.
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      x4.push(shown, FreeInkDisplay::FAST_REFRESH);
      x4.display.syncWriteBufferFromActive();
      const unsigned red = writesOf(x4.display._bus, 0x26);
      assert(x4.display.releaseSecondaryBuffer());
      assert(writesOf(x4.display._bus, 0x26) - red == (pingPong ? 0u : 1u));
      assert(x4.oldPlaneCurrent());
      x4.push(next, FreeInkDisplay::FAST_REFRESH);
      const auto r = x4.replay();
      assert(r.lastDifferential);
      expectBaseline(r, next, false);
    }
    {  // Released with the opt-in, no host copy of the glass to seed from, RED a FAST behind unless ping-pong: a lend
       // during the refresh does not wait for it to seed, and the return leaves a secondary nobody vouches for.
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      x4.draw(shown);
      x4.display.triggerDisplayAsync(FreeInkDisplay::FAST_REFRESH, false);
      assert(x4.display.isRefreshPending());
      const unsigned red = writesOf(x4.display._bus, 0x26);
      uint8_t* const lent = x4.display.borrowSecondaryBufferDuringRefresh(nullptr);
      assert(lent != nullptr);
      std::memset(lent, 0x44, 48000);
      x4.display.completeDisplay();
      assert(x4.display.returnSecondaryBuffer());
      x4.display.syncRedRamFromFrameBuffer();  // the caller's word for a secondary nobody vouches for: refused
      assert(writesOf(x4.display._bus, 0x26) == red);
      assert(x4.oldPlaneCurrent() == pingPong);
      x4.display.syncWriteBufferFromActive();
      assert(x4.display.releaseSecondaryBuffer());
      x4.display.setSingleBufferFastDiff(true);
      x4.push(next, FreeInkDisplay::FAST_REFRESH);
      const auto r = x4.replay();
      assert(r.lastDifferential == pingPong);
      expectBaseline(r, next, false);
    }
  }
  const BoardConfig::Board board = BoardConfig::ACTIVE.board;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  using Model = PanelDriver::FastBaseline;
  {  // Unstated: the X4 rules as they were.
    ModelDriver driver(Model::Unstated);
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Fast && driver.prev != nullptr);
    borrowScratch(display, 0x55);
    assert(display.returnSecondaryBuffer());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Fast && driver.prev == nullptr);  // the one-shot
    assert(display.releaseSecondaryBuffer());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Half);
    display.setSingleBufferFastDiff(true);
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Fast && driver.prev == nullptr);
    display.releaseBuffers();
  }
  {  // HostFrame: the secondary while it is the frame on the glass, never a plane.
    ModelDriver driver(Model::HostFrame);
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Half);  // nothing of ours on the glass yet
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    // The frame before, which the swap then made the write buffer.
    assert(driver.mode == RefreshMode::Fast && driver.prev != nullptr && driver.prev == display.frameBuffer);
    borrowScratch(display, 0x66);
    assert(display.returnSecondaryBuffer());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Half);
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Fast && driver.prev != nullptr);  // the HALF made the secondary the frame
    display.displayBuffer(FreeInkDisplay::HALF_REFRESH, false);
    borrowScratch(display, 0x67);
    assert(display.returnSecondaryBuffer());
    assert(display.oldPlaneCurrent());  // after a HALF, for a controller that had such a plane
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Half);  // this one has none
    assert(display.releaseSecondaryBuffer());
    display.setSingleBufferFastDiff(true);
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(driver.mode == RefreshMode::Half);
    display.releaseBuffers();
  }
  BoardConfig::ACTIVE.board = board;
}

// Before the secondary goes, the frame on the glass goes into the previous-frame plane where it is behind and a FAST
// would read it: at a borrow, a lend and a release for a driver that says OldPlane; at a lend only, as before S5, for
// one on the X4's boards that says nothing; never for one whose FAST takes the host frame. The caller's seed
// (syncRedRamFromFrameBuffer()) writes for a driver that says OldPlane only where it makes the plane current.
static void testSeedFollowsModel() {
  const BoardConfig::Board board = BoardConfig::ACTIVE.board;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  using Model = PanelDriver::FastBaseline;
  struct Seeds {
    Model model;
    unsigned borrow, callerAfterReturn, lend, release;
  };
  for (const Seeds expected : {Seeds{Model::OldPlane, 1, 0, 1, 1}, Seeds{Model::Unstated, 0, 1, 1, 0},
                               Seeds{Model::HostFrame, 0, 1, 0, 0}}) {
    ModelDriver driver(expected.model);
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    const auto planeBehind = [&]() {  // the secondary the frame on the glass, the plane the frame before
      display.displayBuffer(FreeInkDisplay::HALF_REFRESH, false);
      display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
      assert(display.displayedFrame() != nullptr && !display.oldPlaneCurrent());
      return driver.seeds;
    };
    unsigned seeds = planeBehind();
    borrowScratch(display, 0x12);
    assert(driver.seeds - seeds == expected.borrow);
    assert(display.returnSecondaryBuffer());
    seeds = driver.seeds;
    display.syncRedRamFromFrameBuffer();  // OldPlane: refused, the plane is current; else the caller's word, as before
    assert(driver.seeds - seeds == expected.callerAfterReturn);
    seeds = planeBehind();
    assert(display.lendScratch(FreeInkDisplay::LendKeeps::DisplayedFrame, nullptr) != nullptr);
    assert(driver.seeds - seeds == expected.lend);
    assert(display.endScratchLend(FreeInkDisplay::WriteBufferHolds::Unknown));
    seeds = planeBehind();
    assert(display.releaseSecondaryBuffer());
    assert(driver.seeds - seeds == expected.release);
    display.releaseBuffers();
  }
  BoardConfig::ACTIVE.board = board;
}

// The one-shot armed by a realloc or a lend's return makes the next FAST diff against the controller's plane. Deep
// sleep loses that plane (FreeInkDisplay::deepSleep()), so the first FAST after a wake takes the host's frame, as after
// a boot.
static void testDeepSleepDropsOneShot() {
  const BoardConfig::Board board = BoardConfig::ACTIVE.board;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  ModelDriver driver(PanelDriver::FastBaseline::Unstated);
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  display.displayBuffer(FreeInkDisplay::HALF_REFRESH, false);
  for (bool lend : {false, true}) {
    if (lend) {
      borrowScratch(display, 0x31);
      assert(display.returnSecondaryBuffer());
    } else {
      assert(display.releaseSecondaryBuffer());
      assert(display.reallocSecondaryBuffer());
    }
    display.deepSleep();
    display.begin();
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    // The frame before, which the swap then made the write buffer.
    assert(driver.mode == RefreshMode::Fast);
    assert(driver.prev != nullptr && driver.prev == display.frameBuffer);
  }
  display.releaseBuffers();
  BoardConfig::ACTIVE.board = board;
}

// A secondary back from a legacy lend holds whatever the write buffer held. The gray pass's cleanup never hands it to
// the driver as the frame on the glass: the driver gets no baseline and resyncs on the next push, and the write buffer
// still takes the secondary's frame, not the plane the pass left there. Nor does a later lend seed RED from it.
static void testReturnedSecondaryNotFrame() {
  const auto before = frame(191), shown = frame(192), next = frame(193);
  const auto lendAndReturn = [&](X4Rig& x4) {
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(shown, FreeInkDisplay::FAST_REFRESH);
    borrowScratch(x4.display, 0x77);
    assert(x4.display.returnSecondaryBuffer());
    assert(x4.display.displayedFrame() == nullptr);
    assert(std::equal(before.begin(), before.end(), x4.display.frameBufferActive));  // the write buffer's frame
  };
  for (bool pingPong : {false, true}) {
    X4Rig x4(pingPong);
    lendAndReturn(x4);
    uint8_t* const fb = x4.display.getFrameBuffer();
    std::memset(fb, 0x55, 48000);
    x4.display.copyGrayscaleLsbBuffers(fb);
    std::memset(fb, 0xAA, 48000);
    x4.display.copyGrayscaleMsbBuffers(fb);
    x4.display.displayGrayBuffer(false);
    const unsigned red = writesOf(x4.display._bus, 0x26);
    x4.display.cleanupGrayscaleWithPreviousBuffer();
    assert(writesOf(x4.display._bus, 0x26) == red);
    assert(!x4.oldPlaneCurrent());
    assert(std::equal(before.begin(), before.end(), fb));
    x4.clear();
    x4.pushAsync(next);
    assert(x4.oldPlaneCurrent());
    expectBaseline(x4.replay(), next, false);
  }
  using Keeps = FreeInkDisplay::LendKeeps;
  for (Keeps keeps : {Keeps::DisplayedFrame, Keeps::WriteBuffer}) {  // No seed from it, though RED holds a gray plane.
    X4Rig x4;
    lendAndReturn(x4);
    x4.grayPass(shown);
    assert(!x4.oldPlaneCurrent());
    const unsigned red = writesOf(x4.display._bus, 0x26);
    assert(x4.display.lendScratch(keeps, nullptr) != nullptr);
    assert(writesOf(x4.display._bus, 0x26) == red && !x4.oldPlaneCurrent());
    assert(x4.display.endScratchLend(FreeInkDisplay::WriteBufferHolds::Unknown));
  }
}

// A call that changes nothing (a return with nothing lent, a realloc of a present secondary, a refused borrow or release)
// forgets nothing: the secondary, or a keep-lend's framebuffer, stays the frame on the glass. Witch Reader's network
// trim returns unconditionally, then seeds RED and releases: a forgotten frame left the seeded plane flagged stale, and
// what the tracking enables (a keep-lend, the one-pass mask) off.
static void testNoOpCallsKeepFrame() {
  const auto before = frame(201), shown = frame(202), next = frame(203);
  {
    X4Rig x4;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(shown, FreeInkDisplay::FAST_REFRESH);
    assert(!x4.oldPlaneCurrent());
    assert(!x4.display.returnSecondaryBuffer());
    assert(x4.display.reallocSecondaryBuffer());
    assert(x4.display.displayedFrame() != nullptr);
    x4.display.syncRedRamFromFrameBuffer();
    assert(x4.oldPlaneCurrent());
    assert(x4.display.releaseSecondaryBuffer());
    assert(!x4.display.releaseSecondaryBuffer() && x4.display.borrowSecondaryBuffer(nullptr) == nullptr);
    x4.display.setSingleBufferFastDiff(true);
    x4.push(next, FreeInkDisplay::FAST_REFRESH);
    expectBaseline(x4.replay(), next, false);
  }
  {  // Refused while a keep-lend is out: the caller's word is still taken at its end.
    X4Rig x4;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(shown, FreeInkDisplay::FAST_REFRESH);
    assert(x4.display.lendScratch(FreeInkDisplay::LendKeeps::DisplayedFrame, nullptr) != nullptr);
    assert(x4.display.borrowSecondaryBuffer(nullptr) == nullptr);
    assert(!x4.display.releaseSecondaryBuffer() && !x4.display.reallocSecondaryBuffer());
    assert(x4.display.endScratchLend(FreeInkDisplay::WriteBufferHolds::DisplayedFrame));
    const uint8_t* const displayed = x4.display.displayedFrame();
    assert(displayed != nullptr && std::equal(shown.begin(), shown.end(), displayed));
  }
}

// The lend that says what it keeps (lendScratch, endScratchLend), on L1, L3 and L4's call sequences above: the baseline
// holds with ping-pong on and off, and the host does nothing but state its intent. The plane takes the frame on the
// glass at the lend only where the facade does not know it to hold that frame.
using Keeps = FreeInkDisplay::LendKeeps;
using Holds = FreeInkDisplay::WriteBufferHolds;

static unsigned planeWrites(const EpdBus& bus) { return writesOf(bus, 0x24) + writesOf(bus, 0x26); }

static void testScratchLendKeptPage() {
  const auto before = frame(151), shown = frame(152), popup = frame(153), kept = frame(154), next = frame(155);
  for (bool pingPong : {false, true}) {
    X4Rig x4(pingPong);
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(shown, FreeInkDisplay::FAST_REFRESH);
    x4.grayPass(shown);
    x4.display.syncWriteBufferFromActive();
    x4.pushAsync(popup);
    x4.push(kept, FreeInkDisplay::FAST_REFRESH);
    assert(x4.oldPlaneCurrent() == pingPong);
    uint8_t* const writeBuffer = x4.display.getFrameBuffer();
    uint8_t* const secondary = x4.display.frameBufferActive;
    const unsigned red = writesOf(x4.display._bus, 0x26), bw = writesOf(x4.display._bus, 0x24);
    size_t size = 0;
    uint8_t* const lent = x4.display.lendScratch(Keeps::DisplayedFrame, &size);
    // The write buffer's block is lent and the page on the glass is the framebuffer; RED took the page only where it
    // did not hold it.
    assert(lent == writeBuffer && size == 48000 && x4.display.getFrameBuffer() == secondary);
    assert(std::equal(kept.begin(), kept.end(), x4.display.getFrameBuffer()));
    assert(writesOf(x4.display._bus, 0x26) == red + (pingPong ? 0 : 1) && writesOf(x4.display._bus, 0x24) == bw);
    assert(x4.oldPlaneCurrent());
    assert(x4.display.lendScratch(Keeps::DisplayedFrame, nullptr) == nullptr);  // one lend at a time
    std::memset(lent, 0x5A, size);
    assert(x4.display.endScratchLend(Holds::DisplayedFrame));
    assert(!x4.display.endScratchLend(Holds::DisplayedFrame));  // nothing lent
    const uint8_t* const displayed = x4.display.displayedFrame();
    assert(displayed != nullptr && std::equal(kept.begin(), kept.end(), displayed));
    x4.grayPass(kept);
    assert(x4.oldPlaneCurrent());  // the cleanup restored RED from the tracked secondary
    x4.clear();
    const unsigned planes = planeWrites(x4.display._bus);
    x4.pushAsync(next);
    assert(planeWrites(x4.display._bus) == planes + 2);  // RED from the secondary, then the frame
    expectBaseline(x4.replay(), next, false);
  }
}

static void testScratchLendSearch() {
  const auto before = frame(161), list = frame(162), redrawn = frame(163);
  for (bool pingPong : {false, true}) {
    X4Rig x4(pingPong);
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(list, FreeInkDisplay::FAST_REFRESH);
    // The chapter parse: the list stays on the glass.
    std::memset(x4.display.lendScratch(Keeps::DisplayedFrame, nullptr), 0x11, 48000);
    assert(x4.display.endScratchLend(Holds::DisplayedFrame));
    // A draw over what is shown starts from the list (L2).
    const uint8_t* const displayed = x4.display.displayedFrame();
    assert(displayed != nullptr && std::equal(list.begin(), list.end(), displayed));
    // The redraw lends for a glyph miss mid-render: the write buffer holds the frame being drawn, and keeps it.
    x4.clear();
    uint8_t* const drawing = x4.display.getFrameBuffer();
    std::memset(x4.display.lendScratch(Keeps::WriteBuffer, nullptr), 0x22, 48000);
    assert(x4.display.getFrameBuffer() == drawing);
    x4.draw(redrawn);
    assert(x4.display.endScratchLend(Holds::Unknown));
    assert(x4.display.displayedFrame() == nullptr);
    x4.display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    expectBaseline(x4.replay(), redrawn, false);
  }
}

// L4: the prewarm lend before the next page's draw. Ended with the frame on the glass, the next FAST diffs against the
// secondary; drawn into while lent, it diffs against RED, which the lend kept current.
static void testScratchLendPrewarm() {
  const auto before = frame(171), shown = frame(172), next = frame(173);
  for (bool pingPong : {false, true}) {
    for (bool drawnInLend : {false, true}) {
      X4Rig x4(pingPong);
      x4.push(before, FreeInkDisplay::HALF_REFRESH);
      x4.push(shown, FreeInkDisplay::FAST_REFRESH);
      std::memset(x4.display.lendScratch(Keeps::DisplayedFrame, nullptr), 0x33, 48000);
      if (drawnInLend) x4.clear();
      assert(x4.display.endScratchLend(drawnInLend ? Holds::Unknown : Holds::DisplayedFrame));
      assert((x4.display.displayedFrame() != nullptr) == !drawnInLend);
      x4.clear();
      const unsigned planes = planeWrites(x4.display._bus);
      x4.pushAsync(next);
      // Without a host frame the driver writes BW, then BW and RED again after the waveform.
      assert(planeWrites(x4.display._bus) == planes + (drawnInLend ? 3 : 2));
      expectBaseline(x4.replay(), next, false);
    }
  }
}

// When the facade takes the caller's word at the end of a lend, and what each lend lends.
static void testScratchLendStatements() {
  const auto first = frame(181), second = frame(182), popup = frame(183);
  const auto keepLend = [](X4Rig& x4) { assert(x4.display.lendScratch(Keeps::DisplayedFrame, nullptr) != nullptr); };
  const auto shownAfterEnd = [](X4Rig& x4, const Bytes& page) {
    assert(x4.display.endScratchLend(Holds::DisplayedFrame));
    const uint8_t* const displayed = x4.display.displayedFrame();
    return displayed != nullptr && std::equal(page.begin(), page.end(), displayed);
  };
  {  // A full-frame push while lent leaves the framebuffer as the frame on the glass.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.push(second, FreeInkDisplay::FAST_REFRESH);
    keepLend(x4);
    x4.push(popup, FreeInkDisplay::HALF_REFRESH);
    assert(shownAfterEnd(x4, popup));
  }
  {  // A window refresh while lent changes the glass beside the framebuffer: the word is refused, the bytes unchanged.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    keepLend(x4);
    x4.display.displayWindow(0, 0, 64, 8, false);
    assert(!shownAfterEnd(x4, first) && x4.display.displayedFrame() == nullptr);
  }
  {  // So does an inversion.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    keepLend(x4);
    x4.display.setInverted(true);
    assert(!shownAfterEnd(x4, first));
  }
#if FREEINK_CHECK_LEND_STATEMENTS
  for (bool pushed : {false, true}) {  // Drawn into since the lend or the last push: the digest refuses the word.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.push(second, FreeInkDisplay::FAST_REFRESH);
    keepLend(x4);
    if (pushed) x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.draw(popup);
    assert(!shownAfterEnd(x4, popup) && x4.display._redBaselineAuthoritative);
    x4.display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);  // against RED, which the lend kept current
    expectBaseline(x4.replay(), popup, false);
  }
#endif
  {  // With no known frame on the glass (after a legacy return), DisplayedFrame lends the secondary.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    borrowScratch(x4.display, 0x44);
    assert(x4.display.returnSecondaryBuffer());
    uint8_t* const writeBuffer = x4.display.getFrameBuffer();
    uint8_t* const secondary = x4.display.frameBufferActive;
    assert(x4.display.lendScratch(Keeps::DisplayedFrame, nullptr) == secondary);
    assert(x4.display.getFrameBuffer() == writeBuffer);
    assert(!shownAfterEnd(x4, first));
  }
  {  // WriteBuffer lends the secondary and leaves the frame being drawn where it is; Unknown is the legacy return.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.push(second, FreeInkDisplay::FAST_REFRESH);
    x4.draw(popup);
    uint8_t* const writeBuffer = x4.display.getFrameBuffer();
    uint8_t* const secondary = x4.display.frameBufferActive;
    assert(x4.display.lendScratch(Keeps::WriteBuffer, nullptr) == secondary);
    assert(x4.display.getFrameBuffer() == writeBuffer && std::equal(popup.begin(), popup.end(), writeBuffer));
    assert(x4.display.endScratchLend(Holds::Unknown));
    assert(x4.display.displayedFrame() == nullptr && x4.display._redBaselineAuthoritative);
  }
  {  // A legacy borrow takes the word only after a push; returnSecondaryBuffer() ends a keep-lend as it always did.
    X4Rig x4;
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.push(second, FreeInkDisplay::FAST_REFRESH);
    borrowScratch(x4.display, 0x55);
    assert(!shownAfterEnd(x4, second));
    borrowScratch(x4.display, 0x66);
    x4.push(popup, FreeInkDisplay::HALF_REFRESH);
    assert(shownAfterEnd(x4, popup));
    keepLend(x4);
    assert(x4.display.returnSecondaryBuffer());
    assert(x4.display.displayedFrame() == nullptr && x4.display._redBaselineAuthoritative);
  }
  for (bool pingPong : {false, true}) {  // A refresh in flight goes on, unless RED has to take the frame first.
    X4Rig x4(pingPong);
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.draw(second);
    x4.display.triggerDisplayAsync(FreeInkDisplay::FAST_REFRESH, false);
    assert(x4.display.isRefreshPending());
    keepLend(x4);
    assert(x4.display.isRefreshPending() == pingPong);
    x4.display.completeDisplay();
    assert(shownAfterEnd(x4, second));
    x4.clear();
    x4.pushAsync(first);
    expectBaseline(x4.replay(), first, false);
  }
  {  // Inverted output: RED takes the frame in the panel's polarity.
    X4Rig x4;
    x4.display.setInverted(true);
    x4.push(first, FreeInkDisplay::HALF_REFRESH);
    x4.push(second, FreeInkDisplay::FAST_REFRESH);
    assert(!x4.oldPlaneCurrent());
    keepLend(x4);
    assert(x4.oldPlaneCurrent());  // RED is the inverted page the panel was sent
    assert(shownAfterEnd(x4, second));
  }
}
#endif

// The overlay base (refactor step S6, invariant I4): restoreDisplayedFrame() gives the write buffer the frame on the
// glass where the facade tracks it, and everywhere else says no and changes nothing, so the caller redraws. L2's
// sequence is one of those: a lend returned without a word leaves the secondary holding the write buffer's frame,
// which syncWriteBufferFromActive() still copies as the base.
static void testRestoreDisplayedFrame() {
  const auto before = frame(211), shown = frame(212), next = frame(213), drawn = frame(214);
  X4Rig x4;
  FreeInkDisplay& display = x4.display;
  const auto writeBufferIs = [&display](const Bytes& f) {
    return std::equal(f.begin(), f.end(), display.getFrameBuffer());
  };
  const auto restored = [&](const Bytes& f) {
    const size_t writes = display._bus.writes.size();
    return display.restoreDisplayedFrame() && writeBufferIs(f) && display._bus.writes.size() == writes;
  };
  // No: the write buffer keeps what the host drew last, and nothing goes to the panel.
  const auto refused = [&]() {
    x4.draw(drawn);
    const size_t writes = display._bus.writes.size();
    return !display.restoreDisplayedFrame() && writeBufferIs(drawn) && display._bus.writes.size() == writes;
  };
  assert(refused());  // nothing of ours on the glass yet
  x4.push(before, FreeInkDisplay::HALF_REFRESH);
  x4.push(shown, FreeInkDisplay::FAST_REFRESH);
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(refused());  // no second buffer to keep the frame in
#else
  assert(writeBufferIs(before));  // the swap left the frame before
  assert(restored(shown));

  // L2: Book Search's chapter parse lends without a word and returns.
  borrowScratch(display, 0x11);
  assert(refused());  // lent
  assert(display.returnSecondaryBuffer());
  assert(refused());
  display.syncWriteBufferFromActive();
  assert(writeBufferIs(drawn) && !writeBufferIs(shown));  // the old call's base: the return's seed, not the glass
  x4.push(next, FreeInkDisplay::FAST_REFRESH);
  assert(restored(next));

  // Released, then back: nothing vouches for the realloc's seed until a push.
  assert(display.releaseSecondaryBuffer());
  assert(refused());
  assert(display.reallocSecondaryBuffer());
  assert(refused());
  x4.push(shown, FreeInkDisplay::FAST_REFRESH);
  assert(restored(shown));

  // A keep-lend: the framebuffer stays the frame on the glass, but a draw into it would go unseen, so no while lent.
  // The word at its end makes the secondary the frame again.
  assert(display.lendScratch(FreeInkDisplay::LendKeeps::DisplayedFrame, nullptr) != nullptr);
  assert(writeBufferIs(shown) && !display.restoreDisplayedFrame() && writeBufferIs(shown));
  assert(display.endScratchLend(FreeInkDisplay::WriteBufferHolds::DisplayedFrame));
  x4.draw(drawn);
  assert(restored(shown));

  // A text-AA pass leaves the page it painted over as the frame, as before.
  x4.push(next, FreeInkDisplay::FAST_REFRESH);
  x4.grayPass(next);
  assert(restored(next));

  // An inversion: the glass keeps the old polarity until the next push, and then the frame is the page as drawn.
  display.setInverted(true);
  assert(refused());
  x4.push(shown, FreeInkDisplay::HALF_REFRESH);
  assert(restored(shown));
  display.setInverted(false);
#endif
}

#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
// One buffer: an async FAST hands the driver its shadow as the previous frame, and the SSD1677 leaves RED holding that
// frame; a blocking FAST after two async ones has no host frame and RED one frame behind. Ping-pong keeps RED current
// and the FAST diffs against it; without it the facade knows RED is stale and takes a HALF.
static void testSingleBufferAsyncBaseline() {
  const auto before = frame(131), first = frame(132), second = frame(133), third = frame(134);
  for (bool pingPong : {false, true}) {
    X4Rig x4(pingPong);
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.pushAsync(first);
    assert(x4.oldPlaneCurrent());  // no shadow yet: no host frame, the driver synced RED
    x4.pushAsync(second);
    assert(x4.oldPlaneCurrent() == pingPong);  // handed the shadow, RED keeps `first`
    x4.push(third, FreeInkDisplay::FAST_REFRESH);
    assert(x4.oldPlaneCurrent());
    const auto r = x4.replay();
    assert(r.lastDifferential == pingPong);
    expectBaseline(r, third, false);
  }
}
#endif

// The controller keeps RED (ping-pong read back on, trusted: FastBaseline::OldPlaneKept). The host writes only the new
// frame, keeps nothing for the panel's sake, and treats the X4 as the X3. On a panel that swaps the planes after each
// mode-2 update, as the X4 on the camera stand did, the baseline holds through the paths a reader takes; on one that
// does not, it breaks at the second FAST: the fault the stand had to be able to show before the trust could ship.
static unsigned planesWritten(const EpdBus& bus) { return writesOf(bus, 0x24) + writesOf(bus, 0x26); }

static void testTrustRamPingPong() {
  const auto before = frame(171), a = frame(172), b = frame(173), c = frame(174), d = frame(175);
  {  // Nothing to trust: ping-pong reads off.
    X4Rig x4(false, true);
    assert(!x4.display.ramPingPongOn());
    assert(!x4.display.setTrustRamPingPong(true));
    assert(!x4.display.trustsRamPingPong() && x4.display.fastRefreshNeedsHostFrame());
  }
#if FREEINK_PLANE_DIAGNOSTICS
  {  // The host has no controller to read or set.
    X4Rig x4(true, true);
    assert(x4.display.ramPingPongOn());
    assert(!x4.display.setRamPingPong(false) && x4.display.ramPingPongOn());
    const auto never = [](void*, const uint8_t*, uint16_t) { assert(false); };
    assert(!x4.display.readControllerPlane(true, never, nullptr));
  }
#endif
  for (bool works : {true, false}) {
    X4Rig x4(true, true);
    EpdBus& bus = x4.display._bus;
    assert(x4.display.trustsRamPingPong() && !x4.display.fastRefreshNeedsHostFrame());
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    unsigned planes = planesWritten(bus);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    assert(planesWritten(bus) == planes + 1);  // the new frame, though the secondary holds the glass, and nothing after
    planes = planesWritten(bus);
    x4.pushAsync(b);
    assert(planesWritten(bus) == planes + 1);
    const Bytes* last = &b;
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
    // A build releases the secondary: the FAST stays a FAST with no host frame, as on the X3.
    assert(x4.display.releaseSecondaryBuffer());
    planes = planesWritten(bus);
    x4.push(c, FreeInkDisplay::FAST_REFRESH);
    assert(planesWritten(bus) == planes + 1 && replaySsd1677(bus, works).lastDifferential);
    assert(x4.display.reallocSecondaryBuffer());
    x4.push(d, FreeInkDisplay::FAST_REFRESH);
    // A lend and its return, then a text-AA pass and its cleanup.
    borrowScratch(x4.display, 0x44);
    assert(x4.display.returnSecondaryBuffer());
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    x4.grayPass(a);
    x4.push(c, FreeInkDisplay::FAST_REFRESH);
    last = &c;
#endif
    const Ssd1677Replay r = replaySsd1677(bus, works);
    if (works)
      expectBaseline(r, *last, false);
    else
      assert(r.untrusted > 0);
  }
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  {  // The facade does not know the plane current (an aborted post-refresh): the secondary loads it, once.
    X4Rig x4(true, true);
    EpdBus& bus = x4.display._bus;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    x4.display.abortPostRefresh();
    assert(!x4.oldPlaneCurrent());
    const unsigned red = writesOf(bus, 0x26);
    x4.push(b, FreeInkDisplay::FAST_REFRESH);
    assert(writesOf(bus, 0x26) == red + 1 && x4.oldPlaneCurrent());
    x4.push(c, FreeInkDisplay::FAST_REFRESH);
    assert(writesOf(bus, 0x26) == red + 1);  // the controller keeps it again from then on
    expectBaseline(x4.replay(), c, false);
  }
  {  // A window: BW holds the frame before the one on the glass, so the whole frame goes out, with no host frame.
    X4Rig x4(true, true);
    EpdBus& bus = x4.display._bus;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    Bytes patched = a;
    for (unsigned row = 40; row < 140; ++row)
      for (unsigned col = 10; col < 30; ++col) patched[row * 100 + col] = uint8_t(~patched[row * 100 + col]);
    const unsigned red = writesOf(bus, 0x26), bw = writesOf(bus, 0x24);
    x4.draw(patched);
    x4.display.displayWindow(80, 40, 160, 100, false);
    const Ssd1677Replay r = x4.replay();
    assert(r.untrusted == 0 && r.glass == patched && r.lastDifferential);
    assert(writesOf(bus, 0x26) == red && writesOf(bus, 0x24) == bw + 1);
    assert(x4.oldPlaneCurrent());
  }
#endif
  {  // Switched off, or ping-pong read off since: the host frame is back, as before the trust.
    X4Rig x4(true, true);
    EpdBus& bus = x4.display._bus;
    x4.driver._ramPingPong = false;  // as setRamPingPong(false) reads back
    assert(!x4.display.trustsRamPingPong() && x4.display.fastRefreshNeedsHostFrame());
    x4.driver._ramPingPong = true;
    assert(x4.display.trustsRamPingPong());
    assert(!x4.display.setTrustRamPingPong(false) && x4.display.fastRefreshNeedsHostFrame());
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    const unsigned planes = planesWritten(bus);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    assert(planesWritten(bus) > planes + 1);  // RED from the host frame, or synced after the waveform
    expectBaseline(x4.replay(), a, false);
  }
#if FREEINK_PLANE_DIAGNOSTICS
  {  // The fault the camera test needs: trusted with ping-pong off, nothing keeps RED, and the second FAST diffs
     // against the frame before.
    X4Rig x4(false, true);
    assert(x4.display.setTrustEvenIfOff(true));
    assert(x4.display.trustsRamPingPong() && !x4.display.fastRefreshNeedsHostFrame());
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    x4.push(b, FreeInkDisplay::FAST_REFRESH);
    assert(x4.replay().untrusted > 0);
    assert(x4.display.setTrustEvenIfOff(false) && !x4.display.trustsRamPingPong());
  }
#endif
}

// Witch Reader's Sunlight Fading Fix powers the panel down after every refresh. On the X4 that is a power-off after
// the FAST (0xFC keeps the rails up), when ping-pong has left B/W holding an older frame than RED, and it puts the
// planes back in their first order (replaySsd1677()). The driver gives B/W the frame on the glass first; without that
// every later FAST compared against the plane nobody wrote since the HALF (Witch Reader #1115).
static void testPowerDownAfterKeptFast() {
  const auto before = frame(181), a = frame(182), b = frame(183), c = frame(184), d = frame(185), e = frame(186);
  for (bool trust : {true, false}) {
    X4Rig x4(true, trust);
    EpdBus& bus = x4.display._bus;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    unsigned planes = planesWritten(bus);
    x4.push(b, FreeInkDisplay::FAST_REFRESH, /*turnOff=*/true);
    if (trust) assert(planesWritten(bus) == planes + 2);  // the new frame, then B/W again before the power-down
    x4.push(c, FreeInkDisplay::FAST_REFRESH, true);
    x4.pushAsync(d, true);
    x4.push(e, FreeInkDisplay::FAST_REFRESH, true);
    assert(x4.display.fastRefreshNeedsHostFrame() == !trust);
    const Ssd1677Replay r = x4.replay();
    assert(r.lastDifferential);
    expectBaseline(r, e, false);
    // Without the power-down again: the controller keeps RED from the planes it was left, one plane a FAST.
    planes = planesWritten(bus);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    if (trust) assert(planesWritten(bus) == planes + 1);
    expectBaseline(x4.replay(), a, false);
  }
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  for (bool trust : {true, false}) {
    // A lend between two such FASTs: the plane is taken to follow the refresh, so the lend loads nothing (release
    // 2.57's case, where a book or a footnote was left). A two-pass gray page, and a power-off the host asks for
    // between two frames with the rails still up.
    X4Rig x4(true, trust);
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    x4.push(a, FreeInkDisplay::FAST_REFRESH, true);
    borrowScratch(x4.display, 0x44);
    x4.push(b, FreeInkDisplay::FAST_REFRESH, true);
    x4.display.returnSecondaryBuffer();
    x4.push(c, FreeInkDisplay::FAST_REFRESH, true);
    expectBaseline(x4.replay(), c, false);
    x4.push(d, FreeInkDisplay::FAST_REFRESH, true);
    x4.grayPass(d, true);
    x4.push(e, FreeInkDisplay::FAST_REFRESH, true);
    x4.push(a, FreeInkDisplay::FAST_REFRESH);
    expectBaseline(x4.replay(), a, false);
    x4.display.powerOffBetweenFrames();
    x4.push(b, FreeInkDisplay::FAST_REFRESH);
    expectBaseline(x4.replay(), b, false);
  }
  {  // Released secondary: the FASTs have no host frame either way.
    X4Rig x4(true, true);
    EpdBus& bus = x4.display._bus;
    x4.push(before, FreeInkDisplay::HALF_REFRESH);
    assert(x4.display.releaseSecondaryBuffer());
    x4.push(a, FreeInkDisplay::FAST_REFRESH, true);
    x4.pushAsync(b, true);
    x4.push(c, FreeInkDisplay::FAST_REFRESH, true);
    expectBaseline(x4.replay(), c, false);
    assert(x4.display.reallocSecondaryBuffer());
  }
#endif
}

// A power-off between frames on a panel with RAM ping-pong on that the driver never read: only the X4 reads it, not the
// X4 Pro, the X4 Classic or the Sticky. A FAST swapped the planes, a seed then made RED the glass, and the power-down
// puts the planes back in their first order (replaySsd1677()): with two buffers RED then holds the frame before. The
// facade cannot see the swap, so it forgets the plane in either mode, and a FAST with no host frame does not diff
// against it.
static void testIdlePowerOffUnreadPingPong() {
  const auto before = frame(191), shown = frame(192), next = frame(193);
  X4Rig x4;            // the driver takes ping-pong as off, as on every board but the X4
  x4.pingPong = true;  // and the panel has it on
  x4.push(before, FreeInkDisplay::HALF_REFRESH);
  x4.push(shown, FreeInkDisplay::FAST_REFRESH);
  x4.display.syncRedRamFromFrameBuffer();
  assert(x4.oldPlaneCurrent());
  x4.display.powerOffBetweenFrames();
  assert(!x4.oldPlaneCurrent());
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(x4.display.releaseSecondaryBuffer());  // the next FAST has no host frame
  x4.push(next, FreeInkDisplay::FAST_REFRESH);
  expectBaseline(x4.replay(), next, false);
  assert(x4.display.reallocSecondaryBuffer());
#endif
}

// Upstream's bounds test for the facade's windowed gray update, on a driver that offers one: this fork's
// UC8179 keeps its single push and does not take upstream's window update (resync 2026-11-27).
class WindowDriver : public BwOnlyDriver {
 public:
  bool canUpdateGrayscaleWindow() const override { return true; }
  bool displayGrayscaleWindow(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) override {
    ++windows;
    return true;
  }
  int windows = 0;
};

static void testGrayscaleWindowBounds() {
  WindowDriver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  assert(display.canUpdateGrayscaleWindow());

  display._bus.clear();
  assert(!display.displayGrayscaleWindow(0, 0, 0, 1));
  assert(!display.displayGrayscaleWindow(0, 0, 1, 0));
  assert(!display.displayGrayscaleWindow(display.getDisplayWidth(), 0, 1, 1));
  assert(!display.displayGrayscaleWindow(0, display.getDisplayHeight(), 1, 1));
  assert(!display.displayGrayscaleWindow(1, 0, UINT16_MAX, 1));
  assert(!display.displayGrayscaleWindow(0, 1, 1, UINT16_MAX));
  assert(display._bus.writes.empty() && driver.windows == 0);
  assert(display.displayGrayscaleWindow(0, 0, 1, 1) && driver.windows == 1);
  display.releaseBuffers();
}

static void testOnePage() {
  BoardConfig::ACTIVE.board = BoardConfig::Board::OnePage;
  auto& driver = static_cast<Ssd1677Driver&>(ssd1677Driver());
  EpdBus bus;
  driver.begin(bus);
  assert(lastPlane(bus, 0x0C) == Bytes({0xAE, 0xC7, 0xC3, 0xC0, 0x80}));
  assert(lastRegister(bus, 0x3C) == 0x01);
  const auto bw = frame(42), next = frame(67);
  // Quick Resume can paint first with sunlight compensation already enabled.
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0xD7);
  assert(!driver._isScreenOn);
  bus.clear();
  driver.display(bus, next.data(), nullptr, RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0x03);
  assert(!driver._isScreenOn);
  driver.begin(bus);
  // A cold paint clears the old screen; warm turns use Osptek's 0xFC.
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xD4);
  assert(lastRegister(bus, 0x1A) == 0x5A);
  bus.clear();
  driver.display(bus, next.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xFC);
  assert(lastPlane(bus, 0x26) == next);
  assert(driver._isScreenOn);
  for (auto mode : {RefreshMode::Half, RefreshMode::Full}) {
    bus.clear();
    driver.display(bus, bw.data(), nullptr, mode, false);
    assert(lastRegister(bus, 0x22) == (mode == RefreshMode::Half ? 0xD4 : 0x34));
  }
  // The partial sequence keeps power on; sunlight compensation powers off separately.
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0x03);
  assert(!driver._isScreenOn);
  assert(std::count_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x20; }) == 2);
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0x03);
  assert(!driver._isScreenOn);
  // Keep the facade's deferred-refresh and grayscale cleanup contracts.
  bus.clear();
  driver.displayStart(bus, next.data(), bw.data(), RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xD4);
  assert(bus.waits == 0);
  driver.displayFinish(bus, next.data());
  assert(bus.waits == 1);
  bus.clear();
  driver.displayGray(bus, next.data(), false, nullptr, false);
  assert(lastPlane(bus, 0x32) == Bytes(lut_grayscale, lut_grayscale + 105));
  assert(lastRegister(bus, 0x2C) == 0x30);
  driver.cleanupGrayscaleBuffers(bus, next.data());
  bus.clear();
  driver.displayStart(bus, bw.data(), next.data(), RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xFC);
  driver.displayFinish(bus, bw.data());
  // Power-off waits for the deferred partial update to finish.
  bus.clear();
  driver.displayStart(bus, next.data(), bw.data(), RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0xFC);
  assert(bus.waits == 0);
  assert(driver._isScreenOn && driver._pendingPowerOff);
  driver.displayFinish(bus, next.data());
  assert(lastRegister(bus, 0x22) == 0x03);
  assert(!driver._isScreenOn && !driver._pendingPowerOff);
}

static void testDeferredGrayBase() {
  Uc8179Driver blocking, deferred;
  EpdBus first, second;
  const auto a = frame(3), b = frame(89), lsb = frame(14), msb = frame(29);
  for (auto pair : {std::pair<Uc8179Driver*, EpdBus*>{&blocking, &first}, {&deferred, &second}}) {
    auto& driver = *pair.first;
    auto& bus = *pair.second;
    driver.begin(bus);
    driver.beginGrayscale(bus, a.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    driver.displayGray(bus, a.data(), false, nullptr, false);
    driver.cleanupGrayscaleBuffers(bus, a.data());
    bus.clear();
  }
  blocking.beginGrayscale(first, b.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  assert(deferred.supportsDeferredGrayscaleBase());
  assert(deferred.displayGrayscaleBaseStart(second, b.data(), RefreshMode::Fast, false));
  assert(deferred._pendingGrayBase && deferred._pendingRefresh);
  // The post-waveform OLD-plane upload must not happen while the base is running.
  assert(second.writes.size() < first.writes.size());
  deferred.displayFinish(second, b.data());
  assert(!deferred._pendingGrayBase && !deferred._pendingRefresh);
  assert(first.writes.size() == second.writes.size());
  for (size_t i = 0; i < first.writes.size(); ++i) {
    assert(first.writes[i].command == second.writes[i].command);
    assert(first.writes[i].bytes == second.writes[i].bytes);
  }
  assert(deferred._bwPlanesSynced && deferred._oldPlaneValid);
  assert(!deferred._redriveAfterGray);
}

static void testDeferredGrayFacadeUsesCurrentDrawFrame() {
  Uc8179Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  const auto oldPage = frame(3), nextPage = frame(89);
  memcpy(display.getFrameBuffer(), oldPage.data(), oldPage.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  memcpy(display.getFrameBuffer(), nextPage.data(), nextPage.size());
  display._bus.clear();
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(display.supportsDeferredGrayscaleBase());
  assert(display.displayGrayscaleBaseAsync(FreeInkDisplay::FAST_REFRESH));
#else
  assert(!display.supportsDeferredGrayscaleBase());
  assert(!display.displayGrayscaleBaseAsync(FreeInkDisplay::FAST_REFRESH));
#endif
  display.waitRefreshComplete();
  // Both the deferred single-buffer path and blocking dual-buffer fallback
  // must upload the newly drawn page, never the previous displayed buffer.
  for (auto command : {0x10, 0x13}) {
    const auto& bytes = lastPlane(display._bus, command);
    assert(bytes.size() == 60000);
    for (unsigned y = 0; y < 600; ++y)
      for (unsigned x = 0; x < 100; ++x) assert(bytes[y * 100 + x] == (y < 480 ? nextPage[(479 - y) * 100 + x] : 0xff));
  }
  display.releaseBuffers();
  free(driver._grayBase);
}

// Dark mode's single push (PanelDriver::invertsGrayFrame): a driver that mirrors its greys gets the
// frame as the panel shows it, learns the polarity, and the host keeps its logical frame. One that
// cannot is never offered the single push while inverted, and its frames go out B/W.
class GrayFrameDriver : public BwOnlyDriver {
 public:
  explicit GrayFrameDriver(bool inverts) : inverts_(inverts) {}
  bool supportsGrayFrame() const override { return true; }
  bool invertsGrayFrame() const override { return inverts_; }
  void setBackgroundHint(bool dark) override { dark_ = dark; }
  void display(EpdBus&, const uint8_t* fb, const uint8_t*, RefreshMode mode, bool) override {
    shown.assign(fb, fb + 48000);
    lastMode = mode;
    ++bwFrames;
  }
  bool displayGrayFrameStart(EpdBus&, const uint8_t* fb, RefreshMode, bool) override {
    shown.assign(fb, fb + 48000);
    ++grayFrames;
    return false;
  }
  void displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool off) override {
    displayGrayFrameStart(bus, fb, mode, off);
  }
  void copyGrayscaleLsb(EpdBus&, const uint8_t* lsb) override { lsbPlane.assign(lsb, lsb + 48000); }
  void copyGrayscaleMsb(EpdBus&, const uint8_t* msb) override { msbPlane.assign(msb, msb + 48000); }
  Bytes shown, lsbPlane, msbPlane;
  RefreshMode lastMode = RefreshMode::Fast;
  int bwFrames = 0, grayFrames = 0;
  bool dark_ = false;

 private:
  bool inverts_;
};

static Bytes inverted(const Bytes& b) {
  Bytes out(b.size());
  for (size_t i = 0; i < b.size(); ++i) out[i] = static_cast<uint8_t>(~b[i]);
  return out;
}

static void testInvertedGrayFrame() {
  const auto page = frame(41);
  for (const bool inverts : {true, false}) {
    GrayFrameDriver driver(inverts);
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    assert(display.supportsGrayFrame() && display.invertsGrayFrame() == inverts);

    display.setInverted(true);
    assert(driver.dark_ && display.supportsGrayFrame() == inverts);
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    // The first frame after the change is promoted to HALF and goes out B/W, whatever the driver.
    display.displayGrayscaleFrame(FreeInkDisplay::FAST_REFRESH);
    assert(driver.bwFrames == 1 && driver.grayFrames == 0 && driver.lastMode == RefreshMode::Half);
    assert(driver.shown == inverted(page));

    for (const bool deferred : {false, true}) {
      std::memcpy(display.getFrameBuffer(), page.data(), page.size());
      // The page's own planes reach a driver that mirrors them; the push must not compose an earlier page's.
      const auto lsb = frame(deferred ? 7 : 8), msb = frame(deferred ? 9 : 10);
      display.copyGrayscaleLsbBuffers(lsb.data());
      display.copyGrayscaleMsbBuffers(msb.data());
      assert(inverts ? driver.lsbPlane == lsb && driver.msbPlane == msb : driver.lsbPlane.empty());
      if (deferred) {
        display.triggerGrayscaleFrame(FreeInkDisplay::FAST_REFRESH);
      } else {
        display.displayGrayscaleFrame(FreeInkDisplay::FAST_REFRESH);
      }
      assert(driver.shown == inverted(page));  // the panel's view, gray or B/W
      // The host keeps the frame it drew: what it patches next is logical, as after any refresh.
      assert(std::equal(page.begin(), page.end(), display.getFrameBuffer()));
    }
    assert(inverts ? driver.grayFrames == 2 && driver.bwFrames == 1 : driver.grayFrames == 0 && driver.bwFrames == 3);

    // Dark mode never lends the gray canvas: its pictures keep their dither.
    assert(display.grayLevels() == 4 && display.borrowGray8Canvas(nullptr) == nullptr);

    display.setInverted(false);
    assert(!driver.dark_ && display.supportsGrayFrame());
    display.releaseBuffers();
  }
}

// A single push that goes out B/W instead -- the first frame after a polarity change, or no single push while
// inverted -- leaves the buffers as the single push does: no swap, the frame in the write buffer and its copy beside
// it. The firmware's renderer keeps drawing into the pointer it had; left swapped, it drew the next page into the
// displayed copy, and on the Murphy the next page turn came out nearly blank.
static void testGrayFrameFallbackKeepsBuffers() {
  const auto page = frame(43);
  for (const bool deferred : {false, true}) {
    for (const bool inverts : {true, false}) {
      GrayFrameDriver driver(inverts);
      FreeInkDisplay display(12, 11, 13, 18, 14, 6);
      display._driver = &driver;
      display.begin();
      const auto push = [&] {
        uint8_t* const write = display.getFrameBuffer();
        std::memcpy(write, page.data(), page.size());
        if (deferred) {
          display.triggerGrayscaleFrame(FreeInkDisplay::FAST_REFRESH);
        } else {
          display.displayGrayscaleFrame(FreeInkDisplay::FAST_REFRESH);
        }
        assert(display.getFrameBuffer() == write);
        assert(std::equal(page.begin(), page.end(), display.getFrameBuffer()));
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
        assert(std::equal(page.begin(), page.end(), display.frameBufferActive));
#endif
      };
      display.setInverted(true);  // first frame: B/W and HALF
      push();
      assert(driver.bwFrames == 1 && driver.lastMode == RefreshMode::Half);
      push();  // a driver that cannot mirror its greys: B/W again
      assert(inverts ? driver.grayFrames == 1 : driver.bwFrames == 2);
      display.setInverted(false);  // and back: B/W and HALF
      push();
      assert(driver.lastMode == RefreshMode::Half && driver.shown == page);
      push();  // the single push again
      assert(driver.grayFrames == (inverts ? 2 : 1));
      display.releaseBuffers();
    }
  }
}

static void testTextWaveforms() {
  auto polarity = [](unsigned level) { return level == 1 ? 1 : level == 2 ? -1 : 0; };
  const int ssdDose[] = {17, -2, -2, -24};
  for (unsigned row = 0; row < 4; ++row) {
    int dose = 0;
    for (unsigned group = 0; group < 10; ++group)
      for (unsigned phase = 0; phase < 4; ++phase)
        dose += polarity((kX4ProTextSsd1677[row * 10 + group] >> (6 - phase * 2)) & 3) *
                kX4ProTextSsd1677[50 + group * 5 + phase];
    assert(dose == ssdDose[row]);
  }
  const int ucDose[] = {-22, -1, -1, 20};
  for (unsigned row = 1; row <= 4; ++row) {
    int dose = 0;
    for (unsigned group = 0; group < 7; ++group)
      for (unsigned phase = 0; phase < 4; ++phase)
        dose += polarity((kX4ProTextUc8179[row * 42 + group * 6] >> (6 - phase * 2)) & 3) *
                kX4ProTextUc8179[row * 42 + group * 6 + phase + 1] *
                kX4ProTextUc8179[row * 42 + group * 6 + 5];
    assert(dose == ucDose[row - 1]);
  }
  for (const auto* bank : {kX4ProTextUc8279, kX4ProTextUc8279Zhx}) {
    const int doseByRow[] = {-20, -2, -2, 15};
    for (unsigned row = 1; row <= 4; ++row) {
      int dose = 0;
      for (unsigned group = 0; group < 7; ++group)
        for (unsigned phase = 1; phase <= 2; ++phase) {
          const auto v = bank[row * 49 + group * 7 + phase];
          dose += polarity(v >> 6) * (v & 63) * bank[row * 49 + group * 7];
        }
      assert(dose == doseByRow[row - 1]);
    }
  }
}

template<class Driver>
static void testLegacyTextStrips() {
  Driver whole, strips;
  EpdBus a, b;
  whole.begin(a);
  strips.begin(b);
  const auto base = frame(2), lsb = frame(19), msb = frame(25);
  whole.display(a, base.data(), nullptr, RefreshMode::Full, false);
  strips.display(b, base.data(), nullptr, RefreshMode::Full, false);
  strips.setReaderRefresh(true); // image pages still paint their base separately
  a.clear(); b.clear();
  whole.copyGrayscaleLsb(a, lsb.data());
  whole.copyGrayscaleMsb(a, msb.data());
  for (auto plane : {GrayPlane::Lsb, GrayPlane::Msb})
    for (unsigned y = 0; y < 480; y += 80)
      strips.writeGrayscalePlaneStrip(b, plane, (plane == GrayPlane::Lsb ? lsb : msb).data() + y * 100, y, 80);
  assert(lastPlane(a, 0x10) == lastPlane(b, 0x10));
  assert(lastPlane(a, 0x13) == lastPlane(b, 0x13));
  free(whole._grayBase); free(strips._grayBase);
}

template<class Driver>
static void testOnePassText() {
  Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  msb[0] = 0x20;
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  const auto imageEncoding = d.grayscaleCapabilities(GrayscaleMode::Absolute).encoding;
  d.setReaderRefresh(true);
  const auto caps = d.grayscaleCapabilities();
  assert(caps.base == GrayscaleBase::Combined && caps.stripUploads && !caps.asyncBase);
  assert(d.grayscaleCapabilities(GrayscaleMode::Absolute).encoding == imageEncoding);
  for (bool off : {false, true}) {
    base[1] = off ? 0x0f : 0xf0; // the next page must replace, not overlay, the previous text
    bus.clear();
    d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, off);
    for (unsigned y = 0; y < 480; y += 80) {
      d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data() + y * 100, y, 80);
      d.writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb.data() + y * 100, y, 80);
    }
    assert(bus.writes.empty()); // no intermediate B/W presentation
    d.displayGray(bus, base.data(), off, nullptr, false);
    assert(d._textAa.onPanel() && !d._textAa.active());
    // With gray holding, the second page's unchanged gray and white pixels hold (code 10).
    const bool held = d._textAa.holdsGray() && off;
    assert(d._textAa.high()[0] == 0x1f);  // after the refresh: the shown page's white mask
    assert(d._textAa.high()[1] == base[1]);
    assert((d._textAa.low()[1] & static_cast<uint8_t>(~base[1])) == 0);
    assert((d._textAa.low()[0] & 0xe0) == (held ? 0x00 : 0x60)); // black + both gray masks
    unsigned activations = 0;
    for (const auto& w : bus.writes) {
      if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
        if (w.command == 0x22 && w.bytes == Bytes{0xcc}) ++activations;
      } else if (w.command == 0x12) ++activations;
    }
    assert(activations == 1 && d._isScreenOn == !off);
    if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
      Bytes sentHigh(d._textAa.high(), d._textAa.high() + 48000);
      if (held) sentHigh[0] = 0x7f;  // the held page's codes, before high() became its white mask
      assert(lastPlane(bus, 0x24) == sentHigh);
      // Hold-gray silences LUT row 1 (the hold code); otherwise the stock row is sent.
      const Bytes lut = lastPlane(bus, 0x32);
      for (unsigned i = 10; i < 20; ++i)
        assert(lut[i] == (d._textAa.holdsGray() ? 0 : d._textLut[i]));
      assert(lut[0] == d._textLut[0] && lut[20] == d._textLut[20]);
      assert(lastPlane(bus, 0x26) == Bytes(d._textAa.low(), d._textAa.low() + 48000));
    } else {
      const unsigned row = std::is_same_v<Driver, Uc8179Driver> ? 479 : 120;
      assert(lastPlane(bus, 0x10)[row * 100] == d._textAa.low()[0]);
      assert(lastPlane(bus, 0x13)[row * 100] == (held ? 0x7f : d._textAa.high()[0]));
      if constexpr (std::is_same_v<Driver, Uc8279X4Driver>) {
        assert(lastRegister(bus, 0x30) == d._cfg.pll);
        // AA uses the same RAM row order as B/W, including after power-on.
        unsigned panelSettings = 0;
        for (const auto& w : bus.writes) {
          if (w.command != 0x00) continue;
          assert(w.bytes == Bytes({d._cfg.psr0, 0x48}));  // stock one-pass PSR byte 1
          ++panelSettings;
        }
        assert(panelSettings == 2);
        // ids 0x02/0x03: voltage block once, written with the panel powered off.
        const bool qy = BoardConfig::ACTIVE.displayControllerVariant == 2 || BoardConfig::ACTIVE.displayControllerVariant == 3;
        unsigned volts = 0;
        for (size_t i = 0; i < bus.writes.size(); ++i)
          if (bus.writes[i].command == 0x01) { ++volts; assert(i > 0 && bus.writes[i - 1].command == 0x02); }
        assert(volts == (qy && !off ? 1u : 0u));
        // Text waveform bank by panel vendor: QY for 0x02/0x03, ZHX otherwise
        // (ZHX 0x67..0x69 and BOE D/E 0x41/0x42), as in stock.
        const auto* bank = qy ? kX4ProTextUc8279 : kX4ProTextUc8279Zhx;
        for (unsigned r = 0; r < 5; ++r) assert(lastPlane(bus, 0x20 + r) == Bytes(bank + r * 49, bank + r * 49 + 49));
      }
    }
    bus.clear();
    if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
      // Change three white pixels across a byte boundary on the second row.
      auto update = base;
      update[100] = 0;
      update[101] = 0x7f;
      assert(d.canUpdateGrayscaleWindow());
      assert(d.displayGrayscaleWindow(bus, update.data(), 6, 1, 3, 1));
      const auto& high = lastPlane(bus, 0x24);
      const auto& low = lastPlane(bus, 0x26);
      assert(high[100] == 0xfc && high[101] == 0x7f);
      assert(low[100] == 0 && low[101] == 0);
      assert(d._textAa.high()[0] == 0x1f && d._textAa.high()[100] == 0xfc && d._textAa.high()[101] == 0x7f);
      assert(d._textAa.base()[100] == 0xfc && d._textAa.base()[101] == 0x7f);
      for (size_t i = 0; i < 48000; ++i) {
        if (i != 100 && i != 101) assert(high[i] == 0xff && low[i] == 0);
      }
    } else {
      // The affected UltraChip drivers must leave the page on the panel.
      assert(!d.canUpdateGrayscaleWindow());
      assert(!d.displayGrayscaleWindow(bus, base.data(), 0, 0, 480, 24));
      assert(bus.writes.empty() && d._textAa.onPanel());
    }
    bus.clear();
    d.cleanupGrayscaleBuffers(bus, base.data());
    for (const auto& w : bus.writes) assert(w.command != 0x12 && w.command != 0x20);
  }
  d.setReaderRefresh(false);
  bus.clear();
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, true);
  assert(!d._textAa.onPanel() && !bus.writes.empty());
  d.setReaderRefresh(true);
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  bus.clear();
  d.cleanupGrayscaleBuffers(bus, base.data());
  assert(!d._textAa.active() && !d._textAa.onPanel() && !bus.writes.empty());
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  d.copyGrayscaleLsb(bus, lsb.data());
  bus.clear();
  d.displayGray(bus, base.data(), false, nullptr, false);
  assert(bus.writes.empty() && !d._textAa.onPanel()); // refuse incomplete page
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, true);
  assert(!d._textAa.onPanel());
  if constexpr (!std::is_same_v<Driver, Ssd1677Driver>) free(d._grayBase);
}

// UC8279 X4: leaving the reader, a fast refresh after a text page runs the
// same Half (charge scrub) as an explicit Half request.
static void testUc8279X4LeavingReaderHalf() {
  const auto run = [](RefreshMode mode) {
    Uc8279X4Driver d;
    EpdBus bus;
    d.begin(bus);
    Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
    base[0] = 0x7f;
    lsb[0] = 0x40;
    msb[0] = 0x20;
    d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
    d.setReaderRefresh(true);
    d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, true);
    d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data(), 0, 480);
    d.writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb.data(), 0, 480);
    d.displayGray(bus, base.data(), true, nullptr, false);
    assert(d._textAa.onPanel());
    d.cleanupGrayscaleBuffers(bus, base.data());
    bus.clear();
    d.setReaderRefresh(false);
    d.display(bus, base.data(), nullptr, mode, true);
    auto writes = bus.writes;
    free(d._grayBase);
    return writes;
  };
  const auto half = run(RefreshMode::Half);
  const auto fast = run(RefreshMode::Fast);
  assert(fast.size() == half.size());
  for (size_t i = 0; i < half.size(); ++i) assert(fast[i].command == half[i].command && fast[i].bytes == half[i].bytes);
}

// SSD1677 cleanup leaves text selectors in RED. The next text page overwrites
// them; a B/W refresh that diffs against RED first restores the shown page.
static void testSsd1677DeferredTextRestore() {
  Ssd1677Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  msb[0] = 0x20;
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  d.setReaderRefresh(true);
  const auto stagePage = [&] {
    d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, true);
    d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data(), 0, 480);
    d.writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb.data(), 0, 480);
  };
  const auto textPage = [&] {
    stagePage();
    d.displayGray(bus, base.data(), true, nullptr, false);
    assert(d._textAa.onPanel());
  };
  // RED planes written before the first activation.
  const auto redBeforeRefresh = [&] {
    std::vector<const Bytes*> red;
    for (const auto& w : bus.writes) {
      if (w.command == 0x20) break;
      if (w.command == 0x26) red.push_back(&w.bytes);
    }
    return red;
  };
  textPage();
  const Bytes shown(d._textAa.high(), d._textAa.high() + 48000);
  bus.clear();
  d.cleanupGrayscaleBuffers(bus, base.data());
  assert(bus.writes.empty());

  textPage();
  unsigned redWrites = 0;
  for (const auto& w : bus.writes) redWrites += w.command == 0x26;
  assert(redWrites == 1);  // only the new selectors
  d.cleanupGrayscaleBuffers(bus, base.data());
  bus.clear();
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, true);
  auto red = redBeforeRefresh();
  // Outside a reader page this refresh is promoted to a clean Half, which
  // writes the new frame to both planes instead of restoring the shown page.
  assert(red.size() == 1 && *red[0] == base && !d._textAaRestoreOwed);

  // A skipped page has new planes staged; RED still gets the shown page.
  d.setReaderRefresh(true);
  textPage();
  d.cleanupGrayscaleBuffers(bus, base.data());
  stagePage();
  bus.clear();
  d.cleanupGrayscaleBuffers(bus, base.data());
  red = redBeforeRefresh();
  assert(!red.empty() && *red[0] == shown && !d._textAaRestoreOwed);

  // An incomplete page fails compose; RED gets the shown page back at once.
  textPage();
  d.cleanupGrayscaleBuffers(bus, base.data());
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, true);
  d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data(), 0, 480);
  bus.clear();
  d.displayGray(bus, base.data(), true, nullptr, false);
  assert(lastPlane(bus, 0x26) == shown && !d._textAaRestoreOwed);
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Full, true);

  // Half rewrites RED from the frame, so it skips the restore.
  d.setReaderRefresh(true);
  textPage();
  d.cleanupGrayscaleBuffers(bus, base.data());
  bus.clear();
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Half, true);
  red = redBeforeRefresh();
  assert(red.size() == 1 && *red[0] == base && !d._textAaRestoreOwed);

  // A B/W window changes the glass, so the text state no longer describes it.
  d.setReaderRefresh(true);
  textPage();
  d.cleanupGrayscaleBuffers(bus, base.data());
  bus.clear();
  d.displayWindow(bus, base.data(), nullptr, 0, 0, 8, 8, true);
  red = redBeforeRefresh();
  assert(!red.empty() && *red[0] == shown);
  assert(!d._textAa.onPanel() && !d.canUpdateGrayscaleWindow());
}

// A black-pulse board turns a Full into a Half that reads RED.
static void testSsd1677BlackPulseTextRestore() {
  Ssd1677Config cfg = ssd1677DefaultConfig();
  cfg.blackPulseClean = true;
  Ssd1677Driver d(cfg);
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  d.setReaderRefresh(true);
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, true);
  d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data(), 0, 480);
  d.writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb.data(), 0, 480);
  d.displayGray(bus, base.data(), true, nullptr, false);
  assert(d._textAa.onPanel());
  const Bytes shown(d._textAa.high(), d._textAa.high() + 48000);
  d.cleanupGrayscaleBuffers(bus, base.data());
  bus.clear();
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  // RED must hold the shown page before the first pulse.
  const Bytes* red = nullptr;
  for (const auto& w : bus.writes) {
    if (w.command == 0x20) break;
    if (w.command == 0x26) {
      red = &w.bytes;
      break;
    }
  }
  assert(red && *red == shown);
}

template<class Driver>
static void testTextAaAllocationFailure() {
  Driver d;
  EpdBus bus;
  fakeHeapCapsFail = true;
  d.begin(bus);
  fakeHeapCapsFail = false;
  d.setReaderRefresh(true);
  assert(!d._textAa.ready());
  assert(d.grayscaleCapabilities().base == GrayscaleBase::Separate);
  if constexpr (!std::is_same_v<Driver, Ssd1677Driver>) free(d._grayBase);
}

// A 16-level image reaches only a driver that takes one, and not while inverted.
static void testGray16Image() {
  struct Gray16Driver : Ssd1677Driver {
    int draws = 0;
    const uint8_t* levels = nullptr;
    bool turnOff = false, fast = false, captureFirst = false;
    uint8_t first = 0;
    bool supportsGray16Image() const override { return true; }
    bool displayGray16Image(EpdBus&, const uint8_t* l, RefreshMode mode, bool off) override {
      ++draws;
      levels = l;
      if (captureFirst) first = l[0];
      turnOff = off;
      fast = mode == RefreshMode::Fast;
      return true;
    }
  };
  const uint8_t image[4] = {};
  {
    Ssd1677Driver plain;
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &plain;
    display.begin();
    assert(!display.supportsGray16Image() && !display.displayGray16Image(image));
    uint8_t paths[16][3] = {};
    assert(!display.setGray16Levels(paths) && !display.getGray16Levels(paths));
  }
  Gray16Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  assert(display.supportsGray16Image());
  assert(!display.displayGray16Image(nullptr) && driver.draws == 0);
  assert(display.displayGray16Image(image) && driver.levels == image && driver.turnOff && !driver.fast);
  assert(display.displayGray16Image(image, FreeInkDisplay::FAST_REFRESH, false) && !driver.turnOff && driver.fast && driver.draws == 2);
  // Inverted output has no 16-level image (FreeInkDisplay.h, supportsGray16Image): the call is
  // refused, the driver is not reached and the caller's image is left as it was.
  const size_t imageBytes = static_cast<size_t>(display.getDisplayWidth() / 2) * display.getDisplayHeight();
  std::vector<uint8_t> big(imageBytes, 0x1E);
  driver.captureFirst = true;
  display.setInverted(true);
  assert(!display.supportsGray16Image());
  assert(!display.displayGray16Image(big.data(), FreeInkDisplay::FAST_REFRESH, true) && driver.draws == 2);
  assert(big[0] == 0x1E && big[imageBytes - 1] == 0x1E);
  display.setInverted(false);
  assert(display.supportsGray16Image());
  assert(display.displayGray16Image(big.data(), FreeInkDisplay::FAST_REFRESH, true) && driver.draws == 3);
  assert(driver.first == 0x1E);
}

// UltraChip parts take the profile's clock up to the UC8179c's stated 20 MHz (p. 3); a C3 X4 promotes them under
// its 40 MHz SSD1677 profile. The SSD1677 keeps the profile's clock.
static void testUltraChipSpiCap() {
  const uint32_t saved = BoardConfig::ACTIVE.displaySpiHz;
  const uint32_t profiles[] = {40000000u, 20000000u, 10000000u, 0u};
  const uint32_t expected[] = {20000000u, 20000000u, 10000000u, 16000000u};
  for (size_t i = 0; i < 4; ++i) {
    BoardConfig::ACTIVE.displaySpiHz = profiles[i];
    Uc8179Driver uc8179; Uc8279X4Driver uc8279;
    assert(uc8179.spiHz() == expected[i]);
    assert(uc8279.spiHz() == expected[i]);
  }
  BoardConfig::ACTIVE.displaySpiHz = 40000000u;
  Ssd1677Driver ssd;
  assert(ssd.spiHz() == 40000000u);
  BoardConfig::ACTIVE.displaySpiHz = saved;
}

int main(int argc, char** argv) {
  if (argc > 1 && std::strcmp(argv[1], "onepage") == 0) {
    testOnePage();
    std::puts("OnePage Osptek init, partial refresh, power state and grayscale cleanup passed");
    return 0;
  }
  if (argc > 1 && std::strcmp(argv[1], "metalio") == 0) {
    testMetalio();
    std::puts("Metalio refresh, temperature, grayscale fallback and async power-down passed");
    return 0;
  }
  if (argc > 1) {
    testStickyAbsolute();
    std::puts("Sticky absolute capability, activation, power-down and B/W recovery passed");
    return 0;
  }
  testUltraChipSpiCap();
  testGray16Image();
  testTextWaveforms();
  // The UC8179 keeps the fork's single push (testOnePassFrame), not upstream's combined base.
  testLegacyTextStrips<Uc8279X4Driver>();
  for (auto board : {BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = board;
    testOnePassText<Ssd1677Driver>();
    testSsd1677DeferredTextRestore();
    testSsd1677BlackPulseTextRestore();
    testUc8279X4LeavingReaderHalf();
    testTextAaAllocationFailure<Ssd1677Driver>();
    testTextAaAllocationFailure<Uc8279X4Driver>();
    for (uint8_t variant : {0x02, 0x03, 0x67, 0x68, 0x69}) {
      BoardConfig::ACTIVE.displayControllerVariant = variant;
      testOnePassText<Uc8279X4Driver>();
      testUc8279X4OnePassFrame();
    }
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  testDeferredGrayBase();
  testDeferredGrayFacadeUsesCurrentDrawFrame();
  testGrayscaleWindowBounds();
  testGrayBaseFold();
  testGrayBaseRestore<Uc8179Driver>();
  testGrayBaseRestore<Uc8279X4Driver>();
  testUc8179GrayShadeSplit();
  testTextAaCharge();
  testOnePassFrame();
#if FREEINK_UC8179_TEXT_REST
  testRestTextFrame();
#endif

  testUc8179LabFrame();
  testUc8179Gray16Image();
  testInvertedGrayFrame();
  testGrayFrameFallbackKeepsBuffers();
  testUc8279X4WaveformSelection();
  testDirectSleep<Uc8179Driver>();
  testDirectSleep<Uc8279X4Driver>();
  testUltraChipAbsolute<Uc8179Driver>(true, 0, false);
  testSeparateBaseAfterInversion<Uc8179Driver>();
  for (uint8_t variant : {0x02, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    testUltraChipAbsolute<Uc8279X4Driver>(false, 120, true);
    testSeparateBaseAfterInversion<Uc8279X4Driver>();
  }
  testAbsolutePipeline();
  testCapabilities();
  testFastBaselineModel();
  testStream<Uc8179Driver>(true, 0);
  testStream<Uc8279X4Driver>(false, 120);
  testSsd();
  testEarlyPowerOn();
  testUc8179IdlePowerOff();
  testUc8179VcomDc();
  testSsd1677IdlePowerOff();
  testAsyncFrame<Uc8179Driver>();
  testAsyncFrame<Uc8279X4Driver>();
  testDisplayedFrame();
  testRestoreDisplayedFrame();
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  testGrayEntriesReplaceDisplayedFrame();
  testGrayCleanupBaseline();
  testComposedOnePass();
  testAbandonedOnePassMask();
  testSsdComposedOnePass();
  testX4GrayKeepsPanelVcom();
  testSsdLabFrame();
  testLendDuringRefresh();
  testLentFastKeepsBaseline();
  testKeptPageGrayLend();
  testSearchParseLend();
  testLendAfterDualFast();
  testOldPlaneTracking();
  testBaselineResolver();
  testSeedFollowsModel();
  testDeepSleepDropsOneShot();
  testReturnedSecondaryNotFrame();
  testNoOpCallsKeepFrame();
  testScratchLendKeptPage();
  testScratchLendSearch();
  testScratchLendPrewarm();
  testScratchLendStatements();
#else
  testSingleBufferAsyncBaseline();
#endif
  testTrustRamPingPong();
  testPowerDownAfterKeptFast();
  testIdlePowerOffUnreadPingPong();
  std::puts("Pro plane bytes, transaction counts, clean refreshes, power state and async frame ownership passed");
}
