#pragma once

// UC8253 panel driver — Xteink X3 (792x528 B/W + grayscale). Ported from the
// community-sdk `main` lineage (the production X3 implementation CrossPoint
// ships). Selected at runtime via FreeInkDisplay::setDisplayX3() so one binary
// drives both X3 and X4.
//
// Three-tier differential refresh, all single-phase 1-bpp:
//   FAST -> `_fast` turbo LUTs (DTM1 holds prev frame, diffs against it)
//   HALF -> `_half_diff`: the `_half` scrub (WW==BW, WB==BB: every pixel driven to target), then 10
//           frames more for the pixels DTM1 says change
//   FULL -> `_full` OEM bank from a white DTM1 baseline + post-full settle pass
// Grayscale uses the base-dependent `_gc` nudge by default. Direct absolute
// passes select the full four-gray bank and activate only after both planes
// are uploaded. Returning to B/W requires a full rebase of controller RAM.
//
// X3TwoPhase BUSY; SPI clock board-overridable (default 16 MHz).

#include <atomic>

#include "PanelDriver.h"

namespace freeink {

// One UC8253 waveform bank: VCOM + the four transition LUTs.
struct Uc8253LutBank {
  const uint8_t* vcom;
  const uint8_t* ww;
  const uint8_t* bw;
  const uint8_t* wb;
  const uint8_t* bb;
};

struct Uc8253X3Config {
  Uc8253LutBank normal;    // condition-pass / settle (CDI 0xA9)
  Uc8253LutBank half;      // scrub (CDI 0xA9)
  Uc8253LutBank fast;      // turbo differential (CDI 0x29)
  Uc8253LutBank full;      // OEM full / factory (CDI 0x29)
  Uc8253LutBank gc;        // OEM 4-level grayscale nudge (CDI 0x29)
  Uc8253LutBank preBwMid;  // OEM grayscale preconditioning settle (CDI 0xA9)
  uint8_t lutLen;          // bytes per LUT sent to the controller (42)
  const Uc8253LutBank *directGray =
      nullptr; // optional direct grayscale waveform
  // Optional UI HALF that reads DTM1 (CDI 0xA9): the half drive plus extra frames for the pixels that change.
  // Null: the HALF uses `half`.
  const Uc8253LutBank *halfDiff = nullptr;
};

const Uc8253X3Config& uc8253X3DefaultConfig();

class Uc8253X3Driver : public PanelDriver {
 public:
  const char* controllerName() const override { return "UC8253"; }
  explicit Uc8253X3Driver(const Uc8253X3Config& cfg = uc8253X3DefaultConfig());

  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::X3TwoPhase; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  // The booster down while the host is idle (FreeInkDisplay::powerOffBetweenFrames), controller RAM kept. The
  // next refresh powers it up and keeps the mode it asked for: see _idlePoweredOff.
  // Ported from Free-Ink/freeink-sdk PR #220 ("feat(uc8253): add two-pass 16-gray, PTL windowing, and idle
  // power-off on X3", @zuyan9): the power-off between frames that keeps controller RAM, and dropping the wake
  // promotion after it, are theirs. Keeping the promotion after a turnOff power-off, and leaving the timing to the
  // host instead of the driver's 1.2 s timer and press-edge prewarm, are ours.
  void powerOffBetweenFrames(EpdBus& bus) override;
  void beginPowerOn(EpdBus& bus) override;

  // One-pass text, composed by the host (see PanelDriver::composesOnePassText()).
  bool supportsOnePassText() const override { return true; }
  bool composesOnePassText() const override { return true; }
  bool displayOnePassStart(EpdBus& bus, const uint8_t* oldPlane, const uint8_t* page, RefreshMode mode,
                           bool turnOff) override;

  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // Refresh split: displayStart fires the waveform and returns while the ~130-770 ms
  // X3 waveform runs (so the render task can overlap non-SPI work); displayFinish
  // waits BUSY out and, after a full sync, runs its DTM1 upload + conditioning passes.
  // display() above is exactly displayStart()+displayFinish().
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;
  bool settlingAfterWaveform(EpdBus& bus, unsigned long nowMs) override;
  bool supportsAsyncDisplay() const override { return true; }
  bool ghostsUnderFastRefresh() const override { return true; }

  void beginGrayscale(EpdBus &bus, const uint8_t *fb, GrayscaleMode mode,
                            RefreshMode fallback, bool turnOff) override;
  void displayGrayscaleBase(EpdBus &bus, const uint8_t *fb,
                                  RefreshMode fallback, bool turnOff) override;
  void preconditionGrayscale(EpdBus &bus, uint16_t x, uint16_t y, uint16_t w,
                             uint16_t h) override;
  GrayscaleCapabilities grayscaleCapabilities(
      GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode == GrayscaleMode::Direct && !_cfg.directGray) return {};
    if (mode == GrayscaleMode::Absolute || mode == GrayscaleMode::Direct)
      return {GrayscaleEncoding::AbsolutePlanes,
              mode == GrayscaleMode::Direct ? GrayscaleBase::Combined : GrayscaleBase::Separate,
              true, false, false};
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, true,
            false, false};
  }
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  // The overlay and absolute passes; a direct pass runs whole (its partial-window exit follows the waveform).
  bool displayGrayStart(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                        bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;
  void grayscaleRevert(EpdBus& bus, const uint8_t* fb) override;

  void requestResync(uint8_t settlePasses) override;
  void skipInitialResync() override;

private:
  void initController(EpdBus &bus);
  void loadBank(EpdBus &bus, const Uc8253LutBank &bank);
  void loadBankCdi(EpdBus &bus, uint8_t cdi0, uint8_t cdi1,
                   const Uc8253LutBank &bank);
  void triggerRefresh(EpdBus &bus, bool turnOff, const char *label = " X3_DRF");
  void powerOnForRefresh(EpdBus& bus);
  // The rails were down when the host asked for this refresh: off, or on only because beginPowerOn() started them.
  // The wake waveform and the one-pass gate read this, so an early power-on does not change what they choose.
  bool railsWereDown() const { return !_isScreenOn || _earlyPowerOn; }
  void scrubToWhite(EpdBus &bus, const char *label);
  // The grayscale base push behind displayGrayscaleBase() and beginGrayscale(); an absolute base scrubs the glass to
  // white first whatever it holds (see the comment at the scrub).
  void pushGrayscaleBase(EpdBus &bus, const uint8_t *fb, RefreshMode fallback, bool turnOff, bool absoluteBase);
  void grayWindowIn(EpdBus &bus);

  const Uc8253X3Config& _cfg;

  uint16_t _w;
  uint16_t _h;
  uint16_t _wb;
  uint32_t _bufferSize;

  bool _isScreenOn = false;
  // The rails are down because the host powered them off between frames. A refresh whose rails are down is
  // promoted to HALF ("wake transition") when they went down at init or at the end of a refresh that asked for it
  // (turnOff); not after this power-off, which leaves the glass as the last refresh drew it and DTM1/DTM2 as they
  // were, so a FAST diffs exactly as it would with the rails up. Without this every page turn after a second of
  // idle would flash.
  bool _idlePoweredOff = false;
  bool _earlyPowerOn = false;  // beginPowerOn() raised the rails for a refresh that has not run yet
  bool _redRamSynced = false;
  bool _inGrayscaleMode = false;
  bool _absoluteInput = false;
  bool _directGrayPass = false;
  bool _directGrayOnPanel = false;
  uint8_t _initialFullSyncsRemaining = 0;
  bool _forceFullSyncNext = false;
  uint8_t _forcedConditionPassesNext = 0;
  struct GrayState {
    bool lastBaseWasPartial = false;
    bool lsbValid = false;
  } _grayState;
  // The glass physically holds greys that the B/W planes do not describe: an AA
  // or cover gray pass has run since the last waveform that drove every pixel.
  //
  // Distinct from _redRamSynced, which is a statement about controller RAM.
  // cleanupGrayscaleBuffers() restores DTM1/DTM2 to the B/W frame and rightly
  // reports the RAM in sync -- but it moves no particles, so the grey at every
  // anti-aliased glyph edge is still on the panel. A differential update that
  // trusts the RAM then treats those pixels as white-stays-white and gives them
  // the gentle WW cell, which is not enough to clear them. Measured 2026-09-23
  // on an X3: a reader page -> grayscale sleep cover left the page's text
  // outline on the cover; a reader page -> _half scrub did not.
  //
  // Cleared only by a waveform that drives every pixel from a known state:
  // _full (from white), _half (WW==BW, WB==BB), _half_diff (_half plus frames for the
  // pixels that change), scrubToWhite() (the revert's and the gray base's).
  // NOT cleared by _fast (differential) or by a RAM restore.
  bool _grayOnGlass = false;

  // Refresh split state: what displayStart() decided, replayed by displayFinish()
  // for the power-off and a full sync's DTM1 upload + conditioning. _pendingRefresh guards against
  // a displayFinish() with no matching displayStart(). The just-displayed frame is
  // NOT stashed here: the facade re-supplies it fresh to displayFinish() because
  // the caller may release/realloc the buffer holding it in the gap.
  bool _pendingRefresh = false;
  bool _pendingTurnOff = false;
  bool _pendingDoFullSync = false;
  bool _pendingFastMode = false;
  bool _pendingOnePass = false;
  bool _pendingGray = false;  // displayGrayStart(): the finish only waits the waveform out
  // BUSY was seen asserted after the trigger: the waveform ran, so BUSY idle afterwards means it has ended.
  bool _pendingStartSeen = false;
  unsigned long _pendingStartMs = 0;  // millis() at the trigger

  // The settle after a non-FAST waveform (displayFinish()): no panel command for this long after BUSY goes idle.
  static constexpr unsigned long kSettleMs = 200;
  // Where a host polled refreshBusy() off its bus lock, the first idle reading it took: _idleSeq names the refresh it
  // belongs to (_refreshSeq, counted up by every start under the lock), so a reading taken for a refresh another task
  // has finished since never stands in for the next one. Written without the bus lock, hence atomic.
  std::atomic<uint32_t> _refreshSeq{0};
  std::atomic<uint32_t> _idleSeq{0};
  std::atomic<unsigned long> _idleSinceMs{0};

  // Both starts: count the refresh, and confirm its waveform began.
  void armPendingRefresh(EpdBus& bus);
  // displayGray()'s bank for a pass that is not direct, and its state once the waveform has started.
  void loadGrayBank(EpdBus& bus, bool factoryMode);
  void grayStarted();
};

PanelDriver& uc8253X3Driver();

}  // namespace freeink
