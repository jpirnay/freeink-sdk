#pragma once

// UC8279C panel driver for EEGO A4. The panel controller is 768x600; the host
// framebuffer is 768x552 and every transfer appends 48 white padding rows.
// Transfers scan framebuffer rows bottom-to-top and BUSY is active-low.

#include "PanelDriver.h"

namespace freeink {

class Uc8279cA4Driver : public PanelDriver {
 public:
  const char* controllerName() const override { return "UC8279C"; }
  Uc8279cA4Driver();

  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void refreshVcom(EpdBus& bus) override;
  bool wantsVcomReading() const override;
  // Measured with the tuned four-gray waveform (see loadGrayLut): dark and
  // light gray at 0.34 and 0.66 of the way from black to white.
  void imageGrayLevels(uint8_t levels[4]) const override {
    levels[0] = 0;
    levels[1] = 87;
    levels[2] = 168;
    levels[3] = 255;
  }
  void deepSleep(EpdBus& bus) override;
  void beginPowerOn(EpdBus& bus) override;
  void controllerIdle(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // A B/W frame returns once its waveform runs; the DTM1 baseline the next differential frame needs goes out at the
  // finish, from the driver's own copy of the frame (_grayBase), so the host may redraw at once. A one-pass page
  // (displayGrayFrameStart) returns the same way. The other gray paths stay blocking, and every entry point finishes
  // a pending refresh first.
  bool supportsAsyncDisplay() const override { return true; }
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;
  // A clean page's own Gray3 transition, behind its B/W base or its inverse.
  bool startNextWaveform(EpdBus& bus) override;
  // Overlay (anti-aliased text) uses stock's reader "Gray3" path: the B/W base
  // and its gray masks go out as a transition from the previous Gray3 page, so
  // a page turn drives only the pixels that change, in one refresh. A page has
  // white, one gray and black: the dark overlay level is drawn black. With
  // setOverlayFullTone(true) both overlay levels are gray, and a short second
  // refresh lightens the light one.
  // Absolute/direct planes (full images) use the stock four-gray waveform,
  // which drives every pixel from any prior state.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode == GrayscaleMode::Overlay) return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined, true, false, false};
    return {GrayscaleEncoding::AbsolutePlanes, GrayscaleBase::Combined, true, false, false};
  }
  void beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback, bool turnOff) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;
  bool canUpdateGrayscaleWindow() const override { return _gray3HistoryValid && _gray3Session && !_basePending; }
  bool displayGrayscaleWindow(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y, uint16_t w, uint16_t h) override;
  // One-pass text: the page and its gray as one Gray3 transition from the page on the panel. The planes
  // are staged here whether it is on or not; the host decides which pages go out this way.
  bool supportsOnePassText() const override { return true; }
  void setOnePassText(bool on) override { _onePassText = on; }
  bool supportsGrayFrame() const override { return _onePassText; }
  void displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;
  // The page's first refresh is left running (true) and the finish runs what follows it: the page's own Gray3
  // transition behind a B/W base (the first page after a B/W screen) or behind a cleanup page's inverse, and a two-gray
  // page's lighten pass. The host may redraw at once; staging the next page's planes finishes this one first where its
  // transition still needs them.
  bool displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;
  void setReaderRefresh(bool reading) override { _readerRefresh = reading; }
  void setOverlayFullTone(bool fullTone) override { _fullTone = fullTone; }
  void setBackgroundHint(bool darkBackground) override { _darkBackground = darkBackground; }
  // Runs during a Gray3 page-turn waveform, where the CPU otherwise only
  // polls BUSY for about 0.6 s. Cleared by every display() and displayGray(), and by displayGrayFrameStart(),
  // whose caller gets the waveform's time back itself.
  void setRefreshIdleHook(void (*hook)(void* ctx), void* ctx) override {
    _idleHook = hook;
    _idleHookCtx = ctx;
  }

 private:
  void hardwareReset(EpdBus& bus);
  // B/W and Gray3 set the controller up alike, and each refresh of either sends both planes, the interval and all five
  // LUT records. So one follows the other without a reset, which costs about 270 ms between a B/W base and its Gray3
  // page and 165 ms before a B/W screen (measured on an A4). From Free-Ink/freeink-sdk#295 and #289 (aminezar).
  // Four-gray keeps its reset on the way in and out: its LUT records are shorter, and without the reset earlier
  // screens showed through the picture.
  enum class Session : uint8_t { Bw, Gray3, FourGray };
  void initController(EpdBus& bus, Session session);
  void ensurePowerOn(EpdBus& bus);
  void loadFullLut(EpdBus& bus);
  void loadHalfFullLut(EpdBus& bus);
  void loadFastLut(EpdBus& bus, bool longToBlack = false);
  void loadGrayLut(EpdBus& bus);
  void writeFrame(EpdBus& bus, uint8_t command, const uint8_t* fb, bool invert = false);
  struct Gray3Use {
    bool black = false;
    bool whiteClear = false;
    bool lighten = false;  // some pixel needs the second refresh
  };
  // A Gray3 transition: sendGray3() puts both planes and the LUT on the controller, showGray3() runs it and a
  // two-gray page's lighten pass to the end, showGray3Start() leaves it running for finishPending().
  Gray3Use sendGray3(EpdBus& bus, bool inverted, bool twoGrays);
  void showGray3(EpdBus& bus, bool inverted, bool twoGrays);
  void showGray3Start(EpdBus& bus, bool inverted, bool twoGrays);
  // A two-gray page's short second refresh: the light pixels from the gray the first one drew to the light level.
  void lightenGray3(EpdBus& bus);
  // displayGray()'s overlay pass: the stashed base and its masks as Gray3 transitions. With `defer`, the first refresh
  // is left running and the call returns true: finishPending() goes on from there.
  bool showOverlayGray(EpdBus& bus, bool defer);
  // Sends the DTM1 plane, fills _gray3Code (and _gray3Lighten) and updates the Gray3 history.
  void writeGray3Page(EpdBus& bus, bool inverted, bool twoGrays, Gray3Use& use);
  void loadGray3LightenLut(EpdBus& bus);
  void sendGray3Plane(EpdBus& bus, bool dtm1, const uint8_t* codes);
  void loadGray3Lut(EpdBus& bus, bool anyBlack, bool anyWhiteClear);
  void fillControllerRam(EpdBus& bus, uint8_t command, uint8_t fill);
  // DRF, then BUSY confirmed (true) for up to 100 ms; and the wait for the waveform's end. Both record in _refreshFailed
  // what did not go that way.
  bool fireRefresh(EpdBus& bus);
  void waitRefresh(EpdBus& bus, bool sawBusy);
  void refresh(EpdBus& bus, const uint8_t* bwBaseline = nullptr, bool runIdleHook = false);
  // What a deferred refresh leaves for finishPending() after the wait: a B/W frame's DTM1 baseline (from _grayBase),
  // nothing for a Gray3 transition (its planes went out before it), or a two-gray page's lighten pass. The last two are
  // the refresh before a page's own transition, which the finish sends from _grayBase and the staged masks: the page's
  // B/W base, or a cleanup page's inverse.
  enum class PendingRefresh : uint8_t { None, Bw, Gray3, Gray3ThenLighten, BwThenPage, InverseThenPage };
  // The deferred refresh: DRF, then BUSY confirmed (startRefresh); the wait and what `kind` leaves (finishPending).
  // finishPending() does nothing without one, so every entry point calls it first.
  void startRefresh(EpdBus& bus, PendingRefresh kind);
  void finishPending(EpdBus& bus);
  // The pending refresh's finish still reads the staged masks: finish it before they change.
  void releaseStagedMasks(EpdBus& bus) {
    if (pageOwed()) finishPending(bus);
  }
  bool pageOwed() const { return _pending == PendingRefresh::BwThenPage || _pending == PendingRefresh::InverseThenPage; }
  // display() without ending the idle hook's lifetime, for use inside displayGray().
  void displayBw(EpdBus& bus, const uint8_t* fb, RefreshMode mode);
  // displayBw() up to its refresh, which it leaves running when it can (true): a baseline copy is needed for that.
  bool displayBwStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode);
  void clearIdleHook() {
    _idleHook = nullptr;
    _idleHookCtx = nullptr;
  }
  uint8_t* allocateGrayBuffer();
  bool allocateGray3();

  uint16_t _width;
  uint16_t _height;
  uint16_t _widthBytes;
  bool _screenOn = false;
  // millis() when the last refresh finished, or beginPowerOn() raised the rails: controllerIdle()'s delay counts from it
  unsigned long _lastRefreshMs = 0;
  // startRefresh() fired a waveform finishPending() has not waited out (None: there is none).
  PendingRefresh _pending = PendingRefresh::None;
  bool _pendingSawBusy = false;  // BUSY was seen asserted after that DRF
  bool _pendingLighten = false;   // InverseThenPage: the inverse itself owes a lighten pass
  bool _pendingTwoGrays = false;  // the page a *ThenPage finish sends keeps both gray levels
  bool _fourGraySession = false;  // controller is set up for the four-gray waveform
  // BUSY never came after a refresh command, or never ended: the controller's state is unknown, and the next change
  // between B/W and Gray3 resets it. Kept until a reset, so a later good refresh does not hide it.
  bool _refreshFailed = false;
  bool _readerRefresh = false;  // the host is presenting book pages
  bool _onePassText = false;    // the host sends its pages through displayGrayFrame()
  bool _fullTone = false;       // overlay pages keep both gray levels
  bool _darkBackground = false;  // the facade renders inverted frames
  bool _uiShown = false;        // a B/W paint that was not a book page is on the panel
  bool _redriveAfterGray = false;  // re-drive all target pixels after AA, using the requested waveform
  // begin() seeds DTM1 white, but after a reflash/reset the glass holds the
  // previous UI, so a white-assumed diff leaves it ghosting through the first
  // paint. The first frame is driven to its inverse, then to the target with
  // DTM1 = inverse, so every pixel swings both ways under the full LUT.
  bool _firstRefreshPending = false;
  // VCOM_DC for every session: the median of the recorded readings
  // (refreshVcom), stock 0x32 until three exist.
  static constexpr uint8_t STOCK_VCOM_DC = 0x32;
  uint8_t _vcom = STOCK_VCOM_DC;
  uint8_t* _grayLsb = nullptr;
  uint8_t* _grayMsb = nullptr;
  // The overlay base (bit 1 = white): stashed undisplayed by beginGrayscale(),
  // or the frame a plain display() just showed.
  uint8_t* _grayBase = nullptr;
  // A gray pass is an overlay unless beginGrayscale() started it as
  // absolute/direct: callers may display the base with a plain display() and
  // never announce the overlay.
  bool _overlayPass = true;
  bool _basePending = false;   // a stashed base has not reached the panel yet
  bool _cleanupPage = false;   // the stashed base asked for a cleanup (non-FAST) refresh
  // Gray3 frame currently on the panel, as white / gray masks (bit 1 = that
  // level); black is neither. Invalid after any other refresh.
  uint8_t* _gray3White = nullptr;
  uint8_t* _gray3Middle = nullptr;
  // DTM2 plane of the page being shown, in wire order.
  uint8_t* _gray3Code = nullptr;
  // Two-gray pages only, allocated on first use: the gray pixels on the panel
  // that are at the lighter level, and the second refresh's DTM2 plane.
  uint8_t* _gray3Light = nullptr;
  uint8_t* _gray3Lighten = nullptr;
  bool _gray3HistoryValid = false;
  bool _gray3Session = false;  // the last refresh was a Gray3 page's
  void (*_idleHook)(void* ctx) = nullptr;
  void* _idleHookCtx = nullptr;
};

PanelDriver& uc8279cA4Driver();

}  // namespace freeink
