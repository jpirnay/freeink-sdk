#pragma once

// FreeInk SDK — display facade.
//
// FreeInkDisplay is the stable, hardware-independent display API the firmware
// calls. It owns the framebuffer(s) and geometry and delegates every panel
// operation to a PanelDriver selected at begin(). Drivers per controller
// (SSD1677, UC8253-X3, ED2208-M5, UC8253-Murphy) live in standalone files and
// are linked per build; X3 and X4 are both linked in the generic ESP32-C3 bin
// and chosen at runtime (setDisplayX3()), so one binary drives both.
//
// The public surface below is byte-compatible with the EInkDisplay API, so
// firmware builds unchanged through the EInkDisplay.h alias.

#include <Arduino.h>
#include <BoardConfig.h>  // device flags (sizes the framebuffer for the largest panel)
#include <SPI.h>

#include <atomic>

#include "../src/bus/EpdBus.h"
#include "GrayscaleCapabilities.h"

namespace freeink {

class PanelDriver;

class FreeInkDisplay {
 public:
  // Legacy pin arguments are retained for source compatibility. begin() uses
  // BoardConfig::ACTIVE.display, including any runtime-selected board profile.
  FreeInkDisplay(int8_t sclk, int8_t mosi, int8_t cs, int8_t dc, int8_t rst, int8_t busy);
  ~FreeInkDisplay() = default;

  // Refresh modes (public contract — full / balanced-half / fast).
  enum RefreshMode { FULL_REFRESH, HALF_REFRESH, FAST_REFRESH };

  // Select panel geometry/controller before begin().
  void setDisplayX3();
  void setDisplayM5PaperColor();

  // M5 PaperColor: run the next refresh's OTP waveform to completion (one-shot).
  void requestCompleteWaveformNextRefresh();

  // M5 PaperColor: make every FULL_REFRESH run the complete OTP waveform
  // (~15 s, DC-balanced, true white, full color) instead of an interrupted
  // full-panel pass. For consumers whose Full refreshes are all standing
  // images (clock/dashboard apps); readers that page with Full keep the
  // default (off). No-op on other panels.
  void setFullRefreshCompletesWaveform(bool enabled);

  // M5 PaperColor (Spectra-6) accent color planes: 1-bit buffers with the
  // framebuffer's geometry/layout. A set bit recolors that pixel's ink (a
  // 0/black framebuffer bit) to the slot's `colorCode` on complete-waveform
  // refreshes; interrupted refreshes render it as plain ink (color pigments
  // never settle in a cut-off waveform), so accents appear only on standing
  // images. Up to 4 slots — the lowest slot with a set bit wins on overlap;
  // nullptr clears a slot; the caller owns the buffers. No-op on other panels.
  void setAccentPlaneSlot(uint8_t slot, const uint8_t* plane, uint8_t colorCode);
  // ED2208 Spectra-6 controller color codes for setAccentPlaneSlot().
  static constexpr uint8_t SPECTRA_BLACK = 0x0;
  static constexpr uint8_t SPECTRA_WHITE = 0x1;
  static constexpr uint8_t SPECTRA_YELLOW = 0x2;
  static constexpr uint8_t SPECTRA_RED = 0x3;
  static constexpr uint8_t SPECTRA_BLUE = 0x5;
  static constexpr uint8_t SPECTRA_GREEN = 0x6;

  // M5 PaperColor: interrupted-refresh cutoff (ms). The cut freezes the gate
  void setFastRefreshCutoffMs(uint16_t ms);
  uint16_t fastRefreshCutoffMs() const;

  // Hold the periodic anti-ghost full refresh through a live interaction (slider
  // drag): while held, fast refreshes are never promoted to a full. Clear it and
  // force one full afterward to scrub any ghost. No-op on panels without the
  // periodic-full cadence (currently the EEGO A4's UC8279C driver).
  void setHoldPeriodicFullRefresh(bool hold);

  void begin();

  // Legacy compile-time dimensions kept for compatibility.
  static constexpr uint16_t DISPLAY_WIDTH = 800;
  static constexpr uint16_t DISPLAY_HEIGHT = 480;
  static constexpr uint16_t DISPLAY_WIDTH_BYTES = DISPLAY_WIDTH / 8;
  static constexpr uint32_t BUFFER_SIZE = DISPLAY_WIDTH_BYTES * DISPLAY_HEIGHT;
  static constexpr uint16_t X3_DISPLAY_WIDTH = 792;
  static constexpr uint16_t X3_DISPLAY_HEIGHT = 528;
  static constexpr uint16_t X3_DISPLAY_WIDTH_BYTES = X3_DISPLAY_WIDTH / 8;
  static constexpr uint32_t X3_BUFFER_SIZE = X3_DISPLAY_WIDTH_BYTES * X3_DISPLAY_HEIGHT;
  // Sized to the largest panel in the build — derived from the device set in the
  // registry (no device names here). One binary holds whichever panel is
  // runtime-selected; a single-device build gets exactly that panel's size.
  static constexpr uint32_t MAX_BUFFER_SIZE = BoardConfig::MAX_FRAMEBUFFER_BYTES;

  // Selected controller/backend identity; nullptr until a driver is selected by begin().
  // Read-only: never probes hardware or substitutes the board profile default.
  const char* getControllerName() const;
  // Panel part number when the board's probe identified one; nullptr otherwise.
  // Read-only like getControllerName().
  const char* getPanelName() const;

  // Runtime dimensions
  uint16_t getDisplayWidth() const { return displayWidth; }
  uint16_t getDisplayHeight() const { return displayHeight; }
  uint16_t getDisplayWidthBytes() const { return displayWidthBytes; }
  uint32_t getBufferSize() const { return bufferSize; }

  // Frame buffer operations
  void clearScreen(uint8_t color = 0xFF) const;
  void drawImage(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                 bool fromProgmem = false) const;
  void drawImageTransparent(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                            bool fromProgmem = false) const;
  // Persistent black/white output inversion. Framebuffers remain in their
  // normal logical colors, so callers keep drawing exactly as before; the
  // facade transforms frames only while sending them to the panel. The first
  // refresh after a mode change is automatically promoted from FAST to HALF
  // so single-buffer differential panels cannot compare opposite polarities.
  void setInverted(bool inverted);
  bool toggleInverted();
  bool isInverted() const { return _inverted; }
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  void swapBuffers();
#endif
  void setFramebuffer(const uint8_t* bwBuffer) const;

  // X3 grayscale preconditioning settle pass, windowed to the gray region in
  // physical panel coordinates; call after the BW base frame is displayed and
  // before the grayscale planes are written. The no-arg overload settles the
  // full frame. No-op on panels that do not need it. See
  // Uc8253X3Driver::preconditionGrayscale.
  void preconditionGrayscale();
  void preconditionGrayscale(uint16_t x, uint16_t y, uint16_t w, uint16_t h);

  // Display the framebuffer as the base frame for a grayscale overlay that
  // follows. X3 uses the OEM differential base waveform; other panels display
  // normally with `fallback` mode. See PanelDriver::displayGrayscaleBase.
  void displayGrayscaleBase(RefreshMode fallback = HALF_REFRESH, bool turnOffScreen = false);
  // Starts a mode-bound pass. Absolute uploads must cover both complete planes
  // (full buffers or consecutive strips per plane) before displayGrayBuffer().
  // False means the requested mode is unavailable; no base was painted.
  bool displayGrayscaleBase(GrayscaleMode mode, RefreshMode fallback = HALF_REFRESH, bool turnOffScreen = false);
  void copyGrayscaleBuffers(const uint8_t* lsbBuffer, const uint8_t* msbBuffer);
  void copyGrayscaleLsbBuffers(const uint8_t* lsbBuffer);
  void copyGrayscaleMsbBuffers(const uint8_t* msbBuffer);
  enum GrayPlane { GRAY_PLANE_LSB, GRAY_PLANE_MSB };
  void writeGrayscalePlaneStrip(GrayPlane plane, const uint8_t* rows, uint16_t yStart, uint16_t numRows);
  // Current mode availability, including output inversion and base readiness.
  // A query does not alter the pending refresh or the plane encoding.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const;
  // Compatibility wrappers for Overlay mode.
  bool supportsBusyGrayscaleStaging() const;
  void prepareGrayscaleTarget();
  bool supportsStripGrayscale() const;
  // True when displayGrayscaleBase() defers the base activation so the gray
  // planes join it in one waveform (Paper Mono) - see PanelDriver.
  bool combinesGrayscaleBase() const;
  // Restore controller RAM and frameBuffer to the given BW baseline after
  // grayscale. Available in both buffer modes (CrossPoint's dual-buffer HAL
  // wraps it directly).
  void cleanupGrayscaleBuffers(const uint8_t* bwBuffer);
  // Absolute 16-level image (Picco SE0400NQW47, Metalio E-Ink4-Plus): `levels` is 4 bpp, 0 = white
  // .. 15 = darkest, two pixels per byte (high nibble = left pixel), panel-native
  // rows (getDisplayWidth()/2 bytes each). The framebuffer is not used. The next
  // display call first returns the image's drive, then clears with a full
  // refresh. False when unsupported (other panels, inverted output).
  // FREEINK_HAS_GRAY16 lets a consumer test for these calls.
#define FREEINK_HAS_GRAY16 1
  bool supportsGray16Image() const;
  // mode: as displayGray16Base() picks its turn. FAST_REFRESH asks for the
  // panel's fast turn and HALF_REFRESH for a clean draw; FULL_REFRESH is free
  // for a driver with a third behaviour. What each does is panel-defined (see
  // PanelDriver::displayGray16Image).
  bool displayGray16Image(const uint8_t* levels, RefreshMode mode = HALF_REFRESH, bool turnOffScreen = true);
  // The same, left running like displayBufferAsync() where the driver can: the next waitRefreshComplete() or display
  // call waits it out. The driver has taken `levels` over when this returns.
  bool displayGray16ImageAsync(const uint8_t* levels, RefreshMode mode = HALF_REFRESH, bool turnOffScreen = true);
  // Carry a 16-level image's owed drive across deep sleep (PanelDriver::exportGray16State): export before sleeping,
  // import at any time after begin(), and the next display call gives the drive back.
  size_t gray16StateSize() const;
  size_t exportGray16State(uint8_t* out, size_t len) const;
  bool importGray16State(const uint8_t* in, size_t len);
  bool setGray16Turn(uint8_t scrubEvery);
  // 16-level text in two steps (PanelDriver::beginGray16Text): the full-ink
  // base first, then the edge tones. `base` is a 1 bpp frame.
  bool beginGray16Text(const uint8_t* base, const uint8_t* soft = nullptr);
  bool finishGray16Text(const uint8_t* levels, bool turnOffScreen = true);
  bool setGray16TextSoftPull(uint8_t frames);
  // Calibration: coarse-black and pull-back doses and the fast-turn erase, in frames.
  bool setGray16Passes(const uint8_t black[3], const uint8_t white[3], uint8_t erase);
  // Calibration hook: paths[l] = {black dose index 0..3, white dose index 0..3, deep 0/1}.
  // setGray16Levels(nullptr) returns to the built-in levels where the driver supports it.
  bool setGray16Levels(const uint8_t (*paths)[3]);
  bool getGray16Levels(uint8_t (*paths)[3]) const;
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Restore controller RAM and frameBuffer to the BW baseline after grayscale.
  // frameBufferActive is the only valid source, and the driver's baseline only
  // while it is known to hold the frame on the glass (displayedFrame()): the
  // caller is always inside a grayscale plane pass, which has left frameBuffer
  // holding a PLANE, so there is no fallback. Otherwise (the secondary lent,
  // released, or back from a lend that did not say it holds that frame) the
  // driver is told there is no baseline and takes a clean sync on its next push.
  // frameBuffer takes the secondary's frame wherever there is a secondary. Call
  // once per page-turn after displayGrayBuffer() to ensure the next BW draw
  // targets a valid BW frame.
  void cleanupGrayscaleWithPreviousBuffer();
#endif

  void displayBuffer(RefreshMode mode = FAST_REFRESH, bool turnOffScreen = false);

  // Non-blocking refresh: pushes the frame, starts the panel waveform, and
  // returns (~25 ms) while the panel refreshes on its own (~0.3-2 s). Poll
  // refreshBusy(); the framebuffer is free to redraw the moment this returns
  // (the panel refreshes from its own RAM copy). Any blocking display call
  // waits out a pending async refresh first. In single-buffer mode this costs
  // one extra frame buffer (lazily heap-allocated) holding the last-displayed
  // frame as the differential baseline; if that allocation fails it falls
  // back to the blocking path.
  void displayBufferAsync(RefreshMode mode = FAST_REFRESH);
  // Async refresh without the single-buffer shadow (no extra RAM). The caller
  // promises (a) not to touch the framebuffer until the refresh completes
  // (waitRefreshComplete() / refreshBusy()==false / any blocking call), and
  // (b) to rebuild the controller's differential baseline itself before the
  // next differential update — e.g. the tiled-grayscale reader path, whose
  // cleanupGrayscaleBuffers() resyncs the baseline from the framebuffer.
  // In dual-buffer mode this is identical to displayBufferAsync().
  void displayBufferAsyncNoShadow(RefreshMode mode = FAST_REFRESH);
  // True while an async refresh is still running on the panel, and through any settle its driver keeps after the
  // waveform before the next command (PanelDriver::settlingAfterWaveform()): a host that polls this off its bus lock
  // spends that settle with the bus free, where the blocking finish would hold it.
  bool refreshBusy();
  // Once refreshBusy() reads false: starts the pending refresh's next long waveform, if it has one
  // (PanelDriver::startNextWaveform()), and returns true; poll refreshBusy() again then. It sends planes, so a host
  // that polls without its bus lock takes the lock for this call. The finish is still owed either way.
  bool startNextWaveform();
  // Live hardware BUSY pin state (true while any refresh waveform is active,
  // including inside a synchronous setRefreshIdleHook() callback).
  bool isRefreshBusy() const;
  // Block until a pending refresh completes (no-op when none is): the async
  // window drains via the ISR edge wait (finishDisplayAsync), a trigger/complete
  // split via syncPendingAsync's displayFinish path.
  void waitRefreshComplete() {
    finishDisplayAsync();
    syncPendingAsync();
  }
  // True when the active driver's displayAsync() genuinely returns while the
  // panel refreshes; false where it falls back to a blocking refresh. Callers
  // can skip overlap scaffolding (e.g. whole-plane grayscale buffers) when
  // there is nothing to overlap.
  bool supportsAsyncRefresh() const;
  // Whether the active driver can return while its waveform runs at all: what supportsAsyncRefresh() answers
  // whenever the output is not inverted. For a host deciding what to offer on this panel (a setting that only pays
  // with an overlapping refresh), which must not change with Dark Mode. False before begin().
  bool panelSupportsAsyncRefresh() const;

  // What the facade does with this panel, for hosts planning around it. Ask these
  // rather than isX3Mode(): each answers the one question a host has, and the
  // facade's own refresh decisions below are made by these very predicates, so
  // the answer cannot drift from the behaviour.
  //
  // A FAST refresh diffs against the previous frame the HOST keeps: the secondary
  // buffer, or the RED plane seeded from it (syncRedRamFromFrameBuffer()). So while
  // the secondary is released, lent or not known to hold the frame on the glass, a
  // FAST diffs against the plane where the facade knows the plane holds that frame
  // (oldPlaneCurrent()) and is a HALF otherwise (a driver that has not said what it
  // diffs against keeps the older rule: a HALF unless the caller opted in with
  // setSingleBufferFastDiff), and a dramatic frame change
  // can under-drive pixels. False on the X3 panel path, whose controller baseline
  // (DTM1) is re-synced by the driver: there a release costs no FAST refreshes and
  // needs no seed. Keyed on the panel selection, not on the driver -- the X4-family
  // UltraChip drivers re-sync their own DTM1 too, but the facade still feeds them
  // the host frame; see the PanelSel/baseline-model split in the firmware notes.
  // Also false on an X4 whose controller keeps RED itself (trustsRamPingPong()): a
  // release then costs no FAST refreshes and needs no seed there either.
  bool fastRefreshNeedsHostFrame() const;
  // An asynchronous refresh keeps the LIVE frame buffer in use until it completes:
  // the driver re-reads it after the waveform and the facade keeps no shadow copy,
  // so the refresh stays pending (isRefreshPending()) for the whole waveform and
  // the host must not draw into the frame buffer meanwhile. The X3 panel path.
  bool asyncRefreshHoldsFrameBuffer() const { return _panelSel == PanelSel::X3; }
  // See PanelDriver::ghostsUnderFastRefresh(). False before begin().
  bool ghostsUnderFastRefresh() const;

  // True when the driver can defer and redraw-safe storage is available or
  // can be allocated in PSRAM. Allocation can still fail at submission.
#if defined(EINK_DISPLAY_SINGLE_BUFFER_MODE) && !FREEINK_FB_PSRAM
  constexpr bool supportsAsyncShadowRefresh() const { return false; }
#else
  bool supportsAsyncShadowRefresh() const;
#endif

  // End-of-frame idle power policy, for the drivers that implement it (Picco's
  // SSD2677, the SSD1677, the Murphy's UC8253); a no-op on the others. Call
  // under the same bus/render lock as drawing, after ALL grayscale uploads and
  // cleanup. Completes pending refreshes, then powers down analog circuitry,
  // not RAM. Where a FAST diffs against the controller's previous-frame plane, that plane no longer counts as the
  // frame on the glass (oldPlaneCurrent()): the SSD1677's power-down undoes a RAM ping-pong swap.
  void powerOffBetweenFrames();
  // True while halting the chip (light sleep) would harm the panel: a refresh is pending, or the chip scans the panel
  // itself (SQUID) and is still at it, or holds its rails up with a timer of its own. For the latter call
  // powerOffBetweenFrames() and ask again: it does not wait for the panel's rest after a refresh.
  bool panelNeedsChip() const;
  // Starts powering the panel up for a refresh the host is about to draw, without waiting: the controller's power-on
  // runs while the host renders, and the refresh's first write waits out what is left of it. Nothing while a refresh
  // is pending or the rails are up, and nothing on a driver without beginPowerOn().
  void beginPowerOn();
  // True when the selected driver can use an ordinary deferred B/W refresh as
  // the base for a following grayscale pass.
  bool supportsAsyncGrayscaleBase() const;
  bool supportsDeferredGrayscaleBase() const;
  // Framebuffer must remain unchanged until waitRefreshComplete().
  bool displayGrayscaleBaseAsync(RefreshMode fallback = FAST_REFRESH);

  // ------------------------------------------------------------------------
  // CrossPoint EInkDisplay compatibility surface.
  //
  // These preserve the exact method names CrossPoint's HalDisplay / GfxRenderer
  // call, so that firmware builds unchanged through the EInkDisplay alias. Where
  // FreeInk's driver architecture already subsumes a CrossPoint optimization
  // (X4 RED-RAM baseline, single-buffer fast differential) the shim is a thin
  // state accessor; the real behavior lives in the driver.
  // ------------------------------------------------------------------------

  // Two-call refresh split. triggerDisplay() loads RAM and fires the waveform;
  // on X3 it returns while the ~130-770 ms waveform runs so the render task can
  // overlap non-SPI work, and completeDisplay() waits it out and performs the
  // post-waveform DTM1 sync + conditioning. On X4 the refresh completes inside
  // triggerDisplay() (short waveform, RED re-seeded inline) and completeDisplay()
  // is a no-op — matching CrossPoint's behavior. The framebuffer must not be
  // overwritten between the two calls; see PanelDriver::displayStart.
  void triggerDisplay(RefreshMode mode = FAST_REFRESH, bool turnOffScreen = false);
  void completeDisplay();

  // X4 async variant of the trigger/complete split (CrossPoint
  // EInkDisplay::triggerDisplayAsync/finishDisplayAsync). triggerDisplayAsync()
  // performs the full update (RAM writes, MASTER_ACTIVATION, buffer swap) but
  // returns while the waveform runs; finishDisplayAsync() sleeps until it
  // completes (busy-wait power/slice hooks active) and clears the pending
  // state. Between the calls the caller may do CPU/RAM-only work — with both
  // buffers held, the write framebuffer is free (the swap already happened);
  // with the secondary lent or released the one buffer is the frame being shown,
  // which the finish may still read, so it must not be drawn into before that —
  // but must issue no display/bus operation; same-task contract as
  // triggerDisplay()/completeDisplay(). Every blocking display call self-heals
  // by waiting out an unfinished async refresh first (syncPendingAsync()).
  //
  // On X3, triggerDisplayAsync() falls back to triggerDisplay() — already
  // non-blocking there, with completeDisplay() as its finish — and
  // finishDisplayAsync() is a no-op.
  void triggerDisplayAsync(RefreshMode mode = FAST_REFRESH, bool turnOffScreen = false);
  void finishDisplayAsync();

  // True while a deferred refresh is in flight (any of the async/trigger entry
  // points until the finish/wait is consumed). Safe to read from a task that is
  // not the one driving the display, without the host's display lock: the answer
  // may be stale by the time it acts, so use it only to skip work the next
  // display call does anyway (a host's early power-on for a page turn).
  bool isRefreshPending() const { return _refreshPending.load(std::memory_order_acquire); }

  // Whether the controller's previous-frame plane (the SSD1677's RED) holds the frame the panel last showed, so a
  // FAST with no host frame diffs against the glass. Tracked, never assumed: set by a HALF or FULL, by a FAST with
  // no host frame (the driver then syncs the plane), by a FAST given `prev` only where the controller copies the new
  // frame itself (PanelDriver::oldPlaneFollowsRefresh()), by a seed or a gray cleanup from the displayed frame;
  // cleared by everything else that writes controller RAM. Meaningful where fastRefreshNeedsHostFrame(). A FAST with
  // no host copy of the frame on the glass diffs against the plane only while this is true, and runs as a HALF
  // otherwise (a driver whose FAST reads the plane: PanelDriver::FastBaseline::OldPlane). For such a driver a borrow,
  // a release and lendScratch() seed the plane where it is false and the secondary holds the frame on the glass
  // (lendScratch() also for a driver on the X4's boards that has not said). A refresh in flight counts as finished.
  bool oldPlaneCurrent() const { return _oldPlaneCurrent; }
  // CrossPoint's name for the same: always false on the X3, whose baseline lives in DTM1.
  bool isRedRamSynced() const { return _panelSel != PanelSel::X3 && _oldPlaneCurrent; }
  // Re-establish the X4 RED-RAM differential baseline from the displayed frame: the secondary, or the write buffer
  // while the secondary is away (the caller's statement that it is the frame on the glass). For a driver whose FAST
  // reads the plane (PanelDriver::FastBaseline::OldPlane) it writes nothing where the plane is current already or the
  // secondary is not known to hold the frame on the glass; for any other driver it writes the secondary either way.
  // Single-buffer builds keep no copy to seed from and do nothing; kept for API parity.
  void syncRedRamFromFrameBuffer();
  // True while the secondary buffer holds the frame on the glass: a display left it there, and
  // nothing has changed either since (a lend, its return, a canvas push, a mask, an inversion).
  // syncRedRamFromFrameBuffer() seeds RED from this buffer, so a host about to lend it and keep
  // FAST refreshes on the seeded RED asks first whether the seed would be the frame on screen:
  // after a lend has come back the buffer holds whatever the write buffer held. Always false
  // without a secondary buffer, and while the output is inverted.
  bool secondaryHoldsFrameOnScreen() const;
  // The frame the panel shows, as the host drew it: the secondary while it is known to hold it, else nullptr
  // (while lent too, even where the framebuffer holds it: endScratchLend() takes the caller's word on that). Unlike
  // secondaryHoldsFrameOnScreen() it stays valid while the output is inverted: the host buffers keep
  // the logical frame and only the bytes sent to the controller are inverted, so a host can compare
  // its next frame with this one in either polarity. Read-only; always nullptr in single-buffer mode.
  const uint8_t* displayedFrame() const;

  // Opt in to X4 fast differential against the controller's retained RED-RAM baseline
  // while the secondary buffer is released. When set, a FAST refresh with no secondary
  // buffer keeps diffing against RED — the caller must have seeded it with
  // syncRedRamFromFrameBuffer() before releasing. When clear, such a FAST refresh
  // downgrades to HALF (see resolveReleasedMode) so it can't ghost off a stale baseline.
  // Read only for a driver that has not said what its FAST diffs against
  // (PanelDriver::fastBaseline()); for the others the facade decides from what it
  // tracks, and the flag changes nothing. Kept for CrossPoint parity.
  void setSingleBufferFastDiff(bool enabled) { _singleBufferFastDiff = enabled; }
  bool singleBufferFastDiff() const { return _singleBufferFastDiff; }

  // X3-only: pick the fast (community) vs accurate (OEM) grayscale LUT bank.
  // FreeInk's X3 driver currently carries the single community `_gc` bank, so
  // this stores the preference for getFastGrayscaleLut() but does not yet switch
  // banks; see Uc8253X3Driver. No effect on X4.
  void setFastGrayscaleLut(bool fast) { _fastGrayscaleLut = fast; }
  bool getFastGrayscaleLut() const { return _fastGrayscaleLut; }

  // True when the runtime-selected panel is the Xteink X3 (X4 returns false).
  bool isX3Mode() const { return _panelSel == PanelSel::X3; }

  // EXPERIMENTAL: Windowed update - display only a rectangular region. An empty rectangle, or one that leaves the
  // panel, does nothing. Keep the rest of the framebuffer unchanged: a driver may scan the full panel.
  void displayWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool turnOffScreen = false);
  // Replace the rectangle with B/W framebuffer pixels while retaining the grayscale outside it.
  // Returns false without repainting when the driver cannot preserve the visible frame.
  bool canUpdateGrayscaleWindow() const;
  bool displayGrayscaleWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h);
  void displayGrayBuffer(bool turnOffScreen = false, const unsigned char* lut = nullptr, bool factoryMode = false);
  // displayGrayBuffer() without its wait, where the driver splits it (PanelDriver::displayGrayStart()): the gray
  // waveform is left pending, as displayBufferAsync() leaves a B/W one. Poll refreshBusy(); any display call, the
  // grayscale cleanup included, finishes it first. The frame buffer may be drawn into meanwhile: the controller drives
  // the planes it holds. True when the refresh is pending; false when it ran whole, or showed nothing.
  bool displayGrayBufferAsync(bool turnOffScreen = false);
  // Single-push grayscale: composes the framebuffer (B/W) with the staged
  // LSB/MSB planes and displays them as one waveform. Falls back to a plain
  // B/W displayBuffer() when the driver cannot, or when the output is inverted
  // and the driver cannot mirror its greys (invertsGrayFrame()).
  bool supportsGrayFrame() const;
  // The selected driver keeps the single push's greys on an inverted frame: see
  // PanelDriver::invertsGrayFrame(). The plane pair of the two-push flow never
  // does, whatever this says.
  bool invertsGrayFrame() const;
  // PanelDriver::picturesWantFull(). Inverted output does not change the answer.
  bool picturesWantFull() const;
  bool supportsOnePassText() const;
  // Pages that follow go through the single push (see PanelDriver::setOnePassText).
  void setOnePassText(bool on);
  // True while book pages are presented (see PanelDriver::setReaderRefresh).
  void setReaderRefresh(bool reading);
  // One-pass text with no memory beyond the two frame buffers (the X3, the X4). The buffer that holds the
  // frame on screen becomes the old plane: it keeps what was white and stays white, and the write
  // buffer pointer moves to it so the host draws the page's gray into it (set bits only). Then
  // displayOnePassFrame() puts page and gray up in one refresh and makes the page the frame on
  // screen. Null when the frame on screen is not known, after a lend or a window update say: the
  // host then takes its two-pass path.
  // A host that shows something else instead simply does: any other display, a change of polarity and
  // syncWriteBufferFromActive() (which brings the page back) give the mask up, and
  // displayOnePassFrame() is a plain displayBuffer() from then on. While the mask is out the page is in
  // the second buffer, so nothing lends or releases that.
  bool composesOnePassText() const;
  uint8_t* beginOnePassMask();
  void displayOnePassFrame(RefreshMode mode, bool turnOffScreen = false);
  // Development builds only: both RAM planes and an external LUT as given, one blocking refresh (see
  // PanelDriver::displayLabFrame()). False where the driver has no such path.
  bool displayLabFrame(const uint8_t* bw, const uint8_t* red, const uint8_t* lut);
  // Register writes sent with every lab frame until cleared (PanelDriver::setLabRegisters()).
  bool setLabRegisters(const uint8_t* records, size_t len);
  void displayGrayscaleFrame(RefreshMode mode, bool turnOffScreen = false);
  // Deferred displayGrayscaleFrame(): returns while the waveform runs where the
  // driver can. The caller owes a completeDisplay()/finishDisplayAsync() before it
  // next touches the panel -- exactly like triggerDisplay(). Falls back to the
  // blocking form (and leaves nothing pending) on a driver that cannot overlap.
  void triggerGrayscaleFrame(RefreshMode mode, bool turnOffScreen = false);

  // Grey levels this panel can land in one refresh. Four on every dual-plane
  // controller -- that is the size of the (old, new) selector state space, not a
  // tuning choice -- and more only where the driver keeps a multi-bit buffer of
  // its own. Callers use it to choose a rendering strategy, so it reports 4
  // whenever the borrow below cannot be served, inverted output included.
  uint8_t grayLevels() const;
  // Borrow the driver's composition buffer to paint 8-bit grey into directly:
  // one byte per pixel (0x00 black, 0xFF white), `stride` bytes per row, panel
  // height rows, panel orientation. nullptr when unavailable. The loan ends at
  // displayGray8Canvas() or at the next ordinary refresh, which rebuilds the
  // buffer from the 1-bpp framebuffer regardless.
  uint8_t* borrowGray8Canvas(uint16_t* stride);
  // False when nothing was drawn (inverted output, no canvas lent, or the driver
  // refused the push): the panel keeps the previous frame, and the caller draws
  // this one another way.
  bool displayGray8Canvas(RefreshMode mode, bool turnOffScreen = false);
  void displayGrayCalibration(uint16_t customX, uint16_t customY, uint16_t customW, uint16_t customH);

  void refreshDisplay(RefreshMode mode = FAST_REFRESH, bool turnOffScreen = false);

  // Hint the X3 policy to run a one-shot full resync on next update.
  void requestResync(uint8_t settlePasses = 0);
  // True asks overlay passes for every gray level (see PanelDriver::setOverlayFullTone).
  void setOverlayFullTone(bool fullTone);
  // Single-tone text darkness hint (0 = Normal, 1 = Dark, 2 = Darker; see PanelDriver::setTextDarkness).
  void setTextDarkness(uint8_t level);
  // One-shot work to run while the next display call's page-turn waveform
  // drives the panel; it lasts for that one call. It must not touch the
  // display or write its frame buffer, and runs with the caller's locks held
  // (see PanelDriver::setRefreshIdleHook). Only drivers that support it run it.
  void setRefreshIdleHook(void (*hook)(void* ctx), void* ctx);
  // Physical-pixel rectangle; restore=true removes the overlay from the retained gray image.
  bool displayRetainedGrayscaleOverlay(uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool restore = false);
  // After begin(): the caller vouches that the controller already holds the frame on the panel, so the first refresh
  // need not be a clean one. begin() does not put one there: write it first (cleanupGrayscaleBuffers()).
  void skipInitialResync();
  // Restore the controller's baseline from the current framebuffer (which
  // already matches the visible Quick Resume frame on the glass) without
  // refreshing the panel. Returns true when a differential first paint is safe.
  // Only for glass that shows a pure black and white frame: any gray on it is
  // recorded as white or black, then held, so it stays on the next page.
  bool restoreVisibleFrame();
  // The glass shows this B/W frame, e.g. an image left on the panel before a
  // reboot (see PanelDriver::setGlassFrame).
  void setGlassFrame(const uint8_t* bwBuffer);
  void beginDisplayWork();
  void abortPostRefresh();
  bool postRefreshAborted() const;
  // True when the last display sequence actually reached the panel. Panels
  // which paint synchronously always report true, so refresh-cadence callers
  // behave exactly as before on them.
  bool displayCommitted() const;
  void runMaintenance();
  bool hasPendingMaintenance() const;
  bool needsControllerIdle() const;
  void controllerIdle();
  // Free-Ink main's name for beginPowerOn().
  void preparePowerOn() { beginPowerOn(); }

  // debug function
  void grayscaleRevert();

  // Development diagnostics of the controller's RAM planes, for Witch Reader #1067's question: does the X4's RAM
  // ping-pong keep the previous-frame plane current by itself? Built with FREEINK_PLANE_DIAGNOSTICS, for the X4's
  // SSD1677 only; anywhere else each of these returns false. The caller holds the bus, and nothing draws or refreshes
  // meanwhile. A refresh in flight is finished first.
  using PlaneSink = void (*)(void* ctx, const uint8_t* bytes, uint16_t len);
  // Streams the B/W plane, or the previous-frame plane (RED), in chunks and in frame-buffer order. About a second.
  bool readControllerPlane(bool previousFrame, PlaneSink sink, void* ctx);
  // Writes the RAM ping-pong bit and reads it back: true when it now reads as asked. A reset (begin(), a wake) sets
  // it again as the panel's OTP and the driver have it.
  bool setRamPingPong(bool on);
  // Whether ping-pong reads on (PanelDriver::oldPlaneFollowsRefresh()). Not a diagnostic: in every build.
  bool ramPingPongOn() const;
  // Whether the controller keeps its previous-frame plane itself and the host leaves it to it
  // (PanelDriver::FastBaseline::OldPlaneKept): on the X4's SSD1677 while RAM ping-pong reads on, unless a host turned
  // the trust off. A FAST then writes only the new frame where the facade knows the plane is current (with or without
  // a secondary), nothing is synced after it, and fastRefreshNeedsHostFrame() is false, so a host treats the X4 as it
  // treats the X3. In every build. Off, the driver loads the plane from the host frame and syncs it
  // after a FAST, as before the X4's camera test (Witch Reader, 2026-12-11). Returns trustsRamPingPong(). Safe to
  // switch at any time: a host may go on acting on the old answer of fastRefreshNeedsHostFrame() until it asks again,
  // and either answer keeps the facade's tracking right.
  bool setTrustRamPingPong(bool on);
  bool trustsRamPingPong() const;
  // Diagnostics only (FREEINK_PLANE_DIAGNOSTICS, the X4): the host leaves the plane to the controller even while
  // ping-pong reads off, so nothing keeps it current. The fault a glass test must show; false elsewhere.
  bool setTrustEvenIfOff(bool on);

  // LUT control
  void setCustomLUT(bool enabled, const unsigned char* lutData = nullptr);

  // Power management
  void deepSleep();
  // Measures and records VCOM_DC on panels that support it (EEGO A4): several
  // seconds, and the image on screen is disturbed, so redraw afterwards.
  void refreshVcom();
  // True while refreshVcom() has readings left to collect (see PanelDriver::wantsVcomReading).
  bool wantsVcomReading() const;
  // How light the panel's four image gray levels look (black, dark, light,
  // white; 0 = black, 255 = white). Even spacing when no driver is selected.
  void imageGrayLevels(uint8_t levels[4]) const;

  // Optional hooks fired around long BUSY waits (~0.3-2 s per refresh), so host
  // firmware can apply its own power policy (e.g. reduce the CPU clock) for the
  // wait window. Forwards to the bus, which owns every driver's busy-polling.
  // See EpdBus::setBusyWaitHooks for firing semantics.
  void setBusyWaitHooks(void (*beginHook)(), void (*endHook)()) { _bus.setBusyWaitHooks(beginHook, endHook); }

  // Optional slice hook replacing the BUSY poll delay once a wait has proven
  // long, so host firmware can sleep through the refresh instead of polling.
  // See EpdBus::setBusyWaitSliceHook for the contract.
  void setBusyWaitSliceHook(bool (*sliceHook)(int8_t busyPin, uint8_t busyLevel)) {
    _bus.setBusyWaitSliceHook(sliceHook);
  }

  // Access to frame buffer
  uint8_t* getFrameBuffer() const { return frameBuffer; }
  bool framebufferReady() const { return frameBuffer != nullptr; }

  // Copy the just-displayed frame (frameBufferActive) back into the write buffer.
  // displayBuffer() ends with swapBuffers(), so the write buffer would otherwise
  // hold the frame from two refreshes ago. Call this before patching a few regions
  // and re-displaying instead of fully re-rendering. No-op in single-buffer mode.
  // Copies the secondary whether or not it still holds the frame on the glass;
  // restoreDisplayedFrame() is the form that knows.
  void syncWriteBufferFromActive() const;

  // The next draw is an overlay on what the panel shows (a popup, a notice, a
  // screenshot's base): the write buffer takes the frame on the glass, as the
  // host drew it, and the call returns true. Only from the frame the facade
  // tracks as that one (displayedFrame()). Where it tracks none it changes
  // nothing and returns false, and the caller redraws its frame instead of
  // composing over whatever the write buffer holds: while the secondary is
  // released or lent (even where the framebuffer still is the frame on the
  // glass: a draw into it is not seen), after a lend's return or a realloc
  // without a word, after an inversion until the next push, and always in
  // single-buffer mode. Witch Reader #1067's L2 was the other way: a popup
  // over Book Search's list composed over the list one update back, copied
  // from a secondary that a lend's return had seeded from the write buffer.
  // Touches no panel RAM.
  bool restoreDisplayedFrame() const;

  // Release the framebuffer(s) — and the single-buffer async shadow — back to
  // the heap. After this call no display operations may be performed until
  // reallocBuffers() (or begin()) runs; the panel keeps showing its last
  // refreshed image. Two intended uses: transient sessions that reboot on
  // exit (e.g. a web UI), and lending ~48-100 KB to a memory-hungry phase
  // such as a chapter layout build. Safe no-op if already released.
  void releaseBuffers();

  // Reallocate after releaseBuffers(): buffers come back white (0xFF), so the
  // caller must fully redraw before the next display call. Returns false if
  // the heap cannot supply the buffers (the display is then unusable).
  bool reallocBuffers();

  // Lend the primary framebuffer's STORAGE to a transient in-heap build (a
  // chapter/catalog layout) WITHOUT freeing it. Unlike releaseBuffers() +
  // reallocBuffers(), the allocation never moves: freeing and re-mallocing
  // the 48 KB relocated it to a fresh heap position each cycle and
  // progressively fragmented the (PSRAM-less) heap until large arenas could
  // no longer be allocated. Here the caller borrows the framebuffer's own
  // bytes as build scratch; rendering is unavailable (getFrameBuffer() is
  // null) until returnBuildStorage(). Returns the buffer and its usable byte
  // length; null if already lent. Single-buffer path only (the C3 case).
  uint8_t* lendBuildStorage(uint32_t* sizeOut);

  // Reclaim the storage lent by lendBuildStorage(): re-enables rendering and
  // clears the framebuffer to white (the build overwrote it), so the caller
  // must fully redraw. Cannot fail (no allocation). No-op if not lent.
  void returnBuildStorage();

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Release only the secondary (previous-frame) buffer to free ~48-52 KB
  // temporarily — e.g. during chapter compilation when no rendering is
  // happening. Available on every dual-buffer build (not just PSRAM ones):
  // CrossPoint's C3 lends the buffer out of internal DRAM. BW display keeps working.
  // Fast differential refresh continues where the controller's plane holds the
  // frame on the glass (oldPlaneCurrent(): a seed with syncRedRamFromFrameBuffer()
  // just before the release, RAM ping-pong, or, for a driver whose FAST reads the
  // plane, the release's own seed from a secondary that holds the frame on the
  // glass); the SSD1677 driver then diffs
  // against — and re-seeds — the controller's retained RED plane. Otherwise a FAST
  // refresh runs as a HALF so it can't ghost off a stale baseline (for a driver that
  // has not said what it diffs against: unless the caller opted in with
  // setSingleBufferFastDiff(true), see resolveReleasedMode). Grayscale AA is
  // unavailable until restored with reallocSecondaryBuffer(). No-op if already released,
  // or while a one-pass mask is out (beginOnePassMask()). Returns true if freed.
  bool releaseSecondaryBuffer();

  // Reallocate the secondary buffer after releaseSecondaryBuffer(). Seeds it
  // from the live framebuffer — the on-screen frame in released mode, if the
  // host has not drawn since — but cannot vouch for that: the secondary is not
  // the displayed frame (displayedFrame() is nullptr) until the next push, and
  // the next FAST diffs against the controller's plane instead (the one-shot
  // below). Call BEFORE drawing the next frame into the framebuffer. Returns
  // true on success, and when the secondary is already there (changing
  // nothing); false if malloc fails or the secondary is lent.
  bool reallocSecondaryBuffer();

  // Returns true if the secondary buffer is currently allocated.
  bool hasSecondaryBuffer() const;

  // Lend the secondary buffer's memory to the host WITHOUT freeing it: the
  // display drops to single-buffer mode exactly like releaseSecondaryBuffer()
  // (same fast-diff/refresh semantics apply), but the block stays owned here
  // and is handed to the caller for scratch use (e.g. a section-build arena).
  // Unlike release/realloc, the memory never enters the heap, so nothing can
  // allocate inside it and returnSecondaryBuffer() CANNOT fail — the
  // realloc-failure / fragmented-hole class of bugs is impossible by
  // construction. Returns nullptr if there is no secondary buffer, if it is
  // already lent, or while it holds a page whose one-pass mask is out
  // (beginOnePassMask()). *size receives the block size.
  uint8_t* borrowSecondaryBuffer(size_t* size);

  // borrowSecondaryBuffer() for a host that works while the refresh it just
  // started is still painting. A pending refresh's finish reads only the frame it
  // displays, if anything (the X3's and the X4's UltraChip controllers re-sync
  // DTM1 from it; the SSD1677 writes it to a plane it still owes the frame),
  // so the block lent is the one the host would have drawn into next, and the
  // displayed frame becomes the single framebuffer: nothing waits for the
  // waveform. getFrameBuffer() then returns another pointer, and the caller owes
  // finishDisplayAsync() before it next writes the framebuffer. On a panel whose
  // FAST diffs against a host frame (fastRefreshNeedsHostFrame()), the start took
  // the previous frame into RED; a FAST while lent diffs against RED only where the
  // facade knows RED holds the frame on the glass (RAM ping-pong, or a seed with
  // syncRedRamFromFrameBuffer after the finish), and runs as a HALF otherwise. With
  // no refresh pending it is borrowSecondaryBuffer().
  uint8_t* borrowSecondaryBufferDuringRefresh(size_t* size);

  // Take the lent block back and restore dual-buffer mode. Seeds the buffer
  // from the live framebuffer, which the facade does not take for the frame on the
  // glass: the next FAST diffs against the controller's plane where that holds it,
  // and runs as a HALF otherwise (for a driver that has not said what it diffs
  // against, the one-shot RED-baseline handling), identical to
  // reallocSecondaryBuffer() (the build clobbered the contents).
  // Returns false only if nothing was lent.
  bool returnSecondaryBuffer();

  // A lend of the secondary's block that says what the host keeps, so the facade keeps track of the frame on the
  // glass through it (Witch Reader #1067). The calls above are unchanged.
  //  - LendKeeps::DisplayedFrame: the frame on the glass stays there and the host wants memory, not a frame. Where the
  //    secondary is known to hold that frame (displayedFrame()), the block lent is the write buffer's, which holds an
  //    older frame, and the frame on the glass becomes the single framebuffer, as in
  //    borrowSecondaryBufferDuringRefresh(): no copy, and a refresh in flight goes on. getFrameBuffer() then returns
  //    another pointer. Where it is not known, the secondary is lent, as for WriteBuffer.
  //  - LendKeeps::WriteBuffer: the write buffer holds a frame being drawn or staged and stays as it is. The secondary
  //    is lent, and with it the host's copy of the frame on the glass.
  // Before the host's copy goes, the controller's previous-frame plane takes that frame, where a FAST reads the plane
  // and it does not hold the frame already (oldPlaneCurrent(); never with RAM ping-pong on): one plane write. Pushes
  // while lent are single-buffered, as after borrowSecondaryBuffer(). Returns nullptr where borrowSecondaryBuffer()
  // does; *size receives the block size.
  enum class LendKeeps : uint8_t { WriteBuffer, DisplayedFrame };
  uint8_t* lendScratch(LendKeeps keeps, size_t* size);

  // Ends a lend from lendScratch() or borrowSecondaryBuffer(): the block comes back as the secondary, seeded from the
  // framebuffer. WriteBufferHolds::DisplayedFrame is the caller's word that nothing was drawn into the framebuffer since
  // the lend began, or since the last push while lent. The facade takes it where it knows the framebuffer was the frame
  // on the glass at that point and nothing has changed the glass since: the secondary is then the tracked frame on the
  // glass again (displayedFrame()), and the next FAST diffs against it. Otherwise, and for Unknown, this is
  // returnSecondaryBuffer(). Built with FREEINK_CHECK_LEND_STATEMENTS, the facade also checks the word against a digest
  // of the framebuffer taken at that point, and refuses it where they differ: a pass over the framebuffer at the lend,
  // at each push while lent and here, for host tests and development builds. A refused word leaves displayedFrame()
  // null. Returns false only if nothing was lent.
  enum class WriteBufferHolds : uint8_t { Unknown, DisplayedFrame };
  bool endScratchLend(WriteBufferHolds holds);
#endif  // !EINK_DISPLAY_SINGLE_BUFFER_MODE

  // Save the current framebuffer to a PBM file (desktop/test builds only)
  void saveFrameBufferAsPBM(const char* filename);

 private:
  void selectDriver();
  // Shared body of drawImage()/drawImageTransparent(). transparent=true ANDs
  // (black-only); false overwrites. Handles non-byte-aligned x per-pixel.
  void blitImage(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool fromProgmem,
                 bool transparent) const;
  // Block until a pending async refresh completes (no-op when none is).
  // Every blocking panel operation calls this before touching the bus.
  void syncPendingAsync();
  // displayGrayBuffer()'s body; leavePending asks the driver to split the refresh. True when it is pending.
  bool grayBufferPass(bool turnOffScreen, const unsigned char* lut, bool factoryMode, bool leavePending);
  // After a single-push grayscale frame, which leaves frameBuffer as the write buffer
  // (no swap): copy it into frameBufferActive, the displayed frame the host keeps.
  void keepDisplayedCopy();
  // A single-push grayscale frame that goes out B/W instead (the first frame after a polarity change, or no single
  // push to be had): displayBuffer(), then the buffers as the single push leaves them.
  void displayBufferAsGrayFrame(RefreshMode mode, bool turnOffScreen);
  // Shared body of displayBufferAsync() / triggerDisplayAsync(): fire the
  // update and return while the waveform runs (_asyncPending set).
  void displayAsyncImpl(RefreshMode mode, bool turnOffScreen, bool noShadow = false);
  // One framebuffer-sized heap block (runtime panel's bufferSize, not
  // MAX_BUFFER_SIZE): PSRAM-first where available. Valid only after begin()
  // has seeded geometry / panel selection is final.
  uint8_t* allocFrameBufferStorage() const;
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Downgrade a FAST request to HALF when the secondary (previous-frame) buffer is
  // released and the caller hasn't opted into single-buffer fast-diff — mirrors the
  // open-x4 EInkDisplay::triggerDisplay downgrade. X4 only; see the .cpp for rationale.
  RefreshMode resolveReleasedMode(RefreshMode mode) const;
#endif
  // The one baseline decision for a full-frame refresh (see the .cpp): the mode to run, and in `prev` the host frame
  // the driver may diff against. Single-buffer builds pass the frame they have (the async shadow, or nullptr) in.
  RefreshMode resolveBaseline(RefreshMode mode, const uint8_t** prev);

  EpdBus _bus;
  PanelDriver* _driver = nullptr;

  // Async refresh state: pending flag + (single-buffer mode) a lazily
  // allocated shadow of the last-displayed frame, used as the differential
  // baseline while the app redraws the live framebuffer. _shadowValid drops
  // whenever a blocking display path runs (the controller RAM then holds the
  // baseline again).
  // One pending flag for every deferred refresh (X4 async fire, X3 split);
  // drained by syncPendingAsync() through the driver's displayFinish().
  GrayscaleMode _grayscaleMode = GrayscaleMode::Overlay;
  uint16_t _grayRows[2] = {0, 0};
  bool _grayPassFailed = false;
  void cancelGrayscalePass();
  bool acceptGrayscaleRows(unsigned plane, const uint8_t* data, uint16_t y, uint16_t rows);
  // Atomic: isRefreshPending() is read from other tasks (above); the display's own task writes it.
  std::atomic<bool> _refreshPending{false};
  uint8_t* _asyncShadow = nullptr;
  bool _shadowValid = false;
  // frameBufferActive holds the frame on the glass as the host drew it: set where a display leaves the
  // frame it showed there (swapBuffers, keepDisplayedCopy), cleared by anything that changes either
  // without it, an inversion included (setInverted is the only writer of _inverted). It holds in either
  // polarity; secondaryHoldsFrameOnScreen() adds !_inverted for the callers that need the glass's bytes.
  bool _activeHoldsDisplayed = false;
  // While the secondary is lent: the framebuffer was the frame on the glass when the lend began (lendScratch() kept
  // it) or at the last full-frame push since, and nothing has changed the glass since. What endScratchLend() can take
  // the caller's word on.
  bool _lentFrameShown = false;
  uint32_t _lentFrameDigest = 0;  // the framebuffer's at that point, built with FREEINK_CHECK_LEND_STATEMENTS
  // No host buffer is known to hold the frame on the glass: neither the secondary nor, while lent, the framebuffer.
  // Everything that changes the glass or the host buffers without a known result says so here. A one-pass mask was
  // made from the frame that is going, so it goes too.
  void forgetDisplayedFrame() {
    _activeHoldsDisplayed = false;
    _lentFrameShown = false;
    _onePassMask = false;
  }
  // The controller's previous-frame plane holds the frame on the glass: see oldPlaneCurrent().
  bool _oldPlaneCurrent = false;
  // What a full-frame push leaves in that plane, given the mode the driver was asked for and the `prev` it was handed.
  void noteFullFramePush(RefreshMode mode, const uint8_t* prev);
  // The write buffer is a one-pass mask and frameBufferActive its page: from beginOnePassMask() to
  // displayOnePassFrame(), or to whatever gives the mask up before. Mutable: syncWriteBufferFromActive() is const and
  // writes over the mask.
  mutable bool _onePassMask = false;
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Frame submitted to the pending update: the shadow for redraw-safe async,
  // or the live frame for entry points requiring it to remain untouched.
  const uint8_t* _pendingSingleBufferFrame = nullptr;
#endif
  bool _buildLent = false;  // framebuffer storage lent to a build (see lendBuildStorage)

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Secondary buffer lent to the host (see borrowSecondaryBuffer): the block
  // this points at is still owned by frameBuffer0/1; frameBufferActive is null
  // while lent so all released-mode display semantics apply unchanged.
  uint8_t* _secondaryLent = nullptr;
  // One-shot, armed by reallocSecondaryBuffer() and a lend's return (unless
  // endScratchLend() took the caller's word): host allocation never touches
  // controller RAM, so RED holds what the last refresh or seed left there. That
  // is the on-screen frame except after a FAST given `prev` on a controller
  // that does not copy the new frame in (oldPlaneCurrent() says so; the
  // facade does not decide on it yet). The fresh secondary may not hold it
  // either — the host may have scribbled or cleared
  // the framebuffer between release and realloc (blocking section builds do:
  // image warm + clearScreen before the realloc), so the seed copied there is
  // unproven. The next full-frame FAST must diff against the retained RED
  // baseline (prev = nullptr, single-buffer path; the driver's post-refresh
  // resync then re-establishes BW/RED from the displayed frame) instead of
  // pushing the unproven secondary into RED — pushing a wrong baseline leaves
  // undriven pixels: a baked-in ghost of whatever the panel showed (e.g. the
  // indexing popup) until the next absolute waveform. A non-fast update
  // rewrites RED absolutely anyway and just clears the flag. deepSleep() clears
  // it too: RED need not survive the sleep. Read only for a driver that has
  // not said what its FAST diffs against (resolveBaseline()).
  bool _redBaselineAuthoritative = false;
  // Consume the one-shot for a full-frame update: returns the prev pointer the
  // driver should diff against for `effectiveMode`.
  const uint8_t* consumePrevFrameFor(RefreshMode effectiveMode);
  // A full-frame push while lent left the framebuffer as the frame on the glass (see _lentFrameShown).
  void noteLentFrameShown();
  // Before the host gives up its copy of the frame on the glass, the previous-frame plane takes it where needed (see
  // lendScratch()).
  void keepShownFrameInOldPlane();
#endif

  enum class PanelSel : uint8_t { X4, X3, M5 };
  PanelSel _panelSel = PanelSel::X4;

  // CrossPoint compatibility state (see the compatibility surface above).
  // Caller preferences echoed back to CrossPoint's HAL.
  bool _singleBufferFastDiff = false;
  bool _fastGrayscaleLut = false;
  bool _inverted = false;
  // Overlay grayscale passes are allowed in the current polarity.
  bool grayAllowed() const;
  bool _inversionDirty = false;

  // Runtime display geometry (seeded from the driver at begin()).
  uint16_t displayWidth = DISPLAY_WIDTH;
  uint16_t displayHeight = DISPLAY_HEIGHT;
  uint16_t displayWidthBytes = DISPLAY_WIDTH_BYTES;
  uint32_t bufferSize = BUFFER_SIZE;

  // Frame buffer (facade-owned), heap-allocated in begin() on every build:
  // PSRAM-first on devices with it (see FREEINK_FB_PSRAM in BoardConfig.h),
  // internal DRAM otherwise. Heap-backed even without PSRAM so hosts with a
  // single tight heap (ESP32-C3) can lend the buffer out via
  // releaseBuffers()/reallocBuffers() during memory-hungry phases.
  uint8_t* frameBuffer0 = nullptr;
  uint8_t* frameBuffer = nullptr;
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  uint8_t* frameBuffer1 = nullptr;
  uint8_t* frameBufferActive = nullptr;
#endif
};

}  // namespace freeink
