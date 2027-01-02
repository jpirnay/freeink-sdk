#pragma once

// FreeInk SDK — panel driver interface.
//
// One PanelDriver implementation exists per display controller (SSD1677,
// UC8253-X3, ED2208-M5, UC8253-Murphy). The FreeInkDisplay facade owns the
// framebuffer and selects a driver at begin(); the driver owns all
// controller-specific register sequences, LUTs, timing, and cross-call state.
//
// The facade does all framebuffer composition (clear/draw) itself and passes
// raw buffer pointers in here — drivers only touch hardware. `prev` is the
// previous frame in dual-buffer mode, or nullptr in single-buffer mode (the
// controller's own RAM holds the previous frame).

#include <Arduino.h>

#include "../../include/GrayscaleCapabilities.h"
#include "../bus/EpdBus.h"

// Only the Plus dispatches these hooks. Other drivers use the inline defaults.
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
#define FREEINK_PLUS_VIRTUAL virtual
#else
#define FREEINK_PLUS_VIRTUAL
#endif

namespace freeink {

enum class RefreshMode : uint8_t { Full, Half, Fast };
enum class GrayPlane : uint8_t { Lsb, Msb };

struct PanelGeometry {
  uint16_t width;
  uint16_t height;
  uint16_t widthBytes;
  uint32_t bufferSize;
};

// Development diagnostics of a controller's RAM planes, for one question (Witch Reader #1067): does the X4's RAM
// ping-pong keep the previous-frame plane current by itself, so the host could stop writing it? A driver provides
// one only when built with FREEINK_PLANE_DIAGNOSTICS (PanelDriver::planeDiagnostics()); release builds never do.
class PlaneDiagnostics {
 public:
  using Sink = void (*)(void* ctx, const uint8_t* bytes, uint16_t len);
  // Streams a RAM plane back, in chunks, in the order the driver writes it: B/W, or the previous-frame plane. False
  // where the controller cannot be read; the sink may then have seen part of the plane.
  virtual bool readPlane(EpdBus& bus, bool previousFrame, Sink sink, void* ctx) = 0;
  // Writes the controller's RAM ping-pong setting and reads it back; PanelDriver::oldPlaneFollowsRefresh() then
  // reports what was read. False where the setting cannot be read back.
  virtual bool setRamPingPong(EpdBus& bus, bool on) = 0;
  // The fault a glass test must be able to see: the driver leaves the previous-frame plane to the controller
  // (FastBaseline::OldPlaneKept) even while ping-pong reads off, so nothing keeps that plane current. Never in a
  // release build; a reset does not clear it.
  virtual void setTrustEvenIfOff(bool on) = 0;

 protected:
  ~PlaneDiagnostics() = default;
};

class PanelDriver {
 public:
  virtual ~PanelDriver() = default;

  // Stable controller/backend identity, independent of board defaults.
  // Custom drivers may leave it unavailable instead of reporting a guessed name.
  virtual const char* controllerName() const { return nullptr; }

  // --- bus configuration (consumed by the facade before begin()) ---
  virtual uint32_t spiHz() const = 0;
  virtual BusyPolarity busyPolarity() const = 0;
  virtual PanelGeometry geometry() const = 0;
  virtual int8_t spiMiso() const { return -1; }  // SSD1677 uses none; M5 shares MISO
  virtual int8_t coCs() const { return -1; }     // co-resident SPI CS to hold high (M5 SD)

  // True for drivers backed by an external library that manages its own SPI /
  // display hardware (e.g. M5GFX, EPD_Painter). When true the facade does NOT
  // bring up its EpdBus — the driver owns the panel end to end.
  virtual bool usesExternalBus() const { return false; }

  // --- lifecycle ---
  virtual void begin(EpdBus& bus) = 0;
  virtual void deepSleep(EpdBus& bus) = 0;
  // Measures and records the panel's VCOM_DC where the driver supports it. It
  // takes several seconds and disturbs the image, so the caller redraws the
  // screen afterwards (the sleep image is drawn after it).
  virtual void refreshVcom(EpdBus& bus) { (void)bus; }
  // True while refreshVcom() has readings left to collect before the panel's own
  // value is used. A host that only wants the value calls it until this is false.
  virtual bool wantsVcomReading() const { return false; }
  // How light the four image gray levels (black, dark, light, white) look on
  // the panel, 0 = black to 255 = white, as measured with a gray chart. Image
  // dithering quantizes to these. Unmeasured panels report even spacing.
  virtual void imageGrayLevels(uint8_t levels[4]) const {
    levels[0] = 0;
    levels[1] = 85;
    levels[2] = 170;
    levels[3] = 255;
  }
  // Called only after the host's complete frame (including grayscale) finishes.
  // Retain controller RAM and the partial-refresh baseline; never reset/sleep.
  virtual void powerOffBetweenFrames(EpdBus& bus) { (void)bus; }
  // True while the chip has to keep running for the panel although no refresh is pending: a host that halts it (light
  // sleep) asks powerOffBetweenFrames() first and waits until this is false. Only a panel that the chip scans itself
  // has such work; a controller chip goes on alone.
  virtual bool panelNeedsChip() const { return false; }
  // Rails down: start powering them up for the refresh the host is about to draw, without waiting (EpdBus::cmdNoWait).
  // The refresh that follows must choose its waveform as if the rails were still down. Rails up: nothing.
  virtual void beginPowerOn(EpdBus& bus) { (void)bus; }

  // --- core paint path (load RAM + refresh) ---
  virtual void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) = 0;
  virtual void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                             uint16_t h, bool turnOff) {
    display(bus, fb, prev, RefreshMode::Fast, turnOff);
  }

  // True when displayStart() defers (returns true) rather than completing
  // inline. Lets the facade skip async scaffolding (shadow setup) on blocking
  // drivers without a trial call, and lets hosts size overlap buffers up
  // front. Must agree with what displayStart() actually returns.
  virtual bool supportsAsyncDisplay() const { return false; }

  // True when repeated FAST refreshes leave visible residue on this panel --
  // speckle and ghost outlines that only a HALF clears -- so a screen that redraws
  // in place many times (a menu) should spend a periodic HALF. A property of the
  // driver's FAST waveform, not of the board: set by the X3's UC8253 and UC8279d
  // drivers; the X4-family drivers (including the X4 Pro's UC8279) leave it false.
  virtual bool ghostsUnderFastRefresh() const { return false; }

  // Two-call refresh split (CrossPoint EInkDisplay::triggerDisplay/completeDisplay).
  // For the shadowed async path the facade passes its own baseline copy as
  // `prev`, so the live fb may be redrawn immediately; otherwise `fb` must
  // stay intact until displayFinish() returns:
  // controllers whose post-waveform pipeline re-reads the host frame (UC8253 X3
  // syncs DTM1 and runs conditioning passes after BUSY) need it. The contract is
  // the caller does non-SPI CPU work in the gap and issues no other bus op until
  // displayFinish().
  //
  // displayStart() loads RAM, fires the waveform, and either:
  //   - returns true  -> a waveform is in flight; displayFinish() must run to
  //                      wait it out and do post-waveform work, or
  //   - returns false -> the refresh completed synchronously (nothing deferred);
  //                      displayFinish() is then a no-op.
  // The default is the fully-blocking display() (returns false), so a driver
  // gains the split only by overriding both. SSD1677 (X4) does: its
  // displayStart() fires the update and returns while the waveform runs.
  virtual bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
    display(bus, fb, prev, mode, turnOff);
    return false;
  }
  // `fb` is the just-displayed frame, re-supplied fresh by the facade at finish
  // time (not stashed at start): callers may release/realloc the buffer holding
  // it between the two calls, so the driver must not cache the pointer.
  virtual void displayFinish(EpdBus& bus, const uint8_t* fb) {
    (void)bus;
    (void)fb;
  }
  // A deferred refresh of more than one waveform (a clean page, then its gray): called once the running one has ended,
  // starts the next and returns true while it runs. displayFinish() is still owed, and does the same with a wait where
  // the host never calls this. False, with nothing sent, where the finish has no long waveform left.
  virtual bool startNextWaveform(EpdBus& bus) {
    (void)bus;
    return false;
  }
  // Whether a deferred refresh's waveform still runs, for FreeInkDisplay::refreshBusy(). Called from any task, without
  // the bus lock. The BUSY pin; a driver whose panel has none answers from what clocks its waveform out.
  virtual bool waveformRunning(EpdBus& bus) { return bus.isBusy(); }
  // FreeInkDisplay::refreshBusy() asks this while a deferred refresh is pending and BUSY reads idle: true while
  // displayFinish() would still keep the panel waiting before its next command (a settle after the waveform). A host
  // that polls refreshBusy() without its bus lock spends that settle with the bus free as well, and displayFinish()
  // then waits only what is left of it. Called from any task, without the bus lock. False by default: no settle.
  virtual bool settlingAfterWaveform(EpdBus& bus, unsigned long nowMs) {
    (void)bus;
    (void)nowMs;
    return false;
  }

  // Re-seed the controller's host-managed previous-frame plane (SSD1677 RED RAM)
  // with `buf`, WITHOUT triggering a refresh. A dual-buffer fast refresh only
  // writes RED from `prev` at its start, so between refreshes RED holds the frame
  // BEFORE the one on the panel. That is fine while paging (the next refresh
  // rewrites RED) but wrong at the moment the host releases its secondary buffer
  // for single-buffer fast-diff: the first prev==nullptr refresh reuses whatever
  // RED holds. Callers seed the on-screen frame here just before releasing so that
  // first differential diff has a correct baseline. Default no-op: controllers with
  // no host-managed previous-frame plane (X3 DTM1, M5) keep their own baseline.
  virtual void seedPreviousFrame(EpdBus& bus, const uint8_t* buf) {
    (void)bus;
    (void)buf;
  }

  // Whether the controller copies each new frame into its previous-frame plane after a differential refresh (the
  // SSD1677's RAM ping-pong), so that plane holds the frame on the glass even when the refresh loaded it from
  // `prev`. False unless the driver read the controller's setting back: the facade then takes the plane to hold
  // `prev`, which is the safe answer.
  virtual bool oldPlaneFollowsRefresh() const { return false; }

  // What a FAST refresh diffs the new frame against, so what the facade must hand the driver for one (see
  // FreeInkDisplay's baseline resolver).
  //  - Unstated: the driver has not said. The facade keeps the rules it applied before it asked (the X4 panel
  //    selection's FAST->HALF while released, and the one-shot after a return).
  //  - HostFrame: `prev` and nothing else; with prev == nullptr the driver takes a clean refresh of its own.
  //  - OldPlane: `prev` is loaded into the controller's previous-frame plane; with prev == nullptr the refresh diffs
  //    against that plane as it stands (and the driver then syncs it to the new frame).
  //  - OldPlaneKept: as OldPlane, and the controller keeps that plane at the frame on the glass after every FAST by
  //    itself (the SSD1677's RAM ping-pong, read back on and trusted): with prev == nullptr the driver writes only the
  //    new frame and syncs nothing after the waveform, and a host keeps no frame of its own for the panel's sake. The
  //    B/W plane then holds an older frame, so a refresh that writes part of it only must write all of it.
  enum class FastBaseline : uint8_t { Unstated, HostFrame, OldPlane, OldPlaneKept };
  virtual FastBaseline fastBaseline() const { return FastBaseline::Unstated; }

  // Whether a driver that could say OldPlaneKept does: on unless a host turns it off, and only while the controller's
  // setting reads back on. Off, it says OldPlane, as before it was trusted. No effect on any other driver.
  virtual void setTrustRamPingPong(bool on) { (void)on; }

  // This controller's plane diagnostics (see PlaneDiagnostics), or nullptr: always nullptr without
  // FREEINK_PLANE_DIAGNOSTICS.
  virtual PlaneDiagnostics* planeDiagnostics() { return nullptr; }

  // Replace this rectangle and keep all existing grayscale outside it.
  // A software or controller window is insufficient if the waveform can
  // still change ink outside the rectangle.
  // FreeInkDisplay validates the rectangle against the panel before calling.
  virtual bool canUpdateGrayscaleWindow() const { return false; }
  virtual bool displayGrayscaleWindow(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) { return false; }

  // Paint a B/W rectangle over the last absolute gray image, or restore it (fb == nullptr).
  // Returns false without painting when no retained image is available. May repaint the full panel.
  virtual bool displayRetainedGrayscaleOverlay(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y,
                                               uint16_t w, uint16_t h) { return false; }

  // --- grayscale (dual-plane LSB/MSB) ---
  virtual GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const {
    (void)mode;
    return {};
  }
  // Compatibility queries describe Overlay mode. New callers use the descriptor.
  virtual bool supportsStripGrayscale() const { return grayscaleCapabilities().stripUploads; }
  // True when an ordinary deferred B/W refresh is a valid base for a
  // grayscale pass. Set asyncBase in the descriptor only when an ordinary
  // B/W base is sufficient; a dedicated grayscale-base waveform cannot overlap.
  virtual bool supportsAsyncGrayscaleBase() const { return grayscaleCapabilities().asyncBase; }
  // True when displayGrayscaleBase() DEFERS the base activation so the gray
  // planes join it in a single waveform (Paper Mono). Hosts should then route the
  // grayscale base through displayGrayscaleBase() instead of display(): a
  // separate B/W refresh first makes the gray pass re-drive the whole text
  // body through the custom LUT's kick phases (a visible flash).
  virtual bool combinesGrayscaleBase() const { return grayscaleCapabilities().base == GrayscaleBase::Combined; }
  // Display `fb` as the base frame for a grayscale overlay that follows.
  // X3 runs the OEM pipeline (the "AA-pre-BW(mid)" bank as a differential
  // base update with calibrated drives); panels without a dedicated base
  // waveform fall back to a plain display() with `fallback` mode, preserving
  // their previous behavior.
  virtual void displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
    display(bus, fb, nullptr, fallback, turnOff);
  }

  // Starts an Overlay base without touching the framebuffer until displayFinish.
  virtual bool supportsDeferredGrayscaleBase() const { return false; }
  virtual bool displayGrayscaleBaseStart(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
    beginGrayscale(bus, fb, GrayscaleMode::Overlay, fallback, turnOff);
    return false;
  }

  // Mode is fixed before uploads; drivers may adapt the common host encoding.
  virtual void beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback, bool turnOff) {
    (void)mode;
    displayGrayscaleBase(bus, fb, fallback, turnOff);
  }

  // Grayscale preconditioning settle pass (OEM X3 "AA-pre-BW(mid)"), windowed
  // to the panel rect [x, x+w) x [y, y+h) like the OEM's PTL usage; fire after
  // the BW base frame is displayed, before grayscale planes are written.
  // Default no-op for panels whose grayscale needs no conditioning.
  virtual void preconditionGrayscale(EpdBus& bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    (void)bus;
    (void)x;
    (void)y;
    (void)w;
    (void)h;
  }
  virtual void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
    (void)bus;
    (void)lsb;
  }
  virtual void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
    (void)bus;
    (void)msb;
  }
  // Host-retained selector planes can be copied and encoded while the previous
  // B/W waveform is BUSY. Drivers returning true must not touch SPI in either
  // writeGrayscalePlaneStrip() or prepareGrayscaleTarget().
  virtual bool supportsBusyGrayscaleStaging() const { return grayscaleCapabilities().stagingWhileBusy; }
  virtual void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                        uint16_t numRows) {
    (void)bus;
    (void)plane;
    (void)rows;
    (void)yStart;
    (void)numRows;
  }
  virtual void prepareGrayscaleTarget(const uint8_t* bw) { (void)bw; }
  // Single-push grayscale: `fb` is the intact 1-bpp B/W frame and the LSB/MSB
  // planes were staged beforehand (copyGrayscale*/writeGrayscalePlaneStrip);
  // the driver composes and displays base + greys as ONE waveform in `mode`.
  // Only meaningful on a panel whose LUTs can land a grey from any source
  // state -- a driver advertises that with supportsGrayFrame(). Everyone else
  // keeps the two-push base + displayGray() flow.
  virtual bool supportsGrayFrame() const { return false; }
  // The single push above keeps its greys on an INVERTED frame (FreeInkDisplay::setInverted, dark
  // mode): once setBackgroundHint(true) has told it the ink is white, the driver puts each grey where
  // it belongs beside white ink, and it is done with `fb` by the time displayGrayFrame() or
  // displayGrayFrameStart() returns, so the facade can turn the host's frame back at once. Everyone
  // else answers false, and the facade sends their frames B/W while inverted.
  virtual bool invertsGrayFrame() const { return false; }

  // Whether a new frame with a picture or a large gray area, dithered or from the plane pair, wants RefreshMode::Full.
  // True where a Fast takes each pixel straight from its old level to the new one, so that the frame before shows
  // through such areas, and a Full empties the glass first and is still short (SQUID: about 1.05 s against 0.55 s).
  virtual bool picturesWantFull() const { return false; }
  // One-pass text: this panel can put a text page and its grays up in one waveform. Only the
  // host decides when: setOnePassText(true) makes supportsGrayFrame() answer for the frames
  // that follow, and copyGrayscale* stage instead of upload, so a host sets it around a page
  // it will send through displayGrayFrame() and clears it for anything else.
  virtual bool supportsOnePassText() const { return false; }
  virtual void setOnePassText(bool on) { (void)on; }
  // True while the host presents book pages; drivers with a reading waveform use it (the Picco's
  // SSD1677 and SSD2677 panels). Upstream's meaning: it does not switch one-pass text on, so a
  // host may set it around every book page whether one-pass text is on or not.
  virtual void setReaderRefresh(bool reading) { (void)reading; }
  // One-pass text where the host composes the planes, for a board with no memory to stage them:
  // `oldPlane` is 1 where a pixel rests (white before and after) or turns gray, `page` is the B/W page
  // with gray drawn black. (1,1) rests, (0,1) goes white, (1,0) gray, (0,0) black, in one waveform.
  // Same deferral contract as displayStart(). See FreeInkDisplay::beginOnePassMask().
  virtual bool composesOnePassText() const { return false; }
  virtual bool displayOnePassStart(EpdBus& bus, const uint8_t* oldPlane, const uint8_t* page, RefreshMode mode,
                                   bool turnOff) {
    (void)oldPlane;
    return displayStart(bus, page, nullptr, mode, turnOff);
  }
  // A lab's frame, for development builds only: both RAM planes as given and one blocking refresh with the
  // given external LUT, in the driver's own LUT layout. False where the driver has no such path. The RAM then
  // holds the lab's planes, so the next display starts clean.
  virtual bool displayLabFrame(EpdBus& bus, const uint8_t* bw, const uint8_t* red, const uint8_t* lut) {
    (void)bus;
    (void)bw;
    (void)red;
    (void)lut;
    return false;
  }
  // Register writes for the lab's next frames, development builds only: records of (command, length, `length`
  // bytes), sent after the tables and before the refresh of every displayLabFrame() until cleared (null or 0).
  // A driver that takes them puts its own settings back after each such frame. False where it does not, or for
  // records that do not parse.
  virtual bool setLabRegisters(const uint8_t* records, size_t len) {
    (void)records;
    (void)len;
    return false;
  }
  // Deferred form of displayGrayFrame(): queue the frame and return while the
  // waveform runs, so the caller can spend it on its own work. Returns true when
  // it actually deferred, in which case displayFinish() must run before the host
  // touches the panel again -- same contract as displayStart().
  //
  // Default forwards to the blocking form and reports false, so a driver that has
  // no way to overlap is unchanged and its callers still see settled pixels.
  virtual bool displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) {
    displayGrayFrame(bus, fb, mode, turnOff);
    return false;
  }

  virtual void displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) {
    (void)bus;
    (void)fb;
    (void)mode;
    (void)turnOff;
  }

  // --- native grayscale (host-painted 8-bit canvas) ---
  //
  // The dual-plane API above carries two selector bits per pixel, so whatever a
  // panel's waveform can do, that path tops out at FOUR levels. It is not a
  // tuning limit: on a KW controller the LUT is chosen by the (old, new) bit
  // pair, so four is the whole state space (see Uc8279X4Driver::displayGray,
  // "4-level is absolute (defined by the planes)").
  //
  // A panel that keeps its own multi-bit frame buffer has no such ceiling, and
  // for those the host can skip the plane encoding entirely: borrow the driver's
  // composition buffer, paint 8-bit grey into it, and let the driver quantise.

  // Distinct grey levels the panel can land from an arbitrary source state in
  // ONE refresh, rails included. Four is the dual-plane floor every controller
  // meets; report more only when borrowGray8Canvas() is backed.
  virtual uint8_t grayLevels() const { return 4; }

  // Lend the driver's own composition buffer so the host can paint into it with
  // no allocation and no copy. Layout is panel-oriented, one byte per pixel
  // (0x00 = black, 0xFF = white), `stride` bytes per row, panel height rows.
  //
  // The loan lasts until displayGray8Canvas() or the next ordinary display(): no
  // driver shows this buffer on a normal push without rebuilding it from the
  // 1-bpp framebuffer, so a host that borrows and then abandons the frame
  // corrupts nothing. What it holds when lent is undefined: paint all of it.
  // Returns nullptr on a driver with no such buffer -- which is every driver
  // reporting grayLevels() == 4.
  virtual uint8_t* borrowGray8Canvas(uint16_t* stride) {
    (void)stride;
    return nullptr;
  }

  // Quantise the borrowed canvas to the panel's native depth and display it as
  // one waveform. `mode` must select a bank whose columns can land every level;
  // a driver that only greys in its clean bank is free to substitute one.
  // False = nothing was drawn (no canvas lent, or the push was refused, as for
  // want of the memory it needs): the panel still shows the previous frame, and
  // the host has to draw this one another way.
  virtual bool displayGray8Canvas(EpdBus& bus, RefreshMode mode, bool turnOff) {
    (void)bus;
    (void)mode;
    (void)turnOff;
    return false;
  }

  virtual void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) {
    (void)lut;
    (void)factoryMode;
    display(bus, fb, nullptr, RefreshMode::Fast, turnOff);
  }
  // displayGray() split as displayStart()/displayFinish() split display(): everything up to the waveform's start,
  // which is left pending for displayFinish() to wait out. True when it is pending; false when the whole refresh ran
  // here (the default) or nothing was shown. A driver that returns true reads neither fb nor the frame displayFinish()
  // is handed for it: the host may draw into its frame buffer while the waveform runs.
  virtual bool displayGrayStart(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
    displayGray(bus, fb, turnOff, lut, factoryMode);
    return false;
  }
  // Absolute 16-level image in one call (Picco SE0400NQW47). `levels` holds one
  // 4-bit level per pixel, 0 = white .. 15 = darkest, two pixels per byte (high
  // nibble = left pixel), panel-native rows like the framebuffer. The driver
  // owns the sequence, including giving the drive back before the next frame.
  // False = not supported here; nothing was sent.
  virtual bool supportsGray16Image() const { return false; }
  // mode picks the turn, as for displayGray16Base(): Fast asks for the panel's
  // fast turn, Half for a clean draw, Full for a third behaviour where a
  // driver has one. Each driver defines what its fast turn does and when it
  // applies. SSD2677 (Picco): Fast only applies when a 16-level image is
  // already up (one dissolve, no full clears; every setGray16Turn()-th fast
  // turn still draws clean); from anything else, and for Half and Full, it
  // draws clean.
  virtual bool displayGray16Image(EpdBus& bus, const uint8_t* levels, RefreshMode mode, bool turnOff) {
    (void)bus;
    (void)levels;
    (void)mode;
    (void)turnOff;
    return false;
  }
  // displayGray16Image() split as displayStart()/displayFinish() split display():
  // consume the image into the driver's own frame state here, hand the waveform to
  // a deferred path and return true; false means the call completed (or drew
  // nothing) and displayFinish() has nothing to do. `consumed`, when given, reports
  // whether the image is on the glass or headed there; false marks a draw that
  // failed here, so the caller can fall back rather than keep a stale screen.
  FREEINK_PLUS_VIRTUAL bool displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, RefreshMode mode, bool turnOff,
                                                    bool* consumed = nullptr) {
    const bool shown = displayGray16Image(bus, levels, mode, turnOff);
    if (consumed) *consumed = shown;
    return false;
  }
  // 16-level text in two steps, so the page reads before its gray is done
  // (after PR #220's UC8253 two-pass reader).
  // beginGray16Text: `base` (1 bpp framebuffer layout, cleared bit = ink)
  // holds the dark (deep-path) levels black. After a 16-level text page it
  // goes up with one cross-dissolve from that page; otherwise with the B/W
  // turn. Returns once the refresh has started, rails left on, so the caller
  // can render `levels` while the panel draws. `soft` (optional, same layout)
  // marks the lightest deep level's pixels, pulled back inside the turn so
  // they are never black for long.
  // finishGray16Text: the remaining 16-level passes bring `levels` (4 bpp,
  // as displayGray16Image) to their tones; the next B/W frame clears them
  // like any gray. finishGray16Text(nullptr) abandons the gray and powers off.
  // False = unsupported; nothing sent.
  virtual bool beginGray16Text(EpdBus& bus, const uint8_t* base, const uint8_t* soft = nullptr) {
    (void)bus;
    (void)base;
    (void)soft;
    return false;
  }
  // Tuning: frames of the in-turn pull-back on the `soft` pixels (0 = leave
  // them to the pull pass). False = unsupported.
  virtual bool setGray16TextSoftPull(uint8_t frames) {
    (void)frames;
    return false;
  }
  virtual bool finishGray16Text(EpdBus& bus, const uint8_t* levels, bool turnOff) {
    (void)bus;
    (void)levels;
    (void)turnOff;
    return false;
  }
  // Fast turns: a full clean turn after every `scrubEvery` fast ones (0 = never fast).
  virtual bool setGray16Turn(uint8_t scrubEvery) {
    (void)scrubEvery;
    return false;
  }
  // Deep sleep loses the driver's copy of a 16-level image still on the glass, so its drive is never given back and
  // adds up sleep after sleep. exportGray16State() packs that image's levels and the give-back codes it was drawn
  // with into `out` (gray16StateSize() bytes; 0 = nothing owed, or `len` too small), and the caller keeps them across
  // the sleep (on SD, say). importGray16State() hands them back after begin(): the next frame gives the drive back
  // first, with those codes, then clears. That costs the frame up to three more refreshes, so a caller that wants
  // its wake quick imports later, just before a frame that may take longer (the next sleep picture): the glass may
  // show anything by then, only an image of this session still owing its own drive refuses. False = rejected (that,
  // or wrong size, panel or format); nothing changed.
  // Ported from Free-Ink #223 (Katie Paxton-Fear).
  virtual size_t gray16StateSize() const { return 0; }
  virtual size_t exportGray16State(uint8_t* out, size_t len) const {
    (void)out;
    (void)len;
    return 0;
  }
  virtual bool importGray16State(const uint8_t* in, size_t len) {
    (void)in;
    (void)len;
    return false;
  }
  // Calibration: the three doses (frames) of the coarse-black and pull-back
  // passes, and the fast-turn erase (frames toward white on old ink). Gives
  // any image on the glass its drive back first. False = unsupported, or a
  // level path would then net outside the give-back range.
  virtual bool setGray16Passes(EpdBus& bus, const uint8_t black[3], const uint8_t white[3], uint8_t erase) {
    (void)bus;
    (void)black;
    (void)white;
    (void)erase;
    return false;
  }
  // Calibration: choose the drive path of each level. paths[l] = {black dose
  // index 0..3, white dose index 0..3, deep 0/1} (doses: setGray16Passes).
  // An image on the glass gives its drive back first (the balance needs the
  // paths it was drawn with). False = unsupported or out of range; the table
  // is unchanged.
  virtual bool setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
    (void)bus;
    (void)paths;
    return false;
  }
  // The numbers in use, or the driver's starting point when none were set.
  virtual bool getGray16Levels(uint8_t (*paths)[3]) const {
    (void)paths;
    return false;
  }
  // Diagnostic four-gray comparison. The full frame is first rendered with
  // the controller's flashing OTP waveform; `custom*` is then rebuilt with the
  // driver's non-flashing grayscale path. Default drivers keep the OTP frame.
  virtual void displayGrayCalibration(EpdBus& bus, const uint8_t* fb, uint16_t customX, uint16_t customY,
                                      uint16_t customW, uint16_t customH) {
    (void)customX;
    (void)customY;
    (void)customW;
    (void)customH;
    displayGray(bus, fb, false, nullptr, true);
  }
  virtual void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
    (void)bus;
    (void)bw;
  }

  // --- optional, controller-specific hooks (no-op by default) ---
  virtual void requestResync(uint8_t settlePasses) { (void)settlePasses; }
  // True asks overlay passes for every gray level the masks carry, where a
  // driver otherwise renders them with fewer levels in less time.
  virtual void setOverlayFullTone(bool fullTone) { (void)fullTone; }
  // Single-tone text anti-aliasing darkness hint (0 = Normal, 1 = Dark, 2 = Darker).
  // Drivers that render one gray level tune waveform timing instead of asking
  // the host to remap 2bpp coverage levels into solid black.
  virtual void setTextDarkness(uint8_t level) { (void)level; }
  // One-shot host work to run while a page-turn waveform drives the panel,
  // when the CPU would otherwise only poll BUSY. The hook lasts for exactly one
  // display call: set it right before display() or displayGray(); a driver
  // that takes it calls it at most once during that call, on the calling
  // thread, after the waveform has started, and clears it before the call
  // returns whether or not it ran. Not every refresh runs it.
  // The hook must not touch the bus or the display, and must not write the
  // display's frame buffer: it draws only into buffers of its own. It runs
  // inside the display call, so with FreeInkDisplay's power-management lock
  // held and with whatever locks the host holds around its display calls; a
  // hook that takes one of those, or waits on something that does, deadlocks.
  // Default: ignored, the hook never runs.
  virtual void setRefreshIdleHook(void (*hook)(void* ctx), void* ctx) {
    (void)hook;
    (void)ctx;
  }
  virtual void skipInitialResync() {}
  // Restore the controller's baseline from `fb`, which already matches the
  // visible Quick Resume frame on the glass, without triggering a refresh.
  // Returns true when a differential first paint is now safe. Default: unsupported.
  // Only for glass that shows a pure black and white frame: any gray on it is
  // recorded as white or black, then held, so it stays on the next page.
  virtual bool restoreVisibleFrame(EpdBus& bus, const uint8_t* fb) {
    (void)bus;
    (void)fb;
    return false;
  }
  // The glass shows this B/W frame (for example an image left on the panel
  // before a reboot). Drivers that track the glass level of each pixel draw
  // the next frame from it. Default: ignored.
  FREEINK_PLUS_VIRTUAL void setGlassFrame(EpdBus& bus, const uint8_t* bw, bool inverted) {
    (void)inverted;
    (void)bus;
    (void)bw;
  }
  // Content-polarity hint: true while the facade is rendering inverted (dark
  // background) frames. Differential drivers idle unchanged pixels, so on a
  // dark background the residue of every white->black transition parks in the
  // background and accumulates — worst on panels whose corrective pass is
  // non-flashing. Drivers may use this to widen their drive set (re-blacken
  // the unchanged background each update) or bias their deghost direction.
  virtual void setBackgroundHint(bool darkBackground) { (void)darkBackground; }
  // Overlay grayscale masks may follow an inverted B/W page. The masks keep
  // their normal encoding; the facade inverts only B/W frames.
  virtual bool grayscaleWhileInverted() const { return false; }
  // Capture the cancellation generation at the start of a logical UI render.
  // This must happen before CPU-side composition: input arriving while an old
  // frame is being composed must still cancel its optional post-refresh work.
  virtual void beginDisplayWork() {}
  // Cancel optional work which follows the primary B/W refresh (grayscale
  // refinement or ghost cleanup). Drivers should only stop between panel
  // waveforms: an already-triggered waveform must still run to completion.
  virtual void abortPostRefresh() {}
  virtual bool postRefreshAborted() const { return false; }
  // True when a frame actually reached the panel since beginDisplayWork().
  // Drivers that paint synchronously inside display() always commit, so the
  // default is true and their callers are unaffected. Paper Mono batches a
  // three-level target in host RAM across several calls and legitimately
  // discards it when a page turn is superseded; a caller whose periodic
  // ghost-cleanup cadence or explicit refresh request is consumed on submit
  // rather than on commit would silently lose it. Query after the whole
  // display sequence, not between its halves.
  virtual bool displayCommitted() const { return true; }
  // Run deferred panel maintenance after the visible frame has been committed.
  // The default is deliberately empty; only panels with a non-flashing cleanup
  // waveform need it.
  virtual void runMaintenance(EpdBus& bus) { (void)bus; }
  virtual bool hasPendingMaintenance() const { return false; }
  virtual bool needsControllerIdle() const { return false; }
  // Called by the single controller-work consumer only after both foreground
  // and maintenance queues are empty. Panels which keep their analog/clock
  // domains alive across adjacent waveforms can shut them down here.
  virtual void controllerIdle(EpdBus& bus) { (void)bus; }
  virtual void requestCompleteWaveformNextRefresh() {}
  // Standing-image policy (ED2208): when enabled, RefreshMode::Full always
  // runs the panel's complete OTP waveform (~15 s, DC-balanced, true white,
  // full color) instead of an interrupted full-panel pass. Lets a consumer
  // whose Full refreshes are all standing images (e.g. a clock/dashboard) get
  // a clean render on every one without threading the one-shot
  // requestCompleteWaveformNextRefresh() through each call site. Default off:
  // consumers that page with Full (readers) keep the fast behavior.
  virtual void setFullRefreshCompletesWaveform(bool enabled) { (void)enabled; }
  // Accent color planes (ED2208, Spectra-6): each `plane` is a 1-bit buffer
  // with the same logical geometry and layout as the framebuffer; a SET bit
  // recolors that pixel's ink (a 0/black framebuffer bit) to that slot's
  // `colorCode` on complete-waveform refreshes. Interrupted refreshes ignore
  // the planes (color pigments never settle in a cut-off waveform), so
  // accents appear only on standing images. Up to 4 slots; the lowest-
  // numbered slot with a set bit wins where planes overlap. nullptr clears a
  // slot. The caller owns the buffers and must keep them valid across
  // refreshes.
  virtual void setAccentPlaneSlot(uint8_t slot, const uint8_t* plane, uint8_t colorCode) {
    (void)slot;
    (void)plane;
    (void)colorCode;
  }
  // Interrupted-refresh cutoff tuning (ED2208: where the gate scan freezes).
  virtual void setFastRefreshCutoffMs(uint16_t ms) { (void)ms; }
  virtual uint16_t fastRefreshCutoffMs() const { return 0; }
  // Hold the periodic anti-ghost full refresh through a continuous interaction
  // (e.g. a live slider drag): while set, fast refreshes are never promoted to a
  // full, so the drag stays flash-free. Clear it and force one full afterward to
  // scrub any accumulated ghost. No-op on drivers without a periodic-full cadence.
  virtual void setHoldPeriodicFull(bool hold) { (void)hold; }
  virtual void grayscaleRevert(EpdBus& bus, const uint8_t* fb) {
    (void)bus;
    (void)fb;
  }
  virtual void setCustomLut(EpdBus& bus, bool enabled, const unsigned char* data) {
    (void)bus;
    (void)enabled;
    (void)data;
  }
};

}  // namespace freeink

#undef FREEINK_PLUS_VIRTUAL
