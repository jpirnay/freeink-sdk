// Display simulator: one booted device. A Board, the real FreeInkDisplay facade over the real driver, and the board's
// panel model fed from the recording bus. Every facade call goes through a method here, which feeds the model what
// the driver sent and runs the checks.
//
// Ported from Witch Reader's tools/display-sim (its Sim.h), without the app's layer: that one restates the app's
// HalDisplay and GfxRenderer call sites; this one calls the facade, so it states the SDK's contract.
//
// The checks (README "The checks"):
//  C1 Glass       after a push, the glass is the frame the host pushed (when inverted: its complement). Pixels on a
//                 gray tone are not judged; C5 counts them.
//  C2 Baseline    at a differential refresh, the plane the controller diffs against is what the glass shows.
//  C3 Write buf.  after restoreDisplayedFrame() returned true, or syncWriteBufferFromActive() copied the frame
//                 displayedFrame() named, the write buffer is the frame on the glass; lendScratch(WriteBuffer) leaves
//                 the write buffer as it was.
//  C4 Record      whenever displayedFrame() is not null, that buffer is the frame on the glass.
//  I6 Idle        a call that changes neither a host buffer nor the glass leaves displayedFrame() and
//                 oldPlaneCurrent() as they were.
//  UNVERIFIED     the model met a refresh or command it cannot interpret: no verdict is possible, so it fails too.
//  P1-P5          the order of commands broke what the controller's sheet asks (Protocol.h).
//  Chip           a panel the chip drives itself (Model.h, ChipDriven): the driver did what that panel or the chip
//                 does not take, or panelNeedsChip() says no while it does.
//  C5 Gray left   (soft) after a B/W push, no pixel rests on a gray tone. Reported, never a failure.
#pragma once
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "Model.h"
#include "Protocol.h"

#define private public
#define protected public
#include "FreeInkDisplay.h"
#include "KeptBuffers.h"
#include "src/driver/PanelDriver.h"
#undef private
#undef protected

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
#define SIM_DUAL 1
#else
#define SIM_DUAL 0
#endif
// What the facade under test has: run_sim.py probes the header, so the simulator also builds an older SDK (the
// acceptance runs on the parents of the fixes it is meant to catch).
#ifndef SIM_HAS_SCRATCH_LEND
#define SIM_HAS_SCRATCH_LEND 1
#endif
#ifndef SIM_HAS_RESTORE_DISPLAYED_FRAME
#define SIM_HAS_RESTORE_DISPLAYED_FRAME 1
#endif
#ifndef SIM_HAS_PANEL_NEEDS_CHIP
#define SIM_HAS_PANEL_NEEDS_CHIP 1
#endif

namespace sim {

enum class Mode { Fast, Half, Full };
inline freeink::FreeInkDisplay::RefreshMode toSdk(Mode m) {
  return m == Mode::Fast   ? freeink::FreeInkDisplay::FAST_REFRESH
         : m == Mode::Half ? freeink::FreeInkDisplay::HALF_REFRESH
                           : freeink::FreeInkDisplay::FULL_REFRESH;
}

struct Violation {
  enum class Kind { Glass, Baseline, WriteBuffer, Record, Idle, Unverified, Protocol, Chip, GrayLeft };
  Kind kind;
  int pixels;
  int step;
  std::string where;
};
inline const char* name(Violation::Kind k) {
  switch (k) {
    case Violation::Kind::Glass:
      return "C1 glass";
    case Violation::Kind::Baseline:
      return "C2 baseline";
    case Violation::Kind::WriteBuffer:
      return "C3 write buffer";
    case Violation::Kind::Record:
      return "C4 displayed-frame record";
    case Violation::Kind::Idle:
      return "I6 idle call forgot the frame";
    case Violation::Kind::Unverified:
      return "UNVERIFIED";
    case Violation::Kind::Protocol:
      return "protocol";
    case Violation::Kind::Chip:
      return "chip-driven panel";
    case Violation::Kind::GrayLeft:
      return "C5 gray left";
  }
  return "?";
}

// A page of "text": deterministic from its seed, with enough ink that a stale baseline shows.
inline Bytes textPage(int w, int h, unsigned seed) {
  const int wb = w / 8;
  Bytes b(size_t(wb) * h, 0xFF);
  auto ink = [&](int x, int y) {
    if (x >= 0 && x < w && y >= 0 && y < h) b[size_t(y) * wb + x / 8] &= uint8_t(~(0x80 >> (x % 8)));
  };
  std::mt19937 r(seed * 2654435761u + 17);
  const int top = 12 + int(r() % 10), bottom = h - 12 - int(r() % (h / 3));
  for (int y = top; y + 16 <= bottom; y += 26) {
    for (int x = 20; x < w - 20;) {
      const int ww = 15 + int(r() % 70);
      if (x + ww > w - 20) break;
      for (int gx = x; gx < x + ww; gx += 5 + int(r() % 3)) {
        const int t = y + 16 - (10 + int(r() % 6));
        for (int yy = t; yy < y + 16; ++yy)
          for (int k = 0; k < 2 && gx + k < x + ww; ++k) ink(gx + k, yy);
        const int by = y + 6 + int(r() % 8);
        for (int k = 0; k < 4 && gx + k < x + ww; ++k) ink(gx + k, by);
      }
      x += ww + 10;
    }
  }
  return b;
}

class Sim {
 public:
  Board& board;
  PanelModel& m;
  freeink::FreeInkDisplay d{12, 11, 13, 18, 14, 6};
  int W = 0, H = 0, WB = 0;
  size_t N = 0;

  // What the host last pushed, as it drew it, and the polarity it went out in.
  Bytes shown;
  bool shownInverted = false;
  bool shownKnown = false;

  std::vector<Violation> violations;
  int step = 0;
  struct Stats {
    unsigned fastAsked = 0, differential = 0, clean = 0, gray = 0, planeWrites = 0;
    std::string refreshes;  // what the panel ran, in order: d differential, c clean, g gray, o other; W = windowed
  } stats;
  // Self-tests only: changes what the driver sent before the model sees it.
  std::function<void(std::vector<freeink::EpdBus::Write>&)> tamper;
  bool trace = false;
  bool turnOff = false;  // every refresh asks for the panel's power-down (turnOffScreen)

  ProtocolChecker protocol{CommandSet::None};

  explicit Sim(Board& b) : board(b), m(b.model()), protocol(m.commandSet()) {
    for (int i = 0; i < 64; ++i) fakeLevels[i] = 1, fakeModes[i] = 0;
    fakePanelCommand = -1;
    fakeMillis = 0;
    // A register read answers from the panel as it stands after every write the driver has sent, as on the device:
    // enableRamPingPong() reads back its own 0x37 write inside begin().
    boardRead_ = simRegisterRead;
    if (boardRead_)
      simRegisterRead = [this](uint8_t command, int index) {
        feedPending();
        return boardRead_(command, index);
      };
    board.select(d);
    d._bus.busyAfter = busyCommands(m.commandSet());
    simOnDisplayReset = [this] { d._bus.noteReset(); };
    d.begin();
    W = d.displayWidth;
    H = d.displayHeight;
    WB = d.displayWidthBytes;
    N = d.bufferSize;
    if (!(int(N) == WB * H && m.planeBytes() == N)) {
      std::printf("geometry: facade %dx%d wb %d n %u, model %u, driver %s\n", W, H, WB, unsigned(N),
                  unsigned(m.planeBytes()), d._driver ? d._driver->controllerName() : "none");
      std::abort();
    }
    settle("begin", false);
    // Nothing is on the glass yet; what the driver sent is judged already.
    violations.erase(std::remove_if(violations.begin(), violations.end(),
                                    [](const Violation& v) { return v.kind != Violation::Kind::Protocol; }),
                     violations.end());
    // P5. A board that keeps a faster clock on purpose says so in protocolAllowances(); main.cpp prints it.
    if (const uint32_t limit = maxSpiHz(m.commandSet());
        limit && d._bus.spiHz > limit && !protocolAllowed(board.id, "P5 clock")) {
      char buf[120];
      std::snprintf(buf, sizeof buf, "P5 clock: SPI at %u Hz, above the sheet's %u Hz", unsigned(d._bus.spiHz),
                    unsigned(limit));
      flag(Violation::Kind::Protocol, 0, buf);
    }
  }
  ~Sim() {
    simOnDisplayReset = nullptr;
    simRegisterRead = boardRead_;
    d.releaseBuffers();
  }

  // ---------------------------------------------------------------- the write buffer
  Bytes page(unsigned seed) const { return textPage(W, H, seed); }
  uint8_t* fb() { return d.getFrameBuffer(); }
  // A refresh in flight may still read the one buffer that holds its frame; the host finishes it before drawing
  // there. Single-buffer: the frame the pending refresh was given (displayAsyncImpl's shadow-free contract, and
  // triggerDisplay()). Dual-buffer: while the secondary is lent or released, "the one buffer is the frame being
  // shown, which the finish may still read" (FreeInkDisplay.h, triggerDisplayAsync).
  void beforeDrawing() {
    if (!d.isRefreshPending()) return;
#if SIM_DUAL
    if (d.frameBufferActive == nullptr) finishAsync();
#else
    if (d._pendingSingleBufferFrame == d.frameBuffer) finishAsync();
#endif
  }
  void draw(const Bytes& p) {
    beforeDrawing();
    if (fb()) std::memcpy(fb(), p.data(), N);
  }
  void clear(uint8_t v = 0xFF) {
    beforeDrawing();
    d.clearScreen(v);
  }
  Bytes writeBuffer() { return fb() ? Bytes(fb(), fb() + N) : Bytes(); }
  // A small box an overlay draws: black frame, white inside.
  void drawBox(unsigned seed) {
    if (!fb()) return;
    beforeDrawing();
    const int bx = 8 * (2 + int(seed % 5)), by = 40 + int(seed % 7) * 12, bw = 8 * 14, bh = 36;
    for (int y = by; y < by + bh && y < H; ++y)
      for (int x = bx; x < bx + bw && x < W; ++x) {
        const bool edge = y < by + 3 || y >= by + bh - 3 || x < bx + 3 || x >= bx + bw - 3;
        uint8_t& c = fb()[size_t(y) * WB + x / 8];
        const uint8_t bit = uint8_t(0x80 >> (x % 8));
        c = edge ? uint8_t(c & ~bit) : uint8_t(c | bit);
      }
  }

  // ---------------------------------------------------------------- pushes
  void displayBuffer(Mode mode, const char* where = "displayBuffer") {
    if (!fb()) return;
    noteShown(mode);
    d.displayBuffer(toSdk(mode), turnOff);
    settle(where, true);
  }
  void triggerAsync(Mode mode, const char* where = "triggerDisplayAsync") {
    if (!fb()) return;
    noteShown(mode);
    d.triggerDisplayAsync(toSdk(mode), turnOff);
    settle(where, true);
  }
  void finishAsync() {
    d.finishDisplayAsync();
    settle("finishDisplayAsync", false);
  }
  void triggerBlocking(Mode mode) {
    if (!fb()) return;
    noteShown(mode);
    d.triggerDisplay(toSdk(mode), turnOff);
    settle("triggerDisplay", true);
  }
  void completeDisplay() {
    d.completeDisplay();
    settle("completeDisplay", false);
  }

  // ---------------------------------------------------------------- gray passes
  bool grayOverlaySupported() { return d.grayscaleCapabilities().supported(); }
  // The planes a page's anti-aliased text gives: ink beside paper is a gray edge. MSB marks both shades, LSB the
  // dark one, in buffers cleared to 0x00.
  void grayPlanes(const Bytes& p, Bytes& lsb, Bytes& msb) const {
    lsb.assign(N, 0x00);
    msb.assign(N, 0x00);
    for (int y = 0; y < H; ++y)
      for (int xb = 0; xb < WB; ++xb) {
        const size_t i = size_t(y) * WB + xb;
        const uint8_t inkBits = uint8_t(~p[i]);
        const uint8_t edge = uint8_t(((p[i] << 1) | (p[i] >> 1)) & inkBits);
        msb[i] = edge;
        lsb[i] = uint8_t(edge & ((y & 1) ? 0xAA : 0x55));
      }
  }
  // A dithered picture in the middle of page p, and its gray in the planes of p's text. The picture's B/W base is a
  // dither of its own (Witch Reader's 1-bit cache), so a gray lies on white dots of the page as well as on black ones,
  // where the gray of text lies on ink alone.
  void addPicture(Bytes& p, Bytes& lsb, Bytes& msb, unsigned seed) const {
    std::mt19937 r(seed * 2654435761u + 29);
    for (int y = H / 4; y < H - H / 4; ++y)
      for (int xb = WB / 4; xb < WB - WB / 4; ++xb) {
        const size_t i = size_t(y) * WB + xb;
        const uint8_t gray = uint8_t(r()), dark = uint8_t(r() & gray);
        p[i] = uint8_t(r());
        msb[i] = gray;
        lsb[i] = dark;
      }
  }
  // The overlay pass on the frame shown: the planes go up through the write buffer, then the cleanup restores the
  // B/W planes from the previous frame. abortAt: 0 = to the end, 1 = before the LSB copy, 2 = before the MSB copy.
  void grayPassSequential(int abortAt) {
    if (!fb() || !shownKnown) return;
    Bytes lsb, msb;
    grayPlanes(shown, lsb, msb);
    grayPassWith(lsb, msb, abortAt);
  }
  // cleanup false: a host that leaves it out, as a picture viewer may that pushes a clean frame next.
  void grayPassWith(const Bytes& lsb, const Bytes& msb, int abortAt, bool cleanup = true) {
    if (!fb() || !shownKnown) return;
    clear(0x00);
    draw(lsb);
    if (abortAt == 1) return abandonGray();
    d.copyGrayscaleLsbBuffers(fb());
    settle("copyGrayscaleLsbBuffers", false);
    if (!fb()) return;
    clear(0x00);
    draw(msb);
    if (abortAt == 2) return abandonGray();
    d.copyGrayscaleMsbBuffers(fb());
    settle("copyGrayscaleMsbBuffers", false);
    d.displayGrayBuffer(turnOff);
    settle("displayGrayBuffer", false);
    if (cleanup) cleanupWithPrevious();
    checkGlass("gray pass", false);
  }
  // The same pass with the planes sent a band at a time (writeGrayscalePlaneStrip()), where the board takes strips:
  // what a host short of memory does with its gray text.
  void grayPassStrips() {
    if (!fb() || !shownKnown || !d.supportsStripGrayscale()) return;
    Bytes lsb, msb;
    grayPlanes(shown, lsb, msb);
    constexpr int kBand = 64;
    for (int plane = 0; plane < 2; ++plane) {
      const Bytes& rows = plane ? msb : lsb;
      for (int y = 0; y < H; y += kBand) {
        d.writeGrayscalePlaneStrip(
            plane ? freeink::FreeInkDisplay::GRAY_PLANE_MSB : freeink::FreeInkDisplay::GRAY_PLANE_LSB,
            rows.data() + size_t(y) * WB, uint16_t(y), uint16_t(std::min(kBand, H - y)));
        settle("writeGrayscalePlaneStrip", false);
      }
    }
    d.displayGrayBuffer(turnOff);
    settle("displayGrayBuffer", false);
    cleanupWithPrevious();
    checkGlass("gray pass in strips", false);
  }
  void abandonGray() {
    cleanupWithPrevious();
    checkGlass("gray pass abandoned", false);
  }
  void cleanupWithPrevious() {
#if SIM_DUAL
    d.cleanupGrayscaleWithPreviousBuffer();
#else
    d.cleanupGrayscaleBuffers(nullptr);
#endif
    settle("cleanupGrayscaleWithPreviousBuffer", false);
  }
  // The pass that names its baseline: the frame is drawn again into the write buffer and handed to the cleanup. async:
  // the gray started with displayGrayBufferAsync(), the frame drawn again while its waveform runs (a chapter build's
  // page, whose secondary buffer is the build's arena); the cleanup finishes it.
  void grayPassOverFrame(bool abort, bool async = false) {
    if (!fb() || !shownKnown) return;
    Bytes lsb, msb;
    grayPlanes(shown, lsb, msb);
    bool planeSent = false;
    clear(0x00);
    draw(lsb);
    if (!abort) {
      d.copyGrayscaleLsbBuffers(fb());
      planeSent = true;
      clear(0x00);
      draw(msb);
      d.copyGrayscaleMsbBuffers(fb());
      if (async) {
        d.displayGrayBufferAsync(turnOff);
        (void)d.refreshBusy();  // a host polling it off the bus
      } else {
        d.displayGrayBuffer(turnOff);
      }
      settle(async ? "displayGrayBufferAsync" : "displayGrayBuffer", false);
    }
    draw(shown);
    if (planeSent) d.cleanupGrayscaleBuffers(fb());
    settle("cleanupGrayscaleBuffers(frame)", false);
    checkGlass("gray pass over frame", false);
  }
  // Page and gray in one refresh: the page in the write buffer, its gray in the mask. False where the driver refuses
  // the mask; the caller then pushes the two-pass way.
  bool onePassPage(const Bytes& p, Mode mode) {
    if (!fb()) return false;
    draw(p);
    uint8_t* mask = d.beginOnePassMask();
    settle("beginOnePassMask", false);
    if (!mask) return false;
    Bytes lsb, msb;
    grayPlanes(p, lsb, msb);
    for (size_t i = 0; i < N; ++i) mask[i] |= msb[i];
    shown = p;
    shownInverted = d.isInverted();
    shownKnown = true;
    if (mode == Mode::Fast) ++stats.fastAsked;
    d.displayOnePassFrame(toSdk(mode), turnOff);
    settle("displayOnePassFrame", false);
    checkGlass("displayOnePassFrame", false);
    return true;
  }
  // A one-pass page the host does not see through. 0: another page goes up instead. 1: work that wants a buffer asks
  // for one, gets none, and the pass goes on. 2: the page is brought back and goes up plain. False as onePassPage().
  bool onePassGivenUp(const Bytes& p, const Bytes& other, int how) {
    if (!fb()) return false;
    draw(p);
    uint8_t* const mask = d.beginOnePassMask();
    settle("beginOnePassMask", false);
    if (!mask) return false;
    Bytes lsb, msb;
    grayPlanes(p, lsb, msb);
    for (size_t i = 0; i < N; ++i) mask[i] |= msb[i];
    if (how == 0) {
      draw(other);
      displayBuffer(Mode::Fast, "push instead of the one-pass page");
      return true;
    }
    if (how == 1) {
#if SIM_DUAL  // a single-buffer build hands out no mask and has no such calls
      if (uint8_t* lent = d.borrowSecondaryBuffer(nullptr)) std::memset(lent, 0xA5, N);
      d.releaseSecondaryBuffer();
#endif
    } else {
      d.syncWriteBufferFromActive();
    }
    settle("one-pass mask out", false);
    shown = p;
    shownInverted = d.isInverted();
    shownKnown = true;
    ++stats.fastAsked;
    d.displayOnePassFrame(toSdk(Mode::Fast), turnOff);
    settle("displayOnePassFrame", false);
    checkGlass(how == 1 ? "one-pass page after a refused borrow" : "one-pass page as a plain one", false);
    return true;
  }
  // The single-push gray page: the planes, then one waveform.
  void grayFramePage(const Bytes& p, Mode mode, bool async) {
    if (!fb()) return;
    draw(p);
    Bytes lsb, msb;
    grayPlanes(p, lsb, msb);
    shown = p;
    shownInverted = d.isInverted();
    shownKnown = true;
    if (mode == Mode::Fast) ++stats.fastAsked;
    d.copyGrayscaleLsbBuffers(lsb.data());
    d.copyGrayscaleMsbBuffers(msb.data());
    if (async)
      d.triggerGrayscaleFrame(toSdk(mode), turnOff);
    else
      d.displayGrayscaleFrame(toSdk(mode), turnOff);
    settle("grayscaleFrame", false);
    checkGlass("grayscaleFrame", false);
  }

  // ---------------------------------------------------------------- the frame on the glass, for the host
  // restoreDisplayedFrame(): true is a promise that the write buffer now holds the frame on the glass (C3).
  bool restoreDisplayedFrame(const char* where) {
#if SIM_HAS_RESTORE_DISPLAYED_FRAME
    const bool restored = d.restoreDisplayedFrame();
#else
    const bool restored = false;
#endif
    settle("restoreDisplayedFrame", false);
    if (restored) checkWriteBufferIsShown(where);
    return restored;
  }
  // syncWriteBufferFromActive(): where a secondary is there it copies it, and the copy has to be the frame on the
  // glass (C3). Without one it is a no-op and the host redraws.
  void syncWriteBufferFromActive(const char* where) {
#if SIM_DUAL
    const bool copies = d.hasSecondaryBuffer() && d.displayedFrame() != nullptr;
#else
    const bool copies = false;
#endif
    d.syncWriteBufferFromActive();
    settle("syncWriteBufferFromActive", false);
    if (copies) checkWriteBufferIsShown(where);
  }
  // The host's own copy of the frame on the glass, drawn again: what a caller does where the facade says no.
  void redrawShown() {
    if (shownKnown) draw(shown);
  }
  // The panel to deep sleep and back as a device wakes: begin() again, which resets the controller. The glass keeps
  // the frame; the host redraws it and pushes HALF, as after a boot (nothing it knew of the panel survives).
  // failStart: the panel's supply does not answer the begin(), and the first push tries again (ChipDriven only).
  void sleepAndWake(bool failStart = false) {
    d.deepSleep();
    settle("deepSleep", false);
    if (ChipDriven* chip = m.chipDriven(); chip && (chip->working() || chip->powered()))
      flag(Violation::Kind::Chip, 0, "deepSleep: the panel is still at work or powered when the chip goes to sleep");
    board.restart();
    if (failStart && m.chipDriven()) m.chipDriven()->fail(ChipDriven::Fault::Start, 1);
    d.begin();
    settle("begin after deep sleep", false);
    if (!shownKnown) return;
    draw(shown);
    // A FAST leans most on what the controller held. The models lost their RAM at the sleep command, so the facade
    // must turn it clean or have the driver rewrite the old plane from the host's frame.
    displayBuffer(Mode::Fast, "first push after the wake");
  }

  // ---------------------------------------------------------------- the checks
  void flag(Violation::Kind k, int pixels, const std::string& where) {
    violations.push_back({k, pixels, step, where});
    if (trace) std::printf("      ! %s: %d px at step %d (%s)\n", name(k), pixels, step, where.c_str());
  }
  bool failed() const {
    for (const auto& v : violations)
      if (v.kind != Violation::Kind::GrayLeft) return true;
    return false;
  }
  void feedPending() {
    auto& bus = d._bus;
    if (tamper && !bus.writes.empty()) tamper(bus.writes);
    for (const auto& w : bus.writes) {
      protocol.feed(w, bus.waitsInTransaction, protocolFindings_);
      m.feed(w);
      if (entersDeepSleep(m.commandSet(), w)) m.loseRam();
    }
    bus.writes.clear();
  }
  // Feeds the model what the driver sent since the last call, judges the refreshes it ran, then the glass.
  void settle(const char* where, bool pushedBw) {
    feedPending();
    for (const auto& f : protocolFindings_)
      flag(Violation::Kind::Protocol, 0, std::string(f.rule) + ": " + f.what + " (" + where + ")");
    protocolFindings_.clear();
    const bool ranRefresh = !m.events.empty();
    for (const auto& e : m.events) {
      if (trace)
        std::printf("      . %-34s %s%s base!=glass %d left %d gray %d  %s\n", where,
                    e.kind == RefreshEvent::Kind::Clean          ? "clean"
                    : e.kind == RefreshEvent::Kind::Differential ? "diff "
                    : e.kind == RefreshEvent::Kind::Gray         ? "gray "
                                                                 : "other",
                    e.windowed ? " win" : "", e.baselineMismatch, e.leftWrong, e.grayLeft, e.note.c_str());
      stats.refreshes += e.kind == RefreshEvent::Kind::Clean          ? 'c'
                         : e.kind == RefreshEvent::Kind::Differential ? 'd'
                         : e.kind == RefreshEvent::Kind::Gray         ? 'g'
                                                                      : 'o';
      if (e.windowed) stats.refreshes += 'W';
      switch (e.kind) {
        case RefreshEvent::Kind::Clean:
          ++stats.clean;
          break;
        case RefreshEvent::Kind::Differential:
          ++stats.differential;
          if (e.baselineMismatch)
            flag(Violation::Kind::Baseline, e.baselineMismatch, std::string(where) + " [" + e.note + "]");
          break;
        case RefreshEvent::Kind::Gray:
          ++stats.gray;
          break;
        case RefreshEvent::Kind::Other:
          break;
      }
    }
    m.events.clear();
    stats.planeWrites = m.planeWrites;
    // UNVERIFIED: a refresh whose waveform the model had to guess, or anything it did not understand. Each distinct
    // warning is raised once per model, so it fails the run where it first appears.
    if (m.unknownWaveforms != unknownSeen_) {
      flag(Violation::Kind::Unverified, int(m.unknownWaveforms - unknownSeen_),
           std::string(where) + ": a refresh with a waveform the model does not know");
      unknownSeen_ = m.unknownWaveforms;
    }
    for (; warningsSeen_ < m.warnings.size(); ++warningsSeen_)
      flag(Violation::Kind::Unverified, 0, std::string(where) + ": " + m.warnings[warningsSeen_]);
    if (pushedBw) checkGlass(where, true);
    checkRecord(where);
    checkChip(where, ranRefresh);
  }
  // A panel the chip drives itself. Then the driver's task gets a little further, as it does beside the host.
  void checkChip(const char* where, bool ranRefresh) {
    ChipDriven* const chip = m.chipDriven();
    if (!chip) return;
    for (const auto& what : chip->takeBreaches()) flag(Violation::Kind::Chip, 0, what + " (" + where + ")");
#if SIM_HAS_PANEL_NEEDS_CHIP
    if ((chip->working() || chip->powered()) && !d.panelNeedsChip())
      flag(Violation::Kind::Chip, 0,
           std::string("panelNeedsChip() says no with the panel at work or powered (") + where + ")");
#endif
    if (ranRefresh && chip->edges() >= 0 && chip->edges() != int(d.isInverted()))
      flag(Violation::Kind::Chip, 0, std::string("edges driven for the other background (") + where + ")");
    chip->step();
  }
  void checkGlass(const char* where, bool bwPush) {
    if (!shownKnown) return;
    int wrong = 0, gray = 0;
    for (size_t i = 0; i < N; ++i) {
      const uint8_t expect = shownInverted ? uint8_t(~shown[i]) : shown[i];
      wrong += popcount8(uint8_t((m.glass[i] ^ expect) & ~m.grayMask[i]));
      gray += popcount8(m.grayMask[i]);
    }
    if (wrong) flag(Violation::Kind::Glass, wrong, where);
    if (bwPush && gray) flag(Violation::Kind::GrayLeft, gray, where);
  }
  void checkRecord(const char* where) {
    const uint8_t* rec = d.displayedFrame();
    if (!rec || !shownKnown) return;
    int wrong = 0;
    for (size_t i = 0; i < N; ++i) wrong += popcount8(uint8_t(rec[i] ^ shown[i]));
    if (wrong) flag(Violation::Kind::Record, wrong, where);
  }
  void checkWriteBufferIsShown(const char* where) {
    if (!shownKnown || !fb()) return;
    const int wrong = countDiff(writeBuffer(), shown);
    if (wrong) flag(Violation::Kind::WriteBuffer, wrong, where);
  }
  // I6: what a call that changes no buffer and no glass must not lose. A gain is not judged here: a claim the facade
  // cannot back shows as C2 or C4.
  struct Knowledge {
    bool tracked, oldPlaneCurrent;
  };
  Knowledge knowledge() const { return {d.displayedFrame() != nullptr, d.oldPlaneCurrent()}; }
  void checkIdle(const Knowledge& before, const char* call) {
    const Knowledge after = knowledge();
    const bool lostFrame = before.tracked && !after.tracked;
    const bool lostPlane = before.oldPlaneCurrent && !after.oldPlaneCurrent;
    if (lostFrame || lostPlane)
      flag(Violation::Kind::Idle, 0,
           std::string(call) + (lostFrame ? ": displayedFrame() went null" : "") +
               (lostPlane ? ": oldPlaneCurrent() went false" : ""));
  }

 private:
  void noteShown(Mode mode) {
    shown = writeBuffer();
    shownInverted = d.isInverted();
    shownKnown = true;
    if (mode == Mode::Fast) ++stats.fastAsked;
  }
  std::function<uint8_t(uint8_t, int)> boardRead_;  // the board's register answer, wrapped while this Sim lives
  unsigned unknownSeen_ = 0;
  size_t warningsSeen_ = 0;
  std::vector<ProtocolFinding> protocolFindings_;  // from writes fed since the last settle()
};

}  // namespace sim
