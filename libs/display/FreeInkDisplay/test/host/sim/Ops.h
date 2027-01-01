// Display simulator: what a host may do with the facade, as operations; a generator of bounded random walks over them;
// and a shrinker.
//
// Every operation uses the facade the way FreeInkDisplay.h says a host may: it only claims what it knows (a
// WriteBufferHolds::DisplayedFrame word only where nothing was drawn since, a seed or the fast-diff opt-in only where
// secondaryHoldsFrameOnScreen()), it finishes a refresh before it draws into a buffer that refresh still reads, and it
// starts and ends with no lend outstanding. A violation is then the facade's or a driver's, not the walk's.
//
// Not in the alphabet: window refreshes (displayWindow, displayGrayscaleWindow), the accent planes, and the 16-level
// and gray8 canvas paths but on a panel the chip drives (Picture16). README "What it does not cover".
#pragma once
#include "Sim.h"

namespace sim {

enum class OpKind : uint8_t {
  PageFast,             // a full draw, displayBuffer(FAST)
  PageHalf,             // displayBuffer(HALF)
  PageFull,             // displayBuffer(FULL)
  PageFastAsync,        // triggerDisplayAsync(FAST), finishDisplayAsync()
  PageFastDeferred,     // triggerDisplayAsync(FAST); the next operation runs with the refresh in flight
  PageSplit,            // triggerDisplay(FAST), completeDisplay()
  GrayPass,             // the overlay gray pass on the frame shown, then cleanupGrayscaleWithPreviousBuffer()
  GrayAbortLsb,         // ... abandoned before the LSB copy
  GrayAbortMsb,         // ... abandoned before the MSB copy
  GrayStrips,           // ... the planes sent in 64-row strips (writeGrayscalePlaneStrip), where the board takes them
  GrayOverFrame,        // the pass that names its baseline: cleanupGrayscaleBuffers(frame); odd arg: the gray async
  OnePassPage,          // beginOnePassMask() + displayOnePassFrame(); two passes where the mask is refused
  OnePassGivenUp,       // beginOnePassMask(), then (arg % 3) another page, a borrow, or the page brought back
  GrayFramePage,        // displayGrayscaleFrame() / triggerGrayscaleFrame()
  Overlay,              // restoreDisplayedFrame(), else the shown frame redrawn; a box; FAST
  OverlaySync,          // syncWriteBufferFromActive() where displayedFrame() names a frame, else redrawn; a box; FAST
  BorrowQuiet,          // borrowSecondaryBuffer(), returnSecondaryBuffer(); nothing drawn (odd arg: clear first)
  BorrowDraw,           // borrow; the next page drawn while lent; return; FAST (odd arg: seeded, fast-diff opt-in)
  BorrowPushes,         // borrow; 1-2 pages pushed FAST while lent; return (odd arg: seeded, fast-diff opt-in)
  BorrowDuringRefresh,  // a page async; borrowSecondaryBufferDuringRefresh(); finish; 0-1 pushes while lent; return
  LendKeep,             // lendScratch(DisplayedFrame); nothing drawn; endScratchLend(DisplayedFrame)
  LendKeepPushes,       // lendScratch(DisplayedFrame); 1-2 pushes while lent; endScratchLend(DisplayedFrame)
  LendKeepUnknown,      // lendScratch(DisplayedFrame); odd arg: a box drawn; endScratchLend(Unknown)
  LendWrite,            // a page staged; lendScratch(WriteBuffer); endScratchLend(Unknown); the staged page FAST
  ReleaseSession,       // releaseSecondaryBuffer(); 1-2 pushes; reallocSecondaryBuffer() (odd arg: seeded first)
  ReleaseAll,           // releaseBuffers(), reallocBuffers(), the page redrawn, FAST
  BuildLend,            // single-buffer: lendBuildStorage(), returnBuildStorage(), the page redrawn, FAST
  SeedRed,              // syncRedRamFromFrameBuffer()
  InvertToggle,         // setInverted(!), the page redrawn, HALF
  Resync,               // requestResync(arg % 3), then a page FAST
  PowerOff,             // powerOffBetweenFrames()
  IdleCalls,            // I6: calls that change nothing, alone and inside a keep-lend
  SleepWake,            // deepSleep() (the models lose RAM), begin() as a wake does, the page redrawn, FAST. Hand cases
  PowerDownOn,          // every later refresh asks for the power-down. Hand cases and --power-down only
  PicturePage,          // a page with a dithered picture, FAST, and its gray pass: gray on white dots as on black ones
  GrayNoCleanup,        // GrayPass, or PicturePage with an odd arg, and no cleanup after it. Hand cases
  // Only where the chip drives the panel itself (Model.h, ChipDriven):
  Picture16,        // a 16-level picture, displayGray16Image() (odd arg: displayGray8Canvas())
  PowerOnAhead,     // beginPowerOn(), (odd arg: powerOffBetweenFrames()), a page async
  RestThenOff,      // a page FAST; powerOffBetweenFrames() during the rest that follows it, and after it
  HoldEnds,         // half a minute without a refresh
  PowerOffRefused,  // powerOffBetweenFrames() with a supply that does not take it, twice; then it does
  ScanFails,        // a page whose scan breaks off once (odd arg: and its retry, then another page)
  VcomReading,      // refreshVcom()
  StartFails,       // SleepWake with a supply that does not answer the begin(). Hand cases
  Count
};
inline const char* name(OpKind k) {
  static const char* const names[] = {
      "PageFast",        "PageHalf",       "PageFull",        "PageFastAsync", "PageFastDeferred",
      "PageSplit",       "GrayPass",       "GrayAbortLsb",    "GrayAbortMsb",  "GrayStrips",
      "GrayOverFrame",   "OnePassPage",    "OnePassGivenUp",  "GrayFramePage", "Overlay",
      "OverlaySync",     "BorrowQuiet",    "BorrowDraw",      "BorrowPushes",  "BorrowDuringRefresh",
      "LendKeep",        "LendKeepPushes", "LendKeepUnknown", "LendWrite",     "ReleaseSession",
      "ReleaseAll",      "BuildLend",      "SeedRed",         "InvertToggle",  "Resync",
      "PowerOff",        "IdleCalls",      "SleepWake",       "PowerDownOn",   "PicturePage",
      "GrayNoCleanup",   "Picture16",      "PowerOnAhead",    "RestThenOff",   "HoldEnds",
      "PowerOffRefused", "ScanFails",      "VcomReading",     "StartFails"};
  static_assert(sizeof(names) / sizeof(names[0]) == size_t(OpKind::Count), "one name per operation");
  return names[int(k)];
}
struct Op {
  OpKind kind;
  uint8_t arg;  // a page seed, or a small count
};
using Seq = std::vector<Op>;
inline std::string describe(const Seq& s) {
  std::string out;
  for (const auto& op : s) out += (out.empty() ? "" : " > ") + std::string(name(op.kind));
  return out;
}
// "Overlay,BorrowQuiet:3" -> a sequence; an operation's argument follows a colon. Unknown names are reported.
inline Seq parseSeq(const std::string& text, std::string* unknown) {
  Seq seq;
  for (size_t at = 0; at < text.size();) {
    size_t end = text.find(',', at);
    if (end == std::string::npos) end = text.size();
    std::string item = text.substr(at, end - at);
    at = end + 1;
    int arg = int(seq.size()) + 1;
    const size_t colon = item.find(':');
    if (colon != std::string::npos) {
      arg = std::atoi(item.c_str() + colon + 1);
      item.resize(colon);
    }
    bool known = false;
    for (int k = 0; k < int(OpKind::Count); ++k)
      if (item == name(OpKind(k))) {
        seq.push_back({OpKind(k), uint8_t(arg)});
        known = true;
      }
    if (!known && unknown) *unknown += (unknown->empty() ? "" : ",") + item;
  }
  return seq;
}

class Runner {
 public:
  Sim& s;
  unsigned nextPage = 100;
  explicit Runner(Sim& sim) : s(sim) {}

  Bytes fresh(uint8_t arg) { return s.page(1000u + arg * 7u + nextPage++); }

  bool supported(OpKind k) {
    switch (k) {
      case OpKind::GrayPass:
      case OpKind::PicturePage:
      case OpKind::GrayAbortLsb:
      case OpKind::GrayAbortMsb:
      case OpKind::GrayOverFrame:
      case OpKind::GrayNoCleanup:
        return s.grayOverlaySupported();
      case OpKind::GrayStrips:
        return s.grayOverlaySupported() && s.d.supportsStripGrayscale();
      case OpKind::OnePassPage:
      case OpKind::OnePassGivenUp:
        return s.d.composesOnePassText();
      case OpKind::GrayFramePage:
        return s.d.supportsGrayFrame();
      case OpKind::BorrowQuiet:
      case OpKind::BorrowDraw:
      case OpKind::BorrowPushes:
      case OpKind::BorrowDuringRefresh:
      case OpKind::ReleaseSession:
        return SIM_DUAL;
      case OpKind::LendKeep:
      case OpKind::LendKeepPushes:
      case OpKind::LendKeepUnknown:
      case OpKind::LendWrite:
        return SIM_DUAL && SIM_HAS_SCRATCH_LEND;
      case OpKind::BuildLend:
        return !SIM_DUAL;  // "Single-buffer path only" (FreeInkDisplay.h, lendBuildStorage)
      case OpKind::Picture16:
      case OpKind::PowerOnAhead:
      case OpKind::RestThenOff:
      case OpKind::HoldEnds:
      case OpKind::PowerOffRefused:
      case OpKind::ScanFails:
      case OpKind::VcomReading:
      case OpKind::StartFails:
        return s.m.chipDriven() != nullptr;
      default:
        return true;
    }
  }

  void run(const Op& op) {
    ++s.step;
    if (s.trace) std::printf("    [%d] %s:%d\n", s.step, name(op.kind), op.arg);
    if (!supported(op.kind)) return;
    switch (op.kind) {
      case OpKind::PowerDownOn:
        s.turnOff = true;
        break;
      case OpKind::PageFast:
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Fast);
        break;
      case OpKind::PageHalf:
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Half);
        break;
      case OpKind::PageFull:
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Full);
        break;
      case OpKind::PageFastAsync:
        s.draw(fresh(op.arg));
        s.triggerAsync(Mode::Fast);
        s.finishAsync();
        break;
      case OpKind::PageFastDeferred:
        s.draw(fresh(op.arg));
        s.triggerAsync(Mode::Fast);
        break;
      case OpKind::PageSplit:
        s.draw(fresh(op.arg));
        s.triggerBlocking(Mode::Fast);
        s.completeDisplay();
        break;
      case OpKind::GrayPass:
        s.grayPassSequential(0);
        break;
      case OpKind::PicturePage:
        picturePage(op.arg, true);
        break;
      case OpKind::GrayNoCleanup:
        if (op.arg & 1) {
          picturePage(op.arg, false);
        } else if (s.shownKnown) {
          Bytes lsb, msb;
          s.grayPlanes(s.shown, lsb, msb);
          s.grayPassWith(lsb, msb, 0, false);
        }
        break;
      case OpKind::GrayAbortLsb:
        s.grayPassSequential(1);
        break;
      case OpKind::GrayAbortMsb:
        s.grayPassSequential(2);
        break;
      case OpKind::GrayStrips:
        s.grayPassStrips();
        break;
      case OpKind::GrayOverFrame:
        s.grayPassOverFrame(false, (op.arg & 1) != 0);
        break;
      case OpKind::OnePassPage: {
        const Bytes p = fresh(op.arg);
        s.clear();
        if (!s.onePassPage(p, Mode::Fast)) {
          s.draw(p);
          s.triggerAsync(Mode::Fast);
          s.finishAsync();
          if (s.grayOverlaySupported()) s.grayPassSequential(0);
        }
        break;
      }
      case OpKind::OnePassGivenUp: {
        const Bytes p = fresh(op.arg);
        if (s.onePassGivenUp(p, fresh(op.arg), op.arg % 3)) break;
        s.draw(p);
        s.displayBuffer(Mode::Fast);
        break;
      }
      case OpKind::GrayFramePage:
        s.grayFramePage(fresh(op.arg), Mode::Fast, (op.arg & 1) != 0);
        break;
      case OpKind::Overlay:
        overlay(op.arg, false);
        break;
      case OpKind::OverlaySync:
        overlay(op.arg, true);
        break;
      case OpKind::BorrowQuiet:
        borrowQuiet(op.arg);
        break;
      case OpKind::BorrowDraw:
        borrowDraw(op.arg);
        break;
      case OpKind::BorrowPushes:
        borrowPushes(op.arg);
        break;
      case OpKind::BorrowDuringRefresh:
        borrowDuringRefresh(op.arg);
        break;
      case OpKind::LendKeep:
      case OpKind::LendKeepPushes:
      case OpKind::LendKeepUnknown:
        lendKeep(op.kind, op.arg);
        break;
      case OpKind::LendWrite:
        lendWrite(op.arg);
        break;
      case OpKind::ReleaseSession:
        releaseSession(op.arg);
        break;
      case OpKind::ReleaseAll:
        s.d.releaseBuffers();
        s.settle("releaseBuffers", false);
        if (!s.d.reallocBuffers()) break;
        s.settle("reallocBuffers", false);
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Fast, "push after reallocBuffers");
        break;
      case OpKind::BuildLend:
        buildLend(op.arg);
        break;
      case OpKind::SeedRed:
        s.d.syncRedRamFromFrameBuffer();
        s.settle("syncRedRamFromFrameBuffer", false);
        break;
      case OpKind::InvertToggle:
        s.d.setInverted(!s.d.isInverted());
        s.settle("setInverted", false);
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Half, "push after setInverted");
        break;
      case OpKind::Resync:
        s.d.requestResync(uint8_t(op.arg % 3));
        s.draw(fresh(op.arg));
        s.displayBuffer(Mode::Fast, "push after requestResync");
        break;
      case OpKind::PowerOff:
        s.d.powerOffBetweenFrames();
        s.settle("powerOffBetweenFrames", false);
        break;
      case OpKind::SleepWake:
        s.sleepAndWake();
        break;
      case OpKind::IdleCalls:
        idleCalls();
        break;
      case OpKind::Picture16:
        picture16((op.arg & 1) != 0);
        break;
      case OpKind::PowerOnAhead:
        s.d.beginPowerOn();
        s.settle("beginPowerOn", false);
        if (op.arg & 1) {
          s.d.powerOffBetweenFrames();
          s.settle("powerOffBetweenFrames", false);
        }
        s.draw(fresh(op.arg));
        s.triggerAsync(Mode::Fast);
        break;
      case OpKind::RestThenOff:
        restThenOff(op.arg);
        break;
      case OpKind::HoldEnds:
        s.finishAsync();
        s.m.chipDriven()->finish();
        s.m.chipDriven()->timePasses(31000);
        if (s.m.chipDriven()->powered())
          chipFlag("the panel still has its voltages half a minute after the last refresh");
        s.settle("half a minute later", false);
        break;
      case OpKind::PowerOffRefused:
        powerOffRefused();
        break;
      case OpKind::ScanFails:
        scanFails(op.arg);
        break;
      case OpKind::VcomReading:
        s.d.refreshVcom();
        s.settle("refreshVcom", false);
        break;
      case OpKind::StartFails:
        s.sleepAndWake(true);
        if (!s.d.displayCommitted()) chipFlag("displayCommitted() says no for a page that is shown");
        break;
      case OpKind::Count:
        break;
    }
  }

 private:
  // ---------------------------------------------------------------- a panel the chip drives itself
  void chipFlag(const char* what) { s.flag(Violation::Kind::Chip, 0, what); }
  // Sixteen bars from white to black. The harness knows no tones, so it asks for the black and the white bar, and that
  // the rest are tones; the page after it shows whether the driver knows what it left there.
  void picture16(bool canvas) {
    if (canvas ? s.d.grayLevels() <= 4 : !s.d.supportsGray16Image()) return;  // an inverted screen takes none
    auto level = [&](int x) { return x * 16 / s.W; };                         // 0 = white
    bool pushed = false;
    if (canvas) {
      uint16_t stride = 0;
      uint8_t* const pixels = s.d.borrowGray8Canvas(&stride);
      s.settle("borrowGray8Canvas", false);
      if (!pixels) return;
      for (int y = 0; y < s.H; ++y)
        for (int x = 0; x < s.W; ++x) pixels[size_t(y) * stride + x] = uint8_t(255 - level(x) * 17);
      pushed = s.d.displayGray8Canvas(freeink::FreeInkDisplay::FULL_REFRESH, s.turnOff);
    } else {
      Bytes levels(size_t(s.W) * s.H / 2);
      for (size_t i = 0; i < levels.size(); ++i) {
        const int x = int(i % (size_t(s.W) / 2)) * 2;
        levels[i] = uint8_t(level(x) << 4 | level(x + 1));
      }
      pushed = s.d.displayGray16Image(levels.data(), freeink::FreeInkDisplay::HALF_REFRESH, s.turnOff);
    }
    s.shownKnown = false;  // no B/W frame is on the glass
    s.settle(canvas ? "displayGray8Canvas" : "displayGray16Image", false);
    if (!pushed) return chipFlag("the picture was refused");
    int wrong = 0;
    for (int y = 0; y < s.H; y += 9)
      for (int x = 0; x < s.W; ++x) {
        const size_t at = size_t(y) * s.WB + x / 8;
        const uint8_t bit = uint8_t(0x80 >> (x % 8));
        const bool white = s.m.glass[at] & bit, tone = s.m.grayMask[at] & bit;
        const int want = level(x);
        wrong += want == 0 ? tone || !white : want == 15 ? tone || white : false;
        if (!canvas) wrong += want != 0 && want != 15 && !tone;  // the canvas dithers, next to white and black too
      }
    if (wrong) s.flag(Violation::Kind::Glass, wrong, canvas ? "displayGray8Canvas" : "displayGray16Image");
  }
  void restThenOff(uint8_t arg) {
    s.draw(fresh(arg));
    s.displayBuffer(Mode::Fast);
    ChipDriven& chip = *s.m.chipDriven();
    if (chip.working()) {  // the rest, which a host that has nothing to draw must neither wait for nor end
      s.d.powerOffBetweenFrames();
      if (!chip.working()) chipFlag("powerOffBetweenFrames() sat through the panel's rest, or ended it");
      s.settle("powerOffBetweenFrames during the rest", false);
    }
    chip.finish();
    if (s.turnOff && chip.powered())
      chipFlag("the panel keeps its voltages after a refresh that asked for the power-down");
    s.d.powerOffBetweenFrames();
    if (chip.powered()) chipFlag("the panel keeps its voltages after powerOffBetweenFrames()");
#if SIM_HAS_PANEL_NEEDS_CHIP
    if (s.d.panelNeedsChip()) chipFlag("panelNeedsChip() says yes with the panel off and nothing to do: no sleep");
#endif
    s.settle("powerOffBetweenFrames after the rest", false);
  }
  void powerOffRefused() {
    s.finishAsync();
    ChipDriven& chip = *s.m.chipDriven();
    s.d.beginPowerOn();
    chip.finish();
    chip.fail(ChipDriven::Fault::PowerOff, 1000);
    s.d.powerOffBetweenFrames();
    s.settle("powerOffBetweenFrames, refused", false);
    const unsigned long before = fakeMillis;
    s.d.powerOffBetweenFrames();
    if (fakeMillis - before > 100) chipFlag("every call of an idle loop waits for a supply that does not answer");
    s.settle("powerOffBetweenFrames, refused again", false);
    chip.fail(ChipDriven::Fault::PowerOff, 0);
    chip.timePasses(11000);
    s.d.powerOffBetweenFrames();
    if (chip.powered()) chipFlag("the panel keeps its voltages once the supply answers again");
#if SIM_HAS_PANEL_NEEDS_CHIP
    if (s.d.panelNeedsChip()) chipFlag("panelNeedsChip() says yes once the supply answers again: no sleep");
#endif
    s.settle("powerOffBetweenFrames, taken", false);
  }
  void scanFails(uint8_t arg) {
    s.finishAsync();
    const bool twice = (arg & 1) != 0;
    s.m.chipDriven()->fail(ChipDriven::Fault::Scan, twice ? 2 : 1);
    s.draw(fresh(arg));
    if (twice) {
      s.shownKnown = false;  // nobody knows what the glass shows now
      s.d.displayBuffer(toSdk(Mode::Fast), s.turnOff);
      s.settle("a page whose scans break off", false);
      if (s.d.displayCommitted()) chipFlag("displayCommitted() says yes for a page that is not shown");
      s.draw(fresh(arg));
    }
    s.displayBuffer(Mode::Fast, twice ? "the page after one that was lost" : "a page whose first scan broke off");
    if (!s.d.displayCommitted()) chipFlag("displayCommitted() says no for a page that is shown");
  }

  static void scribble(uint8_t* p, size_t n, uint8_t v) {
    if (p) std::memset(p, v, n);
  }
  // A host that seeds the plane and opts in to FAST diffs while the secondary is away, where it may: the secondary
  // holds the frame on the glass, so the seed is that frame.
  bool vouch(bool wanted) {
    if (!wanted || !s.d.secondaryHoldsFrameOnScreen()) return false;
    s.d.syncRedRamFromFrameBuffer();
    s.settle("syncRedRamFromFrameBuffer", false);
    s.d.setSingleBufferFastDiff(true);
    return true;
  }
  void unvouch(bool vouched) {
    if (vouched) s.d.setSingleBufferFastDiff(false);
  }

  void picturePage(uint8_t arg, bool cleanup) {
    Bytes p = fresh(arg), lsb, msb;
    s.grayPlanes(p, lsb, msb);
    s.addPicture(p, lsb, msb, arg);
    s.draw(p);
    s.displayBuffer(Mode::Fast, "picture page");
    s.grayPassWith(lsb, msb, 0, cleanup);
  }
  void overlay(uint8_t arg, bool viaSync) {
    if (!s.shownKnown) return;
    if (viaSync) {
      if (s.d.displayedFrame() != nullptr)
        s.syncWriteBufferFromActive("overlay base (syncWriteBufferFromActive)");
      else
        s.redrawShown();
    } else if (!s.restoreDisplayedFrame("overlay base (restoreDisplayedFrame)")) {
      s.redrawShown();
    }
    s.drawBox(arg);
    s.displayBuffer(Mode::Fast, "overlay push");
  }

  void borrowQuiet(uint8_t arg) {
#if SIM_DUAL
    if (arg & 1) s.clear();
    size_t size = 0;
    uint8_t* lent = s.d.borrowSecondaryBuffer(&size);
    s.settle("borrowSecondaryBuffer", false);
    if (!lent) return;
    scribble(lent, size, 0x5A);
    s.d.returnSecondaryBuffer();
    s.settle("returnSecondaryBuffer", false);
#else
    (void)arg;
#endif
  }
  void borrowDraw(uint8_t arg) {
#if SIM_DUAL
    const bool vouched = vouch(arg & 1);
    size_t size = 0;
    uint8_t* lent = s.d.borrowSecondaryBuffer(&size);
    s.settle("borrowSecondaryBuffer", false);
    scribble(lent, size, 0x77);
    s.clear();
    s.draw(fresh(arg));
    if (lent) {
      s.d.returnSecondaryBuffer();
      s.settle("returnSecondaryBuffer", false);
    }
    s.displayBuffer(Mode::Fast, "push after a borrow that drew");
    unvouch(vouched);
#else
    (void)arg;
#endif
  }
  void borrowPushes(uint8_t arg) {
#if SIM_DUAL
    const bool vouched = vouch(arg & 1);
    size_t size = 0;
    uint8_t* lent = s.d.borrowSecondaryBuffer(&size);
    s.settle("borrowSecondaryBuffer", false);
    if (!lent) return unvouch(vouched);
    scribble(lent, size, 0x11);
    for (int i = 0; i < 1 + (arg >> 1) % 2; ++i) {
      s.draw(fresh(arg));
      s.displayBuffer(Mode::Fast, "push while borrowed");
    }
    s.d.returnSecondaryBuffer();
    s.settle("returnSecondaryBuffer", false);
    unvouch(vouched);
#else
    (void)arg;
#endif
  }
  void borrowDuringRefresh(uint8_t arg) {
#if SIM_DUAL
    s.draw(fresh(arg));
    s.triggerAsync(Mode::Fast);
    size_t size = 0;
    uint8_t* lent = s.d.borrowSecondaryBufferDuringRefresh(&size);
    s.settle("borrowSecondaryBufferDuringRefresh", false);
    if (!lent) return;
    scribble(lent, size, 0x44);
    s.finishAsync();  // "the caller owes finishDisplayAsync() before it next writes the framebuffer"
    if (arg & 1) {
      s.draw(fresh(arg));
      s.displayBuffer(Mode::Fast, "push while borrowed during a refresh");
    }
    s.d.returnSecondaryBuffer();
    s.settle("returnSecondaryBuffer", false);
#else
    (void)arg;
#endif
  }
  void lendKeep(OpKind kind, uint8_t arg) {
#if SIM_DUAL && SIM_HAS_SCRATCH_LEND
    using F = freeink::FreeInkDisplay;
    size_t size = 0;
    uint8_t* lent = s.d.lendScratch(F::LendKeeps::DisplayedFrame, &size);
    s.settle("lendScratch(DisplayedFrame)", false);
    if (!lent) return;
    scribble(lent, size, 0x66);
    bool drewSincePush = false;
    if (kind == OpKind::LendKeepPushes) {
      for (int i = 0; i < 1 + arg % 2; ++i) {
        s.draw(fresh(arg));
        s.displayBuffer(Mode::Fast, "push while lent (keeps)");
      }
    } else if (kind == OpKind::LendKeepUnknown && (arg & 1)) {
      s.drawBox(arg);
      drewSincePush = true;
    }
    // The word DisplayedFrame only where it is true: nothing drawn since the lend began or the last push while lent.
    const bool word = kind != OpKind::LendKeepUnknown && !drewSincePush;
    s.d.endScratchLend(word ? F::WriteBufferHolds::DisplayedFrame : F::WriteBufferHolds::Unknown);
    s.settle(word ? "endScratchLend(DisplayedFrame)" : "endScratchLend(Unknown)", false);
#else
    (void)kind;
    (void)arg;
#endif
  }
  void lendWrite(uint8_t arg) {
#if SIM_DUAL && SIM_HAS_SCRATCH_LEND
    using F = freeink::FreeInkDisplay;
    const Bytes staged = fresh(arg);
    s.draw(staged);
    size_t size = 0;
    uint8_t* lent = s.d.lendScratch(F::LendKeeps::WriteBuffer, &size);
    s.settle("lendScratch(WriteBuffer)", false);
    if (lent) {
      scribble(lent, size, 0x99);
      // "the write buffer holds a frame being drawn or staged and stays as it is"
      const int lost = countDiff(s.writeBuffer(), staged);
      if (lost) s.flag(Violation::Kind::WriteBuffer, lost, "staged page under lendScratch(WriteBuffer)");
      s.d.endScratchLend(F::WriteBufferHolds::Unknown);
      s.settle("endScratchLend(Unknown)", false);
    }
    s.displayBuffer(Mode::Fast, "the staged page");
#else
    (void)arg;
#endif
  }
  void releaseSession(uint8_t arg) {
#if SIM_DUAL
    const bool vouched = vouch(arg & 1);
    const bool released = s.d.releaseSecondaryBuffer();
    s.settle("releaseSecondaryBuffer", false);
    if (!released) return unvouch(vouched);
    for (int i = 0; i < 1 + (arg >> 1) % 2; ++i) {
      s.draw(fresh(arg));
      s.displayBuffer(Mode::Fast, "push while released");
    }
    s.d.reallocSecondaryBuffer();
    s.settle("reallocSecondaryBuffer", false);
    unvouch(vouched);
#else
    (void)arg;
#endif
  }
  void buildLend(uint8_t arg) {
    uint32_t size = 0;
    s.finishAsync();
    uint8_t* lent = s.d.lendBuildStorage(&size);
    s.settle("lendBuildStorage", false);
    if (!lent) return;
    scribble(lent, size, 0x3C);
    s.d.returnBuildStorage();
    s.settle("returnBuildStorage", false);
    s.draw(fresh(arg));  // "the caller must fully redraw"
    s.displayBuffer(Mode::Fast, "push after returnBuildStorage");
  }
  // I6 (freeink-sdk e9fc76bd): a call that changes no host buffer and not the glass keeps what the facade knows.
  void idleCalls() {
    s.finishAsync();
    auto idle = [&](const char* call, auto&& fn) {
      const Sim::Knowledge before = s.knowledge();
      fn();
      s.settle(call, false);
      s.checkIdle(before, call);
    };
    idle("finishDisplayAsync with nothing pending", [&] { s.d.finishDisplayAsync(); });
    idle("completeDisplay with nothing pending", [&] { s.d.completeDisplay(); });
    idle("returnBuildStorage with nothing lent", [&] { s.d.returnBuildStorage(); });
#if SIM_DUAL
    idle("returnSecondaryBuffer with nothing lent", [&] { s.d.returnSecondaryBuffer(); });
    idle("reallocSecondaryBuffer with the secondary there", [&] { s.d.reallocSecondaryBuffer(); });
#if SIM_HAS_SCRATCH_LEND
    // Refused calls inside a keep-lend: the lend's true word must still be taken.
    using F = freeink::FreeInkDisplay;
    const Sim::Knowledge before = s.knowledge();
    size_t size = 0;
    uint8_t* lent = s.d.lendScratch(F::LendKeeps::DisplayedFrame, &size);
    s.settle("lendScratch(DisplayedFrame)", false);
    if (!lent) return;
    size_t other = 0;
    s.d.borrowSecondaryBuffer(&other);
    s.d.lendScratch(F::LendKeeps::WriteBuffer, &other);
    s.d.releaseSecondaryBuffer();
    s.d.reallocSecondaryBuffer();
    s.settle("refused calls while lent", false);
    s.d.endScratchLend(F::WriteBufferHolds::DisplayedFrame);
    s.settle("endScratchLend(DisplayedFrame)", false);
    s.checkIdle(before, "refused calls inside a keep-lend");
#endif
#endif
  }
};

struct Outcome {
  bool failed = false;
  Violation first{Violation::Kind::Glass, 0, 0, ""};
  int hard = 0, soft = 0;
  Sim::Stats stats;
  std::vector<std::string> assumed;  // the model's named assumptions the verdicts rest on (Model.h)
};

// One sequence on a fresh device. Every sequence starts from a page shown with a HALF, as a device does after boot.
// `corrupt`, where given, runs after the sequence and before one last FAST: the self-tests' fault injection.
inline Outcome runSeq(const BoardFactory& make, const Seq& seq, bool trace = false,
                      const std::function<void(Sim&)>& corrupt = nullptr) {
  auto board = make();
  board->prepare();
  Sim s(*board);
  s.trace = trace;
  Runner r(s);
  s.draw(s.page(1));
  s.displayBuffer(Mode::Half);
  for (const auto& op : seq) r.run(op);
  s.finishAsync();
  if (corrupt) corrupt(s);
  Outcome o;
  for (const auto& v : s.violations) {
    if (v.kind == Violation::Kind::GrayLeft) {
      ++o.soft;
      continue;
    }
    if (!o.hard) o.first = v;
    ++o.hard;
  }
  o.failed = o.hard > 0;
  o.stats = s.stats;
  o.assumed = s.m.assumed;
  return o;
}

// Greedy shrink: drop operations while the walk still fails with the same kind of first violation.
inline Seq shrink(const BoardFactory& make, Seq seq, Violation::Kind kind) {
  auto stillFails = [&](const Seq& candidate) {
    const Outcome o = runSeq(make, candidate);
    return o.failed && o.first.kind == kind;
  };
  {
    const Outcome o = runSeq(make, seq);
    if (o.failed && o.first.step > 0 && size_t(o.first.step) < seq.size()) seq.resize(size_t(o.first.step));
  }
  for (size_t chunk = seq.size() / 2; chunk >= 1; chunk /= 2) {
    for (size_t at = 0; at + chunk <= seq.size();) {
      Seq candidate(seq.begin(), seq.begin() + at);
      candidate.insert(candidate.end(), seq.begin() + at + chunk, seq.end());
      if (stillFails(candidate))
        seq = candidate;
      else
        at += chunk;
    }
    if (chunk == 1) break;
  }
  return seq;
}

}  // namespace sim
