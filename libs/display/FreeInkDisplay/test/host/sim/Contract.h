// Display simulator: T3, the capability contract. What a driver answers about itself has to match what the facade entry
// that answer gates then does, on every board:
//  Refuse  the answer is no, or the rectangle is empty or leaves the panel: the entry returns false (or null), sends
//          nothing on the bus, runs no refresh, leaves the glass as it was and drops no claim (displayedFrame(),
//          oldPlaneCurrent(), the single-buffer shadow).
//  Push    the answer is yes: the entry returns true and the panel ran a refresh.
//  Report  an entry with no question to ask first: true when, and only when, the panel ran a refresh; false is a
//          Refuse.
// The checks run in each state a board reaches: B/W pages, a gray overlay on the glass, an absolute gray image on the
// glass, inverted output. They share one device per state, and a check that changed anything (a bus write, a refresh,
// the glass, a claim, an allocation refused, a failure) gets the next check a fresh one: a refusal that passes left
// the device as it found it. The CAPS lines print every answer in each state, and run_sim.py compares them with
// capabilities.txt, so a change that loses a capability shows in review.
// A deviation that is deliberate goes in allowances() with its reason: it prints "allowed", not FAIL. None today.
//
// The past fixes it would have caught: f7efc61b (a gray pass the Murphy could not show replaced the page; today's
// Murphy shows gray, so gray-pass-refused holds the rule where a board refuses one, inverted output), 2ec95814
// (displayGray8Canvas reported a push it could not make), 6602a31d (a zero window went to the controller), 70102f0c
// (the Sticky lost absolute grayscale: capabilities.txt). Acceptance: README "The capability contract".
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "Ops.h"
#include "esp_heap_caps.h"

namespace sim {

enum class State { Pages, GrayOverlay, GrayAbsolute, Inverted };
inline const char* name(State s) {
  switch (s) {
    case State::Pages:
      return "pages";
    case State::GrayOverlay:
      return "gray-overlay";
    case State::GrayAbsolute:
      return "gray-absolute";
    case State::Inverted:
      return "inverted";
  }
  return "?";
}
constexpr State kStates[] = {State::Pages, State::GrayOverlay, State::GrayAbsolute, State::Inverted};

struct ContractLine {
  std::string check;
  std::string says;     // the answer the check asked first, or "-"
  std::string problem;  // empty: kept
};

// A deviation that is deliberate. Board and state match as substrings ("" matches all).
struct Allowance {
  const char* board;
  const char* state;
  const char* check;
  const char* reason;
};
inline const std::vector<Allowance>& allowances() {
  static const std::vector<Allowance> all = {};
  return all;
}
inline const Allowance* allowed(const std::string& board, State state, const std::string& check) {
  for (const auto& a : allowances())
    if (board.find(a.board) != std::string::npos && std::string(name(state)).find(a.state) != std::string::npos &&
        check == a.check)
      return &a;
  return nullptr;
}

class Contract {
 public:
  Contract(Sim& sim, Runner& runner) : s(sim), r(runner) {}

  // What one call did.
  struct Effect {
    bool returned = false;
    size_t busWrites = 0;
    int refreshes = 0;
    bool glassChanged = false;
    std::string lost;
  };
  enum class Expect { Refuse, Push, Report };

  template <class F>
  Effect measure(const char* where, F&& call) {
    s.settle(where, false);
    const Bytes glass = s.m.glass, gray = s.m.grayMask;
    const Claims before = claims();
    Effect e;
    e.returned = call();
    e.busWrites = s.d._bus.writes.size();
    s.feedPending();
    e.refreshes = int(s.m.events.size());
    s.settle(where, false);
    e.glassChanged = s.m.glass != glass || s.m.grayMask != gray;
    const Claims after = claims();
    if (before.tracked && !after.tracked) e.lost += " displayedFrame()";
    if (before.oldPlane && !after.oldPlane) e.lost += " oldPlaneCurrent()";
    if (before.shadow && !after.shadow) e.lost += " the shadow";
    if (e.busWrites || e.refreshes || e.glassChanged || !e.lost.empty()) dirty = true;
    return e;
  }
  bool dirty = false;  // a call changed the device: the next check takes a fresh one

  // The rule `x` holds for `e`, or what broke it. `returns`: the entry has a result to judge.
  static std::string judge(const Effect& e, Expect x, bool returns = true) {
    if (x == Expect::Report) x = e.returned ? Expect::Push : Expect::Refuse;
    std::string p;
    auto add = [&p](const std::string& what) { p += (p.empty() ? "" : ", ") + what; };
    if (x == Expect::Push) {
      if (returns && !e.returned) add("returned false");
      if (!e.refreshes) add(returns ? "returned true but ran no refresh" : "ran no refresh");
      return p;
    }
    if (returns && e.returned) add("returned true");
    if (e.busWrites) add("sent " + std::to_string(e.busWrites) + " bus writes");
    if (e.refreshes) add("ran " + std::to_string(e.refreshes) + " refresh(es)");
    if (e.glassChanged) add("changed the glass");
    if (!e.lost.empty()) add("dropped" + e.lost);
    return p;
  }

  // ---------------------------------------------------------------- states
  bool reach(State st) {
    s.draw(s.page(1));
    s.displayBuffer(Mode::Half);
    r.run({OpKind::PageFast, 1});  // a FAST behind it: the differential path, where a driver has one
    switch (st) {
      case State::Pages:
        break;
      case State::GrayOverlay: {
        if (!s.grayOverlaySupported() || !s.fb()) return false;
        Bytes lsb, msb;
        s.grayPlanes(s.shown, lsb, msb);
        s.clear(0x00);
        s.draw(lsb);
        s.d.copyGrayscaleLsbBuffers(s.fb());
        s.clear(0x00);
        s.draw(msb);
        s.d.copyGrayscaleMsbBuffers(s.fb());
        s.d.displayGrayBuffer(false);
        s.settle("reach gray-overlay", false);
        s.redrawShown();
        break;
      }
      case State::GrayAbsolute: {
        if (!s.d.grayscaleCapabilities(freeink::GrayscaleMode::Absolute).supported() || !s.fb()) return false;
        if (!s.d.displayGrayscaleBase(freeink::GrayscaleMode::Absolute, freeink::FreeInkDisplay::HALF_REFRESH, false))
          return false;
        // White (1,1) where the page is paper, black (0,0) on ink, dark gray (1,0) on the ink's edges.
        Bytes lsb = s.shown, msb = s.shown, edgeLsb, edgeMsb;
        s.grayPlanes(s.shown, edgeLsb, edgeMsb);
        for (size_t i = 0; i < s.N; ++i) lsb[i] |= edgeMsb[i];
        s.d.copyGrayscaleLsbBuffers(lsb.data());
        s.d.copyGrayscaleMsbBuffers(msb.data());
        s.d.displayGrayBuffer(false);
        s.settle("reach gray-absolute", false);
        s.redrawShown();
        break;
      }
      case State::Inverted:
        r.run({OpKind::InvertToggle, 1});
        r.run({OpKind::PageFast, 3});
        break;
    }
    s.violations.clear();  // the contract judges by its own rules
    return true;
  }

  // ---------------------------------------------------------------- the checks
  struct Rect {
    const char* what;
    uint16_t x, y, w, h;
  };
  Rect valid() const { return {"valid", 16, 40, 64, 32}; }
  std::vector<Rect> badRects() const {
    const uint16_t W = uint16_t(s.W), H = uint16_t(s.H);
    return {{"w=0", 16, 40, 0, 32},           {"h=0", 16, 40, 64, 0},          {"x=width", W, 40, 8, 8},
            {"y=height", 16, H, 8, 8},        {"x+w>width", uint16_t(W - 8), 40, 16, 8},
            {"y+h>height", 16, uint16_t(H - 8), 8, 16}};
  }
  // Every bad rectangle is refused; the first that is not, and how many.
  template <class F>
  std::string refuseEvery(F&& call, bool returns) {
    std::string first;
    int broken = 0;
    for (const Rect& b : badRects()) {
      const std::string p = judge(measure("bad rectangle", [&] { return call(b); }), Expect::Refuse, returns);
      if (p.empty()) continue;
      if (!broken++) first = std::string(b.what) + ": " + p;
    }
    if (broken > 1) first += " (and " + std::to_string(broken - 1) + " more)";
    return first;
  }

  static const char* yesNo(bool b) { return b ? "says yes" : "says no"; }
  // For an entry judged by its result: which way it went.
  static const char* outcome(const Effect& e) { return e.returned ? "pushed" : "refused"; }
  static std::string capsText(const freeink::GrayscaleCapabilities& c) {
    using freeink::GrayscaleEncoding;
    if (!c.supported()) return "-";
    std::string t = c.encoding == GrayscaleEncoding::OverlayMasks ? "masks" : "planes";
    t += c.base == freeink::GrayscaleBase::Combined ? " combined" : " separate";
    if (c.stripUploads) t += " strips";
    if (c.asyncBase) t += " async-base";
    if (c.stagingWhileBusy) t += " busy-staging";
    return t;
  }
  // Every answer the facade gives in this state, for capabilities.txt.
  std::string answers() {
    using freeink::GrayscaleMode;
    char buf[400];
    std::snprintf(buf, sizeof buf,
                  "window %d | gray16 %d | levels %d | composes-one-pass %d | gray-frame %d | async %d | overlay %s | "
                  "absolute %s | direct %s",
                  s.d.canUpdateGrayscaleWindow(), s.d.supportsGray16Image(), s.d.grayLevels(),
                  s.d.composesOnePassText(), s.d.supportsGrayFrame(), s.d.supportsAsyncRefresh(),
                  capsText(s.d.grayscaleCapabilities(GrayscaleMode::Overlay)).c_str(),
                  capsText(s.d.grayscaleCapabilities(GrayscaleMode::Absolute)).c_str(),
                  capsText(s.d.grayscaleCapabilities(GrayscaleMode::Direct)).c_str());
    return buf;
  }

  // "An unsupported mode returns the default descriptor" (docs/grayscale-capabilities.md), from the driver and the
  // facade alike.
  ContractLine descriptors() {
    using freeink::GrayscaleMode;
    std::string p;
    for (GrayscaleMode mode : {GrayscaleMode::Overlay, GrayscaleMode::Absolute, GrayscaleMode::Direct})
      for (int facade = 0; facade < 2; ++facade) {
        const auto c = facade ? s.d.grayscaleCapabilities(mode) : s.d._driver->grayscaleCapabilities(mode);
        if (c.supported()) continue;
        if (c.base != freeink::GrayscaleBase::Separate || c.stripUploads || c.asyncBase || c.stagingWhileBusy)
          p += std::string(p.empty() ? "" : ", ") + (facade ? "facade " : "driver ") + "mode " +
               std::to_string(int(mode)) + " unsupported with flags set";
      }
    return {"descriptors", "-", p};
  }

  ContractLine grayscaleWindow() {
    const bool says = s.d.canUpdateGrayscaleWindow();
    const Rect v = valid();
    const Effect e = measure("displayGrayscaleWindow", [&] { return s.d.displayGrayscaleWindow(v.x, v.y, v.w, v.h); });
    return {"grayscale-window", yesNo(says), judge(e, says ? Expect::Push : Expect::Refuse)};
  }
  ContractLine grayscaleWindowBad() {
    return {"grayscale-window-bad", "-",
            refuseEvery([&](const Rect& b) { return s.d.displayGrayscaleWindow(b.x, b.y, b.w, b.h); }, true)};
  }
  ContractLine retainedOverlay(bool restore) {
    const Rect v = valid();
    const Effect e = measure("displayRetainedGrayscaleOverlay",
                             [&] { return s.d.displayRetainedGrayscaleOverlay(v.x, v.y, v.w, v.h, restore); });
    return {restore ? "retained-restore" : "retained-overlay", outcome(e), judge(e, Expect::Report)};
  }
  ContractLine retainedOverlayBad() {
    return {"retained-overlay-bad", "-",
            refuseEvery([&](const Rect& b) { return s.d.displayRetainedGrayscaleOverlay(b.x, b.y, b.w, b.h, false); },
                        true)};
  }
  ContractLine windowBad() {
    return {"window-bad", "-", refuseEvery(
                                   [&](const Rect& b) {
                                     s.d.displayWindow(b.x, b.y, b.w, b.h, false);
                                     return false;
                                   },
                                   false)};
  }
  Bytes levels16() const { return Bytes(size_t(s.W) * s.H / 2, 0x88); }
  ContractLine gray16(bool noMemory) {
    const bool says = s.d.supportsGray16Image();
    if (noMemory && !says) return {};
    const Bytes levels = levels16();
    fakeHeapCapsFail = noMemory;
    const Effect e = measure("displayGray16Image", [&] {
      return s.d.displayGray16Image(levels.data(), freeink::FreeInkDisplay::HALF_REFRESH, false);
    });
    fakeHeapCapsFail = false;
    dirty |= noMemory;
    if (noMemory) return {"gray16-no-memory", outcome(e), judge(e, Expect::Report)};
    return {"gray16", yesNo(says), judge(e, says ? Expect::Push : Expect::Refuse)};
  }
  // The canvas is lent where the driver offers more than 4 levels, and only there; the push it lends for is judged by
  // what it returns. noMemory: the push finds no memory for its planes.
  ContractLine gray8Canvas(bool noMemory) {
    const bool says = s.d.grayLevels() > 4;
    uint16_t stride = 0;
    uint8_t* canvas = nullptr;
    const Effect lend = measure("borrowGray8Canvas", [&] {
      canvas = s.d.borrowGray8Canvas(&stride);
      return canvas != nullptr;
    });
    dirty |= canvas != nullptr || noMemory;  // a canvas lent, or allocations refused
    if (noMemory && !canvas) return {};
    const std::string check = noMemory ? "gray8-canvas-no-memory" : "gray8-canvas";
    if (says != (canvas != nullptr))
      return {check, yesNo(says), canvas ? "lent a canvas" : "lent no canvas"};
    // The loan sends nothing and drops no claim, whatever it answers.
    std::string p = judge(lend, Expect::Refuse, false);
    if (!p.empty()) p = "the loan: " + p;
    if (canvas) std::memset(canvas, 0x80, size_t(stride ? stride : s.W) * s.H);
    fakeHeapCapsFail = noMemory;
    const Effect e = measure("displayGray8Canvas",
                             [&] { return s.d.displayGray8Canvas(freeink::FreeInkDisplay::HALF_REFRESH, false); });
    fakeHeapCapsFail = false;
    const std::string q = judge(e, noMemory || !canvas ? (canvas ? Expect::Report : Expect::Refuse) : Expect::Push);
    if (!q.empty()) p += (p.empty() ? "" : "; ") + q;
    return {check, noMemory ? outcome(e) : yesNo(says), p};
  }
  // Null is allowed whenever the frame on screen is not known (FreeInkDisplay.h); then nothing may happen. A mask
  // handed out ends in a refresh at displayOnePassFrame().
  ContractLine onePassMask() {
    const bool says = s.d.composesOnePassText();
    uint8_t* mask = nullptr;
    const Effect e = measure("beginOnePassMask", [&] {
      mask = s.d.beginOnePassMask();
      return mask != nullptr;
    });
    if (!mask) return {"one-pass-mask", yesNo(says), judge(e, Expect::Refuse)};
    if (!says) return {"one-pass-mask", yesNo(says), "handed out a mask"};
    const Effect f = measure("displayOnePassFrame", [&] {
      s.d.displayOnePassFrame(freeink::FreeInkDisplay::FAST_REFRESH, false);
      return true;
    });
    return {"one-pass-mask", yesNo(says), judge(f, Expect::Push, false)};
  }
  // The typed base call, and the pass it opens: a Combined base defers its waveform to displayGrayBuffer().
  ContractLine grayscaleBase(freeink::GrayscaleMode mode) {
    const char* check = mode == freeink::GrayscaleMode::Absolute ? "base-absolute" : "base-overlay";
    const bool says = s.d.grayscaleCapabilities(mode).supported();
    if (!says) {
      const Effect e = measure("displayGrayscaleBase", [&] {
        return s.d.displayGrayscaleBase(mode, freeink::FreeInkDisplay::HALF_REFRESH, false);
      });
      return {check, yesNo(says), judge(e, Expect::Refuse)};
    }
    Bytes lsb, msb;
    s.grayPlanes(s.shown, lsb, msb);
    if (mode == freeink::GrayscaleMode::Absolute) {
      for (size_t i = 0; i < s.N; ++i) lsb[i] = uint8_t(s.shown[i] | msb[i]);
      msb = s.shown;
    }
    const Effect e = measure("displayGrayscaleBase + pass", [&] {
      if (!s.d.displayGrayscaleBase(mode, freeink::FreeInkDisplay::HALF_REFRESH, false)) return false;
      s.d.copyGrayscaleLsbBuffers(lsb.data());
      s.d.copyGrayscaleMsbBuffers(msb.data());
      s.d.displayGrayBuffer(false);
      return true;
    });
    return {check, yesNo(says), judge(e, Expect::Push)};
  }
  // A host that runs the overlay pass where the answer is no: the glass keeps its page (f7efc61b).
  ContractLine grayPassRefused() {
    if (s.d.grayscaleCapabilities(freeink::GrayscaleMode::Overlay).supported() || !s.fb()) return {};
    Bytes lsb, msb;
    s.grayPlanes(s.shown, lsb, msb);
    const Effect e = measure("gray pass", [&] {
      s.d.copyGrayscaleLsbBuffers(lsb.data());
      s.d.copyGrayscaleMsbBuffers(msb.data());
      s.d.displayGrayBuffer(false);
      return false;
    });
    std::string p;
    if (e.refreshes) p = "ran " + std::to_string(e.refreshes) + " refresh(es)";
    if (e.glassChanged) p += std::string(p.empty() ? "" : ", ") + "changed the glass";
    return {"gray-pass-refused", "says no", p};
  }
  ContractLine labFrame() {
    const Bytes page = s.page(77), lut(1024, 0);
    const Effect e =
        measure("displayLabFrame", [&] { return s.d.displayLabFrame(page.data(), page.data(), lut.data()); });
    return {"lab-frame", outcome(e), judge(e, Expect::Report)};
  }

 private:
  struct Claims {
    bool tracked, oldPlane, shadow;
  };
  Claims claims() const { return {s.d.displayedFrame() != nullptr, s.d.oldPlaneCurrent(), s.d._shadowValid}; }
  Sim& s;
  Runner& r;
};

// A device brought to a state.
struct Device {
  std::unique_ptr<Board> board;
  std::unique_ptr<Sim> sim;
  std::unique_ptr<Runner> runner;
  std::unique_ptr<Contract> contract;
  bool reached = false;
  Device(const BoardFactory& make, State st) : board(make()) {
    board->prepare();
    sim = std::make_unique<Sim>(*board);
    runner = std::make_unique<Runner>(*sim);
    contract = std::make_unique<Contract>(*sim, *runner);
    reached = contract->reach(st);
  }
};

// What the state's first device answered, so a check that cannot apply is skipped without a device.
struct Answers {
  bool gray16, canvas, overlay;
};
struct Check {
  bool (*applies)(const Answers&);
  std::function<ContractLine(Contract&)> run;
  bool afterGray = true;  // also in the two gray states; the typed base and the lab frame follow a cleanup instead
};

struct BoardContract {
  std::vector<std::pair<State, std::string>> answers;  // CAPS, per state reached
  std::vector<std::pair<State, ContractLine>> lines;
};
inline BoardContract runContract(const BoardFactory& make) {
  using freeink::GrayscaleMode;
  using C = Contract;
  auto always = [](const Answers&) { return true; };
  // The ones that refuse on most boards first, as they leave the device to the next; those that push on most last,
  // as the last needs no fresh device after it.
  const std::vector<Check> checks = {
      {always, [](C& c) { return c.descriptors(); }},
      {always, [](C& c) { return c.grayscaleWindowBad(); }},
      {always, [](C& c) { return c.retainedOverlayBad(); }},
      {always, [](C& c) { return c.windowBad(); }},
      {always, [](C& c) { return c.grayscaleWindow(); }},
      {always, [](C& c) { return c.retainedOverlay(false); }},
      {always, [](C& c) { return c.retainedOverlay(true); }},
      {always, [](C& c) { return c.gray16(false); }},
      {always, [](C& c) { return c.gray8Canvas(false); }},
      {[](const Answers& a) { return a.gray16; }, [](C& c) { return c.gray16(true); }},
      {[](const Answers& a) { return a.canvas; }, [](C& c) { return c.gray8Canvas(true); }},
      {[](const Answers& a) { return !a.overlay; }, [](C& c) { return c.grayPassRefused(); }},
      {always, [](C& c) { return c.grayscaleBase(GrayscaleMode::Overlay); }, false},
      {always, [](C& c) { return c.grayscaleBase(GrayscaleMode::Absolute); }, false},
      {always, [](C& c) { return c.labFrame(); }, false},
      {always, [](C& c) { return c.onePassMask(); }},
  };
  BoardContract result;
  for (State st : kStates) {
    auto device = std::make_unique<Device>(make, st);
    if (!device->reached) continue;
    freeink::FreeInkDisplay& d = device->sim->d;
    const Answers answers{d.supportsGray16Image(), d.grayLevels() > 4,
                          d.grayscaleCapabilities(GrayscaleMode::Overlay).supported()};
    result.answers.push_back({st, device->contract->answers()});
    const bool gray = st == State::GrayOverlay || st == State::GrayAbsolute;
    for (const Check& check : checks) {
      if (!check.applies(answers) || (gray && !check.afterGray)) continue;
      if (device->contract->dirty) {
        device.reset();  // one driver singleton at a time
        device = std::make_unique<Device>(make, st);
      }
      ContractLine line = check.run(*device->contract);
      if (line.check.empty()) continue;
      if (!line.problem.empty()) device->contract->dirty = true;
      result.lines.push_back({st, std::move(line)});
    }
  }
  return result;
}

}  // namespace sim
