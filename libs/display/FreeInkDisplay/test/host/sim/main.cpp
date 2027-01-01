// Display simulator: the runner. For every board of this flavour: the self-tests (each check must catch a fault
// injected behind the facade), the hand-written cases with their refresh cost, the capability contract (Contract.h),
// and seeded random walks with a shrunk sequence per distinct failure.
//
// usage: sim [--board SUBSTR] [--walks N] [--len L] [--seed S] [--no-cases] [--no-contract] [--power-down]
//            [--trace CASE] [--replay Op[:arg],Op,...]
// Output: one line per result, "BOARD|SELFTEST|CASE|COST|CAPS|CONTRACT|WALK|SHRUNK|REPLAY ...", for run_sim.py and
// for grep.
// Exit status 1 when a case or a walk fails, or a self-test misses its fault; 2 on a usage error.
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>

#include "Contract.h"
#include "Ops.h"
#include "boards/All.h"
using namespace sim;

namespace {

struct NamedSeq {
  const char* id;
  const char* what;
  Seq seq;
};
using K = OpKind;

// The hand-written cases. Each starts from a shown page (runSeq). An operation a board does not have is skipped, so a
// case is the same text on every board. L1-L4 are Witch Reader #1067's crossings, stated at the facade: the fixes
// f351f092 (L1) and b2a27d62 (L3, L4) name them.
std::vector<NamedSeq> handCases() {
  return {
      {"L1-gray",
       "popup, page, a quiet borrow, gray pass, 2 turns",
       {{K::Overlay, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 0}, {K::GrayPass, 0}, {K::PageFast, 3}, {K::PageFast, 4}}},
      {"L1-abort-lsb",
       "... the pass abandoned before the LSB copy",
       {{K::Overlay, 1},
        {K::PageFast, 2},
        {K::BorrowQuiet, 0},
        {K::GrayAbortLsb, 0},
        {K::PageFast, 3},
        {K::PageFast, 4}}},
      {"L1-abort-msb",
       "... the pass abandoned before the MSB copy",
       {{K::Overlay, 1},
        {K::PageFast, 2},
        {K::BorrowQuiet, 0},
        {K::GrayAbortMsb, 0},
        {K::PageFast, 3},
        {K::PageFast, 4}}},
      {"L1-no-gray",
       "... no pass",
       {{K::Overlay, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 0}, {K::PageFast, 3}, {K::PageFast, 4}}},
      {"L1-async",
       "... the turn after the pass deferred",
       {{K::Overlay, 1},
        {K::PageFast, 2},
        {K::BorrowQuiet, 0},
        {K::GrayPass, 0},
        {K::PageFastDeferred, 3},
        {K::PageFast, 4}}},
      {"L1-released",
       "a page pushed with the secondary released, a quiet borrow, gray pass, 2 turns",
       {{K::ReleaseSession, 0}, {K::BorrowQuiet, 0}, {K::GrayPass, 0}, {K::PageFast, 3}, {K::PageFast, 4}}},
      {"L2",
       "page, page, a quiet borrow, an overlay",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 0}, {K::Overlay, 3}}},
      {"L3",
       "page, page, a quiet borrow, a page drawn while borrowed (seeded), a turn",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 0}, {K::BorrowDraw, 3}, {K::PageFast, 4}}},
      {"L4",
       "page, page, the write buffer cleared and a borrow, a page async, a turn",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 1}, {K::PageFastAsync, 3}, {K::PageFast, 4}}},
      {"L4-plain",
       "page, page, a quiet borrow, 2 turns",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::BorrowQuiet, 0}, {K::PageFast, 3}, {K::PageFast, 4}}},
      {"borrow-pushes",
       "a seeded borrow with pushes while it is out",
       {{K::PageFast, 1}, {K::BorrowPushes, 1}, {K::PageFast, 2}}},
      {"release", "a seeded release with pushes", {{K::PageFast, 1}, {K::ReleaseSession, 1}, {K::PageFast, 2}}},
      {"release-unseeded",
       "a release with pushes, no seed",
       {{K::PageFast, 1}, {K::ReleaseSession, 2}, {K::PageFast, 2}}},
      {"during-refresh",
       "a borrow while the refresh paints, a push while lent",
       {{K::PageFast, 1}, {K::BorrowDuringRefresh, 1}, {K::PageFast, 2}}},
      {"lend-keep",
       "a keep-lend, an overlay, a gray pass, a turn",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::LendKeep, 0}, {K::Overlay, 3}, {K::GrayPass, 0}, {K::PageFast, 4}}},
      {"lend-keep-pushes",
       "a keep-lend with pushes, an overlay, a turn",
       {{K::PageFast, 1}, {K::LendKeepPushes, 1}, {K::Overlay, 2}, {K::PageFast, 3}}},
      {"lend-keep-unknown",
       "a keep-lend that drew, ended Unknown, an overlay, a turn",
       {{K::PageFast, 1}, {K::LendKeepUnknown, 1}, {K::Overlay, 2}, {K::PageFast, 3}}},
      {"lend-write",
       "a staged page through a lendScratch(WriteBuffer), a turn",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::LendWrite, 3}, {K::PageFast, 4}}},
      {"idle",
       "calls that change nothing, a keep-lend, a turn",
       {{K::PageFast, 1}, {K::PageFast, 2}, {K::IdleCalls, 0}, {K::LendKeep, 0}, {K::PageFast, 3}}},
      {"release-all", "releaseBuffers and back, a turn", {{K::PageFast, 1}, {K::ReleaseAll, 2}, {K::PageFast, 3}}},
      {"build-lend", "lendBuildStorage and back, a turn", {{K::PageFast, 1}, {K::BuildLend, 2}, {K::PageFast, 3}}},
      {"sleep-wake", "deep sleep and a wake, a turn", {{K::PageFast, 1}, {K::SleepWake, 0}, {K::PageFast, 2}}},
      {"gray-strips", "a gray pass sent in strips, a turn", {{K::PageFast, 1}, {K::GrayStrips, 0}, {K::PageFast, 2}}},
      {"picture-turn",
       "a page with a dithered picture and its gray, 2 turns",
       {{K::PageFast, 1}, {K::PicturePage, 2}, {K::PageFast, 3}, {K::PageFast, 4}}},
      {"picture-overlay",
       "... an overlay over the picture, a second picture, a deferred turn",
       {{K::PageFast, 1}, {K::PicturePage, 2}, {K::Overlay, 3}, {K::PicturePage, 4}, {K::PageFastDeferred, 5}}},
      {"gray-no-cleanup",
       "a page's gray with no cleanup after it, a turn",
       {{K::PageFast, 1}, {K::GrayNoCleanup, 0}, {K::PageFast, 2}}},
      {"picture-no-cleanup",
       "a picture's gray with no cleanup after it, a turn",
       {{K::PageFast, 1}, {K::GrayNoCleanup, 1}, {K::PageFast, 2}}},
      {"deferred-gray",
       "a gray pass abandoned before its first plane while a deferred turn paints (eae707ac), a turn",
       {{K::PageFast, 1}, {K::PageFastDeferred, 2}, {K::GrayAbortLsb, 0}, {K::PageFast, 3}}},
      {"split",
       "triggerDisplay/completeDisplay pages, an overlay, a deferred turn",
       {{K::PageSplit, 1}, {K::PageSplit, 2}, {K::Overlay, 3}, {K::PageFastDeferred, 4}, {K::PageFast, 5}}},
      {"dark",
       "inverted output: pages, a gray pass, back",
       {{K::InvertToggle, 1},
        {K::PageFast, 2},
        {K::GrayPass, 0},
        {K::PageFast, 3},
        {K::InvertToggle, 4},
        {K::PageFast, 5}}},
      {"dark-lend",
       "inverted output, the L1 shape",
       {{K::InvertToggle, 1},
        {K::Overlay, 1},
        {K::PageFast, 2},
        {K::BorrowQuiet, 0},
        {K::GrayPass, 0},
        {K::PageFast, 3},
        {K::PageFast, 4}}},
      {"onepass",
       "one-pass pages, or the gray frame, where the board has them",
       {{K::OnePassPage, 1}, {K::OnePassPage, 2}, {K::GrayFramePage, 3}, {K::GrayFramePage, 4}, {K::PageFast, 5}}},
      {"onepass-given-up",
       "a one-pass page the host drops for another, asks a buffer of, and brings back plain, a turn after each",
       {{K::PageFast, 1},
        {K::OnePassGivenUp, 0},
        {K::OnePassPage, 2},
        {K::OnePassGivenUp, 1},
        {K::OnePassPage, 3},
        {K::OnePassGivenUp, 2},
        {K::OnePassPage, 4}}},
      {"resync",
       "requestResync before turns, power off between frames",
       {{K::PageFast, 1}, {K::Resync, 1}, {K::PowerOff, 0}, {K::Resync, 2}, {K::PageFast, 3}}},
      {"fade-menu",
       "power-down after every refresh: a menu's moves",
       {{K::PowerDownOn, 0}, {K::PageFast, 1}, {K::PageFast, 2}, {K::Overlay, 3}, {K::PageFastAsync, 4}}},
      {"fade-lend",
       "... a borrow with pushes, a gray pass, 2 turns",
       {{K::PowerDownOn, 0},
        {K::PageFast, 1},
        {K::BorrowPushes, 1},
        {K::PageFast, 2},
        {K::GrayPass, 0},
        {K::PageFast, 3},
        {K::PageFast, 4}}},
  };
}

// For a panel the chip drives itself (Model.h, ChipDriven): what goes on beside the host, and what can fail.
std::vector<NamedSeq> chipCases() {
  return {
      {"rest-power-off",
       "powerOffBetweenFrames() during and after the panel's rest, a turn",
       {{K::PageFast, 1}, {K::RestThenOff, 2}, {K::PageFast, 3}}},
      {"rest-power-down",
       "... with the power-down after every refresh",
       {{K::PowerDownOn, 0}, {K::PageFast, 1}, {K::RestThenOff, 2}, {K::PageFast, 3}}},
      {"rest-cut-short",
       "deferred turns, each while the one before it still paints or the panel rests",
       {{K::PageFastDeferred, 1}, {K::PageFastDeferred, 2}, {K::GrayFramePage, 3}, {K::PageFastDeferred, 4}}},
      {"hold-ends", "half a minute without a refresh, a turn", {{K::PageFast, 1}, {K::HoldEnds, 0}, {K::PageFast, 2}}},
      {"power-on-ahead",
       "the panel powered ahead of a turn, and powered off again before one",
       {{K::PowerOff, 0}, {K::PowerOnAhead, 0}, {K::PowerOnAhead, 1}, {K::PageFast, 3}}},
      {"power-off-refused",
       "a supply that does not take the power-off for a while, a turn",
       {{K::PageFast, 1}, {K::PowerOffRefused, 0}, {K::PageFast, 2}}},
      {"scan-fails", "a scan that breaks off, 2 turns", {{K::ScanFails, 0}, {K::PageFast, 1}, {K::GrayPass, 0}}},
      {"scan-fails-twice",
       "... and its retry: the page is lost, the next one is not",
       {{K::PageFast, 1}, {K::ScanFails, 1}, {K::PageFast, 2}}},
      {"vcom-reading", "a VCOM reading, 2 turns", {{K::VcomReading, 0}, {K::PageFast, 1}, {K::PageFast, 2}}},
      {"start-fails", "a wake that does not find the panel's supply, a turn", {{K::StartFails, 0}, {K::PageFast, 2}}},
      {"picture-16",
       "16-level pictures, as an image and by the canvas, a turn after each",
       {{K::Picture16, 0}, {K::PageFast, 1}, {K::Picture16, 1}, {K::PageFastDeferred, 2}, {K::Picture16, 1}}},
  };
}

std::string firstText(const Outcome& o) {
  if (!o.failed) return "-";
  char buf[320];
  if (o.first.kind == Violation::Kind::Protocol || o.first.kind == Violation::Kind::Chip)  // no pixels to count
    std::snprintf(buf, sizeof buf, "%s at op %d (%s)", name(o.first.kind), o.first.step, o.first.where.c_str());
  else
    std::snprintf(buf, sizeof buf, "%s %d px at op %d (%s)", name(o.first.kind), o.first.pixels, o.first.step,
                  o.first.where.c_str());
  return buf;
}

// ---- self-tests: each check must catch a fault injected behind the facade -----------------------------------------
enum class Verdict { Caught, Missed, NotApplicable };
struct SelfTest {
  const char* id;
  const char* what;
  std::function<Verdict(Sim&, Runner&)> run;
};
bool flagged(const Sim& s, Violation::Kind k, size_t from) {
  for (size_t i = from; i < s.violations.size(); ++i)
    if (s.violations[i].kind == k) return true;
  return false;
}
// A block of the glass flipped in the middle of the panel, on pixels at rest.
void corruptGlass(Sim& s) { s.m.corruptGlass(s.N / 2, std::min<size_t>(64, s.N / 2)); }
uint8_t* secondary(Sim& s) { return const_cast<uint8_t*>(s.d.displayedFrame()); }

std::vector<SelfTest> selfTests() {
  return {
      {"C1", "the glass changed behind the driver: the glass check sees it",
       [](Sim& s, Runner&) {
         const size_t at = s.violations.size();
         corruptGlass(s);
         s.checkGlass("self-test", false);
         return flagged(s, Violation::Kind::Glass, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"C2", "the glass changed behind the driver: the next differential refresh diffs against a wrong plane",
       [](Sim& s, Runner& r) {
         const unsigned diffs = s.stats.differential;
         const size_t at = s.violations.size();
         corruptGlass(s);
         s.draw(r.fresh(9));
         s.displayBuffer(Mode::Fast, "self-test push");
         if (s.stats.differential == diffs) return Verdict::NotApplicable;  // the FAST ran clean: nothing to diff
         return flagged(s, Violation::Kind::Baseline, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"C3", "the frame the facade keeps corrupted: restoreDisplayedFrame() hands it back wrong",
       [](Sim& s, Runner&) {
         if (!SIM_HAS_RESTORE_DISPLAYED_FRAME || !secondary(s)) return Verdict::NotApplicable;
         secondary(s)[s.N / 2] ^= 0xFF;
         const size_t at = s.violations.size();
         s.restoreDisplayedFrame("self-test");
         return flagged(s, Violation::Kind::WriteBuffer, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"C4", "the frame the facade keeps corrupted: displayedFrame() is not the glass",
       [](Sim& s, Runner&) {
         if (!secondary(s)) return Verdict::NotApplicable;
         secondary(s)[s.N / 3] ^= 0x0F;
         const size_t at = s.violations.size();
         s.checkRecord("self-test");
         return flagged(s, Violation::Kind::Record, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"I6", "the facade forgets the frame inside a call that changes nothing",
       [](Sim& s, Runner&) {
         const Sim::Knowledge before = s.knowledge();
         if (!before.tracked && !before.oldPlaneCurrent) return Verdict::NotApplicable;
         const size_t at = s.violations.size();
         s.d.forgetDisplayedFrame();
         s.d._oldPlaneCurrent = false;
         s.checkIdle(before, "self-test");
         return flagged(s, Violation::Kind::Idle, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"unverified", "the model meets something it does not know",
       [](Sim& s, Runner&) {
         const size_t at = s.violations.size();
         s.m.warnings.push_back("self-test: a command the model does not know");
         s.settle("self-test", false);
         return flagged(s, Violation::Kind::Unverified, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"protocol", "no BUSY check after any long operation: the protocol checker sees it",
       [](Sim& s, Runner& r) {
         if (s.protocol.set() == CommandSet::None) return Verdict::NotApplicable;  // nothing on the recorded bus
         const auto busy = busyCommands(s.protocol.set());
         bool after = false, any = false;
         s.tamper = [&](std::vector<freeink::EpdBus::Write>& writes) {
           for (auto& w : writes) {
             if (after && !w.marker) {
               w.checksBefore = w.resetsBefore = 0;
               any = true;
             }
             if (!w.marker) after = busy.test(w.command);
           }
         };
         const size_t at = s.violations.size();
         s.draw(r.fresh(12));
         s.displayBuffer(Mode::Half, "self-test push");
         s.draw(r.fresh(13));
         s.displayBuffer(Mode::Fast, "self-test push");
         s.tamper = nullptr;
         if (!any) return Verdict::Missed;  // a long operation the driver never follows: the hook saw none
         return flagged(s, Violation::Kind::Protocol, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"stream", "every plane the driver sends inverted on the bus: the glass check sees it",
       [](Sim& s, Runner& r) {
         bool any = false;
         s.tamper = [&s, &any](std::vector<freeink::EpdBus::Write>& writes) {
           for (auto& w : writes)
             if (w.bytes.size() >= s.N / 2) {
               for (auto& b : w.bytes) b = uint8_t(~b);
               any = true;
             }
         };
         const size_t at = s.violations.size();
         s.draw(r.fresh(11));
         s.displayBuffer(Mode::Half, "self-test push");
         s.tamper = nullptr;
         if (!any) return Verdict::NotApplicable;  // the panel takes no planes over the recorded bus (LovyanGFX)
         for (size_t i = at; i < s.violations.size(); ++i)
           if (s.violations[i].kind != Violation::Kind::GrayLeft) return Verdict::Caught;
         return Verdict::Missed;
       }},
#if SIM_DRIVER_SQUID
      {"chip-image", "the driver's image written while the refresh still reads it",
       [](Sim& s, Runner& r) {
         const size_t at = s.violations.size();
         s.draw(r.fresh(14));
         s.triggerAsync(Mode::Fast);
         if (!simsquid::imageInFlight) return Verdict::Missed;  // the refresh was over before the host went on
         const_cast<uint8_t*>(simsquid::imageInFlight)[simsquid::kImageBytes / 2] ^= 0xFF;
         s.finishAsync();
         return flagged(s, Violation::Kind::Chip, at) ? Verdict::Caught : Verdict::Missed;
       }},
      {"chip-power", "the panel powered without the driver's knowledge: panelNeedsChip() says no",
       [](Sim& s, Runner&) {
         if (!SIM_HAS_PANEL_NEEDS_CHIP) return Verdict::NotApplicable;
         s.m.chipDriven()->finish();
         s.d.powerOffBetweenFrames();
         s.settle("self-test", false);
         const size_t at = s.violations.size();
         simsquid::power.rails = true;
         s.settle("self-test", false);
         return flagged(s, Violation::Kind::Chip, at) ? Verdict::Caught : Verdict::Missed;
       }},
#endif
  };
}
// Each self-test on a device that has shown two pages FAST.
Verdict runSelfTest(const BoardFactory& make, const SelfTest& t) {
  auto board = make();
  board->prepare();
  Sim s(*board);
  Runner r(s);
  s.draw(s.page(1));
  s.displayBuffer(Mode::Half);
  r.run({K::PageFast, 1});
  r.run({K::PageFast, 2});
  return t.run(s, r);
}

}  // namespace

int main(int argc, char** argv) {
  std::string onlyBoard, traceCase, replay;
  int walks = 50, length = 14, maxShrinks = 10;
  unsigned seed = 1067;
  bool cases = true, contractChecks = true, powerDown = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&] {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return std::string(argv[++i]);
    };
    if (a == "--board")
      onlyBoard = next();
    else if (a == "--walks")
      walks = std::atoi(next().c_str());
    else if (a == "--len")
      length = std::atoi(next().c_str());
    else if (a == "--seed")
      seed = unsigned(std::strtoul(next().c_str(), nullptr, 10));
    else if (a == "--shrinks")
      maxShrinks = std::atoi(next().c_str());
    else if (a == "--no-cases")
      cases = false;
    else if (a == "--no-contract")
      contractChecks = false;
    else if (a == "--power-down")
      powerDown = true;
    else if (a == "--trace")
      traceCase = next();
    else if (a == "--replay")
      replay = next();
    else {
      std::fprintf(stderr, "unknown argument %s\n", a.c_str());
      return 2;
    }
  }
  setvbuf(stdout, nullptr, _IOLBF, 1 << 16);
#if SIM_DUAL
  const char* buffers = "dual";
#else
  const char* buffers = "single";
#endif
  int ran = 0, failures = 0;
  for (auto& make : boardRegistry()) {
    std::string id;
    std::vector<OpKind> kinds;
    bool chipDriven = false;
    {
      auto board = make();
      id = board->id;
      if (!onlyBoard.empty() && id.find(onlyBoard) == std::string::npos) continue;
      board->prepare();
      Sim s(*board);
      Runner probe(s);
      chipDriven = s.m.chipDriven() != nullptr;
      std::printf(
          "BOARD %s | %s | %dx%d | driver %s | model %s | buffers %s | gray-overlay %d | composes-one-pass %d | "
          "gray-frame %d | fast-needs-host-frame %d\n",
          id.c_str(), board->title.c_str(), s.W, s.H, s.d._driver ? s.d._driver->controllerName() : "none", s.m.name(),
          buffers, s.grayOverlaySupported(), s.d.composesOnePassText(), s.d.supportsGrayFrame(),
          s.d.fastRefreshNeedsHostFrame());
      // P5 and the command set the protocol checker judges this board by (Protocol.h).
      const uint32_t limit = maxSpiHz(s.m.commandSet());
      const ProtocolAllowance* fast = limit && s.d._bus.spiHz > limit ? protocolAllowed(id, "P5 clock") : nullptr;
      std::printf("PROTOCOL %s | %s | spi %u Hz, limit %u | %s\n", id.c_str(), name(s.m.commandSet()),
                  unsigned(s.d._bus.spiHz), unsigned(limit),
                  !limit                    ? "no controller on the bus"
                  : s.d._bus.spiHz <= limit ? "ok"
                  : fast                    ? (std::string("allowed: ") + fast->reason).c_str()
                                            : "FAIL");
      // Not in the walks: PowerDownOn (a mode, not a call), and SleepWake. A device wakes by rebooting into a fresh
      // facade, so a wake in the middle of a lend or a pass is a sequence no host makes; the sleep-wake hand case runs
      // it on every board. It also cost the sanitizer build about 27 s of the CI run, as much as all the rest of T5.
      for (int k = 0; k < int(OpKind::Count); ++k)
        if (OpKind(k) != K::PowerDownOn && OpKind(k) != K::SleepWake && OpKind(k) != K::GrayNoCleanup &&
            OpKind(k) != K::StartFails && probe.supported(OpKind(k)))
          kinds.push_back(OpKind(k));
    }
    ++ran;
    std::set<std::string> assumed;
    auto note = [&assumed](const Outcome& o) { assumed.insert(o.assumed.begin(), o.assumed.end()); };
    if (!replay.empty()) {
      std::string unknown;
      const Seq seq = parseSeq(replay, &unknown);
      if (!unknown.empty()) {
        std::fprintf(stderr, "unknown operation(s): %s\n", unknown.c_str());
        return 2;
      }
      std::printf("REPLAY %s | %s\n", id.c_str(), describe(seq).c_str());
      const Outcome o = runSeq(make, seq, true);
      std::printf("REPLAY %s | %s | hard %d soft %d | %s | %s\n", id.c_str(), o.failed ? "FAIL" : "ok", o.hard, o.soft,
                  firstText(o).c_str(), o.stats.refreshes.c_str());
      failures += o.failed;
      continue;
    }
    if (cases) {
      for (const auto& t : selfTests()) {
        const Verdict v = runSelfTest(make, t);
        std::printf("SELFTEST %s | %s | %s | %s\n", id.c_str(), t.id,
                    v == Verdict::Caught   ? "caught"
                    : v == Verdict::Missed ? "MISSED"
                                           : "n/a",
                    t.what);
        failures += v == Verdict::Missed;
      }
      std::vector<NamedSeq> sequences = handCases();
      if (chipDriven)
        for (auto& c : chipCases()) sequences.push_back(std::move(c));
      for (const auto& c : sequences) {
        const bool trace = traceCase == c.id;
        if (trace) std::printf("  trace %s on %s: %s\n", c.id, id.c_str(), describe(c.seq).c_str());
        const Outcome o = runSeq(make, c.seq, trace);
        note(o);
        std::printf("CASE %s | %s | %s | hard %d soft %d | %s\n", id.c_str(), c.id, o.failed ? "FAIL" : "ok", o.hard,
                    o.soft, firstText(o).c_str());
        // T4: what each case costs the panel. run_sim.py compares these lines with costs.txt.
        std::printf("COST %s | %s | %s | %s | planes %u\n", buffers, id.c_str(), c.id,
                    o.stats.refreshes.empty() ? "-" : o.stats.refreshes.c_str(), o.stats.planeWrites);
        failures += o.failed;
      }
    }
    if (contractChecks) {
      // T3: what the driver answers against what its entry then does. The answers go to capabilities.txt.
      const BoardContract contract = runContract(make);
      for (const auto& [state, answers] : contract.answers)
        std::printf("CAPS %s | %s | %s | %s\n", buffers, id.c_str(), name(state), answers.c_str());
      for (const auto& [state, line] : contract.lines) {
        const Allowance* a = line.problem.empty() ? nullptr : allowed(id, state, line.check);
        std::printf("CONTRACT %s | %s | %s | %s | %s | %s\n", id.c_str(), name(state), line.check.c_str(),
                    line.problem.empty() ? "ok" : a ? "allowed" : "FAIL", line.says.c_str(),
                    line.problem.empty() ? "-" : a ? (line.problem + " (allowed: " + a->reason + ")").c_str()
                                                   : line.problem.c_str());
        failures += !line.problem.empty() && !a;
      }
    }
    if (walks > 0) {
      int failed = 0, shrinks = 0;
      std::map<std::string, std::pair<int, std::string>> shrunk;  // sequence -> (count, first violation)
      std::map<std::string, int> byKind;
      for (int w = 0; w < walks; ++w) {
        std::mt19937 rng(seed * 7919u + unsigned(w));
        Seq seq;
        if (powerDown) seq.push_back({K::PowerDownOn, 0});
        for (int i = 0; i < length; ++i) seq.push_back({kinds[rng() % kinds.size()], uint8_t(rng() % 251)});
        const Outcome o = runSeq(make, seq);
        note(o);
        if (!o.failed) continue;
        ++failed;
        ++byKind[name(o.first.kind)];
        if (shrinks >= maxShrinks) continue;
        ++shrinks;
        const Seq small = shrink(make, seq, o.first.kind);
        const Outcome so = runSeq(make, small);
        std::string line;
        for (const auto& op : small)
          line += (line.empty() ? "" : ",") + std::string(name(op.kind)) + ":" + std::to_string(op.arg);
        auto& slot = shrunk[line];
        if (slot.first++ == 0) slot.second = firstText(so);
      }
      std::string kindsText;
      for (const auto& kv : byKind) kindsText += kv.first + " " + std::to_string(kv.second) + "; ";
      std::printf("WALK %s | walks %d len %d seed %u | failed %d | %s\n", id.c_str(), walks, length, seed, failed,
                  kindsText.empty() ? "-" : kindsText.c_str());
      // The replay line: run it again with --board <id> --replay <sequence> [--power-down].
      for (const auto& kv : shrunk)
        std::printf("SHRUNK %s | x%d | %s | %s\n", id.c_str(), kv.second.first, kv.first.c_str(),
                    kv.second.second.c_str());
      failures += failed;
    }
    // What the verdicts above rest on that no unit at hand has checked: the model's notes say what would settle it.
    if (!assumed.empty()) {
      std::string text;
      for (const auto& a : assumed) text += (text.empty() ? "" : "; ") + a;
      std::printf("ASSUMED %s | %s\n", id.c_str(), text.c_str());
    }
  }
  if (!ran) {
    std::printf("no board of this flavour matches\n");
    return onlyBoard.empty() ? 1 : 0;
  }
  std::printf("RESULT %s | %s\n", buffers, failures ? "FAIL" : "ok");
  return failures ? 1 : 0;
}
