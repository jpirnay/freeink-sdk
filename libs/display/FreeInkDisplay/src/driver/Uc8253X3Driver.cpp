#include "Uc8253X3Driver.h"


#include <BoardConfig.h>
#include <SPI.h>
#include <Uc8253X3Diag.h>

#include <algorithm>
#include <atomic>

#include "../lut/Uc8253X3Luts.h"
#include "../lut/UltraChipDirectGrayLuts.h"
#include "UltraChipSpi.h"

namespace freeink {
namespace {
// UC8253 command set.
constexpr uint8_t CMD_PANEL_SETTING = 0x00;
constexpr uint8_t CMD_POWER_SETTING = 0x01;
constexpr uint8_t CMD_POWER_OFF = 0x02;
constexpr uint8_t CMD_POWER_OFF_SEQ = 0x03;
constexpr uint8_t CMD_POWER_ON = 0x04;
constexpr uint8_t CMD_BOOSTER_SOFT_START = 0x06;
constexpr uint8_t CMD_DEEP_SLEEP = 0x07;
constexpr uint8_t CMD_DTM1 = 0x10;
constexpr uint8_t CMD_DATA_STOP = 0x11;
constexpr uint8_t CMD_DISPLAY_REFRESH = 0x12;
constexpr uint8_t CMD_DTM2 = 0x13;
constexpr uint8_t CMD_LUT_VCOM = 0x20;
constexpr uint8_t CMD_LUT_WW = 0x21;
constexpr uint8_t CMD_LUT_BW = 0x22;
constexpr uint8_t CMD_LUT_WB = 0x23;
constexpr uint8_t CMD_LUT_BB = 0x24;
constexpr uint8_t CMD_PLL_CONTROL = 0x30;
constexpr uint8_t CMD_VCOM_DATA_INTERVAL = 0x50;
constexpr uint8_t CMD_RESOLUTION = 0x61;
constexpr uint8_t CMD_GATE_SOURCE_START = 0x65;
constexpr uint8_t CMD_VCOM_DC = 0x82;
constexpr uint8_t CMD_LV_SELECTION = 0xE1;  // not in the UC8179c command table (p. 11); stock sends it
constexpr uint8_t CMD_PARTIAL_WINDOW = 0x90;
constexpr uint8_t CMD_PARTIAL_IN = 0x91;
constexpr uint8_t CMD_PARTIAL_OUT = 0x92;
// TEST BUILD for jpirnay/witchhunt-reader#1180 (measure-only VCOM and temperature diagnostic), not for merge.
constexpr uint8_t CMD_TEMP_SENSOR = 0x40;        // TSC, p. 25
constexpr uint8_t CMD_AUTO_MEASURE_VCOM = 0x80;  // AMV, p. 33
constexpr uint8_t CMD_VCOM_VALUE = 0x81;         // VV
// AMV as the EEGO A4 runs it (UcVcom.cpp, 0x11: AMVT 5 s and AMVE), at each length AMVT[1:0] (D5:D4, p. 33) offers:
// 00 = 3 s, 01 = 5 s, 11 = 10 s. On the maintainer's X3 the reading rose with the length (2026-12-20, 22 C: 0x1D at
// 3 s, 0x21 at 5 s, 0x23 at 10 s), so the 10 s runs are the ones the median comes from.
constexpr uint8_t AUTO_MEASURE_3S = 0x01;
constexpr uint8_t AUTO_MEASURE_5S = 0x11;
constexpr uint8_t AUTO_MEASURE_10S = 0x31;
X3VcomDiag g_x3VcomDiag;
// The code x3RequestVcom() left for the next refresh; 0 = none. Set by the loop task, taken by the render task.
std::atomic<uint8_t> g_x3VcomRequest{0};

// One-pass text: a page and its gray in one refresh of 24 frames, measured with the firmware repo's
// tools/murphy-gray-lab on an X3 (Test 9, 2026-11-07). Each pixel rests, goes black with FAST's 18 frames,
// white with 24, or turns gray: VSL 9, VSH 12, VSL 3. VSH 12 takes white to 9 % and the last VSL 3 lands
// about 46 %; from black the first page lands up to 7 points darker. White had FAST's 18 frames until
// 2026-12-13: with 24, the paper where the next page had ink reads -2.96 against paper no page inked after
// four turns forward and four back, -4.85 and -5.49 with 18 (camera on an X3, Odyssey prose). The refresh
// runs 24 frames either way. The X3's layout: groups of 6, a level byte for four phases (phase 1 in bits
// 7:6), four frame counts, a repeat.
constexpr uint8_t kOnePassRest[42] = {0x00, 24, 0, 0, 0, 1};
constexpr uint8_t kOnePassWhite[42] = {0x80, 24, 0, 0, 0, 1};
constexpr uint8_t kOnePassGray[42] = {0x98, 9, 12, 3, 0, 1};
constexpr uint8_t kOnePassBlack[42] = {0x40, 18, 0, 0, 0, 1};
constexpr Uc8253LutBank kOnePassBank = {kOnePassRest, kOnePassRest, kOnePassWhite, kOnePassGray, kOnePassBlack};
}  // namespace

const Uc8253X3Config& uc8253X3DefaultConfig() {
  static constexpr Uc8253LutBank halfDiff = {lut_x3_vcom_half_diff, lut_x3_ww_half_diff, lut_x3_bw_half_diff,
                                             lut_x3_wb_half_diff, lut_x3_bb_half_diff};
  static constexpr Uc8253LutBank directGray = {
      kUltraChipDirectGray[0], kUltraChipDirectGray[4], kUltraChipDirectGray[2],
      kUltraChipDirectGray[3], kUltraChipDirectGray[1]};
  static const Uc8253X3Config cfg = {
      {lut_x3_vcom_normal, lut_x3_ww_normal, lut_x3_bw_normal, lut_x3_wb_normal, lut_x3_bb_normal},
      {lut_x3_vcom_half, lut_x3_ww_half, lut_x3_bw_half, lut_x3_wb_half, lut_x3_bb_half},
      {lut_x3_vcom_fast, lut_x3_ww_fast, lut_x3_bw_fast, lut_x3_wb_fast, lut_x3_bb_fast},
      {lut_x3_vcom_full, lut_x3_ww_full, lut_x3_bw_full, lut_x3_wb_full, lut_x3_bb_full},
      {lut_x3_vcom_gc, lut_x3_ww_gc, lut_x3_bw_gc, lut_x3_wb_gc, lut_x3_bb_gc},
      {lut_x3_vcom_aa_pre_bw_mid, lut_x3_ww_aa_pre_bw_mid, lut_x3_bw_aa_pre_bw_mid, lut_x3_wb_aa_pre_bw_mid,
       lut_x3_bb_aa_pre_bw_mid},
      42,  // controller accepts 42 bytes of each 43-byte array
      &directGray,
      &halfDiff,
  };
  return cfg;
}

// Resolution comes from the active BoardProfile (XTEINK_X3), exactly like every
// other driver — the X3 profile is selected at runtime by setDisplayX3() before
// begin() constructs this singleton, so ACTIVE already holds 792x528 here.
Uc8253X3Driver::Uc8253X3Driver(const Uc8253X3Config& cfg)
    : _cfg(cfg),
      _w(BoardConfig::ACTIVE.displayWidth),
      _h(BoardConfig::ACTIVE.displayHeight),
      _wb(BoardConfig::ACTIVE.displayWidth / 8),
      _bufferSize(static_cast<uint32_t>(BoardConfig::ACTIVE.displayWidth / 8) * BoardConfig::ACTIVE.displayHeight) {}

uint32_t Uc8253X3Driver::spiHz() const {
  // The profile's clock, capped at the UC8179c's stated 20 MHz (UltraChipSpi.h).
  return ultraChipSpiHz(BoardConfig::ACTIVE.displaySpiHz);
}

PanelGeometry Uc8253X3Driver::geometry() const { return {_w, _h, _wb, _bufferSize}; }

void Uc8253X3Driver::loadBank(EpdBus& bus, const Uc8253LutBank& bank) {
  bus.cmdData(CMD_LUT_VCOM, bank.vcom, _cfg.lutLen);
  bus.cmdData(CMD_LUT_WW, bank.ww, _cfg.lutLen);
  bus.cmdData(CMD_LUT_BW, bank.bw, _cfg.lutLen);
  bus.cmdData(CMD_LUT_WB, bank.wb, _cfg.lutLen);
  bus.cmdData(CMD_LUT_BB, bank.bb, _cfg.lutLen);
}

void Uc8253X3Driver::loadBankCdi(EpdBus& bus, uint8_t cdi0, uint8_t cdi1, const Uc8253LutBank& bank) {
  bus.cmdData2(CMD_VCOM_DATA_INTERVAL, cdi0, cdi1);
  loadBank(bus, bank);
}

void Uc8253X3Driver::triggerRefresh(EpdBus &bus, bool turnOff,
                                    const char *label) {
  powerOnForRefresh(bus);
  bus.cmd(CMD_DISPLAY_REFRESH);
  bus.waitBusy(label);
  if (turnOff) {
    bus.cmdNoWait(CMD_POWER_OFF, " X3_POF");  // the next write waits it out
    _isScreenOn = false;
  }
}

// The rails up for a refresh: a power-on of its own, or the one beginPowerOn() started, which the refresh's first write
// has waited out (EpdBus::settle).
void Uc8253X3Driver::powerOnForRefresh(EpdBus& bus) {
  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" X3_PON");
    _isScreenOn = true;
  }
  _earlyPowerOn = false;
  _idlePoweredOff = false;
}

void Uc8253X3Driver::beginPowerOn(EpdBus& bus) {
  if (_isScreenOn || _pendingRefresh) return;
  bus.cmdNoWait(CMD_POWER_ON, " X3_PON");
  _isScreenOn = true;
  _earlyPowerOn = true;
}

void Uc8253X3Driver::grayWindowIn(EpdBus &bus) {
  const uint16_t xEnd = _w - 1;
  const uint16_t yEnd = _h - 1;
  const uint8_t window[9] = {
      0, 0, static_cast<uint8_t>(xEnd >> 8), static_cast<uint8_t>(xEnd),
      0, 0, static_cast<uint8_t>(yEnd >> 8), static_cast<uint8_t>(yEnd),
      1};
  bus.cmd(CMD_PARTIAL_IN);
  bus.cmdData(CMD_PARTIAL_WINDOW, window, sizeof(window));
}

void Uc8253X3Driver::initController(EpdBus& bus) {
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(0x3F);
  bus.data(0x0A);
  bus.cmd(CMD_RESOLUTION);
  bus.data(0x03);
  bus.data(0x18);
  bus.data(0x02);
  bus.data(0x58);
  bus.cmd(CMD_GATE_SOURCE_START);
  bus.data(0x00);
  bus.data(0x00);
  bus.data(0x00);
  bus.data(0x00);
  bus.cmd(CMD_POWER_OFF_SEQ);
  bus.data(0x20);
  bus.cmd(CMD_POWER_SETTING);
  bus.data(0x07);
  bus.data(0x17);
  bus.data(0x3F);
  bus.data(0x3F);
  bus.data(0x17);
  bus.cmd(CMD_VCOM_DC);
  bus.data(g_x3VcomDiag.setVcom);  // TEST BUILD #1180: the stock 0x24 unless the tester picked another
  bus.cmd(CMD_BOOSTER_SOFT_START);
  bus.data(0x25);
  bus.data(0x25);
  bus.data(0x3C);
  bus.data(0x37);
  bus.cmd(CMD_PLL_CONTROL);
  bus.data(0x09);
  bus.cmd(CMD_LV_SELECTION);
  bus.data(0x02);

  // UC8253 has no auto-write RAM clear (unlike SSD1677); fill both planes white
  // so the first differential refresh diffs against white, not stale content.
  bus.fillPlane(CMD_DTM1, 0xFF, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  bus.fillPlane(CMD_DTM2, 0xFF, _h, _wb);
  bus.cmd(CMD_DATA_STOP);

  _isScreenOn = false;
  _earlyPowerOn = false;
  _idlePoweredOff = false;
}

const X3VcomDiag& x3VcomDiag() { return g_x3VcomDiag; }

void x3RequestVcom(const uint8_t code) {
  if (code < kX3VcomMin || code > kX3VcomMax) return;
  g_x3VcomRequest.store(code, std::memory_order_release);
}

void Uc8253X3Driver::applyVcomRequest(EpdBus& bus) {
  const uint8_t code = g_x3VcomRequest.exchange(0, std::memory_order_acq_rel);
  if (code == 0 || code == g_x3VcomDiag.setVcom) return;
  g_x3VcomDiag.setVcom = code;
  // The datasheet says only that VDCS sets VCOM_DC, not whether a write takes effect with the rails up, and this driver
  // keeps them up between refreshes: take them down, so the full sync's own power-on starts at the new level.
  powerOffBetweenFrames(bus);
  bus.cmdData(CMD_VCOM_DC, &code, 1);
  // The refresh that brings the new level in drives every pixel from white (the full sync), so no pixel keeps a state
  // the old level left it in.
  _forceFullSyncNext = true;
  Serial.printf("[%lu] [EPD] X3 VCOM_DC now 0x%02X (%d mV), rails %s, next refresh a full sync\n", millis(), code,
                vcomCodeToMillivolts(code), _isScreenOn ? "STILL UP" : "down");
}

void Uc8253X3Driver::begin(EpdBus& bus) {
  g_x3VcomDiag.supported = true;
  bus.reset(50);  // X3 needs an extra settle after reset
  _redRamSynced = false;
  // One forced clean after begin(), matching the UC8279/SSD1677 siblings' one-shot
  // _needFullClear. This was 2, which made the paint AFTER the first one a full sync too,
  // whatever mode it asked for (see the doFullSync condition in displayStart). On a
  // consumer that boots into a splash that is measurable: the splash consumed sync #1 and
  // the first real screen still paid sync #2, so a FAST refresh that costs 435 ms once
  // warm cost 2989 ms — the X4 running the identical boot paid 526 ms for the same paint.
  // The remaining sync still clears whatever the panel physically held (the sleep screen),
  // which is what the initial forced clean is for.
  _initialFullSyncsRemaining = 1;
  _forceFullSyncNext = false;
  _forcedConditionPassesNext = 0;
  _inGrayscaleMode = false;
  _grayState = {};
  _grayOnGlass = false;
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayOnPanel = false;
  initController(bus);
}

void Uc8253X3Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  displayStart(bus, fb, prev, mode, turnOff);
  displayFinish(bus, fb);
}

bool Uc8253X3Driver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;
  applyVcomRequest(bus);
  const bool leavingDirectGray = _directGrayOnPanel;
  _absoluteInput = false;
  _directGrayPass = false;
  if (_directGrayOnPanel) {
    // Controller RAM contains selectors, not the displayed B/W baseline.
    _directGrayOnPanel = false;
    _redRamSynced = false;
    _inGrayscaleMode = false;
  }
  if (railsWereDown() && !_idlePoweredOff && !turnOff) {
    mode = RefreshMode::Half;  // wake transition gets a stronger waveform
  }
  if (_inGrayscaleMode) {
    grayscaleRevert(bus, fb);
  }

  const bool fastMode = (mode == RefreshMode::Fast);
  const bool halfMode = (mode == RefreshMode::Half);
  const bool forcedFullSync = _forceFullSyncNext;
  const bool doFullSync =
      (!fastMode && !halfMode) || !_redRamSynced || _initialFullSyncsRemaining > 0 || forcedFullSync;
  const bool doHalfSync = halfMode && !doFullSync;
  _grayState.lastBaseWasPartial = !doFullSync;
  // _full (from a white DTM1), _half (WW==BW, WB==BB) and _half_diff (the _half drive, then more for
  // the pixels that change) drive every pixel to its target regardless of what is on the glass; _fast
  // diffs against DTM1 and gives an unchanged-white pixel only the gentle WW cell, which leaves grey
  // where it finds it.
  if (doFullSync || doHalfSync) _grayOnGlass = false;

  if (leavingDirectGray && doFullSync) {
    // Establish the destination before the full recovery's visible flash.
    // HALF pairs WW==BW and WB==BB, making its drive independent of old RAM.
    loadBankCdi(bus, 0xA9, 0x07, _cfg.half);
    grayWindowIn(bus);
    bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
    bus.cmd(CMD_PARTIAL_OUT);
    triggerRefresh(bus, false, " X3_BW_TARGET_DRF");
  }

  if (doFullSync) {
    // _full OEM bank from a white DTM1 baseline (no software prev-frame buffer).
    loadBankCdi(bus, 0x29, 0x07, _cfg.full);
    bus.fillPlane(CMD_DTM1, 0xFF, _h, _wb);
    bus.cmd(CMD_DATA_STOP);
    bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
  } else if (doHalfSync) {
    // DTM1 holds the frame on the glass here (_redRamSynced), which _half_diff reads for its extra frames on
    // the pixels that change. The other _half loads (the recovery target above, scrubToWhite) have no such DTM1.
    loadBankCdi(bus, 0xA9, 0x07, _cfg.halfDiff ? *_cfg.halfDiff : _cfg.half);
    bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
  } else {
    // TEST BUILD for jpirnay/witchhunt-reader#1180, not for merge: the FAST runs _normal, the OEM-derived
    // differential page turn (24 frames each way, a 1-frame top-up on resting pixels), loaded with CDI 0xA9 as the
    // full sync loads it, instead of the _fast turbo bank. DTM1 retains the previous frame.
    loadBankCdi(bus, 0xA9, 0x07, _cfg.normal);
    bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
  }

  // PON only when the rails are down: a redundant PON on a powered UC8253 gives
  // no BUSY LOW edge, so the X3TwoPhase wait burns its 1000 ms ceiling.
  powerOnForRefresh(bus);
  bus.cmd(CMD_DISPLAY_REFRESH);
  // Confirm the waveform actually started (BUSY dropped LOW) before handing the
  // CPU back, so displayFinish()'s waitBusy() only rides out the second
  // (LOW->HIGH) phase. Short timeout: a missed edge just falls through to the
  // full two-phase wait in displayFinish().
  {
    const int8_t busyPin = bus.pins().busy;
    const unsigned long t0 = millis();
    while (digitalRead(busyPin) == HIGH && millis() - t0 < 50) delay(1);
  }
  _pendingTurnOff = turnOff;
  _pendingDoFullSync = doFullSync;
  _pendingFastMode = fastMode;
  _pendingRefresh = true;
  return true;
}

bool Uc8253X3Driver::displayOnePassStart(EpdBus& bus, const uint8_t* oldPlane, const uint8_t* page,
                                         RefreshMode mode, bool turnOff) {
  applyVcomRequest(bus);  // TEST BUILD #1180: a new level makes this a full sync, which the B/W path below runs
  // A page this driver would promote, a clean refresh, the first after boot or a wake, keeps its B/W path.
  if (mode != RefreshMode::Fast || !_redRamSynced || _initialFullSyncsRemaining > 0 || _forceFullSyncNext ||
      (railsWereDown() && !_idlePoweredOff && !turnOff) || _directGrayOnPanel || _inGrayscaleMode) {
    return displayStart(bus, page, nullptr, mode, turnOff);
  }
  _absoluteInput = false;
  _directGrayPass = false;
  _grayState.lastBaseWasPartial = true;
  loadBankCdi(bus, 0x29, 0x07, kOnePassBank);
  bus.sendPlaneFlipped(CMD_DTM1, oldPlane, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  bus.sendPlaneFlipped(CMD_DTM2, page, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  powerOnForRefresh(bus);
  bus.cmd(CMD_DISPLAY_REFRESH);
  {
    const int8_t busyPin = bus.pins().busy;
    const unsigned long t0 = millis();
    while (digitalRead(busyPin) == HIGH && millis() - t0 < 50) delay(1);
  }
  _pendingTurnOff = turnOff;
  _pendingDoFullSync = false;
  _pendingFastMode = true;
  _pendingOnePass = true;
  _pendingRefresh = true;
  return true;
}

void Uc8253X3Driver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  if (!_pendingRefresh) return;
  _pendingRefresh = false;
  const bool onePass = _pendingOnePass;
  _pendingOnePass = false;
  const bool turnOff = _pendingTurnOff;
  const bool doFullSync = _pendingDoFullSync;
  const bool fastMode = _pendingFastMode;

  // ISR-backed wait: displayStart() already confirmed BUSY dropped LOW, so the
  // waveform is running and waitRefreshComplete() will wake on the exact
  // completion edge rather than polling at 1 ms granularity.
  // Name the bank the waveform actually ran, not just that one ran. Which of the three a
  // refresh took is decided from four flags inside displayStart() and is otherwise invisible
  // from a serial log -- and "was that a real scrub or a single-pass drive?" is the first
  // question any ghosting report needs answered.
  bus.waitRefreshComplete(doFullSync ? " X3_DRF_full" : onePass ? " X3_DRF_onepass" : fastMode ? " X3_DRF_normalfast" : " X3_DRF_half");
  if (turnOff) {
    bus.cmdNoWait(CMD_POWER_OFF, " X3_POF");  // the next write waits it out
    _isScreenOn = false;
  }

  if (!fastMode) delay(200);

  uint8_t postConditionPasses = 0;
  if (doFullSync) {
    if (_forceFullSyncNext) postConditionPasses = _forcedConditionPassesNext;
    else if (_initialFullSyncsRemaining == 1) postConditionPasses = 1;
  }
  if (postConditionPasses > 0) {
    const uint16_t xEnd = static_cast<uint16_t>(_w - 1);
    const uint16_t yEnd = static_cast<uint16_t>(_h - 1);
    const uint8_t w[9] = {0x00, 0x00, static_cast<uint8_t>(xEnd >> 8), static_cast<uint8_t>(xEnd & 0xFF),
                          0x00, 0x00, static_cast<uint8_t>(yEnd >> 8), static_cast<uint8_t>(yEnd & 0xFF),
                          0x01};
    loadBankCdi(bus, 0xA9, 0x07, _cfg.normal);  // _normal: OEM normal loader CDI 0xA9
    for (uint8_t i = 0; i < postConditionPasses; i++) {
      bus.cmd(CMD_PARTIAL_IN);
      bus.cmdData(CMD_PARTIAL_WINDOW, w, 9);
      bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
      bus.cmd(CMD_PARTIAL_OUT);
      triggerRefresh(bus, false);
    }
  }

  // DTM1 ("old" RAM) must hold this frame for the next fast diff. After a FAST, HALF or one-pass refresh the
  // controller has already put it there: the frame it drew from DTM2 is what the next refresh diffs against,
  // without this upload. The X3's chip is a UC8179c, whose CDI bit 3 is N2OCP (p. 27): 0x29 and 0xA9 set it, and it
  // copies NEW to OLD after a refresh. Only the UC8253c lacks that bit; the check on glass (our X3, see the
  // commit) agrees. A full sync keeps the upload: it drew from a white DTM1, and its settle pass below was written
  // around the host's copy.
  // Ported from Free-Ink/freeink-sdk PR #220 ("feat(uc8253): add two-pass 16-gray, PTL windowing, and idle
  // power-off on X3", @zuyan9): leaving DTM1 to the controller outside a full sync is theirs; the check on our X3
  // and the one-pass case are ours.
  if (doFullSync) {
    bus.sendPlaneFlipped(CMD_DTM1, fb, _h, _wb);
    bus.cmd(CMD_DATA_STOP);
  }
  // Both DTM planes now hold a BW frame, not grayscale planes, so the next
  // displayGrayscaleBase() can take the differential happy path. Without this
  // clear, lsbValid stays true after any grayscale page and pins
  // cleanBaseNeeded on forever.
  _grayState.lsbValid = false;
  _redRamSynced = true;

  // First differential after a full garbles on X3; spend a no-op fast settle of
  // the just-displayed frame so the caller's next diff is clean.
  if (doFullSync) {
    loadBankCdi(bus, 0x29, 0x07, _cfg.fast);
    bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
    triggerRefresh(bus, turnOff);
    bus.sendPlaneFlipped(CMD_DTM1, fb, _h, _wb);
    bus.cmd(CMD_DATA_STOP);
  }

  if (doFullSync && _initialFullSyncsRemaining > 0) {
    _initialFullSyncsRemaining--;
  }
  _forceFullSyncNext = false;
  _forcedConditionPassesNext = 0;
  if (onePass) _grayOnGlass = true;  // DTM1 now holds the page, its gray drawn black
}

void Uc8253X3Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback,
                                   bool turnOff) {
  if (mode == GrayscaleMode::Direct && _cfg.directGray) {
    // Stage complete planes before the only display activation. No B/W image is
    // shown.
    _absoluteInput = true;
    _directGrayPass = true;
    _grayState = {};
    _redRamSynced = false;
    _inGrayscaleMode = false;
    bus.cmdData2(CMD_PANEL_SETTING, 0x3F, 0x0A);
    return;
  }
  pushGrayscaleBase(bus, fb, fallback, turnOff, /*absoluteBase=*/mode == GrayscaleMode::Absolute);
  _absoluteInput = mode == GrayscaleMode::Absolute;
}

void Uc8253X3Driver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  pushGrayscaleBase(bus, fb, fallback, turnOff, /*absoluteBase=*/false);
}

void Uc8253X3Driver::pushGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff,
                                       bool absoluteBase) {
  _absoluteInput = false;
  _directGrayPass = false;
  // OEM V5.6.33 grayscale base update: write the new frame to DTM2 and fire
  // the "AA-pre-BW(mid)" bank as a differential refresh against the old frame
  // still held in DTM1. Changed pixels get the strong 0xAA/0x55 transition
  // drives, unchanged pixels the gentle 0x20/0x10 reinforcement -- leaving
  // the whole region in the calibrated state the gray nudge bank expects.
  // When the controller state cannot support a clean differential (DTM1
  // unsynced after AA, boot full-syncs pending, or an explicit resync
  // request), fall back to the normal display path and follow it with the
  // settle flavor of the same bank (DTM1 == DTM2 after display()'s post-
  // refresh sync, so only the gentle WW/BB cells fire).
  const bool reverted = _inGrayscaleMode;
  if (_inGrayscaleMode) {
    // grayscaleRevert scrubs the panel to white and leaves BOTH DTM planes
    // all-white with _redRamSynced set, so DTM1 matches the displayed state
    // and the differential below is valid by construction (white-baseline,
    // the same pattern the full sync uses).
    grayscaleRevert(bus, fb);
  }
  // _grayState.lsbValid means grayscale planes were written over DTM1/DTM2
  // since the last display — the controller RAM no longer holds the displayed
  // BW frame even though _redRamSynced may still read true, so the
  // differential would mis-drive; take the clean fallback path instead.
  const bool ramStale = !_redRamSynced || _grayState.lsbValid;
  const bool fullSyncOwed = _forceFullSyncNext || _initialFullSyncsRemaining > 0;
  if (ramStale || fullSyncOwed || (_grayOnGlass && fallback == RefreshMode::Full)) {
    display(bus, fb, nullptr, fallback, /*turnOff=*/false);
    loadBankCdi(bus, 0xA9, 0x07, _cfg.preBwMid);
    triggerRefresh(bus, turnOff, " X3_GRAYBASE_clean");
    return;
  }
  // _grayOnGlass: the RAM is in sync but does not describe the panel (see the header).
  // The differential below would hand an AA-edge pixel -- grey on the glass, white in
  // DTM1, white in the new frame -- the gentle WW settle, and the absolute gray pass
  // idles WW and BB, so nothing after this point could recover it.
  //
  // A _half straight to the new base is not enough either. The base draws both grays
  // black and the gray pass then lifts them only 2-3 frames toward white, so a gray
  // pixel shows what its black arrived from: a _half gives every pixel the same 24
  // frames whatever it held, the page's black text is pushed deeper than the white
  // around it, and the text shows through the light gray of a sleep cover (X3,
  // 2026-11-08, reader -> sleep in both AA modes). Scrub to white first, as the
  // revert does, then run the differential from that white: every black pixel of
  // the base now arrives from white. Same cost as the _half + settle it replaces:
  // one _half and one _aa_pre_bw_mid.
  //
  // An absolute pass (a sleep cover) scrubs over a B/W screen too. The plain
  // differential gives a pixel black on the screen and black in the base only the
  // gentle BB settle and one arriving from white the strong drive (above), so the
  // base's blacks differ by what the screen held. Seen on the X3: Home -> sleep
  // cover, plain differential, showed Home clearly through the cover (2026-12-06);
  // reader -> sleep cover, scrubbed, was clean (2026-12-07). The overlay pass the
  // reader runs on every page keeps the plain differential: a _half there would
  // cost each turn ~460 ms.
  if (!reverted && (_grayOnGlass || absoluteBase)) scrubToWhite(bus, " X3_GRAYBASE_scrub");
  bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
  loadBankCdi(bus, 0xA9, 0x07, _cfg.preBwMid);
  triggerRefresh(bus, turnOff, " X3_GRAYBASE_diff");
  // Keep the driver invariant that DTM1 mirrors the displayed frame; the gray
  // plane writes that normally follow overwrite both planes anyway.
  bus.sendPlaneFlipped(CMD_DTM1, fb, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  _redRamSynced = true;
}

void Uc8253X3Driver::preconditionGrayscale(EpdBus& bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  // OEM V5.6.33 "AA-pre-BW(mid)" pass: gentle settle of the displayed BW
  // frame (DTM1 == DTM2 == frame after display(): see displayFinish())
  // that leaves particles receptive to the weak grayscale nudge waveform.
  // Without it a strong base refresh sets pixels too firmly for the gray
  // drive to move. Windowed to the gray region via PTL exactly like the OEM
  // loader (PTIN -> window -> CDI/bank -> refresh -> PTOUT). The PTL Y range
  // is in GATE space (logical row y lives at gate H-1-y, see
  // writeGrayscalePlaneStrip); X is byte-aligned outward since PTL horizontal
  // resolution is 8 pixels.
  if (w == 0 || h == 0 || x >= _w || y >= _h) return;
  // The settle is only meaningful (and only safe) when both DTM planes hold
  // the displayed BW frame. Skip when grayscale planes have been written over
  // them (lsbValid), a grayscale refresh left the RAM unsynced, or the gray
  // bank is still loaded — firing the mid bank's strong BW/WB drives against
  // gray-coded state pairs would corrupt the region.
  if (_inGrayscaleMode || !_redRamSynced || _grayState.lsbValid) return;
  const uint16_t xEndLogical = static_cast<uint16_t>(((x + w - 1) < (_w - 1)) ? (x + w - 1) : (_w - 1));
  const uint16_t yEndLogical = static_cast<uint16_t>(((y + h - 1) < (_h - 1)) ? (y + h - 1) : (_h - 1));
  const uint16_t xs = static_cast<uint16_t>(x & ~7u);
  const uint16_t xe = static_cast<uint16_t>(xEndLogical | 7u);
  const uint16_t gateYStart = static_cast<uint16_t>((_h - 1) - yEndLogical);
  const uint16_t gateYEnd = static_cast<uint16_t>((_h - 1) - y);
  const uint8_t win[9] = {static_cast<uint8_t>(xs >> 8),
                          static_cast<uint8_t>(xs & 0xFF),
                          static_cast<uint8_t>(xe >> 8),
                          static_cast<uint8_t>(xe & 0xFF),
                          static_cast<uint8_t>(gateYStart >> 8),
                          static_cast<uint8_t>(gateYStart & 0xFF),
                          static_cast<uint8_t>(gateYEnd >> 8),
                          static_cast<uint8_t>(gateYEnd & 0xFF),
                          0x01};
  bus.cmd(CMD_PARTIAL_IN);
  bus.cmdData(CMD_PARTIAL_WINDOW, win, 9);
  loadBankCdi(bus, 0xA9, 0x07, _cfg.preBwMid);
  triggerRefresh(bus, /*turnOff=*/false);
  bus.cmd(CMD_PARTIAL_OUT);
}

void Uc8253X3Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  if (_directGrayPass) {
    writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb, 0, _h);
    return;
  }
  if (!lsb) {
    _grayState.lsbValid = false;
    return;
  }
  bus.sendPlaneFlipped(CMD_DTM1, lsb, _h, _wb);  // LSB plane -> "old" RAM
  bus.cmd(CMD_DATA_STOP);
  _grayState.lsbValid = true;
}

void Uc8253X3Driver::copyGrayscaleMsb(EpdBus &bus, const uint8_t *msb) {
  if (!msb || !_grayState.lsbValid)
    return;
  if (_directGrayPass) {
    writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb, 0, _h);
    return;
  }
  bus.sendPlaneFlipped(CMD_DTM2, msb, _h, _wb); // MSB plane -> "new" RAM
  bus.cmd(CMD_DATA_STOP);
}

void Uc8253X3Driver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                              uint16_t numRows) {
  if (!rows || numRows == 0) return;
  // PTL partial-window in GATE space (logical row y lives at gate H-1-y), rows
  // emitted bottom-first so they land at the same gates the full-frame write
  // uses. Fixes the AA/image banding from windowing in logical space.
  const uint8_t ramCmd = (plane == GrayPlane::Lsb) ? CMD_DTM1 : CMD_DTM2;
  const uint16_t xEnd = static_cast<uint16_t>(_w - 1);
  const uint16_t yEndLogical = static_cast<uint16_t>(yStart + numRows - 1);
  const uint16_t gateYStart = static_cast<uint16_t>((_h - 1) - yEndLogical);
  const uint16_t gateYEnd = static_cast<uint16_t>((_h - 1) - yStart);
  const uint8_t win[9] = {0x00,
                          0x00,
                          static_cast<uint8_t>(xEnd >> 8),
                          static_cast<uint8_t>(xEnd & 0xFF),
                          static_cast<uint8_t>(gateYStart >> 8),
                          static_cast<uint8_t>(gateYStart & 0xFF),
                          static_cast<uint8_t>(gateYEnd >> 8),
                          static_cast<uint8_t>(gateYEnd & 0xFF),
                          0x01};
  bus.cmd(CMD_PARTIAL_IN);
  bus.cmdData(CMD_PARTIAL_WINDOW, win, 9);
  bus.cmd(ramCmd);
  auto txn = bus.beginTxn();
  for (int r = static_cast<int>(numRows) - 1; r >= 0; r--) {
    txn.writeBytes(rows + static_cast<uint32_t>(r) * _wb, _wb);
  }
  txn.end();
  bus.cmd(CMD_PARTIAL_OUT);
  if (plane == GrayPlane::Lsb) _grayState.lsbValid = true;
}

void Uc8253X3Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                 bool factoryMode) {
  (void)fb;
  (void)lut;
  if (!_grayState.lsbValid) return;

  if (_directGrayPass) {
    bus.cmdData2(CMD_VCOM_DATA_INTERVAL, 0xA9, 0x07);
    const auto& bank = *_cfg.directGray;
    loadBank(bus, bank);
    // Strip uploads leave the last band selected; refresh the entire visible
    // panel.
    grayWindowIn(bus);
    triggerRefresh(bus, turnOff, " X3_DIRECT_GRAY_DRF");
    bus.cmd(CMD_PARTIAL_OUT);
    _directGrayOnPanel = true;
    _absoluteInput = false;
    _directGrayPass = false;
    _grayState = {};
    _redRamSynced = false;
    _inGrayscaleMode = false;
    _initialFullSyncsRemaining = 0;
    _forceFullSyncNext = false;
    _forcedConditionPassesNext = 0;
    return;
  }

  // Differential grayscale leaves the gray bank loaded, so the next BW turn must
  // revert first; factory absolute mode self-cleans.
  _inGrayscaleMode = _absoluteInput || !factoryMode;
  if (_absoluteInput) {
    // (DTM1, DTM2): 00 black, 10 dark, 01 light, 11 white. The B/W base
    // already supplies the endpoints. Retain the two calibrated gray drives
    // and idle both endpoints; no mask conversion or extra framebuffer is needed.
    const Uc8253LutBank absoluteGc = {_cfg.gc.vcom, _cfg.gc.bb, _cfg.gc.bw, _cfg.gc.ww, _cfg.gc.bb};
    loadBankCdi(bus, 0x29, 0x07, absoluteGc);
  } else if (factoryMode) {
    // Legacy factory calls retain their B/W bank; typed direct passes return above.
    loadBankCdi(bus, 0x29, 0x07, _cfg.full);
  } else {
    loadBankCdi(bus, 0x29, 0x07, _cfg.gc);  // OEM 4-level nudge bank
  }
  triggerRefresh(bus, turnOff);

  _redRamSynced = false;
  _grayOnGlass = true;
  _forceFullSyncNext = false;
  _forcedConditionPassesNext = 0;
  _grayState.lsbValid = false;
  _absoluteInput = false;
  _directGrayPass = false;
}

void Uc8253X3Driver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  if (_directGrayPass || _directGrayOnPanel) {
    _absoluteInput = false;
    _directGrayPass = false;
    _grayState = {};
    // A B/W shadow cannot describe the physical gray page for a differential
    // update.
    _redRamSynced = false;
    return;
  }
  _absoluteInput = false;
  _directGrayPass = false;
  if (!bw) {
    _grayState.lsbValid = false;
    _redRamSynced = false;
    return;
  }
  // Rebase both planes from the restored BW buffer (same data to DTM1 + DTM2).
  bus.sendPlaneFlipped(CMD_DTM2, bw, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  bus.sendPlaneFlipped(CMD_DTM1, bw, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  // Both planes now hold the rebased BW frame; this is the per-page cleanup the
  // tiled AA reader path runs, so leaving lsbValid true here is what pins
  // cleanBaseNeeded on in steady state.
  //
  // Deliberately NOT cleared here: _grayOnGlass. This restores what the controller
  // believes; it drives no waveform, so the greys the AA pass just painted are still
  // on the panel. Only a full/half push or a revert clears that claim.
  _grayState.lsbValid = false;
  _redRamSynced = true;
  _forceFullSyncNext = false;
  _forcedConditionPassesNext = 0;
  _inGrayscaleMode = false;
}

void Uc8253X3Driver::grayscaleRevert(EpdBus& bus, const uint8_t* fb) {
  (void)fb;
  if (!_inGrayscaleMode) return;
  _inGrayscaleMode = false;
  scrubToWhite(bus, " X3_DRF");
}

void Uc8253X3Driver::scrubToWhite(EpdBus& bus, const char* label) {
  // Both planes white + the _half scrub bank (CDI 0xA9): every pixel driven to white,
  // whatever DTM1 held.
  bus.fillPlane(CMD_DTM1, 0xFF, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  bus.fillPlane(CMD_DTM2, 0xFF, _h, _wb);
  bus.cmd(CMD_DATA_STOP);
  loadBankCdi(bus, 0xA9, 0x07, _cfg.half);
  triggerRefresh(bus, false, label);
  // Both planes are now all-white (BW-coded), not grayscale planes — clear
  // lsbValid to match, or it stays true forever and forces the clean base
  // path every page.
  _grayState.lsbValid = false;
  _redRamSynced = true;
  _grayOnGlass = false;  // the _half scrub above drove every pixel to white
}

void Uc8253X3Driver::requestResync(uint8_t settlePasses) {
  _grayState = {};
  _absoluteInput = false;
  _directGrayPass = false;
  _forceFullSyncNext = true;
  _forcedConditionPassesNext = settlePasses;
}

void Uc8253X3Driver::skipInitialResync() {
  _initialFullSyncsRemaining = 0;
  _redRamSynced = true;
}

void Uc8253X3Driver::powerOffBetweenFrames(EpdBus& bus) {
  // FreeInkDisplay finishes a deferred refresh (displayFinish) before it calls this; one still pending here
  // has its own end to run, so leave the rails to it.
  if (_pendingRefresh || !_isScreenOn) return;
  bus.cmd(CMD_POWER_OFF);
  bus.waitBusy(" X3_IDLE_POF");
  _isScreenOn = false;
  _earlyPowerOn = false;
  _idlePoweredOff = true;
}

// TEST BUILD for jpirnay/witchhunt-reader#1180, not for merge. Measures only: each run starts from a reset and the
// init (the A4 reads 0x00 from a controller a gray paint left behind), with the rails up as AMV wants them, and the
// driver keeps writing the VCOM_DC it had. The runs drive the panel, so the driver begins again afterwards: the next
// paint is the forced full sync.
void Uc8253X3Driver::measureVcomOnce(EpdBus& bus, const uint8_t amv, uint8_t& value, uint16_t& ms) {
  bus.reset(50);
  initController(bus);
  bus.cmd(CMD_POWER_ON);
  bus.waitBusy(" X3_PON");
  const unsigned long start = millis();
  bus.cmdData(CMD_AUTO_MEASURE_VCOM, &amv, 1);
  // waitBusy() returns at once if BUSY has not asserted yet (UcVcom.cpp).
  while (!bus.isBusy() && millis() - start < 50) delay(1);
  bus.waitBusy(" X3_VCOM_AMV");
  ms = static_cast<uint16_t>(millis() - start);
  bus.readHalfDuplex(CMD_VCOM_VALUE, &value, 1);
  Serial.printf("[%lu] [EPD] X3 VCOM diag AMV 0x%02X: VV 0x%02X (%d mV) in %u ms, VCOM_DC set 0x%02X\n", millis(), amv,
                value, vcomCodeToMillivolts(value), static_cast<unsigned>(ms), g_x3VcomDiag.setVcom);
}

void Uc8253X3Driver::refreshVcom(EpdBus& bus) {
  X3VcomDiag& diag = g_x3VcomDiag;
  diag.measuredAt = diag.setVcom;
  for (uint8_t i = 0; i < X3VcomDiag::RUNS; ++i) {
    measureVcomOnce(bus, AUTO_MEASURE_10S, diag.readings[i], diag.runMs[i]);
    if (i == 0) readTemperature(bus, diag.tempBefore);  // rails still up from the run
  }
  uint8_t sorted[X3VcomDiag::RUNS];
  std::copy(diag.readings, diag.readings + X3VcomDiag::RUNS, sorted);
  std::sort(sorted, sorted + X3VcomDiag::RUNS);
  diag.median = sorted[X3VcomDiag::RUNS / 2];
  diag.agree = sorted[X3VcomDiag::RUNS - 1] - sorted[0] <= 2;
  diag.timed = std::all_of(diag.runMs, diag.runMs + X3VcomDiag::RUNS,
                           [](const uint16_t ms) { return ms >= 9500 && ms <= 11000; });
  diag.inRange = diag.median >= kX3VcomMin && diag.median <= kX3VcomMax;
  measureVcomOnce(bus, AUTO_MEASURE_3S, diag.reading3s, diag.run3sMs);
  measureVcomOnce(bus, AUTO_MEASURE_5S, diag.reading5s, diag.run5sMs);
  readTemperature(bus, diag.tempAfter);
  bus.cmd(CMD_POWER_OFF);
  bus.waitBusy(" X3_POF");
  _isScreenOn = false;
  Serial.printf("[%lu] [EPD] X3 TSC before %02X %02X (%d C), after %02X %02X (%d C)\n", millis(), diag.tempBefore[0],
                diag.tempBefore[1], static_cast<int8_t>(diag.tempBefore[0]), diag.tempAfter[0], diag.tempAfter[1],
                static_cast<int8_t>(diag.tempAfter[0]));
  diag.measured = true;
  Serial.printf("[%lu] [EPD] X3 VCOM median 0x%02X (agree %d, timed %d, in range %d): %s\n", millis(), diag.median,
                diag.agree, diag.timed, diag.inRange, diag.usable() ? "usable" : "not usable");
  // readHalfDuplex() starts the bus again without MISO (this driver has none), and the X3's SD card shares it: start
  // it as readHalfDuplex() does, with the card's MISO, which HalGPIO claimed at boot.
  const auto& display = BoardConfig::ACTIVE.display;
  SPI.end();
  SPI.begin(display.sclk, BoardConfig::ACTIVE.sd.miso, display.mosi, display.cs);
  begin(bus);
}

// TSC senses when sent; the read that follows returns the result. Both bytes kept raw.
void Uc8253X3Driver::readTemperature(EpdBus& bus, uint8_t out[2]) {
  const unsigned long start = millis();
  bus.cmd(CMD_TEMP_SENSOR);
  while (!bus.isBusy() && millis() - start < 20) delay(1);
  bus.waitBusy(" X3_TSC");
  bus.readHalfDuplex(CMD_TEMP_SENSOR, out, 2);
}

void Uc8253X3Driver::deepSleep(EpdBus& bus) {
  _grayState = {};
  _grayOnGlass = false;
  _absoluteInput = false;
  _directGrayPass = false;
  _idlePoweredOff = false;
  _earlyPowerOn = false;
  if (_isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" X3 power-down");
    _isScreenOn = false;
  }
  bus.cmd(CMD_DEEP_SLEEP);
  bus.data(0xA5);
}

// Per-board waveform/LUT injection: a board that drives a different UC8253 panel
// (different LUTs) supplies its own config without editing this driver — define
// `const Uc8253X3Config& yourConfig();` in namespace freeink and build with
// -DFREEINK_UC8253_X3_CONFIG=yourConfig. Resolution is orthogonal: it always
// comes from that board's BoardProfile. A panel that also differs in init or
// rotation should be its own sibling driver instead.
#ifdef FREEINK_UC8253_X3_CONFIG
const Uc8253X3Config& FREEINK_UC8253_X3_CONFIG();
static const Uc8253X3Config& uc8253X3ActiveConfig() { return FREEINK_UC8253_X3_CONFIG(); }
#else
static const Uc8253X3Config& uc8253X3ActiveConfig() { return uc8253X3DefaultConfig(); }
#endif

PanelDriver& uc8253X3Driver() {
  static Uc8253X3Driver instance(uc8253X3ActiveConfig());
  return instance;
}

}  // namespace freeink
