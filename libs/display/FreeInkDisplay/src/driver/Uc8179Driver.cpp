#include "Uc8179Driver.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <string.h>

#include "../lut/Uc8179Gray16Luts.h"
#include "../lut/UltraChipDirectGrayLuts.h"
#include "Gray16Canvas.h"
#include "UltraChipSpi.h"
#if FREEINK_ONE_PASS_TEXT_AA
#include "../lut/X4ProTextAaLuts.h"

#if FREEINK_ONE_PASS_TEXT_AA && FREEINK_UC8179_TEXT_REST
namespace {
// Rest table, tuned on an X4 Pro in the gray lab (2026-11-14): group 0 phases of 4, 4, 4, 1 frames, group 1 of
// 1, 2, 2. 0x21 to white 16, 0x22 rest, 0x23 gray (white 8, black 4, then white 2), 0x24 to black 12.
constexpr uint8_t kRestTextUc8179[210] = {
    0x00, 0x04, 0x04, 0x04, 0x01, 0x01, 0x00, 0x01, 0x02, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xAA, 0x04, 0x04, 0x04, 0x01, 0x01,
    0xA0, 0x01, 0x02, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x04, 0x01, 0x01, 0x00, 0x01, 0x02, 0x02, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA4, 0x04,
    0x04, 0x04, 0x01, 0x01, 0x08, 0x01, 0x02, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0x04, 0x04, 0x04, 0x01, 0x01, 0x00, 0x01,
    0x02, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00,
};

// The same 18 frames with other levels: a row is the level bytes of its two groups.
struct RestTextRows {
  uint8_t white[2], gray[2], black[2];
};

struct RestTextTable {
  uint8_t bytes[210];
};

constexpr RestTextTable restTextTable(const RestTextRows& rows) {
  RestTextTable t{};
  for (unsigned i = 0; i < sizeof(t.bytes); ++i) t.bytes[i] = kRestTextUc8179[i];
  for (unsigned group = 0; group < 2; ++group) {
    t.bytes[1 * 42 + group * 6] = rows.white[group];
    t.bytes[3 * 42 + group * 6] = rows.gray[group];
    t.bytes[4 * 42 + group * 6] = rows.black[group];
  }
  return t;
}

// TEST BRANCH: balanced tables, to be filmed against kRestTextUc8179 (Uc8179Driver::selectTextWaveform()).
// A pixel at its target rests, so its drives to white and to black alternate: with equal doses they cancel without
// a record of the charge. kRestTextUc8179 takes 16 frames to white and 12 to black, and its gray nets 6 toward white.
// The lab's wedge (2026-11-14) has black saturated from 12 frames on, so 16 change no tone.
//
// Black and white balanced, gray as it is: white 16, black 16, gray -6.
constexpr RestTextTable kBwBalancedTextUc8179 = restTextTable({{0xAA, 0xA0}, {0xA4, 0x08}, {0x55, 0x50}});
// A gray that leans toward black too: white 4, black 10, white 4, net +2. Most grays come from white and go back to
// white (16 frames), so a gray that nets toward white adds to the drift. Over 300 simulated text pages the mean drive on
// paper that text has crossed is -68 frames, against -243 with kRestTextUc8179 and -144 with the table above. On one
// X4 Pro (lab, 2026-12-16) this gray reads 82 / 78 % of white from white / from black, today's 76 / 71 %. Black 14 and
// white 4 (net +10) balanced better, 5 frames over the same pages, but read 79 / 59 %: too dark where a letter was.
constexpr RestTextTable kBalancedTextUc8179 = restTextTable({{0xAA, 0xA0}, {0x95, 0x68}, {0x55, 0x50}});

// selectTextWaveform()'s order.
constexpr const uint8_t* const kRestTextTables[] = {kRestTextUc8179, kBwBalancedTextUc8179.bytes,
                                                    kBalancedTextUc8179.bytes};
constexpr int kRestTextTableCount = sizeof(kRestTextTables) / sizeof(kRestTextTables[0]);
}  // namespace
#endif
#endif
#if defined(BOARD_HAS_PSRAM)
#include <esp_heap_caps.h>
#endif

namespace freeink {
namespace {
// The X4 Pro and the X4 Classic: their stock firmware drives this controller with the same commands and waveforms, so
// the text and picture waveforms tuned on an X4 Pro are used on both. An X4 with a UC8179 is a panel of its own.
bool isXteinkS3Panel() {
  return BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4Pro || BoardConfig::isX4Classic();
}

// UC8179 command set (UC8179 datasheet + OEM UC8179_800x480 stream, via Ghidra).
constexpr uint8_t CMD_PANEL_SETTING = 0x00;       // PSR
constexpr uint8_t CMD_POWER_OFF = 0x02;           // POF
constexpr uint8_t CMD_PFS = 0x03;                 // PFS (power-off sequence)
constexpr uint8_t CMD_POWER_ON = 0x04;            // PON
constexpr uint8_t CMD_BOOSTER_SOFT_START = 0x06;  // BTST
constexpr uint8_t CMD_DEEP_SLEEP = 0x07;          // DSLP (check code 0xA5)
constexpr uint8_t CMD_DTM1 = 0x10;                // OLD plane in KW mode
constexpr uint8_t CMD_DTM2 = 0x13;                // NEW plane in KW mode
constexpr uint8_t CMD_DISPLAY_REFRESH = 0x12;     // DRF
constexpr uint8_t CMD_PLL_CONTROL = 0x30;         // PLL
constexpr uint8_t CMD_PARTIAL_WINDOW = 0x90;      // PTL
constexpr uint8_t CMD_PARTIAL_IN = 0x91;          // PTIN (partial refresh in)
constexpr uint8_t CMD_PARTIAL_OUT = 0x92;         // PTOUT (partial refresh out)
constexpr uint8_t CMD_VCOM_DATA_INTERVAL = 0x50;  // CDI
constexpr uint8_t CMD_RESOLUTION = 0x61;          // TRES
constexpr uint8_t CMD_GATE_SOURCE_START = 0x65;   // GSST (4 data bytes)
constexpr uint8_t CMD_CCSET = 0xE0;               // CCSET: D1 TSFIX (use TSSET), D0 CCEN (p. 38)
constexpr uint8_t CMD_GATE_SCAN = 0xE1;           // not in the UC8179c command table (p. 11); stock sends it
constexpr uint8_t CMD_POWER_SAVE = 0xE3;          // PWS (VCOM/source line periods)
constexpr uint8_t CMD_TSSET = 0xE5;               // TSSET: forced temperature, picks the OTP range (p. 39, p. 48)

constexpr uint8_t CDI_INTERVAL = 0x07;  // CDI byte1, constant
constexpr uint8_t PLL_40_HZ = 0x05;
constexpr uint8_t PLL_50_HZ = 0x06;

// B/W-dependent grayscale (AA) waveform LUTs — stock's REAL grayscale set (the
// short 2-frame LUTs FUN_4214ebd0 actually uploads @app1 DROM 0x3c5d8994..),
// uploaded in custom-LUT mode (PSR REG=1). Unlike the full-gray packet, here
// the register command is sent SEPARATELY — blob byte0 is DATA, not the cmd.
// Each LUT is 42 (0x2A) data bytes; only the first ~12 are non-zero. Level
// select by (old=0x10/LSB, new=0x13/MSB): (0,0)=LUTKK black, (0,1)=LUTKW,
// (1,0)=LUTWK, (1,1)=LUTWW white. This is the byte-exact stock set;
// CrossPoint's overlay-mask representation is converted to these absolute
// selectors before upload rather than modifying the waveform.
constexpr uint8_t GRAY_LUT_LEN = 42;  // 0x2A data bytes, command sent separately
struct GrayLut {
  uint8_t cmd;
  uint8_t data[GRAY_LUT_LEN];
};
const GrayLut kGrayLuts[5] = {
    {0x20, {0x00, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}},  // LUTC / VCOM
    {0x21, {0x08, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}},  // LUTWW (white)
    {0x22, {0x20, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}},  // LUTKW
    {0x23, {0x20, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}},  // LUTWK
    {0x24, {0x00, 0x02, 0x02, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}},  // LUTKK (black)
};

// Separate dark gray from light gray for both text and image grayscale.
// UC8179 datasheet R23h: each group is [rail selectors, four frame counts,
// repeat count]. Shorten the VDL phase from two frames to one, moving that
// frame to the following GND phase so the group remains six frames long.
// Other rails, groups, and the light-gray/VCOM/black/white tables stay stock.
constexpr uint8_t kDarkGrayLut[GRAY_LUT_LEN] = {0x20, 0x02, 0x01, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01};

// OEM XTF_PRE_BW_MID conditioning waveform. Each row is command-prefixed:
// byte 0 selects LUT register 0x20..0x24 and the remaining 42 bytes are data.
// It runs over equal B/W planes immediately before the short AA waveform so
// gray and white particle states do not relax after the page stops updating.
const uint8_t kGrayPreBwMid[5][43] = {
    {0x20, 0x00, 0x06, 0x01, 0x06, 0x06, 0x01, 0x00, 0x02, 0x04, 0x00, 0x00, 0x01},
    {0x21, 0x20, 0x06, 0x01, 0x06, 0x06, 0x01, 0x00, 0x02, 0x04, 0x00, 0x00, 0x01},
    {0x22, 0xAA, 0x06, 0x01, 0x06, 0x06, 0x01, 0xA0, 0x02, 0x04, 0x00, 0x00, 0x01},
    {0x23, 0x55, 0x06, 0x01, 0x06, 0x06, 0x01, 0x50, 0x02, 0x04, 0x00, 0x00, 0x01},
    {0x24, 0x00, 0x06, 0x01, 0x06, 0x06, 0x01, 0x10, 0x02, 0x04, 0x00, 0x00, 0x01},
};
}  // namespace

const Uc8179Config& uc8179DefaultConfig() {
  static const Uc8179Config cfg = {
      0x3F,                      // psr0: 0x3B + SHL for FreeInk's framebuffer orientation;
                                 // refresh re-asserts psr0 & 0xDF = 0x1F (OTP + SHL)
      0x0A,                      // psr1: PSR has one data byte; the chip ignores this one (p. 40)
      0x20,                      // pfs (0x03 power-off sequence)
      {0x25, 0x25, 0x3C, 0x25},  // btst (0x06 booster soft-start)
      0x02,                      // gateScan (0xE1)
      0x02,                      // ccset (0xE0): TSFIX, so TSSET replaces the sensor reading (p. 38)
      0x1E,                      // tsset (0xE5) full refresh: a forced 30 C
      0x5A,                      // tssetFast (0xE5) fast refresh: a forced 90 C. REQUIRED: the OTP range
                                 // it selects holds the short partial waveform (per RE)
      0x29,                      // cdiActive (0x50, during refresh)
      0xA9,                      // cdiIdle (0x50, restored after)
      600,                       // tresHeight — panel addressed 800x600 (480 visible)
      0x22,                      // powerSave (0xE3): VCOM 2 lines, source 2 * 660 ns
  };
  return cfg;
}

// Visible geometry comes from the active BoardProfile (X4 / X4 Pro, 800x480).
Uc8179Driver::Uc8179Driver(const Uc8179Config& cfg)
    : _cfg(cfg),
      _w(BoardConfig::ACTIVE.displayWidth),
      _h(BoardConfig::ACTIVE.displayHeight),
      _wb(BoardConfig::ACTIVE.displayWidth / 8),
      _tresH(cfg.tresHeight),
      _bufferSize(static_cast<uint32_t>(BoardConfig::ACTIVE.displayWidth / 8) * BoardConfig::ACTIVE.displayHeight) {}

uint32_t Uc8179Driver::spiHz() const {
  // The profile's clock, capped at the UC8179c's stated 20 MHz (UltraChipSpi.h).
  return ultraChipSpiHz(BoardConfig::ACTIVE.displaySpiHz);
}

PanelGeometry Uc8179Driver::geometry() const { return {_w, _h, _wb, _bufferSize}; }

// The OEM init (FUN_4214dff8): PSR, TRES (800x600), GSST, PFS, BTST, E1. No plane
// fill, no CDI/VCOM here — those are (re)asserted per refresh. OTP waveforms
// (PSR REG bit cleared at refresh), so no LUT upload.
void Uc8179Driver::initController(EpdBus& bus) {
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(_cfg.psr0);
  bus.data(_cfg.psr1);

  // TRES: HRES (16-bit BE) then VRES (16-bit BE). Width from the visible geometry
  // (800 -> 0x03,0x20), height is the addressed gate count (600 -> 0x02,0x58).
  bus.cmd(CMD_RESOLUTION);
  bus.data(static_cast<uint8_t>((_w >> 8) & 0xFF));
  bus.data(static_cast<uint8_t>(_w & 0xFF));
  bus.data(static_cast<uint8_t>((_tresH >> 8) & 0xFF));
  bus.data(static_cast<uint8_t>(_tresH & 0xFF));

  // GSST is a 4-byte register (S_START, banks, G_START x2); the vendor reference
  // writes all four zero bytes.
  bus.cmd(CMD_GATE_SOURCE_START);
  bus.data(0x00);
  bus.data(0x00);
  bus.data(0x00);
  bus.data(0x00);

  bus.cmd(CMD_PFS);
  bus.data(_cfg.pfs);

  bus.cmd(CMD_BOOSTER_SOFT_START);
  bus.data(_cfg.btst[0]);
  bus.data(_cfg.btst[1]);
  bus.data(_cfg.btst[2]);
  bus.data(_cfg.btst[3]);

  bus.cmd(CMD_GATE_SCAN);
  bus.data(_cfg.gateScan);

  // GxEPD2 added this UC8179 setting specifically for dithered-bitmap
  // stability. Keep it configurable because the X4 Pro uses different glass
  // and a 600-gate scan; zero lets a board preserve its OTP/default behavior.
  if (_cfg.powerSave != 0) {
    bus.cmd(CMD_POWER_SAVE);
    bus.data(_cfg.powerSave);
  }

  _isScreenOn = false;
  _grayRefreshedOnce = false;
  _bwPlanesSynced = false;
  _grayBaseValid = false;
  _absoluteGrayPlanes = false;
}

void Uc8179Driver::configureDirectGrayscale(EpdBus& bus) {
  if (_directGrayConfigured) return;
  if (_isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_direct_setup_POF");
  }
  bus.reset(50);
  initController(bus);
  // OEM gray_full packet loader (FUN_4214d79c), with the panel's PSR/SHL.
  const auto* config = kUc8179DirectGrayConfig;
  bus.cmd(0x52);
  bus.data(static_cast<uint8_t>((config[0] & 8) | (config[1] >> 6)));
  bus.cmd(0x30);
  bus.data(static_cast<uint8_t>(config[0] >> 4));
  // PWR bytes 1 and 2 are swapped against the sheet (p. 13: VSR/VS/VG enables, then VCOM_SLEW|VG_LVL) and
  // against the 16-level pass (Uc8179Gray16Luts.h). Kept as the OEM loader sends it; no firmware path reaches
  // GrayscaleMode::Direct.
  bus.cmd(0x01);
  bus.data(0x17);
  bus.data(static_cast<uint8_t>(config[0] & 7));
  bus.data(static_cast<uint8_t>(config[1] & 0x3F));
  bus.data(static_cast<uint8_t>(config[2] & 0x3F));
  bus.data(static_cast<uint8_t>(config[3] & 0x3F));
  bus.cmd(0x2A);
  bus.data(static_cast<uint8_t>(config[2] & 0xC0));
  bus.data(config[4]);
  bus.cmd(0x82);
  bus.data(config[5]);
  bus.cmdData2(CMD_VCOM_DATA_INTERVAL, _cfg.cdiActive, CDI_INTERVAL);
  _directGrayConfigured = true;
}

void Uc8179Driver::restoreBwConfiguration(EpdBus& bus) {
  if (!_directGrayConfigured) return;
  if (_isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_direct_exit_POF");
  }
  // Reset the full-gray power/PLL registers before the OTP or overlay path.
  bus.reset(50);
  initController(bus);
  _directGrayConfigured = false;
  _needFullClear = true;
  _oldPlaneValid = false;
  _redriveAfterGray = false;
}

void Uc8179Driver::begin(EpdBus& bus) {
  _directGrayOnPanel = false;
  _directGrayConfigured = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  _needFullClear = true;
  _oldPlaneValid = false;
  _redriveAfterGray = false;
#if defined(BOARD_HAS_PSRAM)
  if (_grayBase == nullptr) {
    _grayBase = static_cast<uint8_t*>(heap_caps_malloc(_bufferSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
#endif
  bus.reset(50);
  initController(bus);
}

void Uc8179Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  // CrossPoint's whole-plane text-AA path calls ordinary displayBuffer(FAST)
  // for its B/W base. After an AA page, route that base through stock's
  // non-flashing previous->current transition; promoting it to GC fixed the
  // charge but caused a full flash on every page.
  if (mode == RefreshMode::Fast && _redriveAfterGray && _grayRefreshedOnce && _oldPlaneValid && !_needFullClear) {
    transitionGrayscaleBase(bus, fb, turnOff);
    return;
  }
  displayStart(bus, fb, prev, mode, turnOff);
  displayFinish(bus, fb);
}

void Uc8179Driver::transitionGrayscaleBase(EpdBus& bus, const uint8_t* fb, bool turnOff) {
  if (!fb) return;
  const bool pending = transitionGrayscaleBaseStart(bus, fb);
  transitionGrayscaleBaseFinish(bus, fb, turnOff, pending);
}

bool Uc8179Driver::transitionGrayscaleBaseStart(EpdBus& bus, const uint8_t* fb) {
  dropTextHistory();
  _grayBaseValid = false;
  _absoluteGrayPlanes = false;
  if (_grayBase != nullptr) {
    memcpy(_grayBase, fb, _bufferSize);
    _grayBaseValid = true;
  }

  bus.waitBusy(" 8179_gray_base_ready");
  // DTM1 retains the preceding page's clean B/W base; DTM2 receives the new
  // base. XTF_PRE_BW_MID drives that real transition without the OTP GC flash.
  streamPlane(bus, CMD_DTM2, fb);
  _bwPlanesSynced = false;
  return startGrayscalePrecondition(bus);
}

void Uc8179Driver::transitionGrayscaleBaseFinish(EpdBus& bus, const uint8_t* fb, bool turnOff, bool pending) {
  if (pending) finishGrayscalePrecondition(bus);

  // Keep the generic B/W baseline coherent in case no AA pass follows (Home or
  // a menu). An AA upload may immediately overwrite these planes; its cached
  // B/W snapshot above remains intact.
  streamPlane(bus, CMD_DTM1, fb);
  _oldPlaneValid = true;
  _bwPlanesSynced = true;
  _redriveAfterGray = false;
  _needFullClear = false;

  if (turnOff && _isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_gray_base_POF");
    _isScreenOn = false;
  }
}

void Uc8179Driver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  if (!fb) return;

  // Factory.bin's first gray_aa call paints its B/W base normally. Later calls
  // do NOT paint the new base and then condition two equal planes: they load the
  // retained previous base into DTM1, the new base into DTM2, and use
  // XTF_PRE_BW_MID as the page transition itself. Our former extra equal-plane
  // pass caused the visible gray muddling seen in hardware testing and did not
  // discharge the AA residue left by the preceding page.
  // Explicit Full/Half requests must remain real B/W clearing activations.
  // Only Fast may be replaced by the differential stock AA transition.
  if (fallback != RefreshMode::Fast || !_grayRefreshedOnce || !_oldPlaneValid || _needFullClear) {
    display(bus, fb, nullptr, fallback, turnOff);
    return;
  }

  transitionGrayscaleBase(bus, fb, turnOff);
}

bool Uc8179Driver::displayGrayscaleBaseStart(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  if (!fb) return false;
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  if (fallback != RefreshMode::Fast || !_grayRefreshedOnce || !_oldPlaneValid || _needFullClear)
    return displayStart(bus, fb, nullptr, fallback, turnOff);
  _pendingGrayPre = transitionGrayscaleBaseStart(bus, fb);
  _pendingGrayBase = true;
  _pendingTurnOff = turnOff;
  _pendingRefresh = true;
  return true;
}

// Stream a framebuffer into RAM plane `ramCmd`, mirrored vertically via row
// reversal. SHL in PSR handles the horizontal panel direction for FreeInk's
// framebuffer convention. White padding fills the non-visible gates.
void Uc8179Driver::streamPlane(EpdBus& bus, uint8_t ramCmd, const uint8_t* fb, bool invert) {
  uint8_t row[128];
  const uint16_t wb = _wb <= sizeof(row) ? _wb : sizeof(row);
  bus.cmd(ramCmd);
  auto txn = bus.beginTxn();
  for (int y = static_cast<int>(_h) - 1; y >= 0; y--) {
    const uint8_t* src = fb + static_cast<uint32_t>(y) * _wb;
    if (invert) {
      for (uint16_t offset = 0; offset < _wb;) {
        const uint16_t n = static_cast<uint16_t>(_wb - offset) < sizeof(row) ? static_cast<uint16_t>(_wb - offset)
                                                                             : static_cast<uint16_t>(sizeof(row));
        for (uint16_t x = 0; x < n; x++) row[x] = static_cast<uint8_t>(~src[offset + x]);
        txn.writeBytes(row, n);
        offset = static_cast<uint16_t>(offset + n);
      }
    } else {
      txn.writeBytes(src, _wb);
    }
  }
  // Keep padding in the same burst as the visible plane. Opening a separate
  // SPI transaction for each of the 120 padding rows adds avoidable overhead.
  memset(row, 0xFF, wb);
  for (uint16_t y = _h; y < _tresH; y++) txn.writeBytes(row, wb);
}

void Uc8179Driver::streamPlaneXor(EpdBus& bus, uint8_t ramCmd, const uint8_t* lhs, const uint8_t* rhs) {
  uint8_t row[128];
  const uint16_t wb = _wb <= sizeof(row) ? _wb : sizeof(row);
  bus.cmd(ramCmd);
  auto txn = bus.beginTxn();
  for (int y = static_cast<int>(_h) - 1; y >= 0; y--) {
    const uint32_t offset = static_cast<uint32_t>(y) * _wb;
    for (uint16_t x = 0; x < wb; x++) row[x] = static_cast<uint8_t>(lhs[offset + x] ^ rhs[offset + x]);
    txn.writeBytes(row, wb);
  }
  memset(row, 0xFF, wb);
  for (uint16_t y = _h; y < _tresH; y++) txn.writeBytes(row, wb);
}

bool Uc8179Driver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  dropTextHistory();
  const bool paintDestination = _directGrayOnPanel;
  _directGrayOnPanel = false;
  restoreBwConfiguration(bus);
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  (void)prev;
  _bwPlanesSynced = false;
  _absoluteGrayPlanes = false;
  _grayBaseValid = false;
  // Stock derives its B/W base from absolute gray planes (plane0 & plane1).
  // CrossPoint instead displays that B/W base first and then reuses its single
  // framebuffer for transition masks. Preserve the base before returning from
  // this potentially asynchronous entry point so the masks can be converted to
  // stock's absolute selector encoding later.
  if (_grayBase != nullptr && fb != nullptr) {
    memcpy(_grayBase, fb, _bufferSize);
    _grayBaseValid = true;
  }
  // Full and Half use the clearing OTP GC waveform; only an explicit Fast
  // request may use the differential DU partial (PTIN/PTOUT). Half additionally
  // forces every pixel into a transition cell by loading DTM1 with the target's
  // complement. This matters for AA cleanup: a white target paired with a white
  // OLD plane selects WW and can look clean while leaving old text charge parked
  // underneath; gray exposes that latent charge later.
  //
  // GHOSTING FIX: the OLD plane (0x10) MUST hold the PREVIOUS displayed frame for
  // a partial, not a flat 0xFF. In KW mode the (old,new) pair selects the per-
  // pixel LUT; with old=0xFF only WW/WK fire (white-stays and white->black), so
  // KW (black->white) NEVER runs and last page's text is never erased = heavy
  // ghosting. Feeding the previous frame lets KW clear it. (0x10 is synced to the
  // just-displayed frame in displayFinish; a full refresh reseeds it to white.)
  // Half is the explicit strong scrub. Post-AA Fast paints are intercepted by
  // display() and use stock's non-flashing XTF_PRE_BW_MID transition instead.
  const bool scrub = (mode == RefreshMode::Half);
  const bool fast = (mode == RefreshMode::Fast) && !scrub && !_needFullClear && _oldPlaneValid;

  if (paintDestination) {
    streamPlane(bus, CMD_DTM1, fb, true);
    streamPlane(bus, CMD_DTM2, fb);
    startBwRefresh(bus, true);
    bus.waitRefreshComplete(" 8179_BW_TARGET_DRF");
    bus.cmd(CMD_PARTIAL_OUT);
  }

  // NEW plane (0x13) = new frame.
  streamPlane(bus, CMD_DTM2, fb);
  if (!fast) {
    if (scrub) {
      // Charge scrub: target white is driven through BW and target black through
      // WB. No WW/BB pixel is allowed to idle with charge from an older AA page.
      streamPlane(bus, CMD_DTM1, fb, /*invert=*/true);
    } else {
      // Full/forced-first flash retains the known absolute-from-white behavior.
      bus.fillPlane(CMD_DTM1, 0xFF, _tresH, _wb);
    }
  }
  // (Ordinary Fast: OLD still holds the previous frame from displayFinish.)
  // A completed ordinary refresh supersedes any pending post-AA transition.
  _redriveAfterGray = false;

  startBwRefresh(bus, fast);
  _pendingPartial = fast;
  _pendingTurnOff = turnOff;
  _pendingRefresh = true;
  return true;
}

void Uc8179Driver::startBwRefresh(EpdBus& bus, bool fast) {
  // --- Refresh setup (exact OEM order) -----------------------------------------
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(_cfg.cdiActive);  // 0x29
  bus.data(CDI_INTERVAL);
  bus.cmd(CMD_CCSET);
  bus.data(_cfg.ccset);  // 0x02
  bus.cmd(CMD_TSSET);
  bus.data(fast ? _cfg.tssetFast : _cfg.tsset);  // fast 0x5A (90 C range) / full 0x1E (30 C)
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(static_cast<uint8_t>(_cfg.psr0 & 0xDF));  // 0x1F: REG cleared -> OTP + SHL
  bus.data(_cfg.psr1);
  if (fast) {
    // Fast-only: PFS/gate-scan re-assert. Full omits these; without them the OTP
    // waveform runs at the full frame count (same duration + garbled). PFS is only the
    // source-to-gate power-off interval (p. 15) and registers persist, so if one of the
    // two matters it is the undocumented 0xE1.
    bus.cmd(CMD_PFS);
    bus.data(_cfg.pfs);  // 0x03 <- 0x20
    bus.cmd(CMD_GATE_SCAN);
    bus.data(_cfg.gateScan);  // 0xE1 <- 0x02
  }

  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" 8179_PON");
    _isScreenOn = true;
  }

  if (fast) bus.cmd(CMD_PARTIAL_IN);  // PTIN — whole-panel partial (no 0x90 window)
  bus.cmd(CMD_DISPLAY_REFRESH);
  // Confirm the waveform started (BUSY dropped) before returning, so
  // displayFinish() only rides out the completion edge.
  {
    const int8_t busyPin = bus.pins().busy;
    const unsigned long t0 = millis();
    while (digitalRead(busyPin) == HIGH && millis() - t0 < 50) delay(1);
  }
}

void Uc8179Driver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  if (!_pendingRefresh) return;
  _pendingRefresh = false;
#if FREEINK_ONE_PASS_TEXT_AA
  if (_pendingTextFrame) {
    _pendingTextFrame = false;
    finishTextFrame(bus);
    return;
  }
#endif
  if (_pendingGrayBase) {
    _pendingGrayBase = false;
    transitionGrayscaleBaseFinish(bus, fb, _pendingTurnOff, _pendingGrayPre);
    _pendingGrayPre = false;
    return;
  }

  bus.waitRefreshComplete(" 8179_DRF");
  if (_pendingPartial) bus.cmd(CMD_PARTIAL_OUT);  // PTOUT closes the partial window
  // Restore the idle CDI (border) after the refresh, as the OEM does.
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(_cfg.cdiIdle);  // 0xA9
  bus.data(CDI_INTERVAL);

  // Sync the OLD plane (0x10) with the just-displayed frame so the NEXT partial
  // diffs against it (KW clears erased pixels -> no ghosting). This is the piece
  // that makes fast page turns clean.
  streamPlane(bus, CMD_DTM1, fb);
  _oldPlaneValid = true;
  _bwPlanesSynced = true;
  _needFullClear = false;

  if (_pendingTurnOff) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_POF");
    _isScreenOn = false;
  }
}

void Uc8179Driver::requestResync(uint8_t settlePasses) {
  dropTextHistory();
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  (void)settlePasses;
  _needFullClear = true;  // next refresh does a full flash to clear ghosting
}

void Uc8179Driver::skipInitialResync() { _needFullClear = false; }

void Uc8179Driver::powerOffBetweenFrames(EpdBus& bus) {
  // FreeInkDisplay finishes a deferred refresh (displayFinish) before it calls this; one still pending here
  // has its own end to run, so leave the rails to it.
  if (_pendingRefresh || !_isScreenOn) return;
  bus.cmd(CMD_POWER_OFF);
  bus.waitBusy(" 8179_IDLE_POF");
  _isScreenOn = false;
}

void Uc8179Driver::beginPowerOn(EpdBus& bus) {
  if (_isScreenOn || _pendingRefresh) return;
  // The refresh's first write waits for the power-on (EpdBus::settle); its register writes then go to a powered
  // controller, as on every FAST that follows another with the rails up.
  bus.cmdNoWait(CMD_POWER_ON, " 8179_PON");
  _isScreenOn = true;
}

void Uc8179Driver::deepSleep(EpdBus& bus) {
#if FREEINK_ONE_PASS_TEXT_AA
  _textAa.invalidate();
#endif
  _directGrayOnPanel = false;
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  _grayBaseValid = false;
  _absoluteGrayPlanes = false;
  if (_isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179 power-down");
    _isScreenOn = false;
  }
  bus.cmd(CMD_DEEP_SLEEP);
  bus.data(0xA5);
}

// --- 4-level grayscale (anti-aliasing) --------------------------------------
// Load the two bitplanes (oriented + padded like the B/W path) into controller
// RAM; displayGray() then runs the custom-LUT grayscale waveform. CrossPoint's
// masks are converted below to Factory.bin's absolute plane0/plane1 encoding;
// the resulting (DTM1,DTM2) pair selects the WW/BW/WB/BB LUT per pixel.
void Uc8179Driver::runGrayscalePrecondition(EpdBus& bus) {
  if (startGrayscalePrecondition(bus)) finishGrayscalePrecondition(bus);
}

bool Uc8179Driver::startGrayscalePrecondition(EpdBus& bus) {
  // Factory.bin skips XTF_PRE_BW_MID for its first AA page. Callers must have
  // retained the previous B/W base in DTM1 and loaded the new base into DTM2.
  if (!_oldPlaneValid || !_grayRefreshedOnce) return false;

  bus.waitBusy(" 8179_gray_pre_ready");
  bus.cmd(CMD_PARTIAL_IN);
  const uint16_t xEnd = static_cast<uint16_t>(_w - 1);
  const uint16_t yEnd = static_cast<uint16_t>(_h - 1);
  const uint8_t fullWindow[9] = {0x00, 0x00, static_cast<uint8_t>(xEnd >> 8), static_cast<uint8_t>(xEnd | 0x07),
                                 0x00, 0x00, static_cast<uint8_t>(yEnd >> 8), static_cast<uint8_t>(yEnd),
                                 0x01};
  bus.cmdData(CMD_PARTIAL_WINDOW, fullWindow, sizeof(fullWindow));
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(_cfg.psr0);  // REG=1: run the external XTF_PRE_BW_MID tables
  bus.data(_cfg.psr1);
  bus.cmd(CMD_PFS);
  bus.data(_cfg.pfs);
  bus.cmd(CMD_GATE_SCAN);
  bus.data(_cfg.gateScan);
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(_cfg.cdiActive);  // Factory.bin FUN_4214eab4 uses 0x29 for every pre-pass
  bus.data(CDI_INTERVAL);
  bus.cmd(CMD_CCSET);
  bus.data(_cfg.ccset);
  bus.cmd(CMD_TSSET);
  bus.data(_cfg.tssetFast);
  for (const auto& l : kGrayPreBwMid) {
    bus.cmd(l[0]);
    bus.data(&l[1], GRAY_LUT_LEN);
  }

  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" 8179_gray_pre_PON");
    _isScreenOn = true;
  }
  bus.cmd(CMD_DISPLAY_REFRESH);
  return true;
}

void Uc8179Driver::finishGrayscalePrecondition(EpdBus& bus) {
  bus.waitRefreshComplete(" 8179_gray_pre_DRF");
  bus.cmd(CMD_PARTIAL_OUT);
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(_cfg.cdiIdle);
  bus.data(CDI_INTERVAL);
}

void Uc8179Driver::preconditionGrayscale(EpdBus& bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  // Intentionally no extra pass. The correct stock transition has to run while
  // DTM1 still contains the previous page and is therefore performed by
  // displayGrayscaleBase(). After a normal B/W activation both planes are the
  // current page; conditioning that equal pair only adds visible gray muddling.
  (void)bus;
  (void)x;
  (void)y;
  (void)w;
  (void)h;
}

void Uc8179Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback,
                                  bool turnOff) {
  if (mode == GrayscaleMode::Direct) {
    configureDirectGrayscale(bus);
    _absoluteInput = true;
    _directGrayPass = true;
    // Map canonical VCOM/black/light/dark/white rows to absolute selectors.
    static constexpr uint8_t rows[5] = {0, 4, 2, 3, 1};
    for (uint8_t t = 0; t < 5; ++t) {
      bus.cmd(0x20 + t);
      const auto* source = kUltraChipDirectGray[rows[t]];
      bus.data(source, GRAY_LUT_LEN);
    }
    _directGrayPlanes = 0;
    _grayBaseValid = false;
    _absoluteGrayPlanes = false;
    _oldPlaneValid = false;
    _bwPlanesSynced = false;
    _needFullClear = true;
    _redriveAfterGray = false;
    return;
  }
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  displayGrayscaleBase(bus, fb, fallback, turnOff);
  _absoluteInput = mode == GrayscaleMode::Absolute;
}

void Uc8179Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
#if FREEINK_ONE_PASS_TEXT_AA
  // An image pass begun under reader refresh (Absolute or Direct) uploads its planes as it always did.
  if (supportsGrayFrame() && !_absoluteInput) {
    _textAa.stage(0, lsb, 0, _h);
    return;
  }
#endif
  if (!lsb) return;
  if (_absoluteInput) {
    bus.waitBusy(" absolute plane");
    streamPlane(bus, CMD_DTM1, lsb, false);
    if (_directGrayPass) _directGrayPlanes |= 1;
    _bwPlanesSynced = false;
    return;
  }
  bus.waitBusy(" 8179_gray_lsb");  // prior base refresh must finish before RAM writes
  _absoluteGrayPlanes = false;
  if (_grayBaseValid) {
    // Factory firmware feeds the AA LUT absolute selectors, written here as
    // (plane0/DTM1, plane1/DTM2):
    //   black=(0,0), dark=(1,0), light=(0,1), white=(1,1).
    // CrossPoint instead supplies (maskLsb, maskMsb):
    //   black/white=(0,0), dark=(1,1), light=(0,1),
    // while its B/W base is 0 for every non-white pixel and 1 for white.
    // Folding the base into its LSB mask produces stock plane0:
    //   plane0 = base | maskLsb.
    for (uint32_t i = 0; i < _bufferSize; i++) {
      _grayBase[i] = static_cast<uint8_t>(_grayBase[i] | lsb[i]);
    }
    streamPlane(bus, CMD_DTM1, _grayBase);
    _absoluteGrayPlanes = true;
  } else {
    streamPlane(bus, CMD_DTM1, lsb);  // compatibility fallback without a base snapshot
  }
  _grayBaseValid = false;  // _grayBase now holds absolute plane0, not the B/W base
  _bwPlanesSynced = false;
}

void Uc8179Driver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
#if FREEINK_ONE_PASS_TEXT_AA
  // An image pass begun under reader refresh (Absolute or Direct) uploads its planes as it always did.
  if (supportsGrayFrame() && !_absoluteInput) {
    _textAa.stage(1, msb, 0, _h);
    return;
  }
#endif
  if (!msb) return;
  if (_absoluteInput) {
    bus.waitBusy(" absolute plane");
    streamPlane(bus, CMD_DTM2, msb, false);
    if (_directGrayPass) _directGrayPlanes |= 2;
    _bwPlanesSynced = false;
    return;
  }
  bus.waitBusy(" 8179_gray_msb");
  if (_absoluteGrayPlanes) {
    // With plane0=(base|maskLsb), stock plane1 is plane0 XOR maskMsb:
    // black 0^0=0, dark 1^1=0, light 0^1=1, white 1^0=1.
    streamPlaneXor(bus, CMD_DTM2, _grayBase, msb);
    // The stock gray_aa routine restores BOTH controller planes to its B/W base
    // after the gray activation. Recover that base now while plane0 and the MSB
    // mask are still available: base = plane0 & plane1.
    for (uint32_t i = 0; i < _bufferSize; i++) {
      _grayBase[i] = static_cast<uint8_t>(_grayBase[i] & (_grayBase[i] ^ msb[i]));
    }
    _grayBaseValid = true;
  } else {
    streamPlane(bus, CMD_DTM2, msb);  // compatibility fallback
  }
}

void Uc8179Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                               bool factoryMode) {
  // fb = the reader's current frame; used to re-seed the B/W baseline below.
  (void)lut;  // waveform comes from the built-in gray LUT set (kGrayLuts)

  // The base refresh must be fully complete before we upload LUTs / stream — the
  // controller drops LUT/DTM/DRF writes while BUSY.
  if (_directGrayPass) {
    if (_directGrayPlanes != 3) return;
    bus.waitBusy(" 8179_direct_ready");
    if (!_isScreenOn) {
      bus.cmd(CMD_POWER_ON);
      bus.waitBusy(" 8179_direct_PON");
      _isScreenOn = true;
    }
    bus.cmd(CMD_DISPLAY_REFRESH);
    bus.waitBusy(" 8179_DIRECT_GRAY_DRF");
    _directGrayOnPanel = true;
    _directGrayPass = false;
    _directGrayPlanes = 0;
    _absoluteInput = false;
    _needFullClear = true;
    _oldPlaneValid = false;
    _redriveAfterGray = false;
    if (turnOff) {
      bus.cmd(CMD_POWER_OFF);
      bus.waitBusy(" 8179_direct_POF");
      _isScreenOn = false;
    }
    return;
  }
  bus.waitBusy(" 8179_gray_ready");
  _bwPlanesSynced = false;

  // Custom-LUT grayscale uses the stock gray_aa sequence (FUN_4214ec2c),
  // with a separate dark-gray table and FreeInk's SHL bit: PSR 0x3F (REG bit5=1
  // custom LUT; the B/W path masks to 0x1F/OTP) -> upload the 5 short LUTs
  // separately, 42 data bytes each) -> CDI 0x29/07 -> PON -> DRF. Unlike the
  // gray_full path, Factory.bin's gray_aa function sends no POF afterward. It
  // also sends no E0/E5/booster here; those belong to prebw/gray_full.
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(_cfg.psr0);  // 0x3F: REG=1 (custom LUT) + KW + SHL
  bus.data(_cfg.psr1);
  for (const auto& l : kGrayLuts) {
    bus.cmd(l.cmd);
    bus.data(l.cmd == 0x23 ? kDarkGrayLut : l.data, GRAY_LUT_LEN);
  }
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  // Factory.bin FUN_4214ec2c calls vtable +0x118 unconditionally; the UC8179
  // getter at 0x422988b0 returns 0x29. Unlike UC8279, it does not switch the AA
  // activation to the idle/hold CDI after the first page.
  bus.data(_cfg.cdiActive);
  bus.data(CDI_INTERVAL);
  _grayRefreshedOnce = true;

  // Absolute images start from a black/white base. Give the short gray AA LUTs
  // 25% longer to move their gray pixels toward white, then restore the stock
  // rate so ordinary black/white refresh timing is unchanged.
  const bool slowerImageWaveform = factoryMode && _absoluteInput;
  if (slowerImageWaveform) {
    bus.cmd(CMD_PLL_CONTROL);
    bus.data(PLL_40_HZ);
  }

  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" 8179_gray_PON");
    _isScreenOn = true;
  }
  bus.cmd(CMD_DISPLAY_REFRESH);
  bus.waitBusy(" 8179_gray_split_DRF");
  if (slowerImageWaveform) {
    bus.cmd(CMD_PLL_CONTROL);
    bus.data(PLL_50_HZ);
  }
  // Deliberately remain powered. FUN_4214ec2c returns after DRF and RAM/base
  // bookkeeping without issuing command 0x02; deepSleep() still powers down.
  // Its bookkeeping writes the clean B/W base to BOTH DTM1 and DTM2. Besides
  // preserving the next transition's old frame, this prevents a stale gray
  // selector plane from being reused by a later refresh (especially sleep).
  if (_grayBaseValid) {
    streamPlane(bus, CMD_DTM1, _grayBase);
    streamPlane(bus, CMD_DTM2, _grayBase);
    _oldPlaneValid = true;
    _bwPlanesSynced = true;
    _needFullClear = false;
  }
  _grayBaseValid = false;
  _absoluteGrayPlanes = false;

  // `fb` is the MSB mask here, not the B/W frame; the recovered base above was
  // used for the RAM restore. Physically, AA still leaves intermediate charge
  // that a plain DU diff does not neutralize. Route the next Fast B/W base through
  // stock's non-flashing transition; an explicit Half remains the strong purge.
  (void)fb;
  _redriveAfterGray = true;
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  if (factoryMode && turnOff && _isScreenOn) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_absolute_POF");
    _isScreenOn = false;
  }
}

#if FREEINK_ONE_PASS_TEXT_AA
bool Uc8179Driver::supportsOnePassText() const {
  return isXteinkS3Panel() && _w == 800 && _h == 480;
}

void Uc8179Driver::setOnePassText(const bool on) {
  // First use pays for the block, so a reader who leaves the option off never does.
  if (on && !_textAa.ready() && supportsOnePassText()) _textAa.allocate(true, _wb, _h);
  _onePassText = on;
}

int Uc8179Driver::selectTextWaveform(const int index) {
#if FREEINK_UC8179_TEXT_REST
  if (!supportsOnePassText() || index >= kRestTextTableCount) return -1;
  if (index >= 0) _textWaveform = static_cast<uint8_t>(index);
  return _textWaveform;
#else
  (void)index;
  return -1;
#endif
}

// Branch fix-display-updates sends the frame from displayGray() and blocks on the waveform.
// Here it goes through the single-push hook, and the charge bookkeeping runs in the waveform
// window: it only reads the composed planes, and staging drains this refresh first.
bool Uc8179Driver::displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, const RefreshMode mode, const bool turnOff) {
  restoreBwConfiguration(bus);
  _directGrayPass = false;
  _directGrayPlanes = 0;
  _absoluteInput = false;
  if (mode != RefreshMode::Fast || _needFullClear) {
    display(bus, fb, nullptr, mode, false);
#if FREEINK_UC8179_TEXT_REST
    _textAa.glassIs(fb);  // a clean refresh put the page up in B/W: only its gray moves now
#endif
  }
  _textAa.beginStaged(fb);
  if (!_textAa.compose()) {
    _textAa.invalidate();
    display(bus, fb, nullptr, RefreshMode::Half, turnOff);  // the page still goes up, in B/W
    return false;
  }
  bus.waitBusy(" 8179_text_ready");
  streamPlane(bus, CMD_DTM1, _textAa.low());
  streamPlane(bus, CMD_DTM2, _textAa.high());
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(_cfg.psr0);
  bus.data(_cfg.psr1);
  bus.cmd(CMD_PFS);
  bus.data(0x20);
  bus.cmd(CMD_GATE_SCAN);
  bus.data(2);
  for (unsigned i = 0; i < 5; ++i) {
    bus.cmd(0x20 + i);
#if FREEINK_UC8179_TEXT_REST
    bus.data(kRestTextTables[_textWaveform] + i * GRAY_LUT_LEN, GRAY_LUT_LEN);
#else
    bus.data(kX4ProTextUc8179 + i * GRAY_LUT_LEN, GRAY_LUT_LEN);
#endif
  }
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(0x29);
  bus.data(CDI_INTERVAL);
  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" 8179_text_PON");
    _isScreenOn = true;
  }
  bus.cmd(CMD_DISPLAY_REFRESH);
  _textAa.finish(20, -1, -1, -22);
  _pendingTextFrame = true;
  _pendingPartial = false;
  _pendingTurnOff = turnOff;
  _pendingRefresh = true;
  return true;
}

void Uc8179Driver::displayGrayFrame(EpdBus& bus, const uint8_t* fb, const RefreshMode mode, const bool turnOff) {
  if (displayGrayFrameStart(bus, fb, mode, turnOff)) displayFinish(bus, fb);
}

void Uc8179Driver::finishTextFrame(EpdBus& bus) {
  bus.waitRefreshComplete(" 8179_text_DRF");
  if (bus.isBusy()) {
    _textAa.invalidate();
    _needFullClear = true;
    return;
  }
  _grayRefreshedOnce = true;
  _needFullClear = false;
  _bwPlanesSynced = false;
  _redriveAfterGray = true;
  if (_pendingTurnOff) {
    bus.cmd(CMD_POWER_OFF);
    bus.waitBusy(" 8179_text_POF");
    _isScreenOn = false;
  }
  // Grays count as black in the B/W frame the next differential refresh starts from.
  streamPlane(bus, CMD_DTM1, _textAa.high());
  streamPlane(bus, CMD_DTM2, _textAa.high());
  _oldPlaneValid = true;
}
#endif

bool Uc8179Driver::setLabRegisters(const uint8_t* records, const size_t len) {
  if (!records || len == 0) {
    _labRegistersLen = 0;
    return true;
  }
  if (len > sizeof(_labRegisters)) return false;
  for (size_t i = 0; i < len; i += 2 + records[i + 1]) {
    if (i + 1 >= len || i + 2 + records[i + 1] > len) return false;  // a record runs past the end
  }
  memcpy(_labRegisters, records, len);
  _labRegistersLen = static_cast<uint8_t>(len);
  return true;
}

bool Uc8179Driver::displayLabFrame(EpdBus& bus, const uint8_t* bw, const uint8_t* red, const uint8_t* lut) {
  if (!bw || !red || !lut) return false;
  runTableFrame(bus, bw, red, lut, _labRegisters, _labRegistersLen);
  return true;
}

void Uc8179Driver::runTableFrame(EpdBus& bus, const uint8_t* bw, const uint8_t* red, const uint8_t* tables,
                                 const uint8_t* registers, const size_t registersLen) {
  bus.waitBusy(" 8179_lab_ready");
  restoreBwConfiguration(bus);
  _directGrayPass = false;
  _directGrayPlanes = 0;
  _absoluteInput = false;
  // The register sequence of displayGrayFrameStart(), with these planes and tables.
  streamPlane(bus, CMD_DTM1, red);
  streamPlane(bus, CMD_DTM2, bw);
  bus.cmd(CMD_PANEL_SETTING);
  bus.data(_cfg.psr0);
  bus.data(_cfg.psr1);
  bus.cmd(CMD_PFS);
  bus.data(0x20);
  bus.cmd(CMD_GATE_SCAN);
  bus.data(2);
  for (unsigned i = 0; i < 5; ++i) {
    bus.cmd(0x20 + i);
    bus.data(tables + i * GRAY_LUT_LEN, GRAY_LUT_LEN);
  }
  bus.cmd(CMD_VCOM_DATA_INTERVAL);
  bus.data(0x29);
  bus.data(CDI_INTERVAL);
  // The frame's own registers last (frame rate, source voltages, VCOM): after the tables, so they win.
  for (size_t i = 0; i + 1 < registersLen; i += 2 + registers[i + 1]) {
    bus.cmd(registers[i]);
    if (registers[i + 1]) bus.data(registers + i + 2, registers[i + 1]);
  }
  if (!_isScreenOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" 8179_lab_PON");
    _isScreenOn = true;
  }
  bus.cmd(CMD_DISPLAY_REFRESH);
  bus.waitRefreshComplete(" 8179_lab_DRF");
  bus.cmd(CMD_POWER_OFF);
  bus.waitBusy(" 8179_lab_POF");
  _isScreenOn = false;
  if (registersLen) {
    // Back to the controller's own settings: a reset returns what the frame changed to its power-on values, which
    // every other frame assumes (this driver never sets them), and the init puts back what it does set. A reset
    // drives no pixel.
    bus.reset(50);
    initController(bus);
    _directGrayConfigured = false;
  }
  // The glass holds whatever these tables made of each code, which no retained plane describes: no text history
  // survives, and the next frame is a full one.
#if FREEINK_ONE_PASS_TEXT_AA
  _textAa.invalidate();
#endif
  _needFullClear = true;
  _oldPlaneValid = false;
  _bwPlanesSynced = false;
  _redriveAfterGray = false;
}

uint8_t* Uc8179Driver::borrowGray8Canvas(uint16_t* stride) {
  if (!supportsGray16Image()) return nullptr;
  if (!_gray8Canvas) {
    _gray8Canvas =
        static_cast<uint8_t*>(heap_caps_malloc(static_cast<size_t>(_w) * _h, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (!_gray8Canvas) return nullptr;
  if (stride) *stride = _w;
  return _gray8Canvas;
}

static_assert(gray16::strictlyFalling(uc8179_gray16::kLevelTenths), "canvasToLevels() needs levels falling strictly");

bool Uc8179Driver::displayGray8Canvas(EpdBus& bus, const RefreshMode mode, const bool turnOff) {
  if (!_gray8Canvas || !supportsGray16Image()) return false;
  gray16::canvasToLevels(_gray8Canvas, _w, _h, uc8179_gray16::kLevelTenths);
  // False when the 144 KB of PSRAM planes cannot be had: nothing was sent, and the host has to know.
  return displayGray16Image(bus, _gray8Canvas, mode, turnOff);
}

bool Uc8179Driver::supportsGray16Image() const { return isXteinkS3Panel(); }

bool Uc8179Driver::displayGray16Image(EpdBus& bus, const uint8_t* levels, const RefreshMode mode, const bool turnOff) {
  (void)mode;     // the levels were measured on a full-refresh base, so the base is always one
  (void)turnOff;  // every pass powers the panel off at its end
  if (!supportsGray16Image() || !levels) return false;
  // The base and each pass's two selector planes, 1 bpp in the framebuffer's layout (pixel p at byte p / 8, bit
  // 7 - p % 8; _w is a multiple of 8).
  auto* planes = static_cast<uint8_t*>(
      heap_caps_malloc(static_cast<size_t>(_bufferSize) * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!planes) return false;  // no PSRAM for the planes: nothing was sent
  uint8_t* const base = planes;
  uint8_t* const red = planes + _bufferSize;
  uint8_t* const bw = red + _bufferSize;
  const uint32_t pixels = static_cast<uint32_t>(_w) * _h;
  const auto levelAt = [levels](const uint32_t p) -> uint8_t {
    const uint8_t pair = levels[p >> 1];
    return (p & 1) ? static_cast<uint8_t>(pair & 0x0F) : static_cast<uint8_t>(pair >> 4);
  };
  memset(base, 0, _bufferSize);
  for (uint32_t p = 0; p < pixels; ++p) {
    if (uc8179_gray16::kPaths[levelAt(p)].whiteBase) base[p >> 3] |= static_cast<uint8_t>(0x80 >> (p & 7));
  }
  display(bus, base, nullptr, RefreshMode::Full, false);
  for (int pass = 0; pass < 2; ++pass) {
    memset(red, 0, _bufferSize);
    memset(bw, 0, _bufferSize);
    for (uint32_t p = 0; p < pixels; ++p) {
      const uc8179_gray16::Path& path = uc8179_gray16::kPaths[levelAt(p)];
      const uint8_t code = pass == 0 ? path.pass1 : path.pass2;  // DTM1 * 2 + DTM2
      const auto bit = static_cast<uint8_t>(0x80 >> (p & 7));
      if (code & 2) red[p >> 3] |= bit;
      if (code & 1) bw[p >> 3] |= bit;
    }
    if (pass == 0) {
      runTableFrame(bus, bw, red, uc8179_gray16::kPass1Tables, uc8179_gray16::kPass1Registers,
                    sizeof(uc8179_gray16::kPass1Registers));
    } else {
      runTableFrame(bus, bw, red, uc8179_gray16::kPass2Tables, uc8179_gray16::kPass2Registers,
                    sizeof(uc8179_gray16::kPass2Registers));
    }
  }
  heap_caps_free(planes);
  return true;
}

void Uc8179Driver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  bus.waitBusy(" 8179_gray_cleanup");
  _absoluteInput = false;
  _directGrayPass = false;
  _directGrayPlanes = 0;
  _grayBaseValid = false;
  _absoluteGrayPlanes = false;
  if (_directGrayConfigured) {
    _needFullClear = true;
    _oldPlaneValid = false;
    _bwPlanesSynced = false;
    return;
  }
  if (!bw) {
    // No baseline provided — fall back to a full flash on the next B/W refresh.
    _needFullClear = true;
    _oldPlaneValid = false;
    return;
  }
  if (_bwPlanesSynced && _oldPlaneValid) return;
  // Compatibility fallback when no PSRAM base snapshot was available. Stock
  // restores both planes, not only DTM1.
  streamPlane(bus, CMD_DTM1, bw);
  streamPlane(bus, CMD_DTM2, bw);
  _oldPlaneValid = true;
  _bwPlanesSynced = true;
  // RAM restoration does not cancel a requested physical clean.
}

// Per-board config injection, same idiom as the other drivers: define
// `const Uc8179Config& yourConfig();` in namespace freeink and build with
// -DFREEINK_UC8179_CONFIG=yourConfig.
#ifdef FREEINK_UC8179_CONFIG
const Uc8179Config& FREEINK_UC8179_CONFIG();
static const Uc8179Config& uc8179ActiveConfig() { return FREEINK_UC8179_CONFIG(); }
#else
static const Uc8179Config& uc8179ActiveConfig() { return uc8179DefaultConfig(); }
#endif

PanelDriver& uc8179Driver() {
  static Uc8179Driver instance(uc8179ActiveConfig());
  return instance;
}

}  // namespace freeink
