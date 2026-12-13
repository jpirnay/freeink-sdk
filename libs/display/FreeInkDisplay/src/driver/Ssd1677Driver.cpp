#include "Ssd1677Driver.h"
#include "../lut/X4ProTextAaLuts.h"
#if __has_include(<esp_rom_sys.h>)
#include <esp_rom_sys.h>  // ROM printf reaches UART0 consoles (e.g. a USB-serial bridge) when Serial is native USB
#define EPD_LOG(...) esp_rom_printf(__VA_ARGS__)
#else
#define EPD_LOG(...) Serial.printf(__VA_ARGS__)
#endif

#include <BoardConfig.h>
#if __has_include(<driver/gpio.h>)
#include <driver/gpio.h>  // gpio_hold_dis (Picco/Sticky panel probe)
#endif
#if FREEINK_DEVICE_STICKY || FREEINK_DEVICE_X4
#include <SPI.h>  // hand the shared bus pins back after the Sticky panel probe or the X4's option read
#endif

#if FREEINK_DEVICE_PICCO
#include <esp_heap_caps.h>
#endif
#include <array>
#include <cstring>
#include <vector>

#include "../lut/Ssd1677Luts.h"

namespace freeink {
namespace {

// SSD1677 command set.
constexpr uint8_t CMD_SOFT_RESET = 0x12;
constexpr uint8_t CMD_BOOSTER_SOFT_START = 0x0C;
constexpr uint8_t CMD_DRIVER_OUTPUT_CONTROL = 0x01;
constexpr uint8_t CMD_BORDER_WAVEFORM = 0x3C;
constexpr uint8_t CMD_TEMP_SENSOR_CONTROL = 0x18;
constexpr uint8_t CMD_DATA_ENTRY_MODE = 0x11;
constexpr uint8_t CMD_SET_RAM_X_RANGE = 0x44;
constexpr uint8_t CMD_SET_RAM_Y_RANGE = 0x45;
constexpr uint8_t CMD_SET_RAM_X_COUNTER = 0x4E;
constexpr uint8_t CMD_SET_RAM_Y_COUNTER = 0x4F;
constexpr uint8_t CMD_WRITE_RAM_BW = 0x24;
constexpr uint8_t CMD_WRITE_RAM_RED = 0x26;
// The sheet names these two both ways round (P 34-35/47 vs the flow on P 41/47); both get the same value here.
constexpr uint8_t CMD_AUTO_WRITE_BW_RAM = 0x46;
constexpr uint8_t CMD_AUTO_WRITE_RED_RAM = 0x47;
constexpr uint8_t CMD_DISPLAY_UPDATE_CTRL1 = 0x21;
constexpr uint8_t CMD_DISPLAY_UPDATE_CTRL2 = 0x22;
constexpr uint8_t CMD_MASTER_ACTIVATION = 0x20;
constexpr uint8_t CTRL1_NORMAL = 0x00;
constexpr uint8_t CTRL1_BYPASS_RED = 0x40;
constexpr uint8_t CMD_WRITE_LUT = 0x32;
constexpr uint8_t CMD_GATE_VOLTAGE = 0x03;
constexpr uint8_t CMD_SOURCE_VOLTAGE = 0x04;
constexpr uint8_t CMD_WRITE_VCOM = 0x2C;
constexpr uint8_t CMD_WRITE_TEMP = 0x1A;
constexpr uint8_t CMD_DEEP_SLEEP = 0x10;
constexpr uint8_t CMD_READ_DISPLAY_OPTION = 0x2D;   // 11 bytes: A, the VCOM register, then 0x37's B..J (P 30/47)
constexpr uint8_t CMD_WRITE_DISPLAY_OPTION = 0x37;  // 10 bytes: A..J (P 32/47)
constexpr uint8_t DISPLAY_OPTION_LEN = 11;
constexpr uint8_t OPTION_F = 6;                     // 0x37 byte F in the 0x2D reply
constexpr uint8_t OPTION_F_RAM_PING_PONG = 0x40;    // F[6]: RAM ping-pong for display mode 2
#if FREEINK_PLANE_DIAGNOSTICS || FREEINK_DEVICE_X4
constexpr uint8_t CMD_READ_RAM = 0x27;         // the first byte read is a dummy
constexpr uint8_t CMD_READ_RAM_OPTION = 0x41;  // A[0]: 0 reads the BW RAM (0x24), 1 the RED RAM (0x26)
#endif
#if FREEINK_DEVICE_X4
// The ping-pong check's row reads: SCL at 250 kHz, half the diagnostics' plane rate, about 3 ms a row of the X4.
constexpr uint8_t PROBE_HALF_PERIOD_US = 2;

// 0x37's record from a 0x2D read: A, then B..J (the read's second byte is the VCOM register, 0x2C, which 0x37 does
// not carry), with ping-pong as asked and every other bit as read.
void displayOptionRecord(const uint8_t* options, bool pingPong, uint8_t* record) {
  record[0] = options[0];
  memcpy(record + 1, options + 2, DISPLAY_OPTION_LEN - 2);
  if (pingPong)
    record[OPTION_F - 1] |= OPTION_F_RAM_PING_PONG;
  else
    record[OPTION_F - 1] &= static_cast<uint8_t>(~OPTION_F_RAM_PING_PONG);
}
#endif

constexpr uint8_t DRIVER_OUTPUT_SCAN = 0x02;  // SM=1 (no odd/even split; SM=0 interlaces, P 36/47), TB=0
constexpr uint8_t SCAN_TB_FLIP = 0x01;        // OR into the scan byte for mirrorY

// One-pass text composed by the host: kX4ProTextSsd1677 (from the X4 Pro's firmware) with LUT rows 1 and 3
// exchanged. The row is RED * 2 + BW, and here RED says rest or gray, BW the page: row 0 black (VSH1 17),
// row 1 to white (VSL 24), row 2 gray (VSL 6, VSH1 4), row 3 white that stays white (a VSL 2 nudge, as the
// X4 Pro's hold).
constexpr std::array<uint8_t, sizeof(kX4ProTextSsd1677)> textOnePassLut() {
  std::array<uint8_t, sizeof(kX4ProTextSsd1677)> lut{};
  for (size_t i = 0; i < lut.size(); i++) lut[i] = kX4ProTextSsd1677[i];
  constexpr size_t kRowBytes = 10;  // one voltage-select row
  for (size_t i = 0; i < kRowBytes; i++) {
    lut[1 * kRowBytes + i] = kX4ProTextSsd1677[3 * kRowBytes + i];
    lut[3 * kRowBytes + i] = kX4ProTextSsd1677[1 * kRowBytes + i];
  }
  return lut;
}
constexpr auto kTextOnePass = textOnePassLut();

}  // namespace

const Ssd1677Config& ssd1677DefaultConfig() {
  // Xteink X4 / GDEQ0426T82 defaults. The stock X4 paths and the X4 Pro 7.4.4
  // SSD1677 firmware use absolute sequences rather than incremental 0x1C:
  // INIT:  0C=AE C7 C3 C0 80, 3C=80
  // FULL:  3C=C0, 22=F7, 20, ~1800 ms
  // HALF:  3C=C0, 1A=5A, 22=D7, 20
  // PART:  3C=C0, 22=FC, 20, ~500 ms
  // Keep those as the default X4 path; weaker partial selection shows heavy
  // ghosting on some panels.
  static const Ssd1677Config cfg = {
      {0xAE, 0xC7, 0xC3, 0xC0, 0x80},  // booster soft-start
      DRIVER_OUTPUT_SCAN,
      0x80,  // borderWaveformInit: stock X4 init border
      0x5A,  // HALF refresh: a forced 90 C (0x5A0 / 16, P 18/47)
      lut_grayscale,
      0xF7,  // fullSeqOverride: stock X4 full update sequence
      0xFC,  // fastSeqOverride: stock X4 partial update sequence
      0xD7,  // halfSeqOverride: stock X4 warmed/full-clean update sequence
      0xC0,  // borderWaveformFull: stock X4 border
      0xC0,  // borderWaveformFast: stock X4 border
      0xC0,  // borderWaveformHalf: stock X4 border
      0xC0,  // borderWaveformGray: written explicitly with the external AA LUT (vendor
             // reference stage 2); same value the B/W paths leave in the register, so
             // the wire state is unchanged — just no longer relying on carry-over
      false, // grayPowerUpFirst
      true,  // absoluteGrayscale: verified X4 factory LUT
  };
  return cfg;
}

#if FREEINK_DEVICE_ONEPAGE
// Osptek EPD0426A02 reference: Level 2 booster and temperature-loaded partial updates.
static const Ssd1677Config& ssd1677OnePageConfig() {
  static const Ssd1677Config cfg = [] {
    Ssd1677Config config = {{0xAE, 0xC7, 0xC3, 0xC0, 0x80}, DRIVER_OUTPUT_SCAN, 0x01, 0x5A, lut_grayscale};
    config.fastSeqOverride = 0xFC;
    config.absoluteGrayscale = true;
    config.initialHalfRefresh = true;
    return config;
  }();
  return cfg;
}
#endif

// Seeed Sticky. Same SSD1677 controller, resolution, and RAM polarity as the X4
// (Seeed's driver uses "1bpp MSB, 0xFF=white", bit1=white — identical to the SDK
// framebuffer). The one real difference is the waveform: the X4's fast update
// sequence (0x1C) does NOT select this panel's partial/DU waveform — it runs the
// full OTP waveform every refresh (~1.7s, UI unusably slow). Seeed's own SSD1677
// driver uses 0x22 = 0xF7 (full) / 0xFF (partial); those load temperature and
// select the DU waveform. Supplied here as per-board sequences — tune here
// (booster, LUTs, sequences), never in the driver body.
static const Ssd1677Config& ssd1677StickyConfig() {
  static const Ssd1677Config cfg = {
      {0xAE, 0xC7, 0xC3, 0xC0, 0x80},  // booster soft-start (matches Seeed's panel driver)
      DRIVER_OUTPUT_SCAN,
      0x01,  // borderWaveformInit: vendor FULL/partial-clear border
      0x5A,  // halfRefreshTemp (unused once fullSeqOverride loads temperature itself)
      lut_grayscale_sticky,  // own copy: voltage tail is per-module, tune there
                             // (see Ssd1677Luts.h), never in the shared X4 LUT
      0xF7,  // fullSeqOverride: vendor FULL update sequence
      0xFF,  // fastSeqOverride: vendor PARTIAL/DU update sequence (the actual fast path)
      0x00,  // halfSeqOverride: use fullSeqOverride
      0x01,  // borderWaveformFull: vendor FULL/partial-clear border
      0x80,  // borderWaveformFast: vendor PARTIAL/DU border (stops the dark edge ring)
      0x00,  // borderWaveformHalf: use borderWaveformFull
      0x80,  // borderWaveformGray: hold at VCOM; follow-LUT (0x01) drives the border
             // black under the grayscale LUT (black frame on every AA/cover refresh)
      true,  // grayPowerUpFirst: vendor sequences power down after every refresh, so
             // settle the rails before the short gray LUT phases (see Ssd1677Config)
      true,  // absoluteGrayscale
  };
  return cfg;
}

// The Sticky itself adds the one-pass reader text table. Boards that borrow the
// config above (Waveshare 3.97, unrecognized Picco panels) keep the overlay.
static const Ssd1677Config& ssd1677StickyTextConfig() {
  static const Ssd1677Config cfg = [] {
    Ssd1677Config c = ssd1677StickyConfig();
    c.textAaLut = lut_sticky_text;
    return c;
  }();
  return cfg;
}

#if FREEINK_DEVICE_METALIO_EINK4
// GDEM0397T81 settings from metalio-hw-test. B/W refreshes use its OTP waveforms
// via the vendor 0x22 sequence values; the vendor's separately supplied partial
// LUT is unusable (113 initializers for a 112-byte array), so grayscale/AA uses
// the X4 waveforms instead — same SSD1677 controller and 800x480 geometry, and
// the external-LUT path never touches OTP. Both LUTs are the Metalio forks with
// the per-module voltage tail (VSH1 bumped for darker dark tones — see
// Ssd1677Luts.h). borderWaveformGray matches the X4's 0xC0 written alongside
// that LUT.
static const Ssd1677Config& ssd1677MetalioConfig() {
  static const Ssd1677Config cfg = {
      {0xAE, 0xC7, 0xC3, 0xC0, 0x80}, 0x02, 0x01, 0x6A, lut_grayscale_metalio,
      0xF7, 0xFC, 0xD7, 0x01, 0x80, 0x01, 0xC0, false, true, true, true, true, true,
      lut_factory_quality_metalio, lut_fast_metalio, nullptr, nullptr, true};
  return cfg;
}
#endif

#if FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY
// Stock ID read: reset, then the ID command with SDA released for a half-duplex
// read, bit-banged at ~100 kHz. Reset timing is per board (stock values).
static void epdReadId3Wire(uint8_t cmdByte, uint8_t* id, uint8_t n, uint16_t rstLowMs, uint16_t settleMs) {
  const auto& d = BoardConfig::ACTIVE.display;
  // The deep-sleep path latches the display pins (RESET) with gpio_hold_en; a held
  // pad ignores writes, so after a wake the reset pulse would never reach the panel.
  for (const int8_t pin : {d.cs, d.dc, d.sclk, d.mosi, d.rst, d.busy, d.powerEnable}) {
    if (pin >= 0) gpio_hold_dis(static_cast<gpio_num_t>(pin));
  }
  if (d.powerEnable >= 0 && digitalRead(d.powerEnable) != HIGH) {  // the panel must be powered to answer
    pinMode(d.powerEnable, OUTPUT);
    digitalWrite(d.powerEnable, HIGH);
    delay(50);
  }
  pinMode(d.cs, OUTPUT);
  digitalWrite(d.cs, HIGH);
  pinMode(d.dc, OUTPUT);
  digitalWrite(d.dc, HIGH);
  pinMode(d.sclk, OUTPUT);
  digitalWrite(d.sclk, LOW);
  pinMode(d.mosi, OUTPUT);
  pinMode(d.busy, INPUT_PULLUP);
  pinMode(d.rst, OUTPUT);
  digitalWrite(d.rst, LOW);
  delay(rstLowMs);
  digitalWrite(d.rst, HIGH);
  delay(settleMs);

  const auto clockPulse = [&] {
    digitalWrite(d.sclk, HIGH);
    delayMicroseconds(5);
    digitalWrite(d.sclk, LOW);
    delayMicroseconds(5);
  };
  digitalWrite(d.cs, LOW);
  digitalWrite(d.dc, LOW);
  delayMicroseconds(5);
  for (uint8_t cmd = cmdByte, i = 0; i < 8; i++, cmd <<= 1) {
    digitalWrite(d.mosi, (cmd & 0x80) ? HIGH : LOW);
    clockPulse();
  }
  pinMode(d.mosi, INPUT_PULLUP);
  digitalWrite(d.dc, HIGH);
  delayMicroseconds(5);
  for (uint8_t k = 0; k < n; k++) {
    uint8_t b = 0;
    for (uint8_t i = 0; i < 8; i++) {
      b = static_cast<uint8_t>((b << 1) | (digitalRead(d.mosi) == HIGH ? 1 : 0));
      clockPulse();
    }
    id[k] = b;
  }
  digitalWrite(d.cs, HIGH);
  pinMode(d.mosi, OUTPUT);
}
#endif

#if FREEINK_DEVICE_STICKY
// Newer Sticky units carry an SSD2677 (UltraChip-style command set, see
// Ssd2677Driver) in place of the SSD1677. Stock v1.2.0 tells them apart by CMD
// 0x70: an SSD2677 answers 0x07 first (read half-duplex on SDA after a 20 ms /
// 10 ms reset); anything else is the SSD1677. The BUSY line also differs once
// the controller is idle after reset: SSD1677 BUSY is active-high (idle low),
// SSD2677 BUSY active-low (idle high), so an idle-high BUSY also selects the
// SSD2677 when the 0x70 reply is not conclusive. Cached. The display shares its
// SPI bus with the SD card, so a bus SPI already runs is restarted afterwards.
bool stickyHasSsd2677() {
  static int8_t cached = -1;
  if (cached >= 0) return cached == 1;
  uint8_t rev = 0;
  epdReadId3Wire(0x70, &rev, 1, 20, 10);
  delay(30);  // let either controller finish its post-reset busy phase
  const bool busyHigh = digitalRead(BoardConfig::ACTIVE.display.busy) == HIGH;
  cached = (rev == 0x07 || busyHigh) ? 1 : 0;
  // Turning the shared pins into GPIOs detached them from the SPI bus the SD card
  // already started (the pin manager may stop the bus). Restart it on the same
  // pins so both the SD card and the display driver find it working.
  if (SPI.bus()) {
    const auto& b = BoardConfig::ACTIVE;
    const int8_t ss = SPI.pinSS();
    SPI.end();
    SPI.begin(b.display.sclk, b.sd.miso, b.display.mosi, ss);  // the shared bus: display SCLK/MOSI, SD MISO
  }

  // Logged unconditionally: a wrong pick stalls in BUSY waits, so this line
  // must get out first.
  EPD_LOG("[%u] [EPD] Sticky CMD 0x70 reply %02X, BUSY idle %s: %s\n", static_cast<unsigned>(millis()), rev,
          busyHigh ? "high" : "low", cached ? "SSD2677" : "SSD1677");
  return cached == 1;
}
#endif

#if FREEINK_DEVICE_PICCO
// Onyx Picco / BOOX Tiles. Retail units carry one of three SSD1677 panels, told
// apart (as the stock firmware does) by the 10-byte user ID from CMD 0x2E:
//   YRD0426   CA FE 00 16 77 02 10 01 00 91, or 00 AF 00 01 AA 09 12 20 69 00
//   DEPG0397  any other ID starting CA FE 00 16 77
//   OPM040B3  "W040B3"
// None of those -> the stock SSD2677 path, SE0400NQW47 (see Ssd2677Driver).
// BOOX 2959 supplies panel-specific UI, reader, and grayscale waveforms.
// DEPG0397 uses its own stock B/W, image, and AA tables.

static uint8_t piccoClassify(const uint8_t id[10]) {
  static const uint8_t yrdA[10] = {0xCA, 0xFE, 0x00, 0x16, 0x77, 0x02, 0x10, 0x01, 0x00, 0x91};
  static const uint8_t yrdB[10] = {0x00, 0xAF, 0x00, 0x01, 0xAA, 0x09, 0x12, 0x20, 0x69, 0x00};
  static const uint8_t opm[10] = {'W', '0', '4', '0', 'B', '3', 0, 0, 0, 0};
  if (memcmp(id, yrdA, 10) == 0 || memcmp(id, yrdB, 10) == 0) return PiccoYrd0426;
  if (memcmp(id, yrdA, 5) == 0) return PiccoDepg0397;
  if (memcmp(id, opm, 10) == 0) return PiccoOpm040b3;
  return PiccoUnknown;
}

static Ssd1677Config piccoConfig(uint8_t border, const unsigned char* fast, const unsigned char* full) {
  Ssd1677Config c = {{0xAE, 0xC7, 0xC3, 0xC0, 0x80}, DRIVER_OUTPUT_SCAN, border, 0x5A, lut_grayscale_sticky,
                     0xF7, 0xDF, 0xD7};
  c.piccoWaveforms = true;
  c.grayPowerUpFirst = true;
  c.borderWaveformGray = 0x80;
  c.absoluteGrayscale = true;
  c.fastLut = fast;
  c.fullLut = full;
  c.halfLut = full;
  return c;
}

const char* piccoPanelName() {
  static const char* const names[] = {nullptr, "YRD0426", "DEPG0397", "OPM040B3", "SE0400NQW47"};
  const uint8_t panel = BoardConfig::ACTIVE.displayControllerVariant;
  return panel < sizeof(names) / sizeof(names[0]) ? names[panel] : nullptr;
}

uint8_t piccoProbePanel() {
  static bool probed = false;
  if (probed) return BoardConfig::ACTIVE.displayControllerVariant;
  probed = true;
  uint8_t id[10] = {};
  epdReadId3Wire(0x2E, id, 10, 10, 40);
  uint8_t panel = piccoClassify(id);
  if (panel == PiccoUnknown) {
    // Stock falls back to its SSD2677 driver, which identifies SE0400NQW47 by
    // the 3-byte CMD 0x70 reply 07 01 01.
    uint8_t rev[3] = {};
    epdReadId3Wire(0x70, rev, 3, 10, 40);
    if (rev[0] == 0x07 && rev[1] == 0x01 && rev[2] == 0x01) panel = PiccoSe0400nqw47;
    if (Serial) Serial.printf("[%lu] [EPD] Picco CMD 0x70 reply %02X %02X %02X\n", millis(), rev[0], rev[1], rev[2]);
  }
  BoardConfig::ACTIVE.displayControllerVariant = panel;
  if (Serial) {
    const char* name = piccoPanelName();
    Serial.printf("[%lu] [EPD] Picco panel %s, ID %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n", millis(),
                  name ? name : "unknown", id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7], id[8], id[9]);
  }
  return panel;
}

static Ssd1677Config piccoStockConfig(uint8_t border, const unsigned char* image) {
  Ssd1677Config c = piccoConfig(border, lut_picco_fast, nullptr);
  c.piccoStockGrayscale = true;
  c.grayLut = lut_picco_yrd_opm_gray;
  c.factoryGrayLut = image;
  c.fastSeqOverride = 0xDC;
  return c;
}

static const Ssd1677Config& ssd1677PiccoConfig() {
  // YRD/OPM use external mode 3 for UI and OTP mode 2 for reading.
  static const Ssd1677Config yrd = piccoStockConfig(0x01, nullptr);
  static const Ssd1677Config depg = [] {
    Ssd1677Config c = piccoConfig(0x01, lut_picco_depg_custom_fast, lut_picco_depg_full);
    c.piccoStockGrayscale = true;
    c.grayLut = lut_grayscale_sticky;
    c.factoryGrayLut = lut_picco_depg_image;
    c.readerFastLut = lut_picco_depg_custom_fast;  // same drive for UI and book pages
    c.textAaLut = lut_picco_depg_text;
    c.fastSeqOverride = 0xDC;                      // UI: stock mode 3 keeps the rails on
    return c;
  }();
  static const Ssd1677Config opm = piccoStockConfig(0x03, lut_picco_opm_image);

  switch (piccoProbePanel()) {
    case PiccoYrd0426: return yrd;
    case PiccoDepg0397: return depg;
    case PiccoOpm040b3: return opm;
    default: return ssd1677StickyConfig();  // unrecognized ID: previous generic config
  }
}
#endif

// ── Reusable per-board waveform shortcuts ────────────────────────────────────
// Opt-in optimizations a board can layer onto a base Ssd1677Config when its
// specific panel is known to tolerate them. Each is a pure copy-and-tweak so a
// board picks only the shortcuts it has validated — apply like:
//   static const Ssd1677Config cfg = fastDuRefreshShortcut(ssd1677DefaultConfig());
// and add a `case Board::Xxx:` in ssd1677ActiveConfig() returning it.

// Fast-DU refresh shortcut (~77 ms/refresh). A fast BW refresh uses the
// incremental CTRL2=0x1C differential-update path (load LUT + display) instead
// of a 0xFC-style vendor sequence that also reloads temperature and re-cycles
// clock/analog on every refresh. SAFE ONLY on panels that honor 0x1C as a true
// partial update; on panels where 0x1C silently promotes to the FULL waveform
// this is a big regression, so leave fastSeqOverride != 0 there. Validated on
// the Xteink X4 (the CrossPoint community-sdk drives that exact panel with 0x1C).
static Ssd1677Config fastDuRefreshShortcut(Ssd1677Config base) {
  base.fastSeqOverride = 0;  // 0 -> incremental CTRL2=0x1C DU path
  return base;
}

// Xteink X4 with the fast-DU shortcut — OPT-IN via -DFREEINK_X4_FAST_DU_SHORTCUT.
// The X4 default stays the stock 0xFC absolute partial sequence: the 0x1C path
// skips the per-refresh temperature load and power sequencing, which is the
// community-sdk behavior the stock-parity work moved away from after ghosting /
// blotching reports on some panels ("weaker partial selection shows heavy
// ghosting", see ssd1677DefaultConfig). Enable the flag only after validating
// long reading sessions across temperatures on your panel (~85 ms/refresh win).
// A d2-class board that shares this panel can reuse ssd1677X4Config() or build
// its own base and layer the same shortcut(s).
#ifdef FREEINK_X4_FAST_DU_SHORTCUT
static const Ssd1677Config& ssd1677X4Config() {
  static const Ssd1677Config cfg = fastDuRefreshShortcut(ssd1677DefaultConfig());
  return cfg;
}
#endif

// Xteink X4 Pro with the fast-DU shortcut — OPT-IN via
// -DFREEINK_X4PRO_FAST_DU_SHORTCUT. The X4 Pro paints on the stock X4 config
// (same GDEQ0426T82 panel class — see ssd1677ActiveConfig), so the same
// ~85 ms/refresh win applies, and so does the same panel-variance caveat: 0x1C
// skips the per-refresh temperature load and power sequencing, and artifacts
// tend to appear only over long sessions and across temperature. Enable only
// after validating on your unit. SSD1677-batch units only — UC8179/UC8279
// batches select a different driver and never reach this config.
#ifdef FREEINK_X4PRO_FAST_DU_SHORTCUT
static const Ssd1677Config& ssd1677X4ProConfig() {
  static const Ssd1677Config cfg = fastDuRefreshShortcut(ssd1677DefaultConfig());
  return cfg;
}
#endif

bool Ssd1677Driver::grayscaleWhileInverted() const {
  // DEPG's AA pass produces a visible brightness pulse on dark pages.
  return _cfg.piccoWaveforms && _cfg.fastLut != lut_picco_depg_custom_fast;
}

Ssd1677Driver::Ssd1677Driver(const Ssd1677Config& cfg)
    : _cfg(cfg),
      _w(BoardConfig::ACTIVE.displayWidth),
      _h(BoardConfig::ACTIVE.displayHeight),
      _wb(BoardConfig::ACTIVE.displayWidth / 8),
      _bufferSize(static_cast<uint32_t>(BoardConfig::ACTIVE.displayWidth / 8) * BoardConfig::ACTIVE.displayHeight),
      _mirrorX(BoardConfig::ACTIVE.orientation.mirrorX),
#if defined(FREEINK_DISPLAY_FLIPPED) || defined(FLIPPED)
      _mirrorY(true) {}  // FREEINK_DISPLAY_FLIPPED maps to mirrorY
#else
      _mirrorY(BoardConfig::ACTIVE.orientation.mirrorY) {}
#endif

uint32_t Ssd1677Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 20000000;
}

PanelGeometry Ssd1677Driver::geometry() const { return {_w, _h, _wb, _bufferSize}; }

void Ssd1677Driver::begin(EpdBus& bus) {
  _textLut = _cfg.textAaLut;
  if (!_textLut && (BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4Pro || BoardConfig::isX4Classic()))
    _textLut = kX4ProTextSsd1677;
  _textAa.allocate(_textLut != nullptr, _wb, _h);
  _textAa.setHoldGray(BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4Pro || BoardConfig::isX4Classic());
  bus.reset();
  initController(bus);
  _pingPongCheck = PingPongCheck::Pending;  // a reset may have changed what the controller does
  _probeCount = 0;
  enableRamPingPong(bus);
#if FREEINK_DEVICE_PICCO
  if (_cfg.piccoWaveforms) {
    if (!_piccoOld)
      _piccoOld = static_cast<uint8_t*>(heap_caps_malloc(_bufferSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!_piccoGrayMask)
      _piccoGrayMask = static_cast<uint8_t*>(heap_caps_malloc(_bufferSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (_piccoOld) memset(_piccoOld, 0xFF, _bufferSize);
    _piccoGrayPending = false;
  }
#endif
}

void Ssd1677Driver::initController(EpdBus& bus) {
  _piccoAbsoluteRetained = false;
  _earlyPowerOn = false;
  _textAaRestoreOwed = false;
  constexpr uint8_t TEMP_SENSOR_INTERNAL = 0x80;

  bus.cmd(CMD_SOFT_RESET);
  // The X4 Pro production sequence requires a fixed 10 ms settle after
  // SWRESET. Active-high BUSY may not have asserted by the first GPIO sample,
  // so waitBusy() alone is not a substitute for this delay.
  delay(10);
  bus.waitBusy(" CMD_SOFT_RESET");

  if (_cfg.piccoWaveforms) {
    // BOOX 2959 uses the same init bytes for YRD/DEPG; OPM has its own startup paint.
    struct StockInit { uint8_t command, size, data[5]; };
    static const StockInit init[] = {
        {0x01, 3, {0x01, 0x8F, 0x02}}, {0x11, 1, {0x01}},
        {0x44, 4, {0x00, 0x00, 0x03, 0x1F}}, {0x45, 4, {0x01, 0x8F, 0x00, 0x00}},
        {0x4E, 2, {0x00, 0x00}}, {0x4F, 2, {0x01, 0x8F}},
        {0x3C, 1, {0x01}}, {0x21, 2, {0x00, 0x00}},
        {0x0C, 5, {0xAE, 0xC7, 0xC3, 0xC0, 0x80}}, {0x18, 1, {0x80}},
    };
    static const StockInit opmInit[] = {
        {0x01, 3, {0xDF, 0x01, 0x02}}, {0x11, 1, {0x00}},
        {0x44, 4, {0x1F, 0x03, 0x00, 0x00}}, {0x45, 4, {0xDF, 0x01, 0x00, 0x00}},
        {0x18, 1, {0x80}}, {0x0C, 5, {0xAE, 0xC7, 0xC3, 0xC0, 0x80}},
        {0x22, 1, {0xF7}}, {0x3C, 1, {0x03}}, {0x46, 1, {0xE7}},
    };
    const bool opm = _cfg.factoryGrayLut == lut_picco_opm_image;
    const auto* entries = opm ? opmInit : init;
    const unsigned count = opm ? 9 : 10;
    for (unsigned i = 0; i < count; ++i) {
      const auto& entry = entries[i];
      bus.cmd(entry.command);
      bus.data(entry.data, entry.size);
    }
    _isScreenOn = false;
    _needsInitialFull = !opm;
    if (opm) {
      bus.waitBusy("Picco OPM auto fill");
      setRamArea(bus, 0, 0, _w, _h);
      bus.fillPlane(CMD_WRITE_RAM_BW, 0xFF, _h, _wb);
      bus.cmd(CMD_MASTER_ACTIVATION);
      bus.waitRefreshComplete("Picco OPM initial white");
      bus.cmd(CMD_BORDER_WAVEFORM);
      bus.data(0x80);
    }
    return;
  }

  bus.cmd(CMD_TEMP_SENSOR_CONTROL);
  bus.data(TEMP_SENSOR_INTERNAL);

  // Booster soft-start (device-tunable via config).
  bus.cmd(CMD_BOOSTER_SOFT_START);
  for (uint8_t b : _cfg.booster) {
    bus.data(b);
  }

  // Driver output control: display height + scan direction. mirrorY flips the
  // gate scan order (TB bit) for an upside-down mount.
  bus.cmd(CMD_DRIVER_OUTPUT_CONTROL);
#if FREEINK_DEVICE_PICCO
  const bool stockGateOutput = _cfg.piccoWaveforms &&
      (BoardConfig::ACTIVE.displayControllerVariant == PiccoDepg0397 ||
       BoardConfig::ACTIVE.displayControllerVariant == PiccoYrd0426);
  // BOOX 2959 sends these bytes verbatim for DEPG0397/YRD0426.
  bus.data(stockGateOutput ? 0x01 : (_h - 1) % 256);
  bus.data(stockGateOutput ? 0x8F : (_h - 1) / 256);
#else
  bus.data((_h - 1) % 256);
  bus.data((_h - 1) / 256);
#endif
  bus.data(_mirrorY ? (_cfg.driverOutputScan | SCAN_TB_FLIP) : _cfg.driverOutputScan);

  bus.cmd(CMD_BORDER_WAVEFORM);
  bus.data(_cfg.borderWaveformInit);

  setRamArea(bus, 0, 0, _w, _h);

  bus.cmd(CMD_AUTO_WRITE_BW_RAM);
  bus.data(0xF7);
  bus.waitBusy(" CMD_AUTO_WRITE_BW_RAM");

  bus.cmd(CMD_AUTO_WRITE_RED_RAM);
  bus.data(0xF7);
  bus.waitBusy(" CMD_AUTO_WRITE_RED_RAM");

  _isScreenOn = false;
  // Override boards can't use _isScreenOn to detect a cold start (their fast
  // sequence powers down after every page), so arm an explicit one-shot full
  // refresh for the first paint — it clears the boot screen and seeds the baseline.
  _needsInitialFull = (_cfg.fullSeqOverride != 0 || _cfg.initialHalfRefresh);
}

void Ssd1677Driver::setRamArea(EpdBus& bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  // Data-entry bit0 = X direction (1=increment, 0=decrement); bit1 = Y (0=dec).
  // Default is X-increment, Y-decrement. mirrorX reverses the column direction so
  // the controller fills RAM right-to-left, completing a horizontal flip (and,
  // with mirrorY's gate-scan flip, a full 180°). Every RAM write routes through
  // here, so this one branch mirrors the BW, grayscale-strip, and window paths.
  const uint8_t dataEntry = _mirrorX ? 0x00 : 0x01;  // X dec : X inc (Y dec)
  const uint16_t xLo = x, xHi = x + w - 1;
  const uint16_t xStart = _mirrorX ? xHi : xLo;  // counter origin follows X dir
  const uint16_t xEnd = _mirrorX ? xLo : xHi;

  // Gates are physically reversed on this panel.
  y = _h - y - h;

  bus.cmd(CMD_DATA_ENTRY_MODE);
  bus.data(dataEntry);

  bus.cmd(CMD_SET_RAM_X_RANGE);
  bus.data(xStart % 256);
  bus.data(xStart / 256);
  bus.data(xEnd % 256);
  bus.data(xEnd / 256);

  bus.cmd(CMD_SET_RAM_Y_RANGE);
  bus.data((y + h - 1) % 256);
  bus.data((y + h - 1) / 256);
  bus.data(y % 256);
  bus.data(y / 256);

  bus.cmd(CMD_SET_RAM_X_COUNTER);
  bus.data(xStart % 256);
  bus.data(xStart / 256);

  bus.cmd(CMD_SET_RAM_Y_COUNTER);
  bus.data((y + h - 1) % 256);
  bus.data((y + h - 1) / 256);
}

void Ssd1677Driver::writeRam(EpdBus& bus, uint8_t ramCmd, const uint8_t* data, uint32_t size) {
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  uint32_t zeros = 0, ones = 0;
  for (uint32_t i = 0; i < size; ++i) {
    zeros += data[i] == 0x00;
    ones += data[i] == 0xFF;
  }
  EPD_LOG("[SSD1677] RAM 0x%02x %u B: 00=%u FF=%u first=%02x mid=%02x src=%s\n", ramCmd, (unsigned)size,
                 (unsigned)zeros, (unsigned)ones, data[0], data[size / 2],
                 data == _piccoOld ? "piccoOld" : "facade");
#endif
  bus.cmd(ramCmd);
  bus.data(data, static_cast<uint16_t>(size));
}

void Ssd1677Driver::refresh(EpdBus& bus, RefreshMode mode, bool turnOff, bool async, bool grayRecovery) {
  _pendingPowerOff = false;
  const bool earlyPowerOn = _earlyPowerOn;
  _earlyPowerOn = false;
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  const uint32_t dbgStart = millis();
  const char* dbgMode = (mode == RefreshMode::Full) ? "FULL" : (mode == RefreshMode::Half) ? "HALF" : "FAST";
#endif
  bus.cmd(CMD_DISPLAY_UPDATE_CTRL1);
  bus.data((mode == RefreshMode::Fast || _fullFromPrevious) ? CTRL1_NORMAL : CTRL1_BYPASS_RED);
  if (_cfg.writeSecondUpdateControlByte) bus.data(0x00);
  if (_cfg.restoreInternalTemperature && mode != RefreshMode::Half) {
    bus.cmd(CMD_TEMP_SENSOR_CONTROL);
    bus.data(0x80);
  }
  // Board B/W LUT for this mode: load it so the custom-LUT branch below activates
  // it without the OTP reload. Not while a grayscale LUT is already loaded.
  // The first refresh after a book page still erases reading-depth blacks, so it
  // keeps the reading waveform (reader menu, footnotes over a page).
  const bool reading = _readerRefresh || _afterReader;
  _afterReader = _readerRefresh;
  const unsigned char* fastLut = reading && (_cfg.readerFastLut || _cfg.piccoStockGrayscale)
                                     ? _cfg.readerFastLut : _cfg.fastLut;
  const unsigned char* modeLut = (mode == RefreshMode::Fast)   ? fastLut
                                 : (mode == RefreshMode::Half) ? _cfg.halfLut
                                                               : _cfg.fullLut;
  const bool boardLut = modeLut != nullptr && !_customLutActive;
  if (boardLut) {
    setCustomLut(bus, true, modeLut);
    if (mode == RefreshMode::Fast && _cfg.borderWaveformFast != 0) {
      bus.cmd(CMD_BORDER_WAVEFORM);
      bus.data(_cfg.borderWaveformFast);
    }
  }

  // Per-board absolute update sequence (vendor 0x22 values). When set, it selects
  // the panel's waveform directly — including load-temperature and the partial/DU
  // display mode — and self-cycles power. The X4's incremental bit assembly below
  // doesn't trigger some panels' DU waveform (they then run the full waveform on
  // every "fast" refresh); these values fix that. Skipped while a custom grayscale
  // LUT is active (that path needs the 0x0C sequence with the loaded LUT).
  const uint8_t fastSequence = reading && _cfg.piccoWaveforms ? 0xDF : _cfg.fastSeqOverride;
  const uint8_t seqOverride = (mode == RefreshMode::Fast) ? fastSequence
                              : (mode == RefreshMode::Half && _cfg.halfSeqOverride != 0)
                                  ? _cfg.halfSeqOverride
                                  : _cfg.fullSeqOverride;
  // Keep the established absolute-image recovery sequence, including rail enable.
  if (grayRecovery && boardLut && _cfg.borderWaveformGray != 0) {
    bus.cmd(CMD_BORDER_WAVEFORM);
    bus.data(_cfg.borderWaveformGray);
  }
  if (_cfg.piccoWaveforms && !grayRecovery && (!_customLutActive || boardLut)) {
    uint8_t ctrl2 = seqOverride;
    if (boardLut) ctrl2 &= static_cast<uint8_t>(~0x10);  // external LUT, no OTP reload
    if (mode == RefreshMode::Half) {
      bus.cmd(CMD_WRITE_TEMP);
      bus.data(_cfg.halfRefreshTemp);
    }
    // Stock clears shutdown bits when the caller retains power; mode 3 already has them clear.
    if (!turnOff) ctrl2 &= 0xFC;
    if (_isScreenOn) ctrl2 &= 0x3F;
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    bus.data(ctrl2);
    bus.cmd(CMD_MASTER_ACTIVATION);
    if (!async) bus.waitRefreshComplete("refresh");
    _isScreenOn = (ctrl2 & 0x03) == 0;
    if (boardLut) setCustomLut(bus, false, nullptr);
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
    esp_rom_printf("[SSD1677] %s refresh %ums (ctrl2=0x%x, picco)\n", dbgMode, (unsigned)(millis() - dbgStart), ctrl2);
#endif
    return;
  }
  if (seqOverride != 0 && !_customLutActive) {
    // Track the border waveform to the refresh mode (vendor parity): a partial/DU
    // (fast) refresh leaves the border driven dark if it keeps the full-refresh
    // border, producing a black ring around the page. 0 = leave the init value.
    const uint8_t border = (mode == RefreshMode::Fast) ? _cfg.borderWaveformFast
                           : (mode == RefreshMode::Half && _cfg.borderWaveformHalf != 0)
                               ? _cfg.borderWaveformHalf
                               : _cfg.borderWaveformFull;
    if (border != 0) {
      bus.cmd(CMD_BORDER_WAVEFORM);
      bus.data(border);
    }
    if (mode == RefreshMode::Half) {
      bus.cmd(CMD_WRITE_TEMP);
      bus.data(_cfg.halfRefreshTemp);
    }
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    // Rails raised by beginPowerOn(): the sequence without its CLOCK_ON|ANALOG_ON,
    // as the Picco's stock sequences run on powered rails.
    bus.data(earlyPowerOn ? static_cast<uint8_t>(seqOverride & 0x3F) : seqOverride);
    bus.cmd(CMD_MASTER_ACTIVATION);
    if (!async) bus.waitRefreshComplete("refresh");
    // Only sequences carrying the low two disable bits physically power down.
    // X4 Pro DU (0xFC) does not, so a turnOff request must run the documented
    // 0x3C=0x80, 0x22=0x03, 0x20 sequence after the waveform completes instead
    // of merely changing the software flag.
    const bool sequencePowersOff = (seqOverride & 0x03) != 0;
    _isScreenOn = !sequencePowersOff;
    if (turnOff && !sequencePowersOff) {
      // Defer until displayImpl/displayWindow has completed any post-refresh RAM
      // rewire. Async updates consume the same flag in displayFinish().
      _pendingPowerOff = true;
    }
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
    esp_rom_printf("[SSD1677] %s refresh %ums (ctrl2=0x%x, seq)\n", dbgMode, (unsigned)(millis() - dbgStart),
                   seqOverride);
#endif
    return;
  }

  if (boardLut && mode != RefreshMode::Fast) {
    // Board FULL/HALF LUT: clock/analog on + display mode 1 without the OTP LUT
    // load (0x10 clear); FULL loads the temperature (0xE4), HALF writes it (0xC4).
    uint8_t ctrl2 = 0xE4;
    if (mode == RefreshMode::Half) {
      bus.cmd(CMD_WRITE_TEMP);
      bus.data(_cfg.halfRefreshTemp);
      ctrl2 = 0xC4;
    }
    if (turnOff) ctrl2 |= 0x03;
    _isScreenOn = !turnOff;
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    bus.data(ctrl2);
    bus.cmd(CMD_MASTER_ACTIVATION);
    if (!async) bus.waitRefreshComplete("refresh");
    setCustomLut(bus, false, nullptr);
    return;
  }

  uint8_t displayMode = 0x00;
  if (!_isScreenOn) {
    _isScreenOn = true;
    displayMode |= 0xC0;  // CLOCK_ON | ANALOG_ON
  }
  if (turnOff) {
    _isScreenOn = false;
    displayMode |= 0x03;  // ANALOG_OFF_PHASE | CLOCK_OFF
  }

  if (mode == RefreshMode::Full) {
    displayMode |= 0x34;
  } else if (mode == RefreshMode::Half) {
    bus.cmd(CMD_WRITE_TEMP);
    bus.data(_cfg.halfRefreshTemp);
    displayMode |= 0xD4;
  } else if (_customLutActive) {
    // External-LUT (AA grayscale) activation is the absolute 0xCC sequence per the
    // vendor reference — clock/analog enable + display, WITHOUT the OTP LUT reload
    // (0x10 bit clear). The enable bits are a no-op when the rails are already up
    // (the usual X4 case, where stage 1 left them on), and required when they are
    // not, so 0xCC is correct in both states. The OEM AA path leaves power
    // enabled: only the low disable bits added for turnOff power it down.
    displayMode = 0xCC;
    if (turnOff) displayMode |= 0x03;
    _isScreenOn = !turnOff;
  } else {  // Fast
    displayMode |= 0x1C;
  }

  bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
  bus.data(displayMode);
  bus.cmd(CMD_MASTER_ACTIVATION);
  if (!async) bus.waitRefreshComplete("refresh");
  if (boardLut) setCustomLut(bus, false, nullptr);
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  // esp_rom_printf hits the always-on IDF console; Serial (HWCDC) drops on S3.
  esp_rom_printf("[SSD1677] %s refresh %ums (ctrl2=0x%x)\n", dbgMode, (unsigned)(millis() - dbgStart), displayMode);
#endif
}

void Ssd1677Driver::powerOn(EpdBus& bus) {
  if (_isScreenOn) return;
  bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
  bus.data(0xC0);  // CLOCK_ON | ANALOG_ON
  bus.cmd(CMD_MASTER_ACTIVATION);
  bus.waitBusy("gray power-on");
  _isScreenOn = true;
}

// The host's page turn: CLOCK_ON|ANALOG_ON now, waited out by the refresh's first
// write, so the refresh's sequence runs on powered rails.
void Ssd1677Driver::beginPowerOn(EpdBus& bus) {
  if (_isScreenOn) return;
  bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
  bus.data(0xC0);  // CLOCK_ON | ANALOG_ON
  bus.cmdNoWait(CMD_MASTER_ACTIVATION, " SSD1677 early power-on");
  _isScreenOn = true;
  _earlyPowerOn = true;
}

void Ssd1677Driver::powerOffBetweenFrames(EpdBus& bus) {
  // Picco idle shutdown uses BUSY, with one tick for command propagation.
  // Other callers keep their existing production shutdown timing.
  powerOffController(bus, 1);
}

void Ssd1677Driver::powerOffController(EpdBus& bus, uint16_t settleMs, const bool wait) {
  if (!_isScreenOn) return;
  _earlyPowerOn = false;
  bus.cmd(CMD_BORDER_WAVEFORM);
  bus.data(_cfg.borderWaveformInit);  // X4 Pro: 0x80
  bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
  bus.data(0x03);  // ANALOG_OFF_PHASE | CLOCK_OFF
  _isScreenOn = false;
  if (!wait) {
    // After a refresh: nothing needs the rails until the next write, which waits.
    bus.cmdNoWait(CMD_MASTER_ACTIVATION, " display power-down", settleMs);
    return;
  }
  bus.cmd(CMD_MASTER_ACTIVATION);
  // Production X4 Pro power-off time. If BUSY remains asserted after the fixed
  // interval, wait out the remainder before changing the state flag.
  delay(settleMs);
  bus.waitBusy(" display power-down");
}

void Ssd1677Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  displayImpl(bus, fb, prev, mode, turnOff, /*async=*/false);
}

// Deferred refresh: fire the update and return; displayFinish() waits it out.
// Skips the single-buffer post-refresh baseline resync — the facade supplies
// `prev` (its shadow) on shadowed updates, and the no-shadow/grayscale flow
// re-seeds the baseline itself (cleanupGrayscaleBuffers).
bool Ssd1677Driver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode,
                                 bool turnOff) {
  displayImpl(bus, fb, prev, mode, turnOff, /*async=*/true);
  return true;
}

bool Ssd1677Driver::supportsOnePassText() const { return BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4; }

bool Ssd1677Driver::grayKeepsPanelVcom() const {
  return BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4 && !_cfg.piccoWaveforms;
}

bool Ssd1677Driver::displayLabFrame(EpdBus& bus, const uint8_t* bw, const uint8_t* red, const uint8_t* lut) {
  _textAa.invalidate();
  _piccoAbsoluteRetained = false;
  _piccoGrayPending = false;
  if (_cfg.grayPowerUpFirst) powerOn(bus);
  setRamArea(bus, 0, 0, _w, _h);
  writeRam(bus, CMD_WRITE_RAM_BW, bw, _bufferSize);
  writeRam(bus, CMD_WRITE_RAM_RED, red, _bufferSize);
  setCustomLut(bus, true, lut);
  parkBorderForCustomLut(bus);
  refresh(bus, RefreshMode::Fast, /*turnOff=*/false, /*async=*/false);  // the 0xCC external-LUT sequence
  setCustomLut(bus, false, nullptr);
  _needsInitialFull = true;  // the RAM holds a lab's planes, not a page
  return true;
}

// setCustomLut() no longer parks the border; displayGray() does it for the AA pass. The one-pass frame and the
// lab frame load their LUTs outside displayGray() and keep the parking they were measured with.
void Ssd1677Driver::parkBorderForCustomLut(EpdBus& bus) {
  if (_cfg.borderWaveformGray == 0) return;
  bus.cmd(CMD_BORDER_WAVEFORM);
  bus.data(_cfg.borderWaveformGray);
}

bool Ssd1677Driver::displayOnePassStart(EpdBus& bus, const uint8_t* oldPlane, const uint8_t* page, RefreshMode mode,
                                        bool turnOff) {
  // A page this driver would promote (a clean refresh, the first after boot or a wake, gray left by a
  // pass) keeps its B/W path.
  if (mode != RefreshMode::Fast || _needsInitialFull || _needsGrayClear || _inGrayscaleMode ||
      (!turnOff && railsWereDown() && _cfg.fullSeqOverride == 0)) {
    return displayStart(bus, page, nullptr, mode, turnOff);
  }
  _textAa.invalidate();
  _piccoAbsoluteRetained = false;
  if (_cfg.grayPowerUpFirst) powerOn(bus);
  setRamArea(bus, 0, 0, _w, _h);
  writeRam(bus, CMD_WRITE_RAM_BW, page, _bufferSize);
  writeRam(bus, CMD_WRITE_RAM_RED, oldPlane, _bufferSize);
  setCustomLut(bus, true, kTextOnePass.data());
  parkBorderForCustomLut(bus);
  refresh(bus, RefreshMode::Fast, turnOff, /*async=*/true);  // the 0xCC external-LUT sequence
  setCustomLut(bus, false, nullptr);
  _pendingFrameSync = true;  // displayFinish() puts the page in both planes: gray counts as black
  return true;
}

void Ssd1677Driver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  bus.waitRefreshComplete("refresh");
  if (_pingPongCheck == PingPongCheck::Armed) finishPingPongCheck(bus);  // before _pendingFrameSync writes RED
  if (_piccoOld && fb) memcpy(_piccoOld, fb, _bufferSize);
  if (_pendingFrameSync && fb) {
    // The facade retains the displayed frame until finish (or supplies its
    // shadow). Never rewrite the differential baseline during the waveform.
    setRamArea(bus, 0, 0, _w, _h);
    writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
    writeRam(bus, CMD_WRITE_RAM_RED, fb, _bufferSize);
  }
  _pendingFrameSync = false;
  if (_pendingPowerOff) {
    _pendingPowerOff = false;
    powerOffController(bus, 200, /*wait=*/false);
  }
}

bool Ssd1677Driver::refreshReadsRed(const uint8_t* prev, RefreshMode mode) const {
  // Picco diffs against _piccoOld. A black-pulse board can promote Full to a
  // Half that reads RED, so any of its modes needs the restore.
  return prev == nullptr && !(_cfg.piccoWaveforms && _piccoOld) &&
         (mode == RefreshMode::Fast || _cfg.blackPulseClean);
}

void Ssd1677Driver::restoreTextAaBaseline(EpdBus& bus, bool needOldPlane) {
  if (!_textAaRestoreOwed) return;
  _textAaRestoreOwed = false;
  if (!needOldPlane) return;
  // Ink is the complement of the shown page; stage() may already hold new planes.
  setRamArea(bus, 0, 0, _w, _h);
  bus.cmd(CMD_WRITE_RAM_RED);
  auto txn = bus.beginTxn();
  uint8_t chunk[128];
  for (uint32_t offset = 0; offset < _bufferSize; offset += sizeof(chunk)) {
    const uint16_t count = _bufferSize - offset < sizeof(chunk) ? _bufferSize - offset : sizeof(chunk);
    for (uint16_t i = 0; i < count; ++i) chunk[i] = static_cast<uint8_t>(~_textAa.ink()[offset + i]);
    txn.writeBytes(chunk, count);
  }
}

void Ssd1677Driver::displayImpl(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff,
                                bool async) {
  // Leaving the reader: the first fast B/W screen after a text AA page runs one
  // clean (Half) refresh, which clears the page's ghost from the new screen.
  if (mode == RefreshMode::Fast && _textAaRestoreOwed && !_readerRefresh && prev == nullptr &&
      (BoardConfig::ACTIVE.board == BoardConfig::Board::XteinkX4Pro || BoardConfig::isX4Classic()))
    mode = RefreshMode::Half;
  restoreTextAaBaseline(bus, refreshReadsRed(prev, mode));
  _textAa.invalidate();
  _piccoAbsoluteRetained = false;
  const bool cold = _needsInitialFull;
  const bool redHoldsGray = _inGrayscaleMode;
  const bool grayRecovery = _cfg.piccoWaveforms && !_cfg.piccoStockGrayscale && _needsGrayClear;
  if (_cfg.piccoWaveforms && _piccoOld) {
    if (_piccoGrayPending && _piccoGrayMask) {
      // BOOX 2959 renderer: drive every gray pixel toward the new B/W target.
      for (uint32_t i = 0; i < _bufferSize; ++i)
        _piccoOld[i] = (_piccoOld[i] & ~_piccoGrayMask[i]) | (~fb[i] & _piccoGrayMask[i]);
      _inGrayscaleMode = false;
    }
    prev = _piccoOld;
  }
  _piccoGrayPending = false;
  _pendingFrameSync = _cfg.blackPulseClean && async;
  if (_needsGrayClear) {
    if (mode == RefreshMode::Fast) mode = _cfg.halfSeqOverride ? RefreshMode::Half : RefreshMode::Full;
    _needsGrayClear = false;
  }
  // The first paint after boot/wake must be an absolute clean, not a partial/DU
  // refresh: a partial only drives pixels that differ from the RED "old" plane, so
  // it can't clear what is physically on the panel at boot (e.g. the sleep screen).
  // Stock parity: the OEM firmware's only clean primitive in normal operation is
  // the single-pass HALF (0xD7 "_updateFull"); it never runs the multi-flash OTP
  // full waveform (0xF7 is a dead fallback branch there). Promote to HALF where
  // the board has one; boards without (Sticky) promote to their vendor FULL.
  if (_needsInitialFull) {
    if (_cfg.piccoWaveforms) mode = RefreshMode::Full;
    // First paint after boot/wake must not be a differential FAST: it only drives
    // pixels that differ from the RED baseline, so it can't clear whatever is
    // physically on the panel (the boot screen) and that ghosts through. But a HALF
    // or FULL the caller already asked for is non-differential (BYPASS_RED) and
    // clears the panel + seeds the baseline on its own — honor it and just consume
    // the one-shot. Only upgrade a FAST request. This keeps the boot logo (a HALF)
    // from paying an extra multi-inversion FULL-waveform flash on top of its own.
    //
    // Runs for turnOff requests too. The waveform a paint needs is independent of
    // whether the rails drop afterwards, and a caller that powers down on every
    // refresh (CrossPoint's sunlight fading fix) would otherwise never reach this
    // one-shot at all, leaving the sleep screen on the glass after every wake.
    if (mode == RefreshMode::Fast) {
      mode = (_cfg.halfSeqOverride != 0 || _cfg.initialHalfRefresh) ? RefreshMode::Half : RefreshMode::Full;
    }
    _needsInitialFull = false;
  } else if (!turnOff && railsWereDown() && _cfg.fullSeqOverride == 0) {
    // X4-class cold start: panel asleep -> a (warmed) HALF full-clear. Override
    // boards skip this — their fast sequence self-powers, so _isScreenOn is false
    // every page and forcing HALF would make every page a slow full-waveform flash.
    // A turnOff caller powers the panel down itself after every refresh, so
    // !_isScreenOn carries no cold-start signal there either; leave it gated.
    mode = RefreshMode::Half;
  }

  // Leaving grayscale content without the firmware's cleanup: stock parity — the
  // OEM firmware has NO revert waveform (its grayscale sequence just resyncs RED
  // afterwards). RED still holds the gray MSB plane here, so it can't serve as a
  // differential baseline; promote a Fast update to the single-pass HALF clean
  // (absolute waveform, both planes rewritten below), which is also how stock
  // erases AA residue (its periodic 0xD7 promote).
  if (_inGrayscaleMode) {
    _inGrayscaleMode = false;
    if (mode == RefreshMode::Fast) {
      mode = RefreshMode::Half;
    }
  }

  setRamArea(bus, 0, 0, _w, _h);

  if (_cfg.blackPulseClean && mode == RefreshMode::Half) {
    // metalio-hw-test lv_adapter_display.cc::PeriodicBlackPulseClear: avoid
    // the multi-flash OTP D7 waveform, using old -> black -> target via FC.
    // Cold controller RAM has no valid previous image; the demo seeds white.
    if (cold) bus.fillPlane(CMD_WRITE_RAM_RED, 0xFF, _h, _wb);
    else if (prev) writeRam(bus, CMD_WRITE_RAM_RED, prev, _bufferSize);
    bus.fillPlane(CMD_WRITE_RAM_BW, 0x00, _h, _wb);
    refresh(bus, RefreshMode::Fast, false, false);
    setRamArea(bus, 0, 0, _w, _h);
    bus.fillPlane(CMD_WRITE_RAM_BW, 0x00, _h, _wb);
    bus.fillPlane(CMD_WRITE_RAM_RED, 0x00, _h, _wb);
    writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
    // Only the final phase may defer completion or power down.
    refresh(bus, RefreshMode::Fast, turnOff, async);
  } else {
    _fullFromPrevious = _cfg.fullFromPrevious && mode == RefreshMode::Full && !cold && !redHoldsGray;
    if (_fullFromPrevious) {
      // Single-buffer: RED already holds the previous frame from the post-refresh sync.
      writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
      if (prev != nullptr) writeRam(bus, CMD_WRITE_RAM_RED, prev, _bufferSize);
    } else if (mode != RefreshMode::Fast) {
      writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
      if (_cfg.piccoWaveforms) setRamArea(bus, 0, 0, _w, _h);
      writeRam(bus, CMD_WRITE_RAM_RED, fb, _bufferSize);
    } else {
      writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
      if (_darkBackground && _cfg.piccoWaveforms && _cfg.fastLut == lut_picco_depg_custom_fast) {
        // Re-drive every pixel toward its target instead of idling the black background.
        setRamArea(bus, 0, 0, _w, _h);
        bus.cmd(CMD_WRITE_RAM_RED);
        uint8_t chunk[128];
        for (uint32_t offset = 0; offset < _bufferSize;) {
          const uint16_t count = _bufferSize - offset < sizeof(chunk) ? _bufferSize - offset : sizeof(chunk);
          for (uint16_t i = 0; i < count; ++i) chunk[i] = static_cast<uint8_t>(~fb[offset + i]);
          bus.data(chunk, count);
          offset += count;
        }
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
        EPD_LOG("[SSD1677] dark FAST: 8+rest+9 frames, Sticky voltages, RED=complement(target)\n");
#endif
      } else if (prev != nullptr) {
        // Dual-buffer: RED holds the previous frame for the differential compare.
        // Single-buffer (prev == nullptr): RED already holds it from last refresh.
        // The controller keeping RED (keepsOldPlane()): the facade passes `prev` only where it does not know RED to
        // hold the frame on the glass, so it is loaded here as for any other panel.
        if (_cfg.piccoWaveforms) setRamArea(bus, 0, 0, _w, _h);
        writeRam(bus, CMD_WRITE_RAM_RED, prev, _bufferSize);
      }
    }

    if (mode == RefreshMode::Fast && pingPongReadsOn() && _pingPongCheck == PingPongCheck::Pending)
      armPingPongCheck(bus, fb);
    refresh(bus, mode, turnOff, async, grayRecovery);
    if (!async && _pingPongCheck == PingPongCheck::Armed) finishPingPongCheck(bus);  // async: displayFinish()
    _fullFromPrevious = false;
  }

  // Stock X4 syncs both controller RAM planes after activation. Do the same in
  // single-buffer mode so the next differential update starts from a matched
  // BW/RED baseline instead of assuming BW survived the refresh unchanged.
  // The controller keeping RED, a FAST (display mode 2) leaves that to it: the planes swap, and RED is the new frame.
  const bool controllerSyncs = mode == RefreshMode::Fast && keepsOldPlane();
  if ((prev == nullptr || _cfg.blackPulseClean || grayRecovery) && !async &&
      (!_cfg.piccoWaveforms || grayRecovery) && !controllerSyncs) {
    setRamArea(bus, 0, 0, _w, _h);
    writeRam(bus, CMD_WRITE_RAM_BW, fb, _bufferSize);
    writeRam(bus, CMD_WRITE_RAM_RED, fb, _bufferSize);
  }
  // An async update with no host prev comes from a facade whose secondary is lent or
  // released (single-buffer fast differential). Left alone, RED keeps the frame before
  // this one and the next such update diffs against it: every pixel this frame set and
  // the next one clears stays on the glass until a clean refresh (Witch Reader #1067:
  // the pages of a build-through stacked on its last page). The same sync, once the
  // waveform is over: displayFinish() is handed this frame, which the facade keeps
  // intact until then.
  if (prev == nullptr && async && !_cfg.piccoWaveforms && !controllerSyncs) _pendingFrameSync = true;
  if (!async && _piccoOld) memcpy(_piccoOld, fb, _bufferSize);
  if (!async && _pendingPowerOff) {
    _pendingPowerOff = false;
    powerOffController(bus, 200, /*wait=*/false);
  }
}

void Ssd1677Driver::displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y,
                                  uint16_t w, uint16_t h, bool turnOff) {
  if (w == 0 || h == 0 || x + w > _w || y + h > _h) return;
  if (x % 8 != 0 || w % 8 != 0) return;  // window must be byte-aligned
  if (!fb) return;
  if (_cfg.piccoWaveforms) {
    displayImpl(bus, fb, prev, RefreshMode::Fast, turnOff, false);
    return;
  }

  // A windowed diff can't run against grayscale plane contents (RED holds the
  // gray MSB plane, not the previous frame). With no revert waveform (stock
  // parity), exit grayscale by painting the whole frame with the single-pass
  // HALF clean instead; the window content is part of fb, so nothing is lost.
  if (_inGrayscaleMode || _needsGrayClear) {
    displayImpl(bus, fb, nullptr, _cfg.halfSeqOverride ? RefreshMode::Half : RefreshMode::Full, turnOff, /*async=*/false);
    return;
  }
  // The controller keeping RED, BW holds the frame before the one on the glass (the planes swapped after the last
  // FAST), and a window written into BW alone would drive every pixel outside it back to that frame. The whole frame
  // goes out instead: the same pixels change, for one plane write of the full frame.
  if (keepsOldPlane()) {
    displayImpl(bus, fb, prev, RefreshMode::Fast, turnOff, /*async=*/false);
    return;
  }

  // The refresh compares the whole panel, so RED outside the window must match.
  restoreTextAaBaseline(bus, true);
  _textAa.invalidate();
  const uint16_t windowWidthBytes = w / 8;
  const uint32_t windowBufferSize = static_cast<uint32_t>(windowWidthBytes) * h;

  std::vector<uint8_t> windowBuffer(windowBufferSize);
  for (uint16_t row = 0; row < h; row++) {
    const uint16_t srcY = y + row;
    const uint32_t srcOffset = static_cast<uint32_t>(srcY) * _wb + (x / 8);
    const uint32_t dstOffset = static_cast<uint32_t>(row) * windowWidthBytes;
    memcpy(&windowBuffer[dstOffset], &fb[srcOffset], windowWidthBytes);
  }

  setRamArea(bus, x, y, w, h);
  writeRam(bus, CMD_WRITE_RAM_BW, windowBuffer.data(), windowBufferSize);

  if (prev != nullptr) {
    std::vector<uint8_t> previousWindow(windowBufferSize);
    for (uint16_t row = 0; row < h; row++) {
      const uint16_t srcY = y + row;
      const uint32_t srcOffset = static_cast<uint32_t>(srcY) * _wb + (x / 8);
      const uint32_t dstOffset = static_cast<uint32_t>(row) * windowWidthBytes;
      memcpy(&previousWindow[dstOffset], &prev[srcOffset], windowWidthBytes);
    }
    writeRam(bus, CMD_WRITE_RAM_RED, previousWindow.data(), windowBufferSize);
  }

  refresh(bus, RefreshMode::Fast, turnOff);

  if (prev == nullptr) {
    setRamArea(bus, x, y, w, h);
    writeRam(bus, CMD_WRITE_RAM_BW, windowBuffer.data(), windowBufferSize);
    writeRam(bus, CMD_WRITE_RAM_RED, windowBuffer.data(), windowBufferSize);
  }
  if (_pendingPowerOff) {
    _pendingPowerOff = false;
    powerOffController(bus, 200, /*wait=*/false);
  }
}

void Ssd1677Driver::seedPreviousFrame(EpdBus& bus, const uint8_t* buf) {
  if (!buf) return;
  // Write the frame into RED (the differential "old frame" plane) with no refresh —
  // identical to the RED write display() does for `prev`, so the next prev==nullptr
  // fast refresh diffs the new frame against this baseline instead of a stale one.
  setRamArea(bus, 0, 0, _w, _h);
  writeRam(bus, CMD_WRITE_RAM_RED, buf, _bufferSize);
  _textAaRestoreOwed = false;
}

void Ssd1677Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback, bool turnOff) {
  if (mode == GrayscaleMode::Overlay && _readerRefresh && _textAa.ready()) {
    if (fallback != RefreshMode::Fast || _needsInitialFull) display(bus, fb, nullptr, fallback, false);
    _absoluteInput = false;
    _textAa.begin(fb);
    return;
  }
  // Absolute input rewrites both planes; Overlay paints its base with display().
  restoreTextAaBaseline(bus, mode != GrayscaleMode::Absolute && refreshReadsRed(nullptr, fallback));
  _textAa.invalidate();
  _piccoAbsoluteRetained = false;
  _absoluteInput = mode == GrayscaleMode::Absolute;
  // Absolute planes supply every target pixel; activate only the final gray image.
  if (!_absoluteInput) displayGrayscaleBase(bus, fb, fallback, turnOff);
}

void Ssd1677Driver::writeGrayRam(EpdBus& bus, uint8_t command, const uint8_t* data, uint16_t len) {
  if (!_absoluteInput) {
    writeRam(bus, command, data, len);
    return;
  }
  // The X4 factory bank selects black at 11 and white at 00. The public
  // absolute encoding is black=00/white=11, so complement each host plane.
  uint8_t chunk[128];
  bus.cmd(command);
  auto txn = bus.beginTxn();
  for (uint32_t offset = 0; offset < len; offset += sizeof(chunk)) {
    const uint16_t count = (len - offset < sizeof(chunk)) ? len - offset : sizeof(chunk);
    for (uint16_t i = 0; i < count; ++i) chunk[i] = static_cast<uint8_t>(~data[offset + i]);
    txn.writeBytes(chunk, count);
  }
}

void Ssd1677Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  if (_textAa.active()) { _textAa.stage(0, lsb, 0, _h); return; }
  if (!lsb) return;
  setRamArea(bus, 0, 0, _w, _h);
  writeGrayRam(bus, CMD_WRITE_RAM_BW, lsb, _bufferSize);
  if (_absoluteInput && _piccoGrayMask) memcpy(_piccoGrayMask, lsb, _bufferSize);
}

void Ssd1677Driver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  if (_textAa.active()) { _textAa.stage(1, msb, 0, _h); return; }
  if (!msb) return;
  setRamArea(bus, 0, 0, _w, _h);
  writeGrayRam(bus, CMD_WRITE_RAM_RED, msb, _bufferSize);
  if (_absoluteInput && _piccoOld) memcpy(_piccoOld, msb, _bufferSize);
  if (!_absoluteInput && _piccoGrayMask) memcpy(_piccoGrayMask, msb, _bufferSize);
}

void Ssd1677Driver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                             uint16_t numRows) {
  if (_textAa.active()) { _textAa.stage(plane == GrayPlane::Msb, rows, yStart, numRows); return; }
  if (!rows || numRows == 0) return;
  const uint16_t len = static_cast<uint16_t>(static_cast<uint32_t>(numRows) * _wb);
  const uint8_t ramCmd = (plane == GrayPlane::Lsb) ? CMD_WRITE_RAM_BW : CMD_WRITE_RAM_RED;
  setRamArea(bus, 0, yStart, _w, numRows);
  writeGrayRam(bus, ramCmd, rows, len);
  if (_absoluteInput) {
    uint8_t* retained = plane == GrayPlane::Lsb ? _piccoGrayMask : _piccoOld;
    if (retained) memcpy(retained + static_cast<uint32_t>(yStart) * _wb, rows, len);
  }
  if (!_absoluteInput && plane == GrayPlane::Msb && _piccoGrayMask)
    memcpy(_piccoGrayMask + static_cast<uint32_t>(yStart) * _wb, rows, len);
}

// Net drive of one waveform row in frames, black positive: the charge the text
// history model books for a pixel that ran that row.
static int textDose(const unsigned char* lut, unsigned row) {
  int dose = 0;
  for (unsigned group = 0; group < 10; ++group) {
    const uint8_t levels = pgm_read_byte(&lut[row * 10 + group]);
    const int repeats = pgm_read_byte(&lut[50 + group * 5 + 4]) + 1;
    for (unsigned phase = 0; phase < 4; ++phase) {
      const unsigned level = (levels >> (6 - phase * 2)) & 3;
      const int frames = pgm_read_byte(&lut[50 + group * 5 + phase]) * repeats;
      dose += level == 1 ? frames : level == 2 ? -frames : 0;
    }
  }
  return dose;
}

bool Ssd1677Driver::displayGrayscaleWindow(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y, uint16_t w,
                                           uint16_t h) {
  if (!_textAa.beginWindow(fb, x, y, w, h)) return false;
  displayGray(bus, fb, /*turnOff=*/true, nullptr, /*factoryMode=*/false);
  return _textAa.onPanel();
}

void Ssd1677Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
  _earlyPowerOn = false;  // every gray activation below enables the rails or finds them up
  if (_textAa.active()) {
    if (!_textAa.compose()) {
      // A window refresh ignores _needsInitialFull, so RED must hold the shown page.
      restoreTextAaBaseline(bus, true);
      _textAa.invalidate();
      _needsInitialFull = true;
      return;
    }
    powerOn(bus);
    setRamArea(bus, 0, 0, _w, _h);
    writeRam(bus, CMD_WRITE_RAM_BW, _textAa.high(), _bufferSize);
    setRamArea(bus, 0, 0, _w, _h);
    writeRam(bus, CMD_WRITE_RAM_RED, _textAa.low(), _bufferSize);
    _textAaRestoreOwed = false;
    // Row 1 is the hold code. Stock gives it a white phase; with gray pixels
    // holding too it would lighten them on every page, so it drives nothing.
    loadLut(bus, _textLut, _textAa.holdsGray() ? 1 : -1);
    bus.cmd(CMD_BORDER_WAVEFORM);
    bus.data(0xC0);
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL1);
    bus.data(0);
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    bus.data(0xCC);
    bus.cmd(CMD_MASTER_ACTIVATION);
    // Like stock, update the charge history while the waveform runs. Both
    // planes are already in controller RAM; a failed refresh discards it.
    _textAa.finish(textDose(_textLut, 0), textDose(_textLut, 2), textDose(_textLut, 1), textDose(_textLut, 3));
    bus.waitRefreshComplete("SSD1677 one-pass text AA");
    if (bus.isBusy()) { _textAa.invalidate(); _needsInitialFull = true; return; }
    _isScreenOn = true;
    _needsInitialFull = _needsGrayClear = false;
    _inGrayscaleMode = true;
    setCustomLut(bus, false, nullptr);
    if (_piccoOld && _piccoGrayMask) {
      // Picco B/W history: the page's base, with its gray pixels flagged so the
      // next B/W paint drives each of them to its target.
      memcpy(_piccoOld, _textAa.base(), _bufferSize);
      _textAa.writeGrayMask(_piccoGrayMask);
      _piccoGrayPending = true;
    }
    if (turnOff) powerOffController(bus, _cfg.piccoWaveforms ? 1 : 200, /*wait=*/false);
    return;
  }

  if (!_cfg.overlayGrayscale && !_cfg.absoluteGrayscale && lut == nullptr) {
    // Legacy callers may bypass capability negotiation; fall back to B/W.
    display(bus, fb, nullptr, RefreshMode::Full, turnOff);
    return;
  }

  // Differential mode marks grayscale content on the panel (the next BW update
  // must not diff against the gray planes); factory absolute mode self-cleans.
  _piccoAbsoluteRetained = factoryMode && _absoluteInput && !lut && _piccoOld && _piccoGrayMask;
  _inGrayscaleMode = !factoryMode;
  _piccoGrayPending = false;
  if (_cfg.piccoWaveforms && lut) _needsGrayClear = true;

  // Absolute images take the X4 factory LUT below on every Picco SSD1677 panel. The
  // stock 105-byte image waveforms carry no voltages, so they inherited whatever the
  // last B/W LUT loaded (DEPG's custom FAST VCOM/VSH2), and YRD has no image table
  // at all (OTP B/W at the HALF temperature): both lost the gray levels.
  if (_cfg.piccoStockGrayscale && lut == nullptr && !factoryMode && _cfg.grayLut != lut_grayscale_sticky) {
    const unsigned char* waveform = _cfg.grayLut;
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL1);
    bus.data(CTRL1_NORMAL);
    if (waveform) {
      bus.cmd(CMD_WRITE_LUT);
      bus.data(waveform, 105);
    }
    bus.cmd(CMD_WRITE_TEMP);
    bus.data(_cfg.halfRefreshTemp);
    const bool powerOff = turnOff;
    uint8_t ctrl2 = waveform ? 0xC7 : 0xD7;
    if (_isScreenOn) ctrl2 &= 0x3F;
    if (!powerOff) ctrl2 &= 0xFC;
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    bus.data(ctrl2);
    bus.cmd(CMD_MASTER_ACTIVATION);
    bus.waitRefreshComplete("picco gray");
    _isScreenOn = !powerOff;
    _piccoGrayPending = !factoryMode && _piccoOld && _piccoGrayMask;
    _needsGrayClear = !_piccoGrayPending;
    _absoluteInput = false;
    return;
  }

  const unsigned char* selectedLut = lut;
  if (selectedLut == nullptr) {
    // Picco factoryGrayLut is a 105-byte stock table without voltages; don't load it here.
    const bool fullFactoryLut = _cfg.factoryGrayLut && !_cfg.piccoStockGrayscale;
    selectedLut = factoryMode ? (fullFactoryLut ? _cfg.factoryGrayLut : lut_factory_quality)
                              : _cfg.grayLut;
  }
  if (!factoryMode && lut == nullptr && _cfg.fastLut == lut_picco_depg_custom_fast &&
      selectedLut == lut_grayscale_sticky) {
    // Apply VSH1 in the final idle phase of DEPG's three gray selectors.
    unsigned char adjustedAa[110];
    memcpy(adjustedAa, selectedLut, sizeof(adjustedAa));
    adjustedAa[12] |= 0x01;
    adjustedAa[22] |= 0x01;
    adjustedAa[32] |= 0x01;
    setCustomLut(bus, true, adjustedAa);
  } else if (!factoryMode && selectedLut == _cfg.grayLut && grayKeepsPanelVcom()) {
    loadLut(bus, selectedLut, -1, /*writeVcom=*/false);
  } else {
    setCustomLut(bus, true, selectedLut);
  }
  // The border register keeps its last value across refreshes; a follow-LUT value
  // (Sticky's 0x01) would now track the loaded grayscale LUT and drive the border
  // black. Park it for the gray pass; the next normal refresh restores the
  // per-mode border via the seqOverride path. Board B/W LUTs leave it alone (stock).
  if (_cfg.borderWaveformGray != 0) {
    bus.cmd(CMD_BORDER_WAVEFORM);
    bus.data(_cfg.borderWaveformGray);
  }

  if (factoryMode) {
    // Keep shutdown separate from the absolute grayscale activation: combining
    // ANALOG_OFF/CLOCK_OFF with the paint can leave incomplete or smeared grays.
    // Reset CTRL1 to normal — a prior HALF leaves BYPASS_RED set, which would
    // ignore RED RAM and break 4-level grayscale.
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL1);
    bus.data(CTRL1_NORMAL);
    bus.cmd(CMD_DISPLAY_UPDATE_CTRL2);
    bus.data(0xCC);  // CLOCK_ON|ANALOG_ON|MODE_SELECT|DISPLAY_START
    bus.cmd(CMD_MASTER_ACTIVATION);
    bus.waitRefreshComplete("factory_gray");
    _isScreenOn = true;
    if (turnOff) powerOffController(bus, 200, /*wait=*/false);
    _needsGrayClear = true;  // restoring RAM alone cannot restore B/W ink
  } else {
    // Settled rails before the gray waveform (no-op where the panel is already
    // on, i.e. the X4's fast path). refresh() then runs the 0xCC external-LUT
    // sequence (its enable bits are a no-op on already-up rails).
    if (_cfg.grayPowerUpFirst) powerOn(bus);
    // Sticky AA follows the caller's power policy on either board.
    refresh(bus, RefreshMode::Fast, turnOff || (_cfg.piccoWaveforms && selectedLut != lut_grayscale_sticky));
  }

  setCustomLut(bus, false, nullptr);
  if (_cfg.piccoWaveforms && !factoryMode && lut == nullptr) {
    _piccoGrayPending = _piccoOld && _piccoGrayMask;
    _needsGrayClear = !_piccoGrayPending;
  }
  _absoluteInput = false;
}

bool Ssd1677Driver::displayRetainedGrayscaleOverlay(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y,
                                                    uint16_t w, uint16_t h) {
  if (!_piccoAbsoluteRetained || !w || !h || x >= _w || y >= _h || w > _w - x || h > _h - y) return false;
  // Reuse the two Picco history buffers as immutable absolute planes until a normal paint replaces them.
  _absoluteInput = true;
  for (auto plane : {GrayPlane::Lsb, GrayPlane::Msb}) {
    const uint8_t* original = plane == GrayPlane::Lsb ? _piccoGrayMask : _piccoOld;
    const uint8_t command = plane == GrayPlane::Lsb ? CMD_WRITE_RAM_BW : CMD_WRITE_RAM_RED;
    setRamArea(bus, 0, 0, _w, _h);
    bus.cmd(command);
    auto txn = bus.beginTxn();
    uint8_t chunk[128];
    for (uint32_t offset = 0; offset < _bufferSize; offset += sizeof(chunk)) {
      const uint16_t count = std::min<uint32_t>(sizeof(chunk), _bufferSize - offset);
      for (uint16_t i = 0; i < count; ++i) {
        const uint32_t index = offset + i;
        uint8_t value = original[index];
        const uint16_t row = index / _wb;
        const uint16_t column = (index % _wb) * 8;
        if (fb && row >= y && row < y + h) {
          for (uint8_t bit = 0; bit < 8; ++bit) {
            if (column + bit >= x && column + bit < x + w) {
              const uint8_t mask = 0x80 >> bit;
              value = (value & ~mask) | (fb[index] & mask);
            }
          }
        }
        chunk[i] = static_cast<uint8_t>(~value);
      }
      txn.writeBytes(chunk, count);
    }
  }
  displayGray(bus, fb, true, nullptr, true);
  return true;
}

void Ssd1677Driver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  if (_textAa.active()) {
    // A skipped AA pass still owes the caller its deferred B/W page.
    display(bus, bw ? bw : _textAa.base(), nullptr, RefreshMode::Fast, true);
    return;
  }
  if (_textAa.onPanel()) {
    // The next text page rewrites both planes; B/W refreshes that read RED restore it first.
    _textAaRestoreOwed = true;
    _inGrayscaleMode = false;
    return;
  }

  if (!bw) {
    if (_cfg.piccoWaveforms) _needsGrayClear = true;
    return;
  }
  _piccoAbsoluteRetained = false;
  if (_piccoOld) memcpy(_piccoOld, bw, _bufferSize);
  setRamArea(bus, 0, 0, _w, _h);
  writeRam(bus, CMD_WRITE_RAM_RED, bw, _bufferSize);
  // The restored BW frame in RED RAM *is* the clean differential baseline for the
  // next BW page turn, so nothing else is needed — clear the flag (stock parity:
  // the OEM firmware's grayscale sequence ends exactly this way, RED resync only;
  // it has no revert waveform at all).
  _inGrayscaleMode = false;
}

void Ssd1677Driver::setCustomLut(EpdBus& bus, bool enabled, const unsigned char* data) {
  if (!enabled) {
    _customLutActive = false;
    return;
  }
  loadLut(bus, data, -1);
}

void Ssd1677Driver::loadLut(EpdBus& bus, const unsigned char* data, const int silentRow, const bool writeVcom) {
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  EPD_LOG("[SSD1677] LUT vs0=%02x tp0=%02x vcom=%02x\n", data[0], data[50], data[109]);
#endif
  // First 105 bytes: VS + TP/RP + frame rate.
  bus.cmd(CMD_WRITE_LUT);
  for (uint16_t i = 0; i < 105; i++) {
    bus.data(i < 50 && i / 10 == silentRow ? 0 : pgm_read_byte(&data[i]));
  }
  bus.cmd(CMD_GATE_VOLTAGE);  // VGH
  bus.data(pgm_read_byte(&data[105]));

  bus.cmd(CMD_SOURCE_VOLTAGE);  // VSH1, VSH2, VSL
  bus.data(pgm_read_byte(&data[106]));
  bus.data(pgm_read_byte(&data[107]));
  bus.data(pgm_read_byte(&data[108]));

  if (writeVcom) {
    bus.cmd(CMD_WRITE_VCOM);  // VCOM
    bus.data(pgm_read_byte(&data[109]));
  }

  _customLutActive = true;
}

// Witch Reader #1067. The X4's FAST (0xFC, display mode 2, the OTP waveform) drives only the pixels where BW and RED
// differ, so RED has to hold the frame on the glass. With RAM ping-pong on, the controller keeps RED current itself
// after each mode-2 update; with it off, RED keeps whatever the host last wrote. The bit comes from the panel's OTP
// (0x37's bytes "can be stored in OTP", P 32/47). On the X4 we tested it reads on; cleared by hand, a run of
// deferred FASTs while the frame buffer was lent left the page before on the glass under the new one, which is
// #1067's photo, and set again the run was clean. 0x37 also carries the display-mode bits of each waveform set
// (B..F), so the other bytes are written back as read, and only when the bit is off: a panel whose OTP sets it is
// never written.
void Ssd1677Driver::enableRamPingPong(EpdBus& bus) {
#if FREEINK_DEVICE_X4
  _ramPingPong = false;  // until this begin()'s read says otherwise
  if (BoardConfig::ACTIVE.board != BoardConfig::Board::XteinkX4 || _cfg.piccoWaveforms) return;
  uint8_t first[DISPLAY_OPTION_LEN] = {};
  if (!readDisplayOptions(bus, first)) {
    EPD_LOG("[%u] [EPD] SSD1677 display options unreadable, RAM ping-pong left as is\n",
            static_cast<unsigned>(millis()));
    return;
  }
  bool set = false;
  if ((first[OPTION_F] & OPTION_F_RAM_PING_PONG) == 0) {
    uint8_t record[DISPLAY_OPTION_LEN - 1];
    displayOptionRecord(first, true, record);
    bus.cmd(CMD_WRITE_DISPLAY_OPTION);
    bus.data(record, sizeof(record));
    uint8_t second[DISPLAY_OPTION_LEN] = {};
    readRegister(bus, CMD_READ_DISPLAY_OPTION, second, DISPLAY_OPTION_LEN);
    set = (second[OPTION_F] & OPTION_F_RAM_PING_PONG) != 0;
  }
  _ramPingPong = (first[OPTION_F] & OPTION_F_RAM_PING_PONG) != 0 || set;
  const char* state = (first[OPTION_F] & OPTION_F_RAM_PING_PONG) ? "on in OTP"
                      : set                                       ? "off in OTP, set"
                                                                  : "off in OTP, setting it failed";
  EPD_LOG("[%u] [EPD] SSD1677 display options %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X: "
          "RAM ping-pong %s\n",
          static_cast<unsigned>(millis()), first[0], first[1], first[2], first[3], first[4], first[5], first[6],
          first[7], first[8], first[9], first[10], state);
#else
  (void)bus;
#endif
}

#if FREEINK_DEVICE_X4
namespace {
uint32_t rowHash(const uint8_t* row, uint16_t len) {  // FNV-1a
  uint32_t h = 2166136261u;
  for (uint16_t i = 0; i < len; ++i) h = (h ^ row[i]) * 16777619u;
  return h;
}
}  // namespace
#endif

// Probed rows: kProbeCandidates spread over the panel, the first kProbeRows of them where RED, as it stands before the
// waveform, differs from the new frame. A row the frame leaves as it was cannot tell a swap from none. An unreadable
// row fails the check: the trust rests on these reads.
void Ssd1677Driver::armPingPongCheck(EpdBus& bus, const uint8_t* fb) {
#if FREEINK_DEVICE_X4
  // TEST BUILD ONLY (branch test/x4-host-old-plane, issue #1115): never trust the controller's RED. keepsOldPlane()
  // and oldPlaneFollowsRefresh() stay false all boot, so the host writes the old plane everywhere.
  _pingPongCheck = PingPongCheck::Failed;
  EPD_LOG("[%u] [EPD] SSD1677 RAM ping-pong check: skipped in this test build, the host keeps writing the old plane\n",
          static_cast<unsigned>(millis()));
  if (_pingPongCheck == PingPongCheck::Failed) return;
  _probeCount = 0;
  uint8_t row[128];
  if (!fb || _wb > sizeof(row) || _h < kProbeCandidates) return;
  for (uint8_t i = 0; i < kProbeCandidates && _probeCount < kProbeRows; ++i) {
    const uint16_t y = static_cast<uint16_t>((2u * i + 1u) * _h / (2u * kProbeCandidates));
    if (!readRedRow(bus, y, row)) {
      _pingPongCheck = PingPongCheck::Failed;
      EPD_LOG("[%u] [EPD] SSD1677 RAM ping-pong check: RED row %u unreadable, the host keeps writing the old plane\n",
              static_cast<unsigned>(millis()), static_cast<unsigned>(y));
      break;
    }
    const uint8_t* next = fb + static_cast<uint32_t>(y) * _wb;
    if (memcmp(row, next, _wb) != 0) {
      _probeRow[_probeCount] = y;
      _probeHash[_probeCount++] = rowHash(next, _wb);
    }
  }
  setRamArea(bus, 0, 0, _w, _h);
  if (_pingPongCheck == PingPongCheck::Pending && _probeCount > 0) _pingPongCheck = PingPongCheck::Armed;
#else
  (void)bus;
  (void)fb;
#endif
}

void Ssd1677Driver::finishPingPongCheck(EpdBus& bus) {
#if FREEINK_DEVICE_X4
  uint8_t row[128];
  int16_t stale = -1;
  for (uint8_t i = 0; i < _probeCount && stale < 0; ++i)
    if (!readRedRow(bus, _probeRow[i], row) || rowHash(row, _wb) != _probeHash[i])
      stale = static_cast<int16_t>(_probeRow[i]);
  setRamArea(bus, 0, 0, _w, _h);
  _pingPongCheck = stale < 0 ? PingPongCheck::Passed : PingPongCheck::Failed;
  if (stale >= 0)
    EPD_LOG("[%u] [EPD] SSD1677 RAM ping-pong check: RED row %d is not the frame just shown, the host keeps writing "
            "the old plane\n",
            static_cast<unsigned>(millis()), stale);
  else
    EPD_LOG("[%u] [EPD] SSD1677 RAM ping-pong check: RED took the frame (%u rows), the controller keeps the old "
            "plane\n",
            static_cast<unsigned>(millis()), static_cast<unsigned>(_probeCount));
#else
  (void)bus;
#endif
}

// One row of RED in the host's byte order: a one-row window, then 0x41 and 0x27 as the diagnostics' plane read.
bool Ssd1677Driver::readRedRow(EpdBus& bus, uint16_t y, uint8_t* out) {
#if FREEINK_DEVICE_X4
  setRamArea(bus, 0, y, _w, 1);
  bus.cmd(CMD_READ_RAM_OPTION);
  bus.data(0x01);
  uint8_t* at = out;
  const auto copy = [](void* ctx, const uint8_t* bytes, uint16_t n) {
    uint8_t*& to = *static_cast<uint8_t**>(ctx);
    memcpy(to, bytes, n);
    to += n;
  };
  const bool read = readStream(bus, CMD_READ_RAM, 1, _wb, PROBE_HALF_PERIOD_US, copy, &at);
  bus.cmd(CMD_READ_RAM_OPTION);
  bus.data(0x00);
  return read;
#else
  (void)bus;
  (void)y;
  (void)out;
  return false;
#endif
}

// Two 0x2D reads that agree, and not all 0xFF, which is what an SDA nobody drives reads.
bool Ssd1677Driver::readDisplayOptions(EpdBus& bus, uint8_t* options) {
  uint8_t second[DISPLAY_OPTION_LEN] = {};
  if (!readRegister(bus, CMD_READ_DISPLAY_OPTION, options, DISPLAY_OPTION_LEN) ||
      !readRegister(bus, CMD_READ_DISPLAY_OPTION, second, DISPLAY_OPTION_LEN) ||
      memcmp(options, second, DISPLAY_OPTION_LEN) != 0)
    return false;
  for (uint8_t i = 0; i < DISPLAY_OPTION_LEN; ++i)
    if (options[i] != 0xFF) return true;
  return false;
}

bool Ssd1677Driver::readRegister(EpdBus& bus, uint8_t cmd, uint8_t* out, uint8_t len) {
  if (!out) return false;
  uint8_t* at = out;
  const auto copy = [](void* ctx, const uint8_t* bytes, uint16_t n) {
    uint8_t*& to = *static_cast<uint8_t**>(ctx);
    memcpy(to, bytes, n);
    to += n;
  };
  return readStream(bus, cmd, 0, len, 5, copy, &at);
}

// The sheet's 4-wire read (P 12/47): the command with D/C# low, then the controller shifts each byte out MSB first
// on SDA, D/C# high. Register reads have no dummy byte (only RAM reads, 0x27, do). Registers are read with SCL at
// ~100 kHz; the sheet allows 2.5 MHz. SCLK and MOSI belong to the SPI bus, which the X4 shares with the SD card, so
// they are taken from it as GPIOs and handed back; the caller holds the bus lock. The same bit-bang as
// epdReadId3Wire().
bool Ssd1677Driver::readStream(EpdBus& bus, uint8_t cmd, uint8_t dummy, uint32_t len, uint8_t halfPeriodUs,
                               ReadSink sink, void* ctx) {
#if FREEINK_DEVICE_X4
  const EpdPins& p = bus.pins();
  spi_t* spi = SPI.bus();
  if (!sink || len == 0 || p.sclk < 0 || p.mosi < 0 || p.cs < 0 || p.dc < 0 || spi == nullptr) return false;
  bus.settle();
  bus.waitBusy(" register read");
  spiDetachSCK(spi);
  spiDetachMOSI(spi);
  pinMode(p.sclk, OUTPUT);
  digitalWrite(p.sclk, LOW);
  pinMode(p.mosi, OUTPUT);
  const auto pulse = [&] {
    digitalWrite(p.sclk, HIGH);
    delayMicroseconds(halfPeriodUs);
    digitalWrite(p.sclk, LOW);
    delayMicroseconds(halfPeriodUs);
  };
  digitalWrite(p.dc, LOW);
  digitalWrite(p.cs, LOW);
  delayMicroseconds(5);
  for (uint8_t c = cmd, i = 0; i < 8; ++i, c = static_cast<uint8_t>(c << 1)) {
    digitalWrite(p.mosi, (c & 0x80) ? HIGH : LOW);
    pulse();
  }
  pinMode(p.mosi, INPUT_PULLUP);
  digitalWrite(p.dc, HIGH);
  delayMicroseconds(5);
  uint8_t chunk[64];
  uint16_t filled = 0;
  for (uint32_t k = 0; k < dummy + len; ++k) {
    uint8_t b = 0;
    for (uint8_t i = 0; i < 8; ++i) {
      b = static_cast<uint8_t>((b << 1) | (digitalRead(p.mosi) == HIGH ? 1 : 0));
      pulse();
    }
    if (k < dummy) continue;
    chunk[filled++] = b;
    if (filled == sizeof(chunk) || k + 1 == dummy + len) {
      sink(ctx, chunk, filled);
      filled = 0;
    }
  }
  digitalWrite(p.cs, HIGH);
  pinMode(p.mosi, OUTPUT);
  return spiAttachSCK(spi, p.sclk) && spiAttachMOSI(spi, p.mosi);
#else
  (void)bus;
  (void)cmd;
  (void)dummy;
  (void)len;
  (void)halfPeriodUs;
  (void)sink;
  (void)ctx;
  return false;
#endif
}

#if FREEINK_PLANE_DIAGNOSTICS
// 0x41 picks the plane and 0x27 reads it from the address counters, which setRamArea() sets as for a write, so the
// bytes come back in the order the driver writes them. SCL at 500 kHz: a plane takes about a second.
bool Ssd1677Driver::Diagnostics::readPlane(EpdBus& bus, bool previousFrame, Sink sink, void* ctx) {
#if FREEINK_DEVICE_X4
  Ssd1677Driver& d = _driver;
  if (BoardConfig::ACTIVE.board != BoardConfig::Board::XteinkX4 || d._cfg.piccoWaveforms || !sink) return false;
  bus.waitBusy(" plane read");
  d.setRamArea(bus, 0, 0, d._w, d._h);
  bus.cmd(CMD_READ_RAM_OPTION);
  bus.data(previousFrame ? 0x01 : 0x00);
  const bool read = d.readStream(bus, CMD_READ_RAM, 1, d._bufferSize, 1, sink, ctx);
  bus.cmd(CMD_READ_RAM_OPTION);
  bus.data(0x00);
  return read;
#else
  (void)bus;
  (void)previousFrame;
  (void)sink;
  (void)ctx;
  return false;
#endif
}

// Every other bit of 0x37 is written back as read, as in enableRamPingPong(). Until the read-back says otherwise the
// driver takes ping-pong as off, which costs a RED write and nothing else. A reset (begin(), a wake) runs
// enableRamPingPong() again.
bool Ssd1677Driver::Diagnostics::setRamPingPong(EpdBus& bus, bool on) {
#if FREEINK_DEVICE_X4
  Ssd1677Driver& d = _driver;
  if (BoardConfig::ACTIVE.board != BoardConfig::Board::XteinkX4 || d._cfg.piccoWaveforms) return false;
  uint8_t options[DISPLAY_OPTION_LEN] = {};
  if (!d.readDisplayOptions(bus, options)) return false;
  uint8_t record[DISPLAY_OPTION_LEN - 1];
  displayOptionRecord(options, on, record);
  d._ramPingPong = false;
  d._pingPongCheck = PingPongCheck::Pending;  // the host writes RED until a FAST shows the controller taking it
  bus.cmd(CMD_WRITE_DISPLAY_OPTION);
  bus.data(record, sizeof(record));
  const bool readBack = d.readDisplayOptions(bus, options);
  d._ramPingPong = readBack && (options[OPTION_F] & OPTION_F_RAM_PING_PONG) != 0;
  EPD_LOG("[%u] [EPD] SSD1677 RAM ping-pong %s asked: reads %s\n", static_cast<unsigned>(millis()), on ? "on" : "off",
          !readBack ? "nothing" : d._ramPingPong ? "on" : "off");
  return readBack && d._ramPingPong == on;
#else
  (void)bus;
  (void)on;
  return false;
#endif
}
#endif

void Ssd1677Driver::deepSleep(EpdBus& bus) {
  _textAa.invalidate();
  _textAaRestoreOwed = false;
  // Stock parity (_powerOff): park the border at its init value so it is not left
  // driven with the full-refresh waveform through deep sleep, then power down
  // analog/clock. Stock does not touch CTRL1 here.
  powerOffController(bus);
  // Stock parity: deep sleep (0x03; the sheet defines only that value, P 24/47, so the Picco's stock 0x01 is
  // undefined there) discards controller RAM. Nothing may
  // treat RAM as a valid diff baseline after wake — initController() re-arms
  // _needsInitialFull, so the first paint is an absolute clean anyway.
  bus.cmd(CMD_DEEP_SLEEP);
  bus.data(_cfg.piccoWaveforms ? 0x01 : 0x03);
}

// Per-board waveform/LUT injection: a board supplies its own SSD1677 config
// (booster, scan, grayscale LUTs) without editing this driver — define
// `const Ssd1677Config& yourConfig();` in namespace freeink and build with
// -DFREEINK_SSD1677_CONFIG=yourConfig. Resolution is orthogonal: every driver,
// including X3, takes its geometry from the active BoardProfile.
#ifdef FREEINK_SSD1677_CONFIG
const Ssd1677Config& FREEINK_SSD1677_CONFIG();
static const Ssd1677Config& ssd1677ActiveConfig() { return FREEINK_SSD1677_CONFIG(); }
#else
// Select the per-board config from the active profile — no extra build flag, it
// follows the -DFREEINK_DEVICE_<NAME> selection (ACTIVE.board). Boards not listed
// use the X4/GDEQ0426T82 defaults.
static const Ssd1677Config& ssd1677ActiveConfig() {
  switch (BoardConfig::ACTIVE.board) {
#if FREEINK_DEVICE_ONEPAGE
    case BoardConfig::Board::OnePage: return ssd1677OnePageConfig();
#endif
#if FREEINK_DEVICE_METALIO_EINK4
    case BoardConfig::Board::MetalioEInk4: return ssd1677MetalioConfig();
#endif
    case BoardConfig::Board::Sticky: return ssd1677StickyTextConfig();
    // Waveshare ESP32-S3-ePaper-3.97: the vendor driver's bring-up is byte-identical
    // to Seeed's (booster AE C7 C3 C0 80, border 0x01, 0x22 = F7 full / FF partial /
    // D7 fast), so it runs the same config. Grayscale LUT is Sticky's — same panel
    // class, but tune here if a unit shows banding.
    case BoardConfig::Board::WsEpaper397: return ssd1677StickyConfig();
#if FREEINK_DEVICE_PICCO
    // Onyx Picco / BOOX Tiles: per-panel config picked from the panel's user ID
    // (see ssd1677PiccoConfig).
    case BoardConfig::Board::Picco: return ssd1677PiccoConfig();
#endif
    // X4 Pro runs on the stock X4/GDEQ0426T82 config — same controller and panel
    // class, confirmed painting on hardware. No custom LUT or drive voltages needed.
    // Layers the fast-DU shortcut only when the build opts in (ssd1677X4ProConfig).
#ifdef FREEINK_X4PRO_FAST_DU_SHORTCUT
    case BoardConfig::Board::XteinkX4Pro: return ssd1677X4ProConfig();
#else
    case BoardConfig::Board::XteinkX4Pro: return ssd1677DefaultConfig();
#endif
    // X4 layers the fast-DU shortcut on the default only when the build has
    // opted in (see ssd1677X4Config); stock 0xFC parity otherwise.
#ifdef FREEINK_X4_FAST_DU_SHORTCUT
    case BoardConfig::Board::XteinkX4: return ssd1677X4Config();
#endif
    default: return ssd1677DefaultConfig();
  }
}
#endif

PanelDriver& ssd1677Driver() {
  static Ssd1677Driver instance(ssd1677ActiveConfig());
  return instance;
}

}  // namespace freeink
