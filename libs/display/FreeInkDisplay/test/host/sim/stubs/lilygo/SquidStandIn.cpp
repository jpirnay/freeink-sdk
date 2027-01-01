// SquidStandIn.h: the engine, scan, power supply and board under squid's real display object, and the heap and NVS.
// The declarations are squid's own headers, so a change of its interface stops the build here.
#include "SquidStandIn.h"

#include <SquidPanel.h>
#include <squid/squid_display.h>
#include <squid/squid_engine.h>
#include <squid/squid_scan.h>

#include <cstdlib>
#include <cstring>

#include "SimRtos.h"
#include "esp_heap_caps.h"
#include "nvs.h"

namespace simsquid {
std::function<void(const Pass&)> onPass;
Power power;
int failingScans = 0, failingPowerOffs = 0, failingStarts = 0;
const uint8_t* imageInFlight = nullptr;
int panelVcomMv = 1600, savedVcomMv = 1600;
int panelCelsius = 25;
std::vector<std::string> breaches;

namespace {
void breach(const std::string& what) {
  for (const auto& b : breaches)
    if (b == what) return;
  breaches.push_back(what);
}
bool fails(int& times) {
  if (!times) return false;
  --times;
  return true;
}
void checkDriven(const char* what) {
  if (!power.rails || !power.vcom || !power.outputs)
    breach(std::string(what) + " with the panel's supplies off: nothing reaches it");
}
}  // namespace
}  // namespace simsquid

using namespace simsquid;

// ------------------------------------------------------------------ the drawing engine (squid_engine.h)
struct squid_engine {
  uint8_t* record;
};

namespace {
// Whether the pass would drive the edges of erased ink: a pixel that turns into the background, with background that
// stays beside it. Within three pixels along the row here; the engine looks two pixels far, both ways (engine.c,
// SQUID_UPDATE_DARKEN_ERASED_EDGES). Only whether there is one matters: the panel then needs its rest.
bool erasesInk(const uint8_t* target, const uint8_t* record, uint8_t background) {
  const uint8_t both = uint8_t(background << 4 | background);
  for (size_t i = 0; i < kImageBytes; ++i) {
    if (target[i] == record[i]) continue;
    const bool low = (target[i] & 0x0F) == background && (record[i] & 0x0F) != background;
    const bool high = (target[i] >> 4) == background && (record[i] >> 4) != background;
    if (!low && !high) continue;
    const size_t column = i % (kWidth / 2);
    if (column && target[i - 1] == both && record[i - 1] == both) return true;
    if (column + 1 < kWidth / 2 && target[i + 1] == both && record[i + 1] == both) return true;
  }
  return false;
}
bool isRail(int level) { return level == 0 || level == 15; }
}  // namespace

extern "C" {

squid_err_t squid_engine_create(const squid_engine_config_t* config, squid_engine_t** out) {
  if (config->width != kWidth || config->height != kHeight || !config->glass_state_buffer) return SQUID_ERR_ARG;
  *out = new squid_engine{config->glass_state_buffer};
  std::memset(config->glass_state_buffer, 0xFF, kImageBytes);  // "It starts all white" (squid_engine.h)
  return SQUID_OK;
}
void squid_engine_destroy(squid_engine_t* engine) { delete engine; }

squid_err_t squid_engine_update(squid_engine_t* engine, const squid_update_request_t* request,
                                const squid_frame_sink_t*, squid_update_stats_t* stats) {
  *stats = {};
  const bool gray = request->mode != SQUID_MODE_DU;
  const bool oneRow = request->flags & SQUID_UPDATE_TARGET_IS_ONE_ROW;
  const bool everyPixel = request->flags & SQUID_UPDATE_DRIVE_ALL_PIXELS;
  const uint8_t* const target = request->target_image;
  bool driven = everyPixel;
  for (size_t i = 0; !oneRow && i < kImageBytes; ++i) {
    const uint8_t t = target[i], r = engine->record[i];
    if (t == r && !everyPixel) continue;
    driven = true;
    // DU brings a pixel to black or white only, and refuses the whole image otherwise.
    if (!gray && ((((t ^ r) & 0x0F) && !isRail(t & 0x0F)) || (((t ^ r) >> 4) && !isRail(t >> 4))))
      return SQUID_ERR_NOT_FOUND;
  }
  if (!driven) return SQUID_OK;  // nothing to scan

  int edges = -1;
  const bool atOnce = request->flags & SQUID_UPDATE_START_ALL_TRANSITIONS_AT_ONCE;
  if (!everyPixel && atOnce && (request->flags & SQUID_UPDATE_DARKEN_ERASED_EDGES)) edges = 0;
  if (!everyPixel && atOnce && (request->flags & SQUID_UPDATE_LIGHTEN_ERASED_EDGES)) edges = 15;
  stats->erased_edges_driven = edges >= 0 && erasesInk(target, engine->record, uint8_t(edges));

  const bool breaksOff = fails(failingScans);
  checkDriven("a refresh");
  if (onPass) onPass({target, oneRow, engine->record, everyPixel, gray, edges, breaksOff});
  stats->frames_scanned = breaksOff ? 5 : gray ? 50 : 20;
  if (breaksOff) return SQUID_ERR_SINK;  // the record stays (squid_engine.h)

  if (oneRow) {
    // The first pass of a CLEAR. No pause: the harness looks at the panel as soon as a refresh has started.
    for (int row = 0; row < kHeight; ++row)
      std::memcpy(engine->record + size_t(row) * (kWidth / 2), target, kWidth / 2);
    return SQUID_OK;
  }
  const std::vector<uint8_t> image(target, target + kImageBytes);
  imageInFlight = target;
  for (int i = 0; i < kScanPauses; ++i) {
    simrtos::pause();
    if (std::memcmp(image.data(), target, kImageBytes) != 0)
      breach("the image was written while a refresh still read it");
  }
  imageInFlight = nullptr;
  std::memcpy(engine->record, image.data(), kImageBytes);
  return SQUID_OK;
}

squid_err_t squid_engine_hold(squid_engine_t*, const squid_frame_sink_t*, int) {
  checkDriven("the panel's rest");
  simrtos::pause();
  return SQUID_OK;
}

// ------------------------------------------------------------------ the scan (squid_scan.h)
squid_err_t squid_scan_create(const squid_scan_config_t*, squid_scan_t** out) {
  static int theScan;
  *out = reinterpret_cast<squid_scan_t*>(&theScan);
  return SQUID_OK;
}
void squid_scan_destroy(squid_scan_t*) {}
const squid_scan_timing_t* squid_scan_get_timing(const squid_scan_t*) { return nullptr; }
squid_frame_sink_t squid_scan_sink(squid_scan_t*) { return {}; }
void squid_scan_get_stats(const squid_scan_t*, squid_scan_stats_t* stats) { *stats = {}; }
squid_err_t squid_scan_frame(squid_scan_t*, const uint8_t* const*, int, int) {  // the VCOM reading's idle frames
  checkDriven("a VCOM reading");
  return SQUID_OK;
}

// ------------------------------------------------------------------ heap and NVS
void* heap_caps_malloc(size_t size, int) { return fakeHeapCapsFail ? nullptr : std::malloc(size); }
void* heap_caps_calloc(size_t count, size_t size, int) { return fakeHeapCapsFail ? nullptr : std::calloc(count, size); }
void heap_caps_free(void* p) { std::free(p); }
size_t heap_caps_get_free_size(int) { return 4u * 1024u * 1024u; }

esp_err_t nvs_open(const char*, nvs_open_mode_t, nvs_handle_t* out) {
  *out = 1;
  return ESP_OK;
}
esp_err_t nvs_get_i32(nvs_handle_t, const char*, int32_t* out) {
  if (!savedVcomMv) return ESP_ERR_NVS_NOT_FOUND;
  *out = savedVcomMv;
  return ESP_OK;
}
esp_err_t nvs_set_i32(nvs_handle_t, const char*, int32_t value) {
  savedVcomMv = value;
  return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
void nvs_close(nvs_handle_t) {}

}  // extern "C"

// ------------------------------------------------------------------ the board
// Restates libs/hardware/BoardT5S3/src/LilyGoT5S3SquidPanel.cpp, which talks to the TPS65185 and the PCA9535 over I2C
// and cannot compile here. The values of kConfig are that file's.
namespace {

squid_err_t prepareBoard(void*) { return fails(failingStarts) ? SQUID_ERR_IO : SQUID_OK; }
squid_err_t powerOn(void*) {
  power.rails = power.vcom = true;
  return SQUID_OK;
}
squid_err_t powerOff(void*) {
  if (fails(failingPowerOffs)) return SQUID_ERR_IO;
  power = {};
  return SQUID_OK;
}
squid_err_t setOutputEnable(void*, bool enabled) {
  // Switched off without having been on: a power-up ahead of a refresh, which is under way for a while too.
  if (!enabled && !power.outputs) simrtos::pause();
  power.outputs = enabled;
  return SQUID_OK;
}
squid_err_t checkPower(void*) { return power.rails ? SQUID_OK : SQUID_ERR_POWER; }
squid_err_t setVcomEnabled(void*, bool enabled) {
  power.vcom = enabled;
  return SQUID_OK;
}
squid_err_t setVcomMillivolts(void*, int) { return SQUID_OK; }
squid_err_t measureVcom(void*, squid_null_frame_scanner_t scanNullFrames, void* scanner, int* millivoltsOut) {
  *millivoltsOut = panelVcomMv;
  return scanNullFrames(scanner, 5);
}
squid_err_t createPower(void*, const squid_power_options_t*, squid_power_ops_t* out) {
  *out = {};
  out->power_on = powerOn;
  out->power_off = powerOff;
  out->set_output_enable = setOutputEnable;
  out->check_power = checkPower;
  out->set_vcom_enabled = setVcomEnabled;
  out->set_vcom_millivolts = setVcomMillivolts;
  out->measure_vcom = measureVcom;
  return SQUID_OK;
}
squid_err_t getWaveforms(void*, squid_display_waveforms_t* out) {
  static int theTables;  // the engine above reads none
  out->full = out->partial = out->fast = reinterpret_cast<const squid_waveform_t*>(&theTables);
  return SQUID_OK;
}
squid_err_t readTemperature(void*, int* celsiusOut) {
  *celsiusOut = panelCelsius;
  return SQUID_OK;
}
void forcePowerOff() { power = {}; }

const squid_panel_timing_t kPanel = [] {
  squid_panel_timing_t p = {};
  p.name = "ED047TC1";
  p.width = kWidth;
  p.height = kHeight;
  p.bus_width_bits = 8;
  return p;
}();
const squid_board_t kBoard = [] {
  squid_board_t b = {};
  b.panel = &kPanel;
  b.packing = SQUID_PACKING_FIRST_PIXEL_HIGH_BITS;
  b.create_power = createPower;
  b.get_waveforms = getWaveforms;
  b.prepare = prepareBoard;
  b.read_temperature = readTemperature;
  return b;
}();
const freeink::SquidPanelConfig kConfig = [] {
  freeink::SquidPanelConfig c;
  c.board = &kBoard;
  c.defaultVcomMillivolts = 1600;
  c.powerHoldMs = 30000;
  c.grayDark = 7;
  c.grayLight = 13;
  c.darkModeGrayMoreInk = 12;
  c.darkModeGrayLessInk = 5;
  c.autoCalibrateVcomOnFirstBoot = true;
  c.forcePowerOff = forcePowerOff;
  return c;
}();

}  // namespace

namespace freeink {
const SquidPanelConfig& lilygoT5S3SquidPanel() { return kConfig; }
}  // namespace freeink
