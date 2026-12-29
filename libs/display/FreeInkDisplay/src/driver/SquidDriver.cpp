// Ported and adapted from Free-Ink/freeink-sdk#305 and Tcenova/squid
// (https://github.com/Tcenova/squid) by Tcenova, extended for ESP32-S3,
// single-push grayscale anti-aliasing, Dark Mode, 16-gray canvas dithering,
// async waveform overlap, and NVS-persisted TPS65185 VCOM calibration.

#include "SquidDriver.h"

#include <BoardConfig.h>

#if FREEINK_DRIVER_SQUID

#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <squid/squid_board.h>
#include <squid/squid_display.h>
#include <squid/squid_waveform.h>

#include <atomic>
#include <cmath>
#include <cstring>
#endif  // FREEINK_DRIVER_SQUID

namespace freeink {

#if FREEINK_DRIVER_SQUID
namespace {

#ifndef FREEINK_GRAY8_GAMMA
#define FREEINK_GRAY8_GAMMA 2.2f
#endif

constexpr const char* kNvsNamespace = "squid";
constexpr const char* kNvsKeyVcomMv = "vcom_mv";
constexpr int kMinPlausibleVcomMv = 1000;
constexpr int kMaxPlausibleVcomMv = 3000;
constexpr size_t kCacheLineAlign = 64;

#if defined(ENABLE_SERIAL_LOG)
#define SQUID_LOG(fmt, ...) Serial.printf("[squid] " fmt "\n", ##__VA_ARGS__)
#else
#define SQUID_LOG(fmt, ...) \
  do {                      \
  } while (0)
#endif

// 1-bpp (MSB = pixel 0, 1 = white -> 0xF, 0 = black -> 0x0) to SQUID 4-bpp
// (2 pixels/byte, even pixel in LOW nibble, odd pixel in HIGH nibble, little-endian uint32_t = 8 pixels).
struct SquidRailTable {
  uint32_t entry[256];
  constexpr SquidRailTable() : entry{} {
    for (uint32_t bits = 0; bits < 256; ++bits) {
      uint32_t v = 0;
      for (uint32_t px = 0; px < 8; ++px) {
        if (bits & (0x80u >> px)) {
          v |= 0xFu << (px * 4u);
        }
      }
      entry[bits] = v;
    }
  }
};
inline constexpr SquidRailTable kSquidRails{};

void expand1BitToSquid4Bit(uint8_t* dst4bpp, const uint8_t* src1bpp, uint32_t widthBytes, uint32_t height) {
  auto* dst = reinterpret_cast<uint32_t*>(dst4bpp);
  for (uint32_t n = widthBytes * height; n != 0; --n) {
    *dst++ = kSquidRails.entry[*src1bpp++];
  }
}

// Fused single-pass 32-bit composition of 1-bpp B/W base + LSB/MSB AA masks into SQUID 4-bpp:
// avoids a second 518 KB PSRAM walk and eliminates bytewise read-modify-writes.
void composeBwAndGrayToSquid4Bit(uint8_t* dst4bpp, const uint8_t* src1bpp, const uint8_t* lsb, const uint8_t* msb,
                                 uint32_t widthBytes, uint32_t height, uint8_t moreInk, uint8_t lessInk) {
  auto* dst = reinterpret_cast<uint32_t*>(dst4bpp);
  const uint32_t more = static_cast<uint32_t>(moreInk & 0x0Fu);
  const uint32_t less = static_cast<uint32_t>(lessInk & 0x0Fu);
  for (uint32_t n = widthBytes * height; n != 0; --n) {
    const uint8_t bw = *src1bpp++;
    const uint8_t l = *lsb++;
    const uint8_t selected = static_cast<uint8_t>(l | *msb++);
    uint32_t word = kSquidRails.entry[bw];
    if (selected != 0) {
      for (uint32_t px = 0; px < 8; ++px) {
        const uint8_t bit = static_cast<uint8_t>(0x80u >> px);
        if ((selected & bit) == 0) continue;
        const uint32_t shift = px * 4u;
        const uint32_t level = (l & bit) ? more : less;
        word = (word & ~(0xFu << shift)) | (level << shift);
      }
    }
    *dst++ = word;
  }
}

// Overlay LSB (moreInk) and MSB-only (lessInk) 1-bpp masks onto an already-expanded SQUID 4-bpp buffer
// (used by two-pass displayGrayscaleBase + displayGrayStart).
void overlaySquidGray(uint8_t* dst4bpp, const uint8_t* lsb, const uint8_t* msb, uint32_t widthBytes, uint32_t height,
                      uint8_t moreInk, uint8_t lessInk) {
  const uint8_t more = static_cast<uint8_t>(moreInk & 0x0Fu);
  const uint8_t less = static_cast<uint8_t>(lessInk & 0x0Fu);
  for (uint32_t n = widthBytes * height; n != 0; --n, ++lsb, ++msb, dst4bpp += 4) {
    const uint8_t l = *lsb;
    const uint8_t selected = static_cast<uint8_t>(l | *msb);
    if (selected == 0) continue;
    for (uint32_t px = 0; px < 8; ++px) {
      const uint8_t bit = static_cast<uint8_t>(0x80u >> px);
      if ((selected & bit) == 0) continue;
      const uint8_t level = (l & bit) ? more : less;
      uint8_t& pair = dst4bpp[px >> 1];
      pair = static_cast<uint8_t>((px & 1u) ? ((pair & 0x0Fu) | (level << 4)) : ((pair & 0xF0u) | level));
    }
  }
}

uint8_t* allocPsramAligned(size_t bytes) {
  auto* p = static_cast<uint8_t*>(heap_caps_aligned_alloc(kCacheLineAlign, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!p) {
    p = static_cast<uint8_t*>(heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_8BIT));
  }
  return p;
}

squid_display_t* g_display = nullptr;
uint8_t* g_front = nullptr;        // 4-bpp target image (width / 2 * height bytes)
uint8_t* g_lsb = nullptr;          // 1-bpp staged AA LSB plane
uint8_t* g_msb = nullptr;          // 1-bpp staged AA MSB plane
uint8_t* g_gray8Canvas = nullptr;  // 8-bpp lazy composition canvas (width * height bytes)

uint16_t g_w = 0;
uint16_t g_h = 0;
uint16_t g_wb = 0;
size_t g_frontBytes = 0;
size_t g_planeBytes = 0;

bool g_darkBackground = false;
bool g_forceFullNext = false;
bool g_baseStaged = false;
RefreshMode g_stagedBaseMode = RefreshMode::Fast;
bool g_vcomCalibrated = false;

uint8_t g_grayRemap[256];
uint8_t g_grayOptical[16];
uint8_t g_grayDrive = 0;
uint8_t g_grayDistinct = 4;
bool g_grayRemapReady = false;
const squid_waveform_phases_t* g_grayResponsePhases = nullptr;

TaskHandle_t g_workerTask = nullptr;
SemaphoreHandle_t g_jobReadySem = nullptr;
SemaphoreHandle_t g_jobDoneSem = nullptr;
std::atomic<bool> g_workerBusy{false};
bool g_jobInFlight = false;
squid_refresh_t g_jobRefresh = SQUID_REFRESH_FAST;
bool g_jobTurnOff = false;
bool g_jobAllowPartialFallback = false;

const char* refreshName(squid_refresh_t r) {
  switch (r) {
    case SQUID_REFRESH_FAST:
      return "FAST(DU)";
    case SQUID_REFRESH_PARTIAL:
      return "PARTIAL(GC16)";
    case SQUID_REFRESH_CLEAN:
      return "CLEAN(GL16)";
    case SQUID_REFRESH_FULL:
      return "FULL(GC16)";
    case SQUID_REFRESH_CLEAR:
      return "CLEAR(W+GC16)";
  }
  return "?";
}

void squidWorkerTask(void* /*arg*/) {
  for (;;) {
    if (xSemaphoreTake(g_jobReadySem, portMAX_DELAY) != pdTRUE) continue;

    squid_display_stats_t stats = {};
    squid_refresh_t req = g_jobRefresh;
    squid_err_t err = squid_display_update(g_display, g_front, req, &stats);
    if (err == SQUID_ERR_NOT_FOUND && g_jobAllowPartialFallback && req == SQUID_REFRESH_FAST) {
      req = SQUID_REFRESH_PARTIAL;
      err = squid_display_update(g_display, g_front, req, &stats);
    }
    if (g_jobTurnOff) {
      squid_display_power_off(g_display);
    }

    if (err != SQUID_OK) {
      SQUID_LOG("update FAILED: req=%s err=%d dur=%luus", refreshName(req), static_cast<int>(err),
                static_cast<unsigned long>(stats.duration_us));
    } else {
      SQUID_LOG(
          "update ok: mode=%s->%s frames=%d/%d dirty_rows=%d pwr=%lums ana=%luus rnd=%luus(max=%luus) total=%lums "
          "frame_avg=%luus late=%lu repeated=%lu temp=%dC",
          refreshName(req), refreshName(stats.refresh), stats.update.frames_rendered, stats.update.frames_scanned,
          stats.update.dirty_rows, static_cast<unsigned long>(stats.power_on_us / 1000u),
          static_cast<unsigned long>(stats.update.analysis_us),
          static_cast<unsigned long>(stats.update.render_total_us),
          static_cast<unsigned long>(stats.update.render_max_us), static_cast<unsigned long>(stats.duration_us / 1000u),
          static_cast<unsigned long>(stats.average_frame_us), static_cast<unsigned long>(stats.filler_frames),
          static_cast<unsigned long>(stats.repeated_frames), stats.temperature_celsius);
    }

    g_workerBusy.store(false, std::memory_order_release);
    xSemaphoreGive(g_jobDoneSem);
  }
}

void awaitWorker() {
  if (!g_jobInFlight) return;
  xSemaphoreTake(g_jobDoneSem, portMAX_DELAY);
  g_jobInFlight = false;
}

bool launchWorker(squid_refresh_t refresh, bool turnOff, bool allowPartialFallback) {
  if (!g_display || !g_front || !g_workerTask) return false;
// Half is the refresh the app cleans up with, so it has to drive the white background too. SQUID_REFRESH_CLEAN (GL16)
// leaves white on white alone, and that is where old text stays behind: on a T5S3 after 17 turns it was still 4.2 %
// (of black to white) darker than clean paper after a CLEAN, 0.5 % after a FULL.
  if (g_forceFullNext && refresh < SQUID_REFRESH_FULL) {
    refresh = SQUID_REFRESH_FULL;
  }
  g_forceFullNext = false;
  g_jobRefresh = refresh;
  g_jobTurnOff = turnOff;
  g_jobAllowPartialFallback = allowPartialFallback;
  g_jobInFlight = true;
  g_workerBusy.store(true, std::memory_order_release);
  xSemaphoreGive(g_jobReadySem);
  return true;
}

squid_refresh_t mapBwRefresh(RefreshMode mode) {
  switch (mode) {
    case RefreshMode::Full:
      return SQUID_REFRESH_CLEAR;
    case RefreshMode::Half:
      return SQUID_REFRESH_FULL;
    case RefreshMode::Fast:
    default:
      return SQUID_REFRESH_FAST;
  }
}

squid_refresh_t mapGrayRefresh(RefreshMode mode) {
  switch (mode) {
    case RefreshMode::Full:
      return SQUID_REFRESH_CLEAR;
    case RefreshMode::Half:
      return SQUID_REFRESH_FULL;
    case RefreshMode::Fast:
    default:
      return SQUID_REFRESH_PARTIAL;
  }
}

bool loadSavedVcomMv(int* outMv) {
  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) return false;
  int32_t val = 0;
  const esp_err_t err = nvs_get_i32(handle, kNvsKeyVcomMv, &val);
  nvs_close(handle);
  if (err != ESP_OK || val < kMinPlausibleVcomMv || val > kMaxPlausibleVcomMv) return false;
  *outMv = static_cast<int>(val);
  return true;
}

void saveVcomMv(int mv) {
  if (mv < kMinPlausibleVcomMv || mv > kMaxPlausibleVcomMv) return;
  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
  if (nvs_set_i32(handle, kNvsKeyVcomMv, static_cast<int32_t>(mv)) == ESP_OK) {
    nvs_commit(handle);
  }
  nvs_close(handle);
}

bool runAndPersistVcomCalibration() {
  if (!g_display) return false;
  awaitWorker();
  int measuredMv = 0;
  const squid_err_t err = squid_display_calibrate_vcom(g_display, &measuredMv);
  if (err != SQUID_OK || measuredMv < kMinPlausibleVcomMv || measuredMv > kMaxPlausibleVcomMv) {
    SQUID_LOG("VCOM calibration failed (err=%d measured=%dmV); keeping previous VCOM", static_cast<int>(err),
              measuredMv);
    return false;
  }
  saveVcomMv(measuredMv);
  g_vcomCalibrated = true;
  SQUID_LOG("VCOM calibrated and saved to NVS: -%d mV", measuredMv);
  return true;
}

// Derive the panel's true optical impulse-response curve g_grayOptical[0..15] from SQUID's
// 2D GC16 waveform table (simulating 0 -> level net white drive steps) and invert it across
// plateau boundaries (e.g. ED047TC2 levels 8..11 all land at optical step 9 at 24 C), so
// equal steps of 8-bit input luminance map to equal steps of optical reflectance and 4x4
// Bayer dithering always pairs two optically distinct levels.
void updateSquidGrayResponseForTemp(const squid_board_t* board, int celsius) {
  if (!board || !board->get_waveforms) return;

  squid_display_waveforms_t wfs = {};
  if (board->get_waveforms(board->context, &wfs) != SQUID_OK || !wfs.full) return;
  const squid_waveform_phases_t* phases = squid_waveform_find_phases(wfs.full, SQUID_MODE_GC16, celsius);
  if (!phases) return;
  if (g_grayRemapReady && phases == g_grayResponsePhases) return;

  const int phaseCount = squid_waveform_phase_count(phases);
  if (phaseCount <= 0) return;

  // Measure net drive from black (level 0 -> level) across the GC16 table.
  int rawPos[16] = {};
  int minPos = 0;
  for (int level = 0; level < 16; ++level) {
    int pos = 0;
    for (int p = 0; p < phaseCount; ++p) {
      const uint8_t code = squid_waveform_drive_code(phases, p, 0, static_cast<uint8_t>(level));
      if (code == SQUID_DRIVE_TOWARD_BLACK) {
        --pos;
      } else if (code == SQUID_DRIVE_TOWARD_WHITE) {
        ++pos;
      }
    }
    rawPos[level] = pos;
    if (pos < minPos) minPos = pos;
  }

  // Shift so level 0 sits at >= 0 and verify monotonic non-decreasing response.
  const int bias = (minPos < 0) ? -minPos : 0;
  for (int level = 0; level < 16; ++level) {
    rawPos[level] += bias;
  }
  const int drive = rawPos[15] - rawPos[0];
  bool monotonic = drive >= 2;
  for (int level = 1; level < 16 && monotonic; ++level) {
    if (rawPos[level] < rawPos[level - 1]) monotonic = false;
  }

  if (!monotonic) {
    // Fallback for non-monotonic / custom 2D tables: pure gamma brightening across 16 levels.
    g_grayDrive = 15;
    g_grayDistinct = 16;
    for (int level = 0; level < 16; ++level) g_grayOptical[level] = static_cast<uint8_t>(level);
    for (int v = 0; v < 256; ++v) {
      const float brightened = powf(static_cast<float>(v) / 255.0f, 1.0f / (FREEINK_GRAY8_GAMMA));
      const int byte = static_cast<int>(brightened * 255.0f + 0.5f);
      g_grayRemap[v] = static_cast<uint8_t>(byte < 0 ? 0 : (byte > 255 ? 255 : byte));
    }
    g_grayResponsePhases = phases;
    g_grayRemapReady = true;
    SQUID_LOG("gray response: 16 nominal levels (non-separable GC16), gamma=%.2f",
              static_cast<double>(FREEINK_GRAY8_GAMMA));
    return;
  }

  bool seen[128] = {false};
  uint8_t distinct = 0;
  for (int level = 0; level < 16; ++level) {
    const int norm = rawPos[level] - rawPos[0];
    const uint8_t clamped = static_cast<uint8_t>(norm > 127 ? 127 : norm);
    g_grayOptical[level] = clamped;
    if (!seen[clamped]) {
      seen[clamped] = true;
      ++distinct;
    }
  }
  g_grayDrive = g_grayOptical[15];
  g_grayDistinct = distinct;

  for (int v = 0; v < 256; ++v) {
    const float brightened = powf(static_cast<float>(v) / 255.0f, 1.0f / (FREEINK_GRAY8_GAMMA));
    const float target = brightened * static_cast<float>(g_grayDrive);
    if (target >= static_cast<float>(g_grayOptical[15])) {
      g_grayRemap[v] = 255;
      continue;
    }
    // Pick the LAST level of any optical plateau <= target so Bayer dithering pairs
    // it with level (lower + 1) of a genuinely different optical reflectance.
    int lower = 0;
    for (int level = 0; level < 15; ++level) {
      if (static_cast<float>(g_grayOptical[level]) <= target && static_cast<float>(g_grayOptical[level + 1]) > target) {
        lower = level;
      }
    }
    const float lo = static_cast<float>(g_grayOptical[lower]);
    const float hi = static_cast<float>(g_grayOptical[lower + 1]);
    const float frac = (hi > lo) ? (target - lo) / (hi - lo) : 0.0f;
    // displayGray8Canvas() quantises byte c via ((c + bayer - 8) >> 4), so c = level * 16 + 8
    // lands on `level` across every Bayer cell and intermediate values dither in sixteenths.
    const int byte = static_cast<int>((static_cast<float>(lower) + frac) * 16.0f + 8.5f);
    g_grayRemap[v] = static_cast<uint8_t>(byte < 0 ? 0 : (byte > 255 ? 255 : byte));
  }
  g_grayResponsePhases = phases;
  g_grayRemapReady = true;
  SQUID_LOG("gray response (%dC): %u drive steps, %u distinct optical levels, gamma=%.2f", celsius,
            static_cast<unsigned>(g_grayDrive), static_cast<unsigned>(g_grayDistinct),
            static_cast<double>(FREEINK_GRAY8_GAMMA));
}

void buildSquidGrayResponse(const squid_board_t* board) {
  g_grayRemapReady = false;
  g_grayResponsePhases = nullptr;
  g_grayDistinct = 4;
  int celsius = 25;
  if (board && board->read_temperature) {
    int readC = 25;
    if (board->read_temperature(board->context, &readC) == SQUID_OK && readC >= -20 && readC <= 70) {
      celsius = readC;
    }
  }
  updateSquidGrayResponseForTemp(board, celsius);
}

}  // namespace
#endif  // FREEINK_DRIVER_SQUID

SquidDriver::SquidDriver(const SquidPanelConfig& cfg) : _cfg(cfg) {}

PanelGeometry SquidDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void SquidDriver::begin(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (g_display) return;

  g_w = BoardConfig::ACTIVE.displayWidth;
  g_h = BoardConfig::ACTIVE.displayHeight;
  g_wb = g_w / 8;
  g_frontBytes = (static_cast<size_t>(g_w) / 2u) * g_h;
  g_planeBytes = static_cast<size_t>(g_wb) * g_h;

  const size_t dmaBefore = heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  const size_t psramBefore = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

  if (!g_front) g_front = allocPsramAligned(g_frontBytes);
  if (!g_lsb) g_lsb = allocPsramAligned(g_planeBytes);
  if (!g_msb) g_msb = allocPsramAligned(g_planeBytes);
  if (g_front) memset(g_front, 0xFF, g_frontBytes);
  if (g_lsb) memset(g_lsb, 0, g_planeBytes);
  if (g_msb) memset(g_msb, 0, g_planeBytes);

  int vcomMv = _cfg.defaultVcomMillivolts > 0 ? _cfg.defaultVcomMillivolts : 1600;
  int savedMv = 0;
  if (loadSavedVcomMv(&savedMv)) {
    vcomMv = savedMv;
    g_vcomCalibrated = true;
    SQUID_LOG("loaded calibrated VCOM from NVS: -%d mV", vcomMv);
  } else {
    g_vcomCalibrated = false;
    SQUID_LOG("no NVS VCOM entry; starting with default -%d mV", vcomMv);
  }

  const squid_display_config_t dispCfg = {
      .board = _cfg.board,
      .vcom_millivolts = vcomMv,
      .power_hold_ms = _cfg.powerHoldMs,
      .frame_buffer_count = 3,
  };
  const squid_err_t err = squid_display_create(&dispCfg, &g_display);
  if (err != SQUID_OK || !g_display) {
    SQUID_LOG("squid_display_create FAILED (err=%d)", static_cast<int>(err));
    return;
  }

  if (!g_jobReadySem) g_jobReadySem = xSemaphoreCreateBinary();
  if (!g_jobDoneSem) g_jobDoneSem = xSemaphoreCreateBinary();
  if (!g_workerTask && g_jobReadySem && g_jobDoneSem) {
    const UBaseType_t prio = (configMAX_PRIORITIES > 6) ? 5 : (configMAX_PRIORITIES - 1);
    xTaskCreate(squidWorkerTask, "squid_worker", 4096, nullptr, prio, &g_workerTask);
  }

  buildSquidGrayResponse(_cfg.board);

  const squid_scan_timing_t* timing = squid_display_timing(g_display);
  const size_t dmaAfter = heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  const size_t psramAfter = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  SQUID_LOG("init ok: %ux%u pclk=%luHz frame=%luus (%lu.%03luHz) internal_dma=-%uB psram=-%uKB",
            static_cast<unsigned>(g_w), static_cast<unsigned>(g_h),
            static_cast<unsigned long>(timing ? timing->pixel_clock_hz : 0),
            static_cast<unsigned long>(timing ? timing->frame_us : 0),
            static_cast<unsigned long>(timing ? timing->frame_rate_millihertz / 1000u : 0),
            static_cast<unsigned long>(timing ? timing->frame_rate_millihertz % 1000u : 0),
            static_cast<unsigned>(dmaBefore > dmaAfter ? dmaBefore - dmaAfter : 0),
            static_cast<unsigned>((psramBefore > psramAfter ? psramBefore - psramAfter : 0) / 1024u));

  if (!g_vcomCalibrated && _cfg.autoCalibrateVcomOnFirstBoot) {
    runAndPersistVcomCalibration();
  }
#endif
}

void SquidDriver::deepSleep(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  awaitWorker();
  if (g_display) {
    squid_display_power_off(g_display);
  }
  if (_cfg.forcePowerOff) {
    _cfg.forcePowerOff();
  }
#endif
}

void SquidDriver::powerOffBetweenFrames(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  awaitWorker();
  if (g_display) {
    squid_display_power_off(g_display);
  }
#endif
}

void SquidDriver::refreshVcom(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  runAndPersistVcomCalibration();
#endif
}

bool SquidDriver::wantsVcomReading() const {
#if FREEINK_DRIVER_SQUID
  return !g_vcomCalibrated;
#else
  return false;
#endif
}

bool SquidDriver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
#if FREEINK_DRIVER_SQUID
  if (!fb || !g_front || !g_display) return false;
  awaitWorker();
  g_baseStaged = false;
  expand1BitToSquid4Bit(g_front, fb, g_wb, g_h);
  return launchWorker(mapBwRefresh(mode), turnOff, /*allowPartialFallback=*/true);
#else
  (void)fb;
  (void)mode;
  (void)turnOff;
  return false;
#endif
}

void SquidDriver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  (void)fb;
#if FREEINK_DRIVER_SQUID
  awaitWorker();
#endif
}

bool SquidDriver::waveformRunning(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  return g_workerBusy.load(std::memory_order_acquire);
#else
  return false;
#endif
}

void SquidDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  if (displayStart(bus, fb, prev, mode, turnOff)) {
    displayFinish(bus, fb);
  }
}

void SquidDriver::setBackgroundHint(bool darkBackground) {
#if FREEINK_DRIVER_SQUID
  g_darkBackground = darkBackground;
#else
  (void)darkBackground;
#endif
}

bool SquidDriver::displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (!fb || !g_front || !g_lsb || !g_msb || !g_display) return false;
  awaitWorker();
  g_baseStaged = false;
  const uint8_t moreInk = g_darkBackground ? _cfg.darkModeGrayMoreInk : _cfg.grayDark;
  const uint8_t lessInk = g_darkBackground ? _cfg.darkModeGrayLessInk : _cfg.grayLight;
  composeBwAndGrayToSquid4Bit(g_front, fb, g_lsb, g_msb, g_wb, g_h, moreInk, lessInk);
  return launchWorker(mapGrayRefresh(mode), turnOff, /*allowPartialFallback=*/false);
#else
  (void)fb;
  (void)mode;
  (void)turnOff;
  return false;
#endif
}

void SquidDriver::displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) {
  if (displayGrayFrameStart(bus, fb, mode, turnOff)) {
    displayFinish(bus, fb);
  }
}

void SquidDriver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  (void)bus;
  (void)turnOff;
#if FREEINK_DRIVER_SQUID
  if (!fb || !g_front) return;
  awaitWorker();
  expand1BitToSquid4Bit(g_front, fb, g_wb, g_h);
  g_baseStaged = true;
  g_stagedBaseMode = fallback;
#else
  (void)fb;
  (void)fallback;
#endif
}

void SquidDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (g_lsb && lsb) memcpy(g_lsb, lsb, g_planeBytes);
#else
  (void)lsb;
#endif
}

void SquidDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (g_msb && msb) memcpy(g_msb, msb, g_planeBytes);
#else
  (void)msb;
#endif
}

void SquidDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  uint8_t* dst = (plane == GrayPlane::Lsb) ? g_lsb : g_msb;
  if (!dst || !rows || yStart >= g_h) return;
  const uint16_t clampedRows = (numRows > g_h - yStart) ? static_cast<uint16_t>(g_h - yStart) : numRows;
  memcpy(dst + static_cast<size_t>(yStart) * g_wb, rows, static_cast<size_t>(clampedRows) * g_wb);
#else
  (void)plane;
  (void)rows;
  (void)yStart;
  (void)numRows;
#endif
}

bool SquidDriver::displayGrayStart(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                   bool factoryMode) {
  (void)bus;
  (void)fb;
  (void)lut;
  (void)factoryMode;
#if FREEINK_DRIVER_SQUID
  if (!g_front || !g_lsb || !g_msb || !g_display) return false;
  awaitWorker();
  const RefreshMode baseMode = g_baseStaged ? g_stagedBaseMode : RefreshMode::Fast;
  g_baseStaged = false;
  const uint8_t moreInk = g_darkBackground ? _cfg.darkModeGrayMoreInk : _cfg.grayDark;
  const uint8_t lessInk = g_darkBackground ? _cfg.darkModeGrayLessInk : _cfg.grayLight;
  overlaySquidGray(g_front, g_lsb, g_msb, g_wb, g_h, moreInk, lessInk);
  return launchWorker(mapGrayRefresh(baseMode), turnOff, /*allowPartialFallback=*/false);
#else
  (void)turnOff;
  return false;
#endif
}

void SquidDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  if (displayGrayStart(bus, fb, turnOff, lut, factoryMode)) {
    displayFinish(bus, fb);
  }
}

void SquidDriver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  awaitWorker();
  g_baseStaged = false;
  if (bw && g_front) {
    expand1BitToSquid4Bit(g_front, bw, g_wb, g_h);
  }
#else
  (void)bw;
#endif
}

uint8_t SquidDriver::grayLevels() const {
#if FREEINK_DRIVER_SQUID
  return g_grayRemapReady ? g_grayDistinct : 4;
#else
  return 4;
#endif
}

uint8_t* SquidDriver::borrowGray8Canvas(uint16_t* stride) {
#if FREEINK_DRIVER_SQUID
  if (!g_grayRemapReady || g_w == 0 || g_h == 0) return nullptr;
  awaitWorker();
  if (!g_gray8Canvas) {
    g_gray8Canvas = allocPsramAligned(static_cast<size_t>(g_w) * g_h);
  }
  if (!g_gray8Canvas) return nullptr;
  if (stride) *stride = g_w;
  return g_gray8Canvas;
#else
  (void)stride;
  return nullptr;
#endif
}

bool SquidDriver::displayGray8Canvas(EpdBus& bus, RefreshMode mode, bool turnOff) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (!g_gray8Canvas || !g_front || !g_display) return false;
  awaitWorker();
  g_baseStaged = false;

  if (_cfg.board && _cfg.board->read_temperature) {
    int celsius = 25;
    if (_cfg.board->read_temperature(_cfg.board->context, &celsius) == SQUID_OK && celsius >= -20 && celsius <= 70) {
      updateSquidGrayResponseForTemp(_cfg.board, celsius);
    }
  }

  static constexpr uint8_t kBayer4x4[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  for (uint16_t y = 0; y < g_h; ++y) {
    const uint8_t* srcRow = g_gray8Canvas + static_cast<size_t>(y) * g_w;
    uint8_t* dstRow = g_front + static_cast<size_t>(y) * (g_w / 2u);
    const uint8_t* bayerRow = &kBayer4x4[(y & 3u) << 2];
    for (uint16_t x = 0; x < g_w; x += 2) {
      const uint8_t c0 = g_grayRemapReady ? g_grayRemap[srcRow[x]] : srcRow[x];
      const uint8_t c1 = g_grayRemapReady ? g_grayRemap[srcRow[x + 1]] : srcRow[x + 1];
      const int l0 = (static_cast<int>(c0) + bayerRow[x & 3u] - 8) >> 4;
      const int l1 = (static_cast<int>(c1) + bayerRow[(x + 1u) & 3u] - 8) >> 4;
      const uint8_t n0 = static_cast<uint8_t>(l0 < 0 ? 0 : (l0 > 15 ? 15 : l0));
      const uint8_t n1 = static_cast<uint8_t>(l1 < 0 ? 0 : (l1 > 15 ? 15 : l1));
      dstRow[x >> 1] = static_cast<uint8_t>(n0 | (n1 << 4));
    }
  }

  // SQUID's 2D GC16 table drives every pixel from its tracked glass_state to its exact 4-bit
  // target in a single pass (~625 ms), matching LgfxEpdDriver's single clean-bank push without
  // an unnecessary extra white-clear pass.
  (void)mode;
  if (launchWorker(SQUID_REFRESH_FULL, turnOff, /*allowPartialFallback=*/false)) {
    awaitWorker();
    return true;
  }
  return false;
#else
  (void)mode;
  (void)turnOff;
  return false;
#endif
}

bool SquidDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, RefreshMode mode, bool turnOff) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (!levels || !g_front || !g_display) return false;
  awaitWorker();
  g_baseStaged = false;

  // PanelDriver::displayGray16Image passes 0 = white .. 15 = black, high nibble = left (even) pixel.
  // SQUID expects 0 = black .. 15 = white, low nibble = left (even) pixel.
  for (size_t i = 0; i < g_frontBytes; ++i) {
    const uint8_t b = levels[i];
    const uint8_t even = static_cast<uint8_t>(15u - (b >> 4));
    const uint8_t odd = static_cast<uint8_t>(15u - (b & 0x0Fu));
    g_front[i] = static_cast<uint8_t>(even | (odd << 4));
  }

  const squid_refresh_t refresh = (mode == RefreshMode::Fast)   ? SQUID_REFRESH_PARTIAL
                                  : (mode == RefreshMode::Full) ? SQUID_REFRESH_CLEAR
                                                                : SQUID_REFRESH_FULL;
  if (launchWorker(refresh, turnOff, /*allowPartialFallback=*/false)) {
    awaitWorker();
    return true;
  }
  return false;
#else
  (void)levels;
  (void)mode;
  (void)turnOff;
  return false;
#endif
}

void SquidDriver::requestResync(uint8_t settlePasses) {
#if FREEINK_DRIVER_SQUID
  if (settlePasses > 0) g_forceFullNext = true;
#else
  (void)settlePasses;
#endif
}

void SquidDriver::skipInitialResync() {
#if FREEINK_DRIVER_SQUID
  if (g_display && g_front) {
    awaitWorker();
    squid_display_set_glass(g_display, g_front);
  }
#endif
}

#if FREEINK_DRIVER_SQUID && FREEINK_DEVICE_LILYGO
const SquidPanelConfig& lilygoT5S3SquidPanel();
PanelDriver& squidDriver() {
  static SquidDriver instance(lilygoT5S3SquidPanel());
  return instance;
}
#elif FREEINK_DRIVER_SQUID && defined(FREEINK_SQUID_PANEL_CONFIG)
const SquidPanelConfig& FREEINK_SQUID_PANEL_CONFIG();
PanelDriver& squidDriver() {
  static SquidDriver instance(FREEINK_SQUID_PANEL_CONFIG());
  return instance;
}
#elif FREEINK_DRIVER_SQUID
#error \
    "FREEINK_DRIVER_SQUID requires a board panel config: define `const SquidPanelConfig& yourPanel();` in namespace freeink and build with -DFREEINK_SQUID_PANEL_CONFIG=yourPanel"
#else
PanelDriver& squidDriver() {
  static const SquidPanelConfig kNone = {};
  static SquidDriver instance(kNone);
  return instance;
}
#endif

}  // namespace freeink
