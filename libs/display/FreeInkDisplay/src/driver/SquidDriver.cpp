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

#include <atomic>
#include <cstring>

#include "SquidTone.h"
#endif  // FREEINK_DRIVER_SQUID

namespace freeink {

#if FREEINK_DRIVER_SQUID
namespace {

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

TaskHandle_t g_workerTask = nullptr;
SemaphoreHandle_t g_jobReadySem = nullptr;
SemaphoreHandle_t g_jobDoneSem = nullptr;
std::atomic<bool> g_workerBusy{false};
// Jobs given to the worker that it has not left yet: g_workerBusy ends with the refresh, this only after the rest that
// may follow it. A count, because the next job can be given while the rest is being cut short for it.
std::atomic<int> g_jobsUnderWay{0};
// The rails are known to be down: set by a power-off that worked, cleared by what may raise them. The hold's own timer
// ends without a word, so false means "may still be up".
std::atomic<bool> g_panelOff{false};
uint32_t g_powerOffFailedMs = 0;  // powerOffBetweenFrames(), 0: the last one worked
constexpr uint32_t kPowerOffRetryMs = 10000;
std::atomic<bool> g_lastFrameShown{true};
bool g_jobInFlight = false;
bool g_jobIsPowerOn = false;  // the job in flight only powers the panel up; it leaves g_front alone
squid_refresh_t g_jobRefresh = SQUID_REFRESH_FAST;
bool g_jobTurnOff = false;
bool g_jobDarkBackground = false;
bool g_jobAllowPartialFallback = false;
uint32_t g_composeUs = 0;     // what filling g_front took for the next refresh, 0: not measured
uint32_t g_jobComposeUs = 0;  // the same for the one in flight

const char* refreshName(squid_refresh_t r) {
  switch (r) {
    case SQUID_REFRESH_FAST:
      return "FAST(DU)";
    case SQUID_REFRESH_PARTIAL:
      return "PARTIAL(GC16)";
    case SQUID_REFRESH_FULL:
      return "FULL(GC16)";
    case SQUID_REFRESH_CLEAR:
      return "CLEAR(2xGC16)";
  }
  return "?";
}

void giveJob() {
  g_jobsUnderWay.fetch_add(1, std::memory_order_acq_rel);
  xSemaphoreGive(g_jobReadySem);
}

bool powerOffPanel() {
  const bool off = squid_display_power_off(g_display) == SQUID_OK;
  if (off) g_panelOff.store(true, std::memory_order_release);
  return off;
}

// Whether the worker has nothing else to do: a new job ends the panel's rest.
bool noJobWaiting(void* /*context*/) { return uxSemaphoreGetCount(g_jobReadySem) == 0; }

void squidWorkerTask(void* /*arg*/) {
  for (;;) {
    if (xSemaphoreTake(g_jobReadySem, portMAX_DELAY) != pdTRUE) continue;
    // Here and not in giveJob(): the power-off that ends the job before this one may still be running then.
    g_panelOff.store(false, std::memory_order_release);

    if (g_jobIsPowerOn) {
      squid_display_power_on(g_display);  // a failure is the refresh's to report: it powers up again itself
      g_jobsUnderWay.fetch_sub(1, std::memory_order_acq_rel);
      xSemaphoreGive(g_jobDoneSem);
      continue;
    }

    squid_display_stats_t stats = {};
    squid_refresh_t req = g_jobRefresh;
    [[maybe_unused]] const uint32_t composeUs = g_jobComposeUs;
    squid_display_set_background(g_display, g_jobDarkBackground);
    squid_err_t err = squid_display_update(g_display, g_front, req, &stats);
    if (err == SQUID_ERR_NOT_FOUND && g_jobAllowPartialFallback && req == SQUID_REFRESH_FAST) {
      req = SQUID_REFRESH_PARTIAL;
      err = squid_display_update(g_display, g_front, req, &stats);
    }
    if (err != SQUID_OK) {
      // The image is still in g_front, so try once more here: a lost I2C write or one late interrupt does not come
      // twice. The display makes it a CLEAR when part of the first waveform reached the panel.
      SQUID_LOG("update FAILED: req=%s err=%d frames=%d gap=%luus dur=%luus, trying again", refreshName(req),
                static_cast<int>(err), stats.update.frames_scanned,
                static_cast<unsigned long>(stats.longest_refill_gap_us), static_cast<unsigned long>(stats.duration_us));
      req = SQUID_REFRESH_FULL;
      err = squid_display_update(g_display, g_front, req, &stats);
    }
    g_lastFrameShown.store(err == SQUID_OK, std::memory_order_release);
    // After driven edges the panel rests for half a second. The page is there, so nobody waits for that.
    const bool turnOffLater = g_jobTurnOff && stats.update.erased_edges_driven;
    if (g_jobTurnOff && !turnOffLater) {
      powerOffPanel();
    }
    g_workerBusy.store(false, std::memory_order_release);
    xSemaphoreGive(g_jobDoneSem);

    // From here on the g_job fields may already be those of the next refresh.
    if (err != SQUID_OK) {
      SQUID_LOG("update FAILED twice: err=%d dur=%luus", static_cast<int>(err),
                static_cast<unsigned long>(stats.duration_us));
    } else {
      SQUID_LOG(
          "update ok: mode=%s->%s frames=%d/%d dirty_rows=%d pwr=%lums ana=%luus rnd=%luus(max=%luus) total=%lums "
          "frame_avg=%luus late=%lu repeated=%lu gap=%luus temp=%dC",
          refreshName(req), refreshName(stats.refresh), stats.update.frames_rendered, stats.update.frames_scanned,
          stats.update.dirty_rows, static_cast<unsigned long>(stats.power_on_us / 1000u),
          static_cast<unsigned long>(stats.update.analysis_us),
          static_cast<unsigned long>(stats.update.render_total_us),
          static_cast<unsigned long>(stats.update.render_max_us), static_cast<unsigned long>(stats.duration_us / 1000u),
          static_cast<unsigned long>(stats.average_frame_us), static_cast<unsigned long>(stats.filler_frames),
          static_cast<unsigned long>(stats.repeated_frames), static_cast<unsigned long>(stats.longest_refill_gap_us),
          stats.temperature_celsius);
      SQUID_LOG(
          "timing: compose %luus, scan after %luus (temp %luus plan %ldus first frame %ldus started after %d) waited %ldus "
          "commit %ldus frames %lu..%luus decisions missed=%lu late=%lu rows drawn=%d idle=%d phases=%d->%d stack free=%u",
          static_cast<unsigned long>(composeUs), static_cast<unsigned long>(stats.scan_start_us),
          static_cast<unsigned long>(stats.temperature_us),
          static_cast<long>(stats.update.planning_us), static_cast<long>(stats.update.first_frame_render_us),
          stats.update.runs_before_start, static_cast<long>(stats.update.sink_wait_total_us),
          static_cast<long>(stats.update.glass_commit_us),
          static_cast<unsigned long>(stats.shortest_frame_us), static_cast<unsigned long>(stats.longest_frame_us),
          static_cast<unsigned long>(stats.missed_decisions), static_cast<unsigned long>(stats.late_decisions),
          stats.update.rows_rendered, stats.update.rows_skipped_idle_in_phase, stats.update.waveform_phases,
          stats.update.rescheduled_phases, static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    }

    [[maybe_unused]] const uint32_t restStartMs = millis();
    if (!squid_display_rest(g_display, noJobWaiting, nullptr)) {
      SQUID_LOG("rest cut short after %lums", static_cast<unsigned long>(millis() - restStartMs));
    } else if (stats.update.erased_edges_driven) {
      SQUID_LOG("rested for %lums", static_cast<unsigned long>(millis() - restStartMs));
    }
    if (turnOffLater && noJobWaiting(nullptr)) powerOffPanel();
    g_jobsUnderWay.fetch_sub(1, std::memory_order_acq_rel);
  }
}

// Creates the display and its worker; true when both are there. Without them the screen stays as it is, and one lost
// I2C write at boot is enough to get here, so every refresh tries again.
bool ensureDisplay(const SquidPanelConfig& cfg);

void awaitWorker() {
  if (!g_jobInFlight) return;
  xSemaphoreTake(g_jobDoneSem, portMAX_DELAY);
  g_jobInFlight = false;
}

// Before g_front is written: a refresh in flight reads it, a power-on does not.
void awaitRefresh() {
  if (!g_jobIsPowerOn) awaitWorker();
}

bool launchWorker(squid_refresh_t refresh, bool turnOff, bool allowPartialFallback) {
  if (!g_display || !g_front || !g_workerTask) return false;
  awaitWorker();  // a power-on that beginPowerOn() started
  if (g_forceFullNext && refresh < SQUID_REFRESH_FULL) {
    refresh = SQUID_REFRESH_FULL;
  }
  g_forceFullNext = false;
  g_jobRefresh = refresh;
  g_jobTurnOff = turnOff;
  g_jobDarkBackground = g_darkBackground;
  g_jobAllowPartialFallback = allowPartialFallback;
  g_jobComposeUs = g_composeUs;
  g_composeUs = 0;
  g_jobIsPowerOn = false;
  g_jobInFlight = true;
  g_workerBusy.store(true, std::memory_order_release);
  giveJob();
  return true;
}

// Half is the refresh the app cleans up with, so it has to drive the white background too. The GL16 mode of
// the tables leaves white on white alone, and that is where old text stays behind: on a T5S3 after 17 turns it was still
// 4.2 % (of black to white) darker than clean paper after a GL16 refresh, 0.5 % after a FULL.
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
  esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_i32(handle, kNvsKeyVcomMv, static_cast<int32_t>(mv));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK) SQUID_LOG("VCOM not saved (err=%d): the next start measures it again", static_cast<int>(err));
}

bool runAndPersistVcomCalibration() {
  if (!g_display) return false;
  awaitWorker();
  int measuredMv = 0;
  g_panelOff.store(false, std::memory_order_release);
  const squid_err_t err = squid_display_calibrate_vcom(g_display, &measuredMv);
  // Again: a late power-off of the worker can have come in between, and the reading leaves the supplies up.
  g_panelOff.store(false, std::memory_order_release);
  if (err != SQUID_OK || measuredMv < kMinPlausibleVcomMv || measuredMv > kMaxPlausibleVcomMv) {
    SQUID_LOG("VCOM calibration failed (err=%d measured=%dmV); keeping previous VCOM", static_cast<int>(err),
              measuredMv);
    return false;
  }
  saveVcomMv(measuredMv);
  g_vcomCalibrated = true;
  SQUID_LOG("VCOM calibrated: -%d mV", measuredMv);
  return true;
}

bool ensureWorker() {
  if (g_workerTask) return true;
  if (!g_jobReadySem) g_jobReadySem = xSemaphoreCreateBinary();
  if (!g_jobDoneSem) g_jobDoneSem = xSemaphoreCreateBinary();
  if (g_jobReadySem && g_jobDoneSem) {
    const UBaseType_t prio = (configMAX_PRIORITIES > 6) ? 5 : (configMAX_PRIORITIES - 1);
    if (xTaskCreate(squidWorkerTask, "squid_worker", 4096, nullptr, prio, &g_workerTask) != pdPASS) {
      g_workerTask = nullptr;
    }
  }
  if (!g_workerTask) SQUID_LOG("no memory for the worker task: refresh not shown");
  return g_workerTask != nullptr;
}

// The board, with its temperature reading passed through here: the display picks the waveform by it and says which only
// with the finished refresh, but displayGray8Canvas() needs it before.
squid_board_t g_board = {};
squid_err_t (*g_boardReadTemperature)(void* context, int* celsiusOut) = nullptr;
std::atomic<int> g_panelCelsius{squid_tone::kUnknownCelsius};

squid_err_t readTemperature(void* context, int* celsiusOut) {
  const squid_err_t err = g_boardReadTemperature(context, celsiusOut);
  // After a failed reading the display keeps the last good one, and so does this.
  if (err == SQUID_OK) g_panelCelsius.store(*celsiusOut, std::memory_order_release);
  return err;
}

bool ensureDisplay(const SquidPanelConfig& cfg) {
  if (g_display) return ensureWorker();
  if (!g_front) return false;
  const size_t dmaBefore = heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  const size_t psramBefore = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  int vcomMv = cfg.defaultVcomMillivolts > 0 ? cfg.defaultVcomMillivolts : 1600;
  int savedMv = 0;
  if (loadSavedVcomMv(&savedMv)) {
    vcomMv = savedMv;
    g_vcomCalibrated = true;
    SQUID_LOG("loaded calibrated VCOM from NVS: -%d mV", vcomMv);
  } else {
    g_vcomCalibrated = false;
    SQUID_LOG("no NVS VCOM entry; starting with default -%d mV", vcomMv);
  }

  if (cfg.board) {
    g_board = *cfg.board;
    g_boardReadTemperature = g_board.read_temperature;
    if (g_boardReadTemperature) g_board.read_temperature = readTemperature;
  }
  const squid_display_config_t dispCfg = {
      .board = cfg.board ? &g_board : nullptr,
      .vcom_millivolts = vcomMv,
      .power_hold_ms = cfg.powerHoldMs,
      .frame_buffer_count = 3,
  };
  const squid_err_t err = squid_display_create(&dispCfg, &g_display);
  if (err != SQUID_OK || !g_display) {
    SQUID_LOG("squid_display_create FAILED (err=%d)", static_cast<int>(err));
    g_lastFrameShown.store(false, std::memory_order_release);
    return false;
  }

  const bool workerReady = ensureWorker();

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

  if (!g_vcomCalibrated && cfg.autoCalibrateVcomOnFirstBoot) {
    runAndPersistVcomCalibration();
  }
  return workerReady;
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

  if (!g_front) g_front = allocPsramAligned(g_frontBytes);
  if (!g_lsb) g_lsb = allocPsramAligned(g_planeBytes);
  if (!g_msb) g_msb = allocPsramAligned(g_planeBytes);
  if (g_front) memset(g_front, 0xFF, g_frontBytes);
  if (g_lsb) memset(g_lsb, 0, g_planeBytes);
  if (g_msb) memset(g_msb, 0, g_planeBytes);

  ensureDisplay(_cfg);
#endif
}

void SquidDriver::deepSleep(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  awaitWorker();
  if (g_display) {
    squid_display_rest(g_display, nullptr, nullptr);  // nothing can do it later
    powerOffPanel();
  }
  if (_cfg.forcePowerOff) {
    _cfg.forcePowerOff();
  }
#endif
}

void SquidDriver::powerOffBetweenFrames(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  if (g_jobsUnderWay.load(std::memory_order_acquire) != 0) return;
  awaitWorker();
  if (!g_display || g_panelOff.load(std::memory_order_acquire)) return;
  // A power supply that does not answer takes a second to give up: not on every call of an idle loop.
  if (g_powerOffFailedMs != 0 && millis() - g_powerOffFailedMs < kPowerOffRetryMs) return;
  g_powerOffFailedMs = powerOffPanel() ? 0 : (millis() | 1u);
#endif
}

bool SquidDriver::panelNeedsChip() const {
#if FREEINK_DRIVER_SQUID
  return g_display &&
         (g_jobsUnderWay.load(std::memory_order_acquire) != 0 || !g_panelOff.load(std::memory_order_acquire));
#else
  return false;
#endif
}

void SquidDriver::beginPowerOn(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_SQUID
  // During a refresh the rails are up, and the job fields are its own.
  if (!g_display || !g_workerTask || g_workerBusy.load(std::memory_order_acquire)) return;
  if (g_jobInFlight && xSemaphoreTake(g_jobDoneSem, 0) != pdTRUE) return;  // still powering up
  g_jobIsPowerOn = true;
  g_jobInFlight = true;
  giveJob();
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
  if (!fb || !ensureDisplay(_cfg)) return false;
  awaitRefresh();
  g_baseStaged = false;
  const uint32_t startUs = micros();
  expand1BitToSquid4Bit(g_front, fb, g_wb, g_h);
  g_composeUs = micros() - startUs;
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
  if (!fb || !g_lsb || !g_msb || !ensureDisplay(_cfg)) return false;
  awaitRefresh();
  g_baseStaged = false;
  const uint8_t moreInk = g_darkBackground ? _cfg.darkModeGrayMoreInk : _cfg.grayDark;
  const uint8_t lessInk = g_darkBackground ? _cfg.darkModeGrayLessInk : _cfg.grayLight;
  const uint32_t startUs = micros();
  composeBwAndGrayToSquid4Bit(g_front, fb, g_lsb, g_msb, g_wb, g_h, moreInk, lessInk);
  g_composeUs = micros() - startUs;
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
  awaitRefresh();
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
  if (!g_lsb || !g_msb || !ensureDisplay(_cfg)) return false;
  awaitRefresh();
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
  awaitRefresh();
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
  return g_display ? 16 : 4;
#else
  return 4;
#endif
}

uint8_t* SquidDriver::borrowGray8Canvas(uint16_t* stride) {
#if FREEINK_DRIVER_SQUID
  if (!g_display) return nullptr;
  awaitRefresh();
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
  if (!g_gray8Canvas || !ensureDisplay(_cfg)) return false;
  awaitRefresh();
  g_baseStaged = false;

  // Powered up first, so that the temperature is the one this refresh is driven for. The refresh would do it anyway,
  // and the rails stay up meanwhile.
  beginPowerOn(bus);
  awaitWorker();
  const int celsius = g_panelCelsius.load(std::memory_order_acquire);
  const bool measured = squid_tone::isMeasuredAt(celsius);
  SQUID_LOG("picture: temp=%dC, %s grays", celsius, measured ? "measured" : "even");
  uint8_t position[256];
  for (unsigned v = 0; v < 256; ++v) position[v] = squid_tone::position(static_cast<uint8_t>(v), measured);

  static constexpr uint8_t kBayer4x4[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  for (uint16_t y = 0; y < g_h; ++y) {
    const uint8_t* srcRow = g_gray8Canvas + static_cast<size_t>(y) * g_w;
    uint8_t* dstRow = g_front + static_cast<size_t>(y) * (g_w / 2u);
    const uint8_t* bayerRow = &kBayer4x4[(y & 3u) << 2];
    for (uint16_t x = 0; x < g_w; x += 2) {
      const uint8_t even = squid_tone::code(position[srcRow[x]], bayerRow[x & 3u]);
      const uint8_t odd = squid_tone::code(position[srcRow[x + 1]], bayerRow[(x + 1u) & 3u]);
      dstRow[x >> 1] = static_cast<uint8_t>(even | (odd << 4));
    }
  }

  // The app asks for FULL: white first, then the picture. Straight from the old screen its text shows through dark and
  // middle grays, and smooth shading gets rings. About 1.05 s at 24 C.
  if (launchWorker(mapGrayRefresh(mode), turnOff, /*allowPartialFallback=*/false)) {
    awaitWorker();
    return g_lastFrameShown.load(std::memory_order_acquire);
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
  if (!levels || !ensureDisplay(_cfg)) return false;
  awaitRefresh();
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
    return g_lastFrameShown.load(std::memory_order_acquire);
  }
  return false;
#else
  (void)levels;
  (void)mode;
  (void)turnOff;
  return false;
#endif
}

bool SquidDriver::displayCommitted() const {
#if FREEINK_DRIVER_SQUID
  return g_lastFrameShown.load(std::memory_order_acquire);
#else
  return true;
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
