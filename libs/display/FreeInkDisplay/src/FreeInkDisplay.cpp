#include "FreeInkDisplay.h"

#include <utility>

#include <BoardConfig.h>
#include <sdkconfig.h>

#include <cstring>
#ifndef ARDUINO
#include <fstream>
#include <vector>
#endif
#if defined(ARDUINO) && CONFIG_PM_ENABLE
#include <esp_pm.h>
#endif
#if FREEINK_FB_PSRAM
#include <cstdlib>

#include "esp_heap_caps.h"
#elif defined(ESP_PLATFORM)
#include <esp_heap_caps.h>

#include "BlockInTightHeap.h"
#endif

#include "driver/PanelDriver.h"

// Which panel drivers link is derived from the device set (-DFREEINK_DEVICE_*)
// in BoardConfig.h, included above, which defines each FREEINK_DRIVER_* to 0/1.
// A build links the drivers it can reach and selects among them at runtime
// (X3 + X4 both link in the generic C3 build; setDisplayX3() picks at runtime).

#if FREEINK_DRIVER_SSD1677
#include "driver/Ssd1677Driver.h"
#endif
#if FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY
#include "driver/Ssd2677Driver.h"
#endif
#if FREEINK_DRIVER_UC8253_X3
#include "driver/Uc8253X3Driver.h"
#endif
#if FREEINK_DRIVER_UC8279
#include "driver/Uc8279Driver.h"
#endif
#if FREEINK_DRIVER_UC8179
#include "driver/Uc8179Driver.h"
#endif
#if FREEINK_DRIVER_UC8179_E1001
#include "driver/Uc8179E1001Driver.h"
#endif
#if FREEINK_DRIVER_UC8279_X4
#include "driver/Uc8279X4Driver.h"
#endif
#if FREEINK_DRIVER_UC8279C
#include "driver/Uc8279cA4Driver.h"
#endif
#if FREEINK_DRIVER_ED2208
#include "driver/Ed2208M5Driver.h"
#endif
#if FREEINK_DRIVER_M5_OFFICIAL
#include "driver/M5OfficialDriver.h"
#endif
#if FREEINK_DRIVER_UC8253_MURPHY
#include "driver/Uc8253MurphyDriver.h"
#endif
#if FREEINK_DRIVER_LGFX_EPD
#include "driver/LgfxEpdDriver.h"
#endif
#if FREEINK_DRIVER_IT8951
#include "driver/It8951Driver.h"
#endif
#if FREEINK_DRIVER_EPDIY
#include "driver/EpdiyDriver.h"
#endif
#if FREEINK_DRIVER_SQUID
#include "driver/SquidDriver.h"
#endif
#if FREEINK_DRIVER_PAPER_MONO
#include "driver/PaperMonoDriver.h"
#endif

namespace freeink {
namespace {
RefreshMode toInternal(FreeInkDisplay::RefreshMode m) {
  switch (m) {
    case FreeInkDisplay::FULL_REFRESH:
      return RefreshMode::Full;
    case FreeInkDisplay::HALF_REFRESH:
      return RefreshMode::Half;
    default:
      return RefreshMode::Fast;
  }
}

#if defined(ARDUINO) && CONFIG_PM_ENABLE
esp_pm_lock_handle_t displayNoLightSleepLock() {
  static esp_pm_lock_handle_t lock = nullptr;
  static bool initialized = false;
  if (!initialized) {
    initialized = true;
    if (esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "freeink-display", &lock) != ESP_OK) {
      lock = nullptr;
    }
  }
  return lock;
}

class DisplayPmLock {
 public:
  DisplayPmLock() {
    _lock = displayNoLightSleepLock();
    _acquired = _lock != nullptr && esp_pm_lock_acquire(_lock) == ESP_OK;
  }

  ~DisplayPmLock() {
    if (_acquired) esp_pm_lock_release(_lock);
  }

  DisplayPmLock(const DisplayPmLock&) = delete;
  DisplayPmLock& operator=(const DisplayPmLock&) = delete;

 private:
  esp_pm_lock_handle_t _lock = nullptr;
  bool _acquired = false;
};
#else
class DisplayPmLock {
 public:
  DisplayPmLock() = default;
  DisplayPmLock(const DisplayPmLock&) = delete;
  DisplayPmLock& operator=(const DisplayPmLock&) = delete;
};
#endif

void invertBytes(uint8_t* buffer, const uint32_t size) {
  if (!buffer) return;
  for (uint32_t i = 0; i < size; ++i) {
    buffer[i] = static_cast<uint8_t>(~buffer[i]);
  }
}
}  // namespace

FreeInkDisplay::FreeInkDisplay(int8_t, int8_t, int8_t, int8_t, int8_t, int8_t)
    : frameBuffer(nullptr)
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
      ,
      frameBufferActive(nullptr)
#endif
{
}

void FreeInkDisplay::setDisplayX3() {
  _panelSel = PanelSel::X3;
  // Swap the active profile to X3's sibling so resolution (and any board-level
  // reads, e.g. touch mapping) come from BoardProfile, like every other device.
  // Called before begin(), so the X3 driver singleton sees 792x528 at construction.
  // If the boot probe already selected the UC8279 X3 sibling, keep it — both
  // X3 profiles route through PanelSel::X3 and share their geometry.
  if (BoardConfig::ACTIVE.board != BoardConfig::Board::XteinkX3Uc8279) {
    BoardConfig::selectDevice(BoardConfig::Board::XteinkX3);
  }
  displayWidth = X3_DISPLAY_WIDTH;
  displayHeight = X3_DISPLAY_HEIGHT;
  displayWidthBytes = X3_DISPLAY_WIDTH_BYTES;
  bufferSize = X3_BUFFER_SIZE;
}

void FreeInkDisplay::setDisplayM5PaperColor() {
  _panelSel = PanelSel::M5;
  // Landscape memory layout (panel is physically 600x400).
  displayWidth = 600;
  displayHeight = 400;
  displayWidthBytes = 600 / 8;
  bufferSize = static_cast<uint32_t>(displayWidthBytes) * displayHeight;
}

void FreeInkDisplay::selectDriver() {
  // Selection is purely _panelSel + the linked FREEINK_DRIVER_* set — no device
  // names. Multi-driver C3 builds pick X3 vs X4 via setDisplayX3(); single-driver
  // builds (M5/Murphy/Silkscreen/LilyGo) fall through to the one linked driver below.
  switch (_panelSel) {
#if FREEINK_DRIVER_M5_OFFICIAL || FREEINK_DRIVER_ED2208
    case PanelSel::M5:
#if FREEINK_DRIVER_M5_OFFICIAL
      _driver = &m5OfficialDriver();  // M5 official M5GFX backend
#else
      _driver = &ed2208M5Driver();  // fast hand-rolled ED2208 backend
#endif
      break;
#endif
#if FREEINK_DRIVER_UC8253_X3 || FREEINK_DRIVER_UC8279
    case PanelSel::X3:
      // Two X3 production runs share the panel selection: the original UC8253
      // and the newer UC8279d. Which one is running was decided before begin()
      // (XteinkDetect display probe -> selectDevice), so route on the ACTIVE
      // profile's controller here.
#if FREEINK_DRIVER_UC8279
      if (BoardConfig::ACTIVE.displayController == BoardConfig::DisplayController::UC8279) {
        _driver = &uc8279Driver();
        break;
      }
#endif
#if FREEINK_DRIVER_UC8253_X3
      _driver = &uc8253X3Driver();
#endif
      break;
#endif
    case PanelSel::X4:
    default:
#if FREEINK_DRIVER_UC8179
      // Newer X4 / X4 Pro batches swap the SSD1677 for an UltraChip part.
      // Which silicon a unit carries is decided before begin() by the boot-time
      // display-bus probe (probe-only; NVS hw_calib/screenType is diagnostics),
      // which sets ACTIVE.displayController (and, for the UC8279 800x480
      // variant, ACTIVE.displayControllerVariant from the VER LUT_VER byte).
      if (BoardConfig::ACTIVE.displayController == BoardConfig::DisplayController::UC8179) {
        _driver = &uc8179Driver();
        break;
      }
#endif
#if FREEINK_DRIVER_UC8279_X4
      // UC8279 (800x480) — the second UltraChip variant of this panel. Distinct
      // from the X3's UC8279d driver, which routes via PanelSel::X3 above.
      if (BoardConfig::ACTIVE.displayController == BoardConfig::DisplayController::UC8279) {
        _driver = &uc8279X4Driver();
        break;
      }
#endif
#if FREEINK_DEVICE_PICCO
      // Onyx Picco: the panel ID decides between the SSD1677 panels and the
      // SE0400NQW47 on the stock "SSD2677" path.
      if (BoardConfig::isPicco() && piccoProbePanel() == PiccoSe0400nqw47) {
        _driver = &ssd2677Driver();
        break;
      }
#endif
#if FREEINK_DEVICE_STICKY
      // Newer Stickys carry an SSD2677 in place of the SSD1677.
      if (BoardConfig::ACTIVE.board == BoardConfig::Board::Sticky && stickyHasSsd2677()) {
        _driver = &ssd2677Driver();
        break;
      }
#endif
#if FREEINK_DRIVER_UC8179_E1001
      _driver = &uc8179E1001Driver();
#elif FREEINK_DRIVER_UC8279C
      _driver = &uc8279cA4Driver();
#elif FREEINK_DRIVER_SSD1677
      _driver = &ssd1677Driver();
#elif FREEINK_DRIVER_PAPER_MONO
      _driver = &paperMonoDriver();
#elif FREEINK_DRIVER_UC8253_MURPHY
      _driver = &uc8253MurphyDriver();
#elif FREEINK_DRIVER_M5_OFFICIAL
      _driver = &m5OfficialDriver();
#elif FREEINK_DRIVER_ED2208
      _driver = &ed2208M5Driver();
#elif FREEINK_DRIVER_UC8253_X3
      _driver = &uc8253X3Driver();
#elif FREEINK_DRIVER_LGFX_EPD
      _driver = &lgfxEpdDriver();
#elif FREEINK_DRIVER_SQUID
      _driver = &squidDriver();
#elif FREEINK_DRIVER_IT8951
      _driver = &it8951Driver();
#elif FREEINK_DRIVER_EPDIY
      _driver = &epdiyDriver();
#endif
      break;
  }
  // A driver chosen after setInverted() (begin(), setDisplayX3()) must still
  // learn the standing content polarity.
  if (_driver) _driver->setBackgroundHint(_inverted);
}

const char* FreeInkDisplay::getControllerName() const { return _driver ? _driver->controllerName() : nullptr; }

const char* FreeInkDisplay::getPanelName() const {
#if FREEINK_DEVICE_PICCO
  if (BoardConfig::isPicco()) return piccoPanelName();
#endif
  return nullptr;
}

void FreeInkDisplay::begin() {
  forgetDisplayedFrame();
  _oldPlaneCurrent = false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  selectDriver();

  // External-library drivers (e.g. M5GFX) own the SPI/display hardware; only
  // bring up FreeInk's bus for native controller drivers.
  if (!_driver->usesExternalBus()) {
    // Pins come from the active board profile (set by selectDriver()/setDisplayX3),
    // not the constructor args — same source the IT8951 driver already uses, so one
    // binary drives whichever panel is runtime-selected and per-board pins (incl.
    // the EPD power-enable) are always correct. Constructor pin arguments are
    // retained for source compatibility; the active profile supplies the wiring.
    const auto& d = BoardConfig::ACTIVE.display;
    const EpdPins pins{d.sclk, d.mosi, d.cs, d.dc, d.rst, d.busy, d.powerEnable};
    _bus.begin(pins, _driver->spiHz(), _driver->busyPolarity(), _driver->spiMiso(), _driver->coCs());
  }

  const PanelGeometry geom = _driver->geometry();
  displayWidth = geom.width;
  displayHeight = geom.height;
  displayWidthBytes = geom.widthBytes;
  bufferSize = geom.bufferSize;

  // Heap-backed framebuffer(s) on every build — allocate once. MAX_BUFFER_SIZE
  // covers the largest panel in this build (one panel for a single-device
  // M5Paper bin). PSRAM-first where available, internal RAM otherwise; heap
  // rather than static storage so tight-DRAM hosts can lend the buffer out
  // via releaseBuffers()/reallocBuffers().
  if (!frameBuffer0) frameBuffer0 = allocFrameBufferStorage();
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (!frameBuffer1) frameBuffer1 = allocFrameBufferStorage();
#endif

  frameBuffer = frameBuffer0;
  if (frameBuffer0) memset(frameBuffer0, 0xFF, bufferSize);
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  frameBufferActive = frameBuffer1;
  if (frameBuffer1) memset(frameBuffer1, 0xFF, bufferSize);
#endif

  _driver->begin(_bus);
}

// ============================================================================
// Framebuffer composition (facade-owned; no driver involvement)
// ============================================================================

void FreeInkDisplay::clearScreen(uint8_t color) const {
  if (frameBuffer) memset(frameBuffer, color, bufferSize);  // null while the storage is lent or released
}

// Blit a 1bpp image (MSB-first, 1=white/0=black) into the framebuffer.
// `transparent` = only paint black pixels (AND, leaving white untouched);
// otherwise overwrite the region. The byte-aligned case (x%8==0) keeps the
// original whole-byte copy; a non-byte-aligned x uses a per-pixel path so the
// image lands at the exact column instead of snapping to the nearest byte
// (e.g. a logo centered at x=180 no longer shifts to 176). Source row stride is
// ceil(w/8), so non-multiple-of-8 widths are handled too.
void FreeInkDisplay::blitImage(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                               bool fromProgmem, bool transparent) const {
  if (!frameBuffer) return;
  const uint16_t imageWidthBytes = (w + 7) / 8;

  if ((x & 7) == 0) {
    // Byte-aligned fast path (unchanged behavior).
    const uint16_t xByte = x / 8;
    for (uint16_t row = 0; row < h; row++) {
      const uint16_t destY = y + row;
      if (destY >= displayHeight) break;
      const uint32_t destOffset = static_cast<uint32_t>(destY) * displayWidthBytes + xByte;
      const uint32_t srcOffset = static_cast<uint32_t>(row) * imageWidthBytes;
      for (uint16_t col = 0; col < imageWidthBytes; col++) {
        if ((xByte + col) >= displayWidthBytes) break;
        const uint8_t srcByte = fromProgmem ? pgm_read_byte(&imageData[srcOffset + col]) : imageData[srcOffset + col];
        uint8_t& destByte = frameBuffer[destOffset + col];
        const bool isPartialFinalByte = col + 1 == imageWidthBytes && (w & 7) != 0;
        if (!isPartialFinalByte) {
          if (transparent)
            destByte &= srcByte;  // only black pixels are drawn
          else
            destByte = srcByte;
          continue;
        }

        // Only the high `w % 8` bits belong to the image. Preserve the
        // destination pixels represented by padding bits in its final byte.
        const uint8_t validMask = static_cast<uint8_t>(0xFFU << (8U - (w & 7)));
        if (transparent)
          destByte &= static_cast<uint8_t>(srcByte | static_cast<uint8_t>(~validMask));
        else
          destByte = static_cast<uint8_t>((destByte & static_cast<uint8_t>(~validMask)) | (srcByte & validMask));
      }
    }
    return;
  }

  // Non-byte-aligned: per-pixel placement.
  for (uint16_t row = 0; row < h; row++) {
    const uint16_t destY = y + row;
    if (destY >= displayHeight) break;
    const uint32_t srcRow = static_cast<uint32_t>(row) * imageWidthBytes;
    const uint32_t destRow = static_cast<uint32_t>(destY) * displayWidthBytes;
    for (uint16_t col = 0; col < w; col++) {
      const uint16_t destX = x + col;
      if (destX >= displayWidth) break;
      const uint8_t srcByte =
          fromProgmem ? pgm_read_byte(&imageData[srcRow + (col >> 3)]) : imageData[srcRow + (col >> 3)];
      const bool white = (srcByte >> (7 - (col & 7))) & 1;  // 1 = white, 0 = black
      const uint8_t mask = static_cast<uint8_t>(0x80 >> (destX & 7));
      uint8_t& cell = frameBuffer[destRow + (destX >> 3)];
      if (transparent) {
        if (!white) cell &= static_cast<uint8_t>(~mask);  // paint black only
      } else {
        if (white)
          cell |= mask;
        else
          cell &= static_cast<uint8_t>(~mask);
      }
    }
  }
}

void FreeInkDisplay::drawImage(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                               bool fromProgmem) const {
  blitImage(imageData, x, y, w, h, fromProgmem, /*transparent=*/false);
}

void FreeInkDisplay::drawImageTransparent(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                          bool fromProgmem) const {
  blitImage(imageData, x, y, w, h, fromProgmem, /*transparent=*/true);
}

void FreeInkDisplay::setFramebuffer(const uint8_t* bwBuffer) const {
  if (frameBuffer && bwBuffer) memcpy(frameBuffer, bwBuffer, bufferSize);
}

void FreeInkDisplay::setInverted(const bool inverted) {
  if (_inverted != inverted) cancelGrayscalePass();
  if (_inverted == inverted) return;
  syncPendingAsync();
  _inverted = inverted;
  _inversionDirty = true;
  if (_onePassMask) syncWriteBufferFromActive();  // the page, for a plain push: a mask knows no polarity
  forgetDisplayedFrame();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  if (_driver) _driver->setBackgroundHint(inverted);
}

bool FreeInkDisplay::toggleInverted() {
  setInverted(!_inverted);
  return _inverted;
}

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
void FreeInkDisplay::swapBuffers() {
  // When the secondary buffer has been released, frameBufferActive is null.
  // Swapping would set frameBuffer to null and corrupt every subsequent pixel
  // write. The driver already handles prev==nullptr correctly (X3 ignores it;
  // X4 re-seeds both BW and RED controller RAM after the refresh), so keeping
  // frameBuffer on the same allocation is correct here.
  if (!frameBufferActive) {
    _activeHoldsDisplayed = false;
    noteLentFrameShown();
    return;
  }
  uint8_t* temp = frameBuffer;
  frameBuffer = frameBufferActive;
  frameBufferActive = temp;
  _activeHoldsDisplayed = !_onePassMask;  // called right after a display: the frame it showed; a mask is none
  _onePassMask = false;
}

FreeInkDisplay::RefreshMode FreeInkDisplay::resolveReleasedMode(RefreshMode mode) const {
  // Mirror open-x4 EInkDisplay::triggerDisplay's FAST->HALF downgrade. Only the X4
  // (SSD1677) differential keeps its previous-frame baseline in host-managed RED RAM;
  // once the secondary buffer is released there is no host copy to write into RED, so a
  // FAST refresh would diff the new frame against whatever RED still holds. Keep FAST
  // only when the caller opted into diffing against the controller's retained RED plane
  // (setSingleBufferFastDiff(true) — valid only if RED was seeded before the release, see
  // syncRedRamFromFrameBuffer). Otherwise downgrade to a self-contained HALF that writes
  // both planes and cannot ghost off a stale baseline. X3 keeps its baseline in the
  // controller (DTM1) and M5 uses a different model, so a host-side release never
  // degrades their fast path — no downgrade there.
  if (mode == FAST_REFRESH && fastRefreshNeedsHostFrame() && !frameBufferActive && !_singleBufferFastDiff) {
    return HALF_REFRESH;
  }
  return mode;
}
#endif

// A HALF or FULL writes the controller's planes from the frame and compares nothing. A FAST compares the new frame with
// a previous one, and gets one only where that is known to be the frame on the glass: the secondary (dual-buffer) or
// the async shadow (single-buffer, `prev` on entry), else, for a driver that diffs against its previous-frame plane,
// that plane while oldPlaneCurrent(). With neither it runs as a HALF: slower, never a guess (Witch Reader #1067's
// stacked pages were FASTs diffed against a frame that was not the glass). So a release, a lend and its return need
// nothing from the host to keep FAST correct, and the fast-diff opt-in and the one-shot after a return decide nothing.
// Where the controller keeps that plane itself (OldPlaneKept) the plane comes first: a FAST while it is current gets no
// host frame even with the secondary at hand, so the plane is never written from the host and the glass owes nothing to
// the secondary; where it is not current the secondary loads it, and the controller keeps it from then on.
// A driver that has not said what it diffs against (PanelDriver::fastBaseline()) keeps the rules from before: on the
// X4 panel selection a FAST while released turns HALF unless the host opted in (setSingleBufferFastDiff), and after a
// return the one-shot diffs against the plane unchecked.
FreeInkDisplay::RefreshMode FreeInkDisplay::resolveBaseline(RefreshMode mode, const uint8_t** prev) {
  const PanelDriver::FastBaseline model = _driver->fastBaseline();
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (model == PanelDriver::FastBaseline::Unstated) {
    mode = resolveReleasedMode(mode);
    *prev = consumePrevFrameFor(mode);
    return mode;
  }
  _redBaselineAuthoritative = false;  // what the one-shot assumed, the plane's tracking now knows
  *prev = frameBufferActive;          // as for any HALF or FULL; a FAST below gets it only while it is the glass
  if (mode != FAST_REFRESH) return mode;
  const bool diffsOldPlane = model != PanelDriver::FastBaseline::HostFrame;
  if (model == PanelDriver::FastBaseline::OldPlaneKept && _oldPlaneCurrent) {
    *prev = nullptr;
    return mode;
  }
  if (frameBufferActive && _activeHoldsDisplayed) return mode;
  if (diffsOldPlane && _oldPlaneCurrent) {
    *prev = nullptr;
    return mode;
  }
#else
  if (model == PanelDriver::FastBaseline::Unstated || mode != FAST_REFRESH) return mode;
  if (model == PanelDriver::FastBaseline::OldPlaneKept && _oldPlaneCurrent) {
    *prev = nullptr;  // the async shadow too: the plane is the baseline
    return mode;
  }
  if (*prev != nullptr) return mode;
  if (model != PanelDriver::FastBaseline::HostFrame && _oldPlaneCurrent) return mode;
#endif
  return HALF_REFRESH;
}

// The frame just pushed is frameBuffer, and with no swap it stays the write buffer. Every other
// display leaves the panel's frame in frameBufferActive, and syncWriteBufferFromActive() hands that
// back to whatever paints over the screen (popups, a light drawer, a screenshot); a single-push
// frame left it at whatever the last swap had put there, an earlier page or the boot screen
// (LilyGo T5 S3: the light drawer pulled down over a chapter's last page showed an earlier page
// without its status bar). So the frame is copied there. Safe while the waveform runs: the only
// driver with this path copied the frame into its own canvas before returning and never reads the
// host buffers during the refresh. While the secondary is lent there is nothing to keep; its return
// seeds it from frameBuffer, which is now the frame on the glass.
void FreeInkDisplay::keepDisplayedCopy() {
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (frameBuffer && frameBufferActive) memcpy(frameBufferActive, frameBuffer, bufferSize);
  _activeHoldsDisplayed = frameBuffer && frameBufferActive;
  _onePassMask = false;
  if (!frameBufferActive) noteLentFrameShown();
#endif
}

// A HALF or FULL writes the plane from the frame. A FAST with no host frame diffs against the plane, and the driver
// then syncs it to the frame (at once, or in displayFinish()). A FAST given `prev` loads the plane from it, so the
// plane keeps the frame before, unless the controller copies the new one in. A driver that turns a FAST into a clean
// refresh of its own leaves the plane current where this says it is not, which is the safe side.
void FreeInkDisplay::noteFullFramePush(RefreshMode mode, const uint8_t* prev) {
  _oldPlaneCurrent = mode != FAST_REFRESH || prev == nullptr || (_driver && _driver->oldPlaneFollowsRefresh());
}

void FreeInkDisplay::syncWriteBufferFromActive() const {
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (frameBuffer && frameBufferActive) memcpy(frameBuffer, frameBufferActive, bufferSize);
  _onePassMask = false;  // overwritten by its page: taken for a mask, it would keep the old page's ink under the white
#endif
}

bool FreeInkDisplay::restoreDisplayedFrame() const {
  const uint8_t* const shown = displayedFrame();
  if (!shown || !frameBuffer) return false;
  if (shown != frameBuffer) memcpy(frameBuffer, shown, bufferSize);
  return true;
}

#if defined(ESP_PLATFORM) && !FREEINK_FB_PSRAM
namespace {
struct SystemHeap {
  static constexpr uint32_t kCaps = MALLOC_CAP_8BIT | MALLOC_CAP_DEFAULT;
  size_t largestFreeBlock() const { return heap_caps_get_largest_free_block(kCaps); }
  void* allocate(size_t size) { return heap_caps_malloc(size, kCaps); }
  void* grow(void* block, size_t size) { return heap_caps_realloc(block, size, kCaps); }
  void release(void* block) { heap_caps_free(block); }
};
}  // namespace
#endif

uint8_t* FreeInkDisplay::allocFrameBufferStorage() const {
  // MEMFIX-PORT: runtime-sized framebuffer (~4-5 KB on X4); portable SDK change
  // Sized to the RUNTIME panel, not MAX_BUFFER_SIZE: the dual-panel C3 binary
  // otherwise pays the largest panel's size on every board (X4 measured a
  // 53.2 KB block for its 48.0 KB framebuffer — 5.2 KB of dead slack in the
  // heap map). Panel selection (setDisplayX3) precedes begin(), and every
  // caller runs after geometry is seeded, so bufferSize is final here.
#if FREEINK_FB_PSRAM
  uint8_t* buf = static_cast<uint8_t*>(heap_caps_malloc(bufferSize, MALLOC_CAP_SPIRAM));
  if (buf) return buf;
#endif
  auto* const storage = static_cast<uint8_t*>(malloc(bufferSize));
#if defined(ESP_PLATFORM) && !FREEINK_FB_PSRAM
  // A released secondary comes back to the hole it left, less what was put there since. X3: 52,484 bytes free in one
  // piece, and the 52,272 of the frame refused.
  if (!storage) {
    SystemHeap heap;
    return blockInTightHeap(heap, bufferSize);
  }
#endif
  return storage;
}

void FreeInkDisplay::releaseBuffers() {
  cancelGrayscalePass();
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // The secondary block is in the host's hands — freeing it here would be a
  // use-after-free and would orphan _secondaryLent. returnSecondaryBuffer() first.
  if (_secondaryLent) return;
#endif
  if (_buildLent) return;  // the borrower still holds frameBuffer0; returnBuildStorage() first
  forgetDisplayedFrame();
  syncPendingAsync();  // a refresh in flight was fed from these buffers
  free(frameBuffer0);
  frameBuffer0 = nullptr;
  frameBuffer = nullptr;
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  free(frameBuffer1);
  frameBuffer1 = nullptr;
  frameBufferActive = nullptr;
#endif
  // The lazily-allocated async baseline is framebuffer-sized too; hand it
  // back as well. It re-allocates (and re-seeds) on the next async display.
  free(_asyncShadow);
  _asyncShadow = nullptr;
  _shadowValid = false;
}

bool FreeInkDisplay::reallocBuffers() {
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // While lent, frameBuffer0/1 still hold the block, so the slot checks below
  // would reattach it as frameBufferActive and memset the borrower's scratch.
  if (_secondaryLent) return false;
#endif
  if (_buildLent) return false;  // would memset the borrower's scratch
  forgetDisplayedFrame();
  if (!frameBuffer0) frameBuffer0 = allocFrameBufferStorage();
  if (!frameBuffer0) return false;
  frameBuffer = frameBuffer0;
  memset(frameBuffer0, 0xFF, bufferSize);
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (!frameBuffer1) frameBuffer1 = allocFrameBufferStorage();
  if (!frameBuffer1) return false;
  frameBufferActive = frameBuffer1;
  memset(frameBuffer1, 0xFF, bufferSize);
#endif
  return true;
}

uint8_t* FreeInkDisplay::lendBuildStorage(uint32_t* sizeOut) {
  if (_buildLent || frameBuffer0 == nullptr) {
    if (sizeOut != nullptr) *sizeOut = 0;
    return nullptr;
  }
  forgetDisplayedFrame();
  syncPendingAsync();  // a refresh in flight was reading these bytes
  _buildLent = true;
  frameBuffer = nullptr;                          // rendering is unavailable while the bytes are lent
  _shadowValid = false;                           // controller baseline no longer matches
  if (sizeOut != nullptr) *sizeOut = bufferSize;  // full alloc is usable as scratch
  return frameBuffer0;                            // the allocation itself is never freed, so it never moves
}

void FreeInkDisplay::returnBuildStorage() {
  if (!_buildLent) return;
  forgetDisplayedFrame();
  _buildLent = false;
  frameBuffer = frameBuffer0;
  if (frameBuffer0 != nullptr) memset(frameBuffer0, 0xFF, bufferSize);  // build clobbered it
  _shadowValid = false;
}

namespace {
// The driver says its FAST without a previous frame diffs against the previous-frame plane.
bool fastDiffsOldPlane(const PanelDriver* driver) {
  if (driver == nullptr) return false;
  switch (driver->fastBaseline()) {
    case PanelDriver::FastBaseline::OldPlane:
    case PanelDriver::FastBaseline::OldPlaneKept:
      return true;
    case PanelDriver::FastBaseline::Unstated:
    case PanelDriver::FastBaseline::HostFrame:
      return false;
  }
  return false;
}
}  // namespace

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// Secondary-buffer release/realloc is available on every dual-buffer build, not
// just PSRAM ones: CrossPoint's C3 (no PSRAM) lends the ~48-52 KB secondary
// buffer out of internal DRAM during chapter compilation. allocFrameBufferStorage()
// is PSRAM-first with a malloc fallback, so this is correct with or without PSRAM.
bool FreeInkDisplay::releaseSecondaryBuffer() {
  if (!frameBufferActive || _onePassMask) return false;  // as in borrowSecondaryBuffer()
  if (fastDiffsOldPlane(_driver)) keepShownFrameInOldPlane();  // the next FAST then diffs against it, not a HALF
  forgetDisplayedFrame();
  // A deferred refresh is still reading these bytes: the last displayStart + swap parked the
  // displayed frame here, and X3's post-waveform DTM1 sync reads it in displayFinish(). Freeing
  // underneath that leaves the finish pointing at freed memory or, once it falls back to
  // frameBuffer, reseeding the controller's previous-frame plane from a frame that was never
  // displayed. Drain first -- the same reason, and the same one-line fix, as
  // borrowSecondaryBuffer() above.
  //
  // Without this the obligation lands on every consumer: a caller that ships a refresh
  // asynchronously must remember to finish it before freeing a framebuffer, and the failure is
  // silent and deferred -- a later refresh diffs against a baseline that no longer describes the
  // panel. Draining here retires that obligation rather than restating it at each call site.
  syncPendingAsync();
  if (frameBufferActive == frameBuffer0) {
    free(frameBuffer0);
    frameBuffer0 = nullptr;
  } else {
    free(frameBuffer1);
    frameBuffer1 = nullptr;
  }
  frameBufferActive = nullptr;
  return true;
}

bool FreeInkDisplay::reallocSecondaryBuffer() {
  if (frameBufferActive) return true;
  if (_secondaryLent) return false;  // lent, not freed: returnSecondaryBuffer() is the only way back
  forgetDisplayedFrame();
  uint8_t** slot = (frameBuffer0 == nullptr) ? &frameBuffer0 : &frameBuffer1;
  *slot = allocFrameBufferStorage();
  if (!*slot) return false;
  frameBufferActive = *slot;
  // Best-effort seed with the last frame the host displayed: correct when the
  // caller reallocs before drawing the next page (frameBuffer then still holds
  // the on-screen frame), and it gives windowed updates a sane prev. But the
  // host may have scribbled or cleared the framebuffer since the last refresh
  // (blocking section builds warm image caches + clearScreen before this), so
  // the seed is UNPROVEN as a differential baseline — arm the one-shot below
  // so the next full-frame FAST diffs against the controller's retained RED
  // plane instead of pushing this copy into RED. Diffing a new page against a
  // wrong baseline leaves undriven pixels: a baked-in ghost of whatever the
  // panel showed (e.g. the indexing popup) on every section crossing. (open-x4
  // avoided this by skipping the RED write while _redRamSynced; FreeInk's
  // driver always writes RED from prev, so prev must never be trusted here.)
  if (frameBuffer) {
    memcpy(frameBufferActive, frameBuffer, bufferSize);
  } else {
    memset(frameBufferActive, 0xFF, bufferSize);
  }
  _redBaselineAuthoritative = true;
  return true;
}

const uint8_t* FreeInkDisplay::consumePrevFrameFor(RefreshMode effectiveMode) {
  const uint8_t* prev = frameBufferActive;
  if (_redBaselineAuthoritative) {
    // One-shot (see the header): after reallocSecondaryBuffer() the secondary
    // is unproven; the controller's RED RAM is the only trustworthy baseline.
    // FAST diffs against it via the prev==nullptr single-buffer path; non-fast
    // modes rewrite RED absolutely, so either way the baseline is
    // re-established and the flag can drop.
    _redBaselineAuthoritative = false;
    if (effectiveMode == FAST_REFRESH && prev != nullptr) {
      prev = nullptr;
    }
  }
  return prev;
}

bool FreeInkDisplay::hasSecondaryBuffer() const { return frameBufferActive != nullptr; }

uint8_t* FreeInkDisplay::borrowSecondaryBuffer(size_t* size) {
  // With a one-pass mask out the secondary holds the page that goes up next, and the host draws into the mask through
  // a pointer it keeps: neither buffer is free, and neither may move.
  if (!frameBufferActive || _secondaryLent || _onePassMask) return nullptr;
  if (fastDiffsOldPlane(_driver)) keepShownFrameInOldPlane();  // as in releaseSecondaryBuffer()
  forgetDisplayedFrame();
  // A deferred refresh is still reading these bytes (the last displayStart +
  // swap parked the displayed frame here; X3's post-waveform DTM1 sync reads
  // it in displayFinish). Drain before the host scribbles — same reason
  // lendBuildStorage() syncs before lending the primary.
  syncPendingAsync();
  _secondaryLent = frameBufferActive;
  frameBufferActive = nullptr;  // single-buffer mode, same as releaseSecondaryBuffer()
  if (size) *size = bufferSize;
  return _secondaryLent;
}

uint8_t* FreeInkDisplay::borrowSecondaryBufferDuringRefresh(size_t* size) {
  if (!_refreshPending) return borrowSecondaryBuffer(size);
  if (!frameBufferActive || !frameBuffer || _secondaryLent) return nullptr;
  forgetDisplayedFrame();
  // The display that started the refresh swapped the frame being painted into
  // frameBufferActive, and the pending finish reads that frame alone, if anything:
  // the X3's controllers and the X4's UltraChip ones re-sync it into DTM1, the
  // SSD1677 takes it for the planes it still owes (Ssd1677Driver.h, displayFinish()). Its start has taken
  // `prev` already. frameBuffer holds an older frame, read by nothing: lend it,
  // and keep the painted frame as the single buffer. syncPendingAsync() then hands
  // the driver frameBuffer (frameBufferActive is null), which is the same frame,
  // and a framebuffer that matches the glass.
  _secondaryLent = frameBuffer;
  frameBuffer = frameBufferActive;
  frameBufferActive = nullptr;
  if (size) *size = bufferSize;
  return _secondaryLent;
}

bool FreeInkDisplay::returnSecondaryBuffer() {
  if (!_secondaryLent) return false;
  forgetDisplayedFrame();
  frameBufferActive = _secondaryLent;
  _secondaryLent = nullptr;
  // Identical post-restore handling to reallocSecondaryBuffer(): the scratch
  // user clobbered the contents, so seed from the live framebuffer and arm the
  // one-shot so the next FAST diffs against the controller's retained RED.
  if (frameBuffer) {
    memcpy(frameBufferActive, frameBuffer, bufferSize);
  } else {
    memset(frameBufferActive, 0xFF, bufferSize);
  }
  _redBaselineAuthoritative = true;
  return true;
}

// endScratchLend() checks the caller's word against a digest of the framebuffer (see the header).
#ifndef FREEINK_CHECK_LEND_STATEMENTS
#define FREEINK_CHECK_LEND_STATEMENTS 0
#endif
#if FREEINK_CHECK_LEND_STATEMENTS
namespace {
uint32_t frameDigest(const uint8_t* frame, uint32_t size) {  // FNV-1a
  uint32_t hash = 2166136261u;
  for (uint32_t i = 0; i < size; ++i) hash = (hash ^ frame[i]) * 16777619u;
  return hash;
}
}  // namespace
#endif

void FreeInkDisplay::noteLentFrameShown() {
  _lentFrameShown = _secondaryLent != nullptr && frameBuffer != nullptr;
#if FREEINK_CHECK_LEND_STATEMENTS
  if (_lentFrameShown) _lentFrameDigest = frameDigest(frameBuffer, bufferSize);
#endif
}

// Once the secondary is lent or released, the previous-frame plane is the only record of the frame on the glass the
// next FAST could diff against (resolveBaseline()), for a driver whose FAST reads that plane. Never with RAM ping-pong
// on: the plane is current after every refresh. Not while the secondary is a frame nobody vouches for: the plane then
// stays as tracked, and the next FAST runs on it where it is current or as a HALF. A borrow and a release seed only for
// a driver that says OldPlane; a lend also for one on the X4's boards that says nothing, as it did before they said.
void FreeInkDisplay::keepShownFrameInOldPlane() {
  if (!_driver || _oldPlaneCurrent || !_activeHoldsDisplayed || !frameBufferActive) return;
  switch (_driver->fastBaseline()) {
    case PanelDriver::FastBaseline::OldPlane:
    case PanelDriver::FastBaseline::OldPlaneKept:  // only where it is behind; from then on the controller keeps it
      break;
    case PanelDriver::FastBaseline::HostFrame:
      return;  // its FAST writes the host frame into the plane every time
    case PanelDriver::FastBaseline::Unstated:
      if (!fastRefreshNeedsHostFrame()) return;
      break;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();  // never write the plane while a waveform reads it
  if (_inverted) invertBytes(frameBufferActive, bufferSize);
  _driver->seedPreviousFrame(_bus, frameBufferActive);
  if (_inverted) invertBytes(frameBufferActive, bufferSize);
  _oldPlaneCurrent = true;
}

uint8_t* FreeInkDisplay::lendScratch(LendKeeps keeps, size_t* size) {
  if (!frameBufferActive || _secondaryLent || _onePassMask) return nullptr;  // as in borrowSecondaryBuffer()
  const bool keepShown = keeps == LendKeeps::DisplayedFrame && _activeHoldsDisplayed && frameBuffer;
  keepShownFrameInOldPlane();  // waits for a refresh in flight only when it writes the plane
  if (keepShown) {
    // The write buffer's block holds the frame before the one on the glass, which nothing reads: the swap of
    // borrowSecondaryBufferDuringRefresh(), whose reasoning covers a refresh still in flight.
    _secondaryLent = frameBuffer;
    frameBuffer = frameBufferActive;
  } else {
    syncPendingAsync();  // a refresh in flight may still read the secondary, as in borrowSecondaryBuffer()
    _secondaryLent = frameBufferActive;
  }
  frameBufferActive = nullptr;
  forgetDisplayedFrame();
  if (keepShown) noteLentFrameShown();
  if (size) *size = bufferSize;
  return _secondaryLent;
}

bool FreeInkDisplay::endScratchLend(WriteBufferHolds holds) {
  if (!_secondaryLent) return false;
  bool shown = holds == WriteBufferHolds::DisplayedFrame && _lentFrameShown && frameBuffer;
#if FREEINK_CHECK_LEND_STATEMENTS
  if (shown && frameDigest(frameBuffer, bufferSize) != _lentFrameDigest) shown = false;  // drawn into since
#endif
  if (!shown) return returnSecondaryBuffer();
  frameBufferActive = _secondaryLent;
  _secondaryLent = nullptr;
  memcpy(frameBufferActive, frameBuffer, bufferSize);
  _lentFrameShown = false;
  _activeHoldsDisplayed = true;
  // The secondary is a known baseline again: the next FAST diffs against it, and the plane need not stand in.
  _redBaselineAuthoritative = false;
  return true;
}
#endif  // !EINK_DISPLAY_SINGLE_BUFFER_MODE

// ============================================================================
// Panel operations (delegated to the active driver)
// ============================================================================

void FreeInkDisplay::syncPendingAsync() {
  // Single pending state: any deferred refresh — X4 async fire or X3 split —
  // completes through the driver's displayFinish(), which waits out the
  // waveform (ISR edge wait, done-level fast path) and runs any post-waveform
  // pipeline (X3 DTM1 sync + conditioning). A plain waitBusy would skip that
  // and leave the controller mid-pipeline.
  if (!_refreshPending) return;
  DisplayPmLock pmLock;
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  _driver->displayFinish(_bus, _pendingSingleBufferFrame);
  _pendingSingleBufferFrame = nullptr;
#else
  _driver->displayFinish(_bus, frameBufferActive ? frameBufferActive : frameBuffer);
#endif
  _refreshPending = false;
}

void FreeInkDisplay::powerOffBetweenFrames() {
  // Any board: a driver without its own powerOffBetweenFrames() does nothing, and the host decides whether to ask.
  if (!_driver) return;
  DisplayPmLock pmLock;
  waitRefreshComplete();
  _driver->powerOffBetweenFrames(_bus);
  // A power-down puts the planes RAM ping-pong swapped back in their first order
  // (Ssd1677Driver::powerOffAfterRefresh()), so the plane a FAST diffs against may hold the frame before. Only the X4
  // reads whether ping-pong is on: forget the plane wherever a FAST reads it, not only where ping-pong reads on.
  if (fastDiffsOldPlane(_driver) || _driver->oldPlaneFollowsRefresh()) _oldPlaneCurrent = false;
}

bool FreeInkDisplay::panelNeedsChip() const { return _refreshPending || (_driver && _driver->panelNeedsChip()); }

void FreeInkDisplay::beginPowerOn() {
  if (!_driver || _refreshPending) return;
  DisplayPmLock pmLock;
  _driver->beginPowerOn(_bus);
}

bool FreeInkDisplay::supportsAsyncRefresh() const {
  return !_inverted && !_inversionDirty && _driver != nullptr && _driver->supportsAsyncDisplay();
}

bool FreeInkDisplay::panelSupportsAsyncRefresh() const { return _driver != nullptr && _driver->supportsAsyncDisplay(); }

bool FreeInkDisplay::ghostsUnderFastRefresh() const { return _driver != nullptr && _driver->ghostsUnderFastRefresh(); }

#if !defined(EINK_DISPLAY_SINGLE_BUFFER_MODE) || FREEINK_FB_PSRAM
bool FreeInkDisplay::supportsAsyncShadowRefresh() const {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // X3's shadow contract cannot be honored (displayFinish re-reads the frame),
  // so it takes the blocking path there.
  return _panelSel != PanelSel::X3 && supportsAsyncRefresh();
#else
  return frameBufferActive && supportsAsyncRefresh();
#endif
}
#endif

bool FreeInkDisplay::grayAllowed() const {
  return !_inverted || (_driver && _driver->grayscaleWhileInverted());
}

GrayscaleCapabilities FreeInkDisplay::grayscaleCapabilities(GrayscaleMode mode) const {
  if (!_driver || (_inverted && (mode != GrayscaleMode::Overlay || !grayAllowed()))) return {};
  auto caps = _driver->grayscaleCapabilities(mode);
  if (!caps.supported()) return {};
  if (_inversionDirty) caps.asyncBase = false;
  return caps;
}

bool FreeInkDisplay::supportsAsyncGrayscaleBase() const { return grayscaleCapabilities().asyncBase; }

bool FreeInkDisplay::refreshBusy() {
  // Does NOT clear the pending state on completion: the driver's post-waveform
  // work (X3 DTM1 sync) must run through displayFinish(). When this returns
  // false, call waitRefreshComplete() (or any blocking display op) to drain it.
  if (!_refreshPending) return false;
  DisplayPmLock pmLock;
  // After the waveform, the driver's settle (settlingAfterWaveform()): the finish would wait it out with the bus held.
  return _refreshPending && (_driver->waveformRunning(_bus) || _driver->settlingAfterWaveform(_bus, millis()));
}

bool FreeInkDisplay::startNextWaveform() {
  if (!_refreshPending) return false;
  DisplayPmLock pmLock;
  return _driver->startNextWaveform(_bus);
}

bool FreeInkDisplay::isRefreshBusy() const { return _driver != nullptr && _bus.isBusy(); }

void FreeInkDisplay::displayBuffer(RefreshMode mode, bool turnOffScreen) {
  cancelGrayscalePass();
  _grayPassFailed = false;
  DisplayPmLock pmLock;
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  Serial.printf("[EPD] displayBuffer mode=%d off=%d inverted=%d dirty=%d\n", (int)mode, (int)turnOffScreen,
                (int)_inverted, (int)_inversionDirty);
#endif
  syncPendingAsync();
  if (_inversionDirty && mode == FAST_REFRESH) {
    mode = HALF_REFRESH;
  }
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  const uint8_t* noFrame = nullptr;
  mode = resolveBaseline(mode, &noFrame);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  if (_inverted) invertBytes(frameBuffer, bufferSize);
  _driver->display(_bus, frameBuffer, nullptr, toInternal(mode), turnOffScreen);
  if (_inverted) invertBytes(frameBuffer, bufferSize);
  noteFullFramePush(mode, nullptr);
  // The blocking path resynced the controller's baseline from the live
  // framebuffer; the async shadow no longer matches what is displayed.
  _shadowValid = false;
#else
  const uint8_t* prev = nullptr;
  const RefreshMode effMode = resolveBaseline(mode, &prev);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  uint8_t* const next = frameBuffer;
  if (_inverted) {
    invertBytes(next, bufferSize);
    invertBytes(const_cast<uint8_t*>(prev), bufferSize);
  }
  _driver->display(_bus, next, prev, toInternal(effMode), turnOffScreen);
  if (_inverted) {
    invertBytes(next, bufferSize);
    invertBytes(const_cast<uint8_t*>(prev), bufferSize);
  }
  noteFullFramePush(effMode, prev);
  swapBuffers();
#endif
  _inversionDirty = false;
}

void FreeInkDisplay::displayBufferAsync(RefreshMode mode) { displayAsyncImpl(mode, /*turnOffScreen=*/false); }

void FreeInkDisplay::displayAsyncImpl(RefreshMode mode, bool turnOffScreen, bool noShadow) {
  cancelGrayscalePass();
  _grayPassFailed = false;
  // Keeping the host framebuffer logical is the core inversion contract.
  // Deferred paths may re-read it after returning or allow the caller to draw
  // immediately, so inverted output takes the safe blocking path.
  if (_inverted || _inversionDirty) {
    displayBuffer(mode, turnOffScreen);
    return;
  }
  // Blocking-fallback drivers finish the refresh inside displayAsync(); marking
  // it pending would make the next BUSY sync spin an edge-detect timeout
  // against an idle panel (X3TwoPhase: 1 s). Take the blocking path outright.
  if (!_driver->supportsAsyncDisplay()) {
    displayBuffer(mode, turnOffScreen);
    return;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (noShadow) {
    // Shadow-free contract: the caller keeps the framebuffer untouched until
    // the refresh completes and rebuilds the differential baseline itself
    // (e.g. the tiled-grayscale cleanup), so controller RAM stays the
    // baseline (prev = nullptr) and no 48 KB shadow is allocated.
    const uint8_t* noFrame = nullptr;
    mode = resolveBaseline(mode, &noFrame);
    forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
    _refreshPending = _driver->displayStart(_bus, frameBuffer, nullptr, toInternal(mode), turnOffScreen);
    noteFullFramePush(mode, nullptr);
    _pendingSingleBufferFrame = frameBuffer;
    _shadowValid = false;
    return;
  }
  // The shadow contract lets the caller redraw the framebuffer immediately —
  // a panel whose displayFinish() re-reads the frame (X3 DTM1 sync) cannot
  // honor that; take the blocking path there. Use the noShadow entry (with its
  // frame-intact contract) or triggerDisplay() for X3 overlap.
  if (asyncRefreshHoldsFrameBuffer()) {
    displayBuffer(mode, turnOffScreen);
    return;
  }
  if (_asyncShadow == nullptr) {
    // PSRAM-first, like allocBuffers(): the deferred pass streams the shadow
    // at line rate just like epdiy's own framebuffers, and keeping ~100 KB
    // out of internal RAM keeps the async path alive under Wi-Fi/TLS heap
    // pressure instead of falling back to blocking refreshes.
#if FREEINK_FB_PSRAM
    _asyncShadow = static_cast<uint8_t*>(heap_caps_malloc(bufferSize, MALLOC_CAP_SPIRAM));
#endif
    if (_asyncShadow == nullptr) _asyncShadow = static_cast<uint8_t*>(malloc(bufferSize));
    _shadowValid = false;
  }
  if (_asyncShadow == nullptr) {  // allocation failed: blocking fallback
    displayBuffer(mode, turnOffScreen);
    return;
  }
  // First async update after boot or a blocking display: the controller's RED
  // plane still holds the displayed frame (single-buffer prev = nullptr path);
  // from then on the shadow supplies the baseline on every update.
  const uint8_t* shadowPrev = _shadowValid ? _asyncShadow : nullptr;
  mode = resolveBaseline(mode, &shadowPrev);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  _refreshPending = _driver->displayStart(_bus, frameBuffer, shadowPrev, toInternal(mode), turnOffScreen);
  noteFullFramePush(mode, shadowPrev);
  memcpy(_asyncShadow, frameBuffer, bufferSize);
  _pendingSingleBufferFrame = _asyncShadow;
  _shadowValid = true;
#else
  (void)noShadow;  // dual-buffer: the secondary buffer is the baseline; no shadow exists
  // `prev` may be nullptr (the secondary lent, released or not the glass): the driver then diffs against retained RED
  // and resyncs it from the frame at displayFinish(), which syncPendingAsync() hands it (the SSD1677).
  const uint8_t* prev = nullptr;
  const RefreshMode effMode = resolveBaseline(mode, &prev);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  _refreshPending = _driver->displayStart(_bus, frameBuffer, prev, toInternal(effMode), turnOffScreen);
  noteFullFramePush(effMode, prev);
  swapBuffers();
#endif
}

// ============================================================================
// CrossPoint EInkDisplay compatibility surface
// ============================================================================

void FreeInkDisplay::triggerDisplay(RefreshMode mode, bool turnOffScreen) {
  cancelGrayscalePass();
  _grayPassFailed = false;
  if (_inverted || _inversionDirty) {
    displayBuffer(mode, turnOffScreen);
    return;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();  // finish any prior split/async refresh before starting another
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  const uint8_t* noFrame = nullptr;
  mode = resolveBaseline(mode, &noFrame);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  const bool deferred = _driver->displayStart(_bus, frameBuffer, nullptr, toInternal(mode), turnOffScreen);
  noteFullFramePush(mode, nullptr);
  _pendingSingleBufferFrame = frameBuffer;
  _shadowValid = false;
#else
  // Pass frameBufferActive as the previous frame, then swap so the caller draws
  // into the inactive buffer while the just-displayed frame is preserved for the
  // X3 post-waveform DTM1 sync the driver stashed a pointer to.
  const uint8_t* prev = nullptr;
  const RefreshMode effMode = resolveBaseline(mode, &prev);
  forgetDisplayedFrame();  // the push changes the glass; the swap after it says what holds it
  const bool deferred = _driver->displayStart(_bus, frameBuffer, prev, toInternal(effMode), turnOffScreen);
  noteFullFramePush(effMode, prev);
  swapBuffers();
#endif
  _refreshPending = deferred;
}

void FreeInkDisplay::triggerDisplayAsync(RefreshMode mode, bool turnOffScreen) {
  if (asyncRefreshHoldsFrameBuffer()) {
    // X3's triggerDisplay() already returns while the waveform runs;
    // completeDisplay() remains its finish and finishDisplayAsync() a no-op.
    triggerDisplay(mode, turnOffScreen);
    return;
  }
  displayAsyncImpl(mode, turnOffScreen);
}

// Compat aliases: one pending state, one finish path (see syncPendingAsync).
void FreeInkDisplay::finishDisplayAsync() { syncPendingAsync(); }

void FreeInkDisplay::completeDisplay() { syncPendingAsync(); }

bool FreeInkDisplay::secondaryHoldsFrameOnScreen() const {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  return false;
#else
  return frameBufferActive && _activeHoldsDisplayed && !_inverted;
#endif
}

const uint8_t* FreeInkDisplay::displayedFrame() const {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  return nullptr;
#else
  return _activeHoldsDisplayed ? frameBufferActive : nullptr;
#endif
}

void FreeInkDisplay::syncRedRamFromFrameBuffer() {
  // X3 has no host-managed previous-frame plane (its baseline lives in DTM1); the
  // advisory flag is meaningless there.
  if (_panelSel == PanelSel::X3) return;
  DisplayPmLock pmLock;
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  // Single-buffer builds keep no second copy of the frame on the glass, and the write buffer may already hold the
  // next one: nothing to seed from, and the plane stays as tracked. (An async push handed the shadow as `prev`
  // leaves the plane one frame behind on a controller that does not copy; see noteFullFramePush().)
#else
  // Dual-buffer: a fast refresh writes RED from `prev` only at its START, so between
  // refreshes RED holds the frame BEFORE the one now on the panel. That is fine while
  // paging (the next refresh rewrites RED), but the caller is about to release the
  // secondary buffer and switch to single-buffer fast-diff, where the first
  // prev==nullptr refresh reuses whatever RED currently holds. Push the on-screen frame
  // into RED now so that first diff has the correct baseline — this is the anti-ghost
  // seed the reader does before an indexing/build release. Hosts call it around releases
  // and lends, never per page: the normal per-page path relies on the driver's own `prev`
  // write, so this adds no per-refresh SPI cost.
  //
  // Where the driver says its FAST reads the plane, the plane decides the next FAST
  // (resolveBaseline()): write it only where that makes it the frame on the glass. A plane
  // that already is stays as it is, and a secondary nobody vouches for (back from a lend)
  // is not written over it; the next FAST is then a HALF unless the plane is current. For
  // any other driver the secondary is written either way, by the caller's word.
  if (fastDiffsOldPlane(_driver) && (_oldPlaneCurrent || (frameBufferActive && !_activeHoldsDisplayed))) return;
  syncPendingAsync();  // never touch RED while a waveform is still reading it
  const uint8_t* onScreen = frameBufferActive ? frameBufferActive : frameBuffer;
  if (onScreen) {
    if (_inverted) invertBytes(const_cast<uint8_t*>(onScreen), bufferSize);
    _driver->seedPreviousFrame(_bus, onScreen);
    if (_inverted) invertBytes(const_cast<uint8_t*>(onScreen), bufferSize);
  }
  // The plane holds the frame on the glass if the secondary is known to, or, with the secondary away, by the
  // caller's word for the write buffer.
  _oldPlaneCurrent = frameBufferActive ? _activeHoldsDisplayed : onScreen != nullptr;
  // The host just asserted a known baseline; the post-realloc one-shot (if
  // armed) is superseded.
  _redBaselineAuthoritative = false;
#endif
}

// Kept as a stable entry point for firmware already calling it; the logic
// lives in displayAsyncImpl's noShadow path.
void FreeInkDisplay::displayBufferAsyncNoShadow(RefreshMode mode) {
  displayAsyncImpl(mode, /*turnOffScreen=*/false, /*noShadow=*/true);
}

void FreeInkDisplay::displayWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool turnOffScreen) {
  // An empty rectangle, or one that leaves the panel, is no refresh. The drivers used to decide: the SSD1677 sent
  // nothing, the others a whole-panel FAST, and the facade had forgotten the frame on screen either way.
  if (!w || !h || x >= getDisplayWidth() || y >= getDisplayHeight() || w > getDisplayWidth() - x ||
      h > getDisplayHeight() - y)
    return;
  forgetDisplayedFrame();
  cancelGrayscalePass();
  DisplayPmLock pmLock;
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  Serial.printf("[EPD] displayWindow %u,%u %ux%u\n", x, y, w, h);
#endif
  // These drivers keep the complete displayed OLD plane in controller RAM.
  bool invertWindow = false;
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
#if FREEINK_DRIVER_UC8279C
  invertWindow = _inverted && _driver == &uc8279cA4Driver();
#elif FREEINK_DRIVER_UC8279_X4
  invertWindow = _inverted && _driver == &uc8279X4Driver();
#endif
#if FREEINK_DRIVER_UC8179
  invertWindow |= _inverted && _driver == &uc8179Driver() && (BoardConfig::isX4Pro() || BoardConfig::isX4Classic());
#endif
#endif
  if (_inversionDirty || (_inverted && !invertWindow)) {
    displayBuffer(FAST_REFRESH, turnOffScreen);
    return;
  }
  syncPendingAsync();
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (invertWindow) invertBytes(frameBuffer, bufferSize);
  _driver->displayWindow(_bus, frameBuffer, nullptr, x, y, w, h, turnOffScreen);
  if (invertWindow) invertBytes(frameBuffer, bufferSize);
  _shadowValid = false;
  _oldPlaneCurrent = false;  // not tracked through a window's refresh
#else
  // A controller that keeps the plane gets the whole frame and no host frame while the plane is current (the driver
  // sends a full-frame FAST then), so the secondary, which this window does not vouch for, is never read.
  const bool keptPlane = _oldPlaneCurrent && trustsRamPingPong();
  _driver->displayWindow(_bus, frameBuffer, keptPlane ? nullptr : frameBufferActive, x, y, w, h, turnOffScreen);
  _oldPlaneCurrent = keptPlane;  // otherwise not tracked through a window's refresh
#endif
}

bool FreeInkDisplay::supportsGrayFrame() const {
  return _driver && (!_inverted || _driver->invertsGrayFrame()) && _driver->supportsGrayFrame();
}

bool FreeInkDisplay::invertsGrayFrame() const { return _driver && _driver->invertsGrayFrame(); }

bool FreeInkDisplay::picturesWantFull() const { return _driver && _driver->picturesWantFull(); }

bool FreeInkDisplay::supportsOnePassText() const { return _driver && _driver->supportsOnePassText(); }

void FreeInkDisplay::setOnePassText(const bool on) {
  if (_driver) _driver->setOnePassText(on);
}

void FreeInkDisplay::setReaderRefresh(const bool reading) {
  if (_driver) _driver->setReaderRefresh(reading);
}

bool FreeInkDisplay::composesOnePassText() const { return _driver && _driver->composesOnePassText(); }

uint8_t* FreeInkDisplay::beginOnePassMask() {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  return nullptr;
#else
  if (_onePassMask || _inverted || _inversionDirty || !composesOnePassText() || !frameBuffer || !frameBufferActive)
    return nullptr;
  DisplayPmLock pmLock;
  syncPendingAsync();  // a refresh in flight may still be reading the frame on screen
  if (!_activeHoldsDisplayed) return nullptr;
  for (uint32_t i = 0; i < bufferSize; i++) frameBufferActive[i] &= frameBuffer[i];  // white before and after
  std::swap(frameBuffer, frameBufferActive);
  forgetDisplayedFrame();  // until displayOnePassFrame() puts the page there
  _onePassMask = true;
  return frameBuffer;
#endif
}

bool FreeInkDisplay::setLabRegisters(const uint8_t* records, size_t len) {
  return _driver != nullptr && _driver->setLabRegisters(records, len);
}

bool FreeInkDisplay::displayLabFrame(const uint8_t* bw, const uint8_t* red, const uint8_t* lut) {
  if (!_driver || !bw || !red || !lut) return false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  // False where the driver has no lab path, before it sends anything: the panel and the facade's record stand.
  if (!_driver->displayLabFrame(_bus, bw, red, lut)) return false;
  forgetDisplayedFrame();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  return true;
}

void FreeInkDisplay::displayOnePassFrame(RefreshMode mode, bool turnOffScreen) {
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (_onePassMask) {
    std::swap(frameBuffer, frameBufferActive);  // the page is back in the write buffer, the mask beside it
    _onePassMask = false;
    cancelGrayscalePass();
    _grayPassFailed = false;
    DisplayPmLock pmLock;
    syncPendingAsync();
    _shadowValid = false;
    _oldPlaneCurrent = false;  // the composed frame's planes are the driver's
    _refreshPending =
        _driver->displayOnePassStart(_bus, frameBufferActive, frameBuffer, toInternal(mode), turnOffScreen);
    // Both planes went out before the waveform started, so the mask is spent: the page takes its place
    // as the frame on screen, which the driver's displayFinish() reads (syncPendingAsync passes it).
    memcpy(frameBufferActive, frameBuffer, bufferSize);
    _activeHoldsDisplayed = true;
    _inversionDirty = false;
    return;
  }
#endif
  displayBuffer(mode, turnOffScreen);
}

// displayBuffer() ends in a swap; the single push does not, and its callers count on that (the firmware's renderer
// keeps drawing into the frame it had). Left swapped, the write buffer holds an older page while the caller draws its
// next page into the displayed copy, and the next single push composes the wrong frame against the glass: on the
// Murphy the first page turn after leaving Dark Mode came out nearly blank. So the swap is undone and the frame copied
// beside it, as a single push leaves the two.
void FreeInkDisplay::displayBufferAsGrayFrame(RefreshMode mode, bool turnOffScreen) {
  displayBuffer(mode, turnOffScreen);
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  swapBuffers();
  keepDisplayedCopy();
#endif
}

void FreeInkDisplay::triggerGrayscaleFrame(RefreshMode mode, bool turnOffScreen) {
  if (_inversionDirty || !supportsGrayFrame()) {
    displayBufferAsGrayFrame(mode, turnOffScreen);
    return;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  // Inverted: the driver composes from the frame the panel shows, and is done with it on return
  // (PanelDriver::invertsGrayFrame), so the host's frame is turned back at once.
  if (_inverted) invertBytes(frameBuffer, bufferSize);
  _refreshPending = _driver->displayGrayFrameStart(_bus, frameBuffer, toInternal(mode), turnOffScreen);
  if (_inverted) invertBytes(frameBuffer, bufferSize);
  // No swapBuffers(), for the same reason displayGrayscaleFrame() omits it -- see there.
  keepDisplayedCopy();
}

void FreeInkDisplay::displayGrayscaleFrame(RefreshMode mode, bool turnOffScreen) {
  if (_inversionDirty || !supportsGrayFrame()) {
    displayBufferAsGrayFrame(mode, turnOffScreen);
    return;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  if (_inverted) invertBytes(frameBuffer, bufferSize);  // as in triggerGrayscaleFrame()
  _driver->displayGrayFrame(_bus, frameBuffer, toInternal(mode), turnOffScreen);
  if (_inverted) invertBytes(frameBuffer, bufferSize);
  keepDisplayedCopy();
  // Deliberately NO swapBuffers(), unlike displayBuffer().
  //
  // It was added here once, reasoning that a display should leave the buffer it
  // showed as the previous one. On this path that reasoning does not apply: the
  // only driver advertising supportsGrayFrame() ignores `prev` entirely and
  // diffs against its own panel buffer, so the swap bought nothing — and it left
  // frameBuffer pointing at an OLDER page the moment a push finished, so any
  // path that pushes without a full re-render would flash stale content.
  // jetaudio's crosspoint-aurora, which is the reference consumer of this
  // waveform and is verified flicker-free on the hardware, does not swap either.
}

uint8_t FreeInkDisplay::grayLevels() const {
  // Inverted output is deliberately a crisp B/W mode; a grey ramp does not
  // survive the inversion, so report the dual-plane floor and let callers take
  // their existing path. Same guard as supportsGrayFrame().
  if (_inverted || !_driver) return 4;
  return _driver->grayLevels();
}

uint8_t* FreeInkDisplay::borrowGray8Canvas(uint16_t* stride) {
  if (_inverted || _inversionDirty || !_driver) return nullptr;
  // The host is about to write the driver's own buffer: no refresh may be
  // reading it, and no queued async push may land on top of what it paints.
  syncPendingAsync();
  return _driver->borrowGray8Canvas(stride);
}

bool FreeInkDisplay::displayGray8Canvas(RefreshMode mode, bool turnOffScreen) {
  if (_inverted || _inversionDirty || !_driver) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  // Refused: the driver sent nothing (PanelDriver::displayGray8Canvas), so the glass still shows the frame
  // frameBufferActive holds, and the shadow and the RED baseline still describe it.
  if (!_driver->displayGray8Canvas(_bus, toInternal(mode), turnOffScreen)) return false;
  // The frame came from the canvas, not from frameBuffer, so neither the shadow
  // nor the RED baseline describes what is on the panel any more.
  _shadowValid = false;
  _oldPlaneCurrent = false;
  forgetDisplayedFrame();
  // No swapBuffers(), for the same reason displayGrayscaleFrame() omits it: the
  // driver diffs against its own panel buffer and never reads `prev`, so a swap
  // would only leave frameBuffer pointing at an older page.
  //
  // But keep frameBuffer as the displayed copy, as the single push does
  // (keepDisplayedCopy): the caller drew the frame's 1-bit image there and
  // stamped it onto the canvas, so it is the nearest the host has to what is
  // on the glass. Left as it was, syncWriteBufferFromActive() handed whatever
  // paints over the screen (a popup, the light drawer, a screenshot) the frame
  // from before this one. Not claimed to match the glass: the canvas carries
  // grey that the copy does not.
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (frameBuffer && frameBufferActive) memcpy(frameBufferActive, frameBuffer, bufferSize);
#endif
  return true;
}

bool FreeInkDisplay::canUpdateGrayscaleWindow() const {
  return _driver && !_inverted && !_inversionDirty && frameBuffer && _driver->canUpdateGrayscaleWindow();
}

bool FreeInkDisplay::displayGrayscaleWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  if (!canUpdateGrayscaleWindow() || !w || !h || x >= getDisplayWidth() || y >= getDisplayHeight() ||
      w > getDisplayWidth() - x || h > getDisplayHeight() - y)
    return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  if (!_driver->displayGrayscaleWindow(_bus, frameBuffer, x, y, w, h)) return false;
  forgetDisplayedFrame();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  return true;
}

void FreeInkDisplay::displayGrayBuffer(bool turnOffScreen, const unsigned char* lut, bool factoryMode) {
  grayBufferPass(turnOffScreen, lut, factoryMode, /*leavePending=*/false);
}

bool FreeInkDisplay::displayGrayBufferAsync(bool turnOffScreen) {
  return grayBufferPass(turnOffScreen, nullptr, false, /*leavePending=*/true);
}

bool FreeInkDisplay::grayBufferPass(bool turnOffScreen, const unsigned char* lut, bool factoryMode,
                                    bool leavePending) {
#if defined(SSD1677_PROBE_DEBUG) && SSD1677_PROBE_DEBUG
  Serial.printf("[EPD] displayGrayBuffer\n");
#endif
  // A refresh idle hook lasts for this call, including the returns below that
  // never reach the driver.
  struct IdleHookScope {
    PanelDriver* driver;
    ~IdleHookScope() {
      if (driver) driver->setRefreshIdleHook(nullptr, nullptr);
    }
  } idleHookScope{_driver};
  // Inverted mode renders a crisp BW page unless the driver overlays masks on it.
  if (!grayAllowed()) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;  // grayscale leaves RED holding a gray plane, not the BW baseline
  if (_grayPassFailed) return false;
  if (_grayscaleMode != GrayscaleMode::Overlay) {
    if (_grayRows[0] != getDisplayHeight() || _grayRows[1] != getDisplayHeight() || lut != nullptr) {
      cancelGrayscalePass();
      return false;
    }
    _driver->displayGray(_bus, frameBuffer, turnOffScreen, nullptr, true);
    _inversionDirty = false;
    cancelGrayscalePass();
    return false;
  }
  if (leavePending) {
    _refreshPending = _driver->displayGrayStart(_bus, frameBuffer, turnOffScreen, lut, factoryMode);
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
    _pendingSingleBufferFrame = nullptr;  // the driver's finish reads no frame for it
#endif
    return _refreshPending;
  }
  _driver->displayGray(_bus, frameBuffer, turnOffScreen, lut, factoryMode);
  return false;
}

void FreeInkDisplay::displayGrayCalibration(uint16_t customX, uint16_t customY, uint16_t customW, uint16_t customH) {
  cancelGrayscalePass();
  if (_inverted) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  forgetDisplayedFrame();
  _driver->displayGrayCalibration(_bus, frameBuffer, customX, customY, customW, customH);
}

bool FreeInkDisplay::displayRetainedGrayscaleOverlay(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                                    bool restore) {
  if (!_driver || _inverted || !frameBuffer || !w || !h || x >= getDisplayWidth() || y >= getDisplayHeight() ||
      w > getDisplayWidth() - x || h > getDisplayHeight() - y) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  cancelGrayscalePass();
  if (!_driver->displayRetainedGrayscaleOverlay(_bus, restore ? nullptr : frameBuffer, x, y, w, h)) return false;
  forgetDisplayedFrame();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  return true;
}

void FreeInkDisplay::refreshDisplay(RefreshMode mode, bool turnOffScreen) { displayBuffer(mode, turnOffScreen); }

void FreeInkDisplay::copyGrayscaleBuffers(const uint8_t* lsbBuffer, const uint8_t* msbBuffer) {
  // Inverted, the planes are staged only for a driver whose single push mirrors them (invertsGrayFrame()):
  // left out, its next push would compose the planes of an earlier page. A driver that overlays its masks
  // on an inverted page (grayscaleWhileInverted()) takes them as well.
  if (!grayAllowed() && !invertsGrayFrame()) return;
  DisplayPmLock pmLock;
  if (!grayscaleCapabilities(_grayscaleMode).stagingWhileBusy) syncPendingAsync();  // RAM writes must not race a deferred refresh
  if (!acceptGrayscaleRows(0, lsbBuffer, 0, getDisplayHeight())) return;
  _oldPlaneCurrent = false;
  _driver->copyGrayscaleLsb(_bus, lsbBuffer);
  if (!acceptGrayscaleRows(1, msbBuffer, 0, getDisplayHeight())) return;
  _driver->copyGrayscaleMsb(_bus, msbBuffer);
}

void FreeInkDisplay::cancelGrayscalePass() {
  if (_grayscaleMode == GrayscaleMode::Overlay) return;
  if (_driver) _driver->requestResync(1);
  _grayscaleMode = GrayscaleMode::Overlay;
  _grayRows[0] = _grayRows[1] = 0;
  _grayPassFailed = true;
}

bool FreeInkDisplay::acceptGrayscaleRows(unsigned plane, const uint8_t* data, uint16_t y, uint16_t rows) {
  if (_grayscaleMode == GrayscaleMode::Overlay) return true;
  const auto h = getDisplayHeight();
  if (_grayPassFailed || !data || !rows || (plane == 1 && _grayRows[0] == 0) || y != _grayRows[plane] || y >= h ||
      rows > h - y) {
    _grayPassFailed = true;
    return false;
  }
  _grayRows[plane] += rows;
  return true;
}

bool FreeInkDisplay::displayGrayscaleBase(GrayscaleMode mode, RefreshMode fallback, bool turnOffScreen) {
  cancelGrayscalePass();
  const auto caps = grayscaleCapabilities(mode);
  if (!caps.supported()) return false;
  // The base comes from the write buffer (Absolute: from the planes that follow), so the secondary no longer
  // holds the panel's frame -- unless the inverted path below paints it with displayBuffer(), which swaps.
  forgetDisplayedFrame();
  // From Free-Ink PR #212 by Justin Mitchell. A pending polarity change used to go out through displayBuffer()
  // first, whose swap then handed beginGrayscale() the frame from two refreshes ago: after Dark Mode, the sleep
  // cover and the BMP viewer laid their gray planes over the Dark Mode page on every Separate-base panel. The
  // base push crosses the change itself instead, never FAST, as displayBuffer() would have taken it.
  const bool dirtyBase =
      !_inverted && _inversionDirty && (mode == GrayscaleMode::Overlay || caps.base == GrayscaleBase::Separate);
  if (_inverted) displayBuffer(fallback, turnOffScreen);
  if (dirtyBase && fallback == FAST_REFRESH) fallback = HALF_REFRESH;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  _grayPassFailed = false;
  // The inverted B/W base is already on the panel; only its masks follow.
  if (!_inverted) _driver->beginGrayscale(_bus, frameBuffer, mode, toInternal(fallback), turnOffScreen);
  if (dirtyBase) _inversionDirty = false;
  _grayscaleMode = mode;
  _grayRows[0] = _grayRows[1] = 0;
  return true;
}

void FreeInkDisplay::displayGrayscaleBase(RefreshMode fallback, bool turnOffScreen) {
  cancelGrayscalePass();
  _grayPassFailed = false;
  forgetDisplayedFrame();  // as in the overload above
  if (_inverted || _inversionDirty) {
    displayBuffer(fallback, turnOffScreen);
    return;
  }
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  _driver->beginGrayscale(_bus, frameBuffer, GrayscaleMode::Overlay, toInternal(fallback), turnOffScreen);
}

bool FreeInkDisplay::supportsDeferredGrayscaleBase() const {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  return !_inverted && !_inversionDirty && _driver && _driver->supportsDeferredGrayscaleBase();
#else
  // The deferred API borrows the current draw frame without swapping buffers.
  // Dual-buffer consumers retain their established blocking grayscale path.
  return false;
#endif
}

bool FreeInkDisplay::displayGrayscaleBaseAsync(RefreshMode fallback) {
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  if (supportsDeferredGrayscaleBase()) {
    DisplayPmLock pmLock;
    cancelGrayscalePass();
    syncPendingAsync();
    _grayPassFailed = false;
    _shadowValid = false;
    _oldPlaneCurrent = false;
    _grayscaleMode = GrayscaleMode::Overlay;
    _grayRows[0] = _grayRows[1] = 0;
    _refreshPending = _driver->displayGrayscaleBaseStart(_bus, frameBuffer, toInternal(fallback), false);
    _pendingSingleBufferFrame = _refreshPending ? frameBuffer : nullptr;
    return _refreshPending;
  }
#endif
  displayGrayscaleBase(fallback, false);
  return false;
}

void FreeInkDisplay::preconditionGrayscale() {
  if (_inverted) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _oldPlaneCurrent = false;
  _driver->preconditionGrayscale(_bus, 0, 0, getDisplayWidth(), getDisplayHeight());
}

void FreeInkDisplay::preconditionGrayscale(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  if (_inverted) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _oldPlaneCurrent = false;
  _driver->preconditionGrayscale(_bus, x, y, w, h);
}

void FreeInkDisplay::copyGrayscaleLsbBuffers(const uint8_t* lsbBuffer) {
  if (!grayAllowed() && !invertsGrayFrame()) return;  // see copyGrayscaleBuffers()
  DisplayPmLock pmLock;
  if (!grayscaleCapabilities(_grayscaleMode).stagingWhileBusy) syncPendingAsync();
  if (!acceptGrayscaleRows(0, lsbBuffer, 0, getDisplayHeight())) return;
  _oldPlaneCurrent = false;
  _driver->copyGrayscaleLsb(_bus, lsbBuffer);
}

void FreeInkDisplay::copyGrayscaleMsbBuffers(const uint8_t* msbBuffer) {
  if (!grayAllowed() && !invertsGrayFrame()) return;  // see copyGrayscaleBuffers()
  DisplayPmLock pmLock;
  if (!grayscaleCapabilities(_grayscaleMode).stagingWhileBusy) syncPendingAsync();
  if (!acceptGrayscaleRows(1, msbBuffer, 0, getDisplayHeight())) return;
  _oldPlaneCurrent = false;
  _driver->copyGrayscaleMsb(_bus, msbBuffer);
}

void FreeInkDisplay::writeGrayscalePlaneStrip(GrayPlane plane, const uint8_t* rows, uint16_t yStart, uint16_t numRows) {
  if (!grayAllowed()) return;
  if (!acceptGrayscaleRows(plane == GRAY_PLANE_LSB ? 0 : 1, rows, yStart, numRows)) return;
  // Overlay passes skip the row accounting above; drivers copy by yStart unchecked.
  if (!rows || !numRows || yStart >= displayHeight || numRows > displayHeight - yStart) return;
  DisplayPmLock pmLock;
  // Paper Mono retains these bytes in PSRAM and performs no bus access here, so
  // staging can overlap the B/W waveform. Other drivers may write controller
  // RAM and must drain the pending refresh first.
  if (!grayscaleCapabilities(_grayscaleMode).stagingWhileBusy) syncPendingAsync();
  _oldPlaneCurrent = false;
  _driver->writeGrayscalePlaneStrip(_bus, plane == GRAY_PLANE_LSB ? freeink::GrayPlane::Lsb : freeink::GrayPlane::Msb,
                                    rows, yStart, numRows);
}

bool FreeInkDisplay::supportsBusyGrayscaleStaging() const { return grayscaleCapabilities().stagingWhileBusy; }

void FreeInkDisplay::prepareGrayscaleTarget() {
  if (grayscaleCapabilities().stagingWhileBusy) {
    _driver->prepareGrayscaleTarget(frameBuffer);
  }
}

bool FreeInkDisplay::supportsStripGrayscale() const { return grayscaleCapabilities().stripUploads; }

bool FreeInkDisplay::combinesGrayscaleBase() const { return grayscaleCapabilities().base == GrayscaleBase::Combined; }

void FreeInkDisplay::cleanupGrayscaleBuffers(const uint8_t* bwBuffer) {
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  // The caller's word: bwBuffer is the frame on the glass.
  if (!_inverted) {
    _driver->cleanupGrayscaleBuffers(_bus, bwBuffer);
    _oldPlaneCurrent = bwBuffer != nullptr;
  } else if (grayAllowed()) {
    // The driver retains the frame as its next differential baseline.
    invertBytes(const_cast<uint8_t*>(bwBuffer), bufferSize);
    _driver->cleanupGrayscaleBuffers(_bus, bwBuffer);
    invertBytes(const_cast<uint8_t*>(bwBuffer), bufferSize);
    _oldPlaneCurrent = bwBuffer != nullptr;
  }
  // Restore frameBuffer so subsequent BW draws paint onto a valid BW baseline
  // rather than the stale LSB/MSB grayscale plane data that was there before.
  if (frameBuffer && bwBuffer && frameBuffer != bwBuffer) memcpy(frameBuffer, bwBuffer, bufferSize);
}

bool FreeInkDisplay::supportsGray16Image() const {
  return !_inverted && _driver != nullptr && _driver->supportsGray16Image();
}

bool FreeInkDisplay::displayGray16Image(const uint8_t* levels, RefreshMode mode, bool turnOffScreen) {
  if (!levels || !supportsGray16Image()) return false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  // Refused (no memory for the planes, say): nothing was sent, so what the facade knows of the panel stands.
  if (!_driver->displayGray16Image(_bus, levels, toInternal(mode), turnOffScreen)) return false;
  _shadowValid = false;
  _oldPlaneCurrent = false;
  forgetDisplayedFrame();  // a picture from `levels`, which no host buffer holds
  return true;
}

bool FreeInkDisplay::displayGray16ImageAsync(const uint8_t* levels, RefreshMode mode, bool turnOffScreen) {
  if (!levels || !supportsGray16Image()) return false;
  if (!_driver->supportsAsyncDisplay()) return displayGray16Image(levels, mode, turnOffScreen);
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  bool consumed = false;
  if (_driver->displayGray16ImageStart(_bus, levels, toInternal(mode), turnOffScreen, &consumed)) _refreshPending = true;
  if (!consumed) return false;
  _shadowValid = false;
  _oldPlaneCurrent = false;
  forgetDisplayedFrame();
  return true;
}

size_t FreeInkDisplay::gray16StateSize() const { return supportsGray16Image() ? _driver->gray16StateSize() : 0; }

size_t FreeInkDisplay::exportGray16State(uint8_t* out, size_t len) const {
  return out && supportsGray16Image() ? _driver->exportGray16State(out, len) : 0;
}

bool FreeInkDisplay::importGray16State(const uint8_t* in, size_t len) {
  if (!in || !supportsGray16Image()) return false;
  // A refresh still running ends first: what it notes when it is over is about the frame it drew.
  DisplayPmLock pmLock;
  syncPendingAsync();
  return _driver->importGray16State(in, len);
}

bool FreeInkDisplay::beginGray16Text(const uint8_t* base, const uint8_t* soft) {
  if (!base || !supportsGray16Image()) return false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  _shadowValid = false;
  _oldPlaneCurrent = false;
  return _driver->beginGray16Text(_bus, base, soft);
}

bool FreeInkDisplay::finishGray16Text(const uint8_t* levels, bool turnOffScreen) {
  if (!supportsGray16Image()) return false;
  DisplayPmLock pmLock;
  return _driver->finishGray16Text(_bus, levels, turnOffScreen);
}

bool FreeInkDisplay::setGray16TextSoftPull(uint8_t frames) {
  return supportsGray16Image() && _driver->setGray16TextSoftPull(frames);
}

bool FreeInkDisplay::setGray16Turn(uint8_t scrubEvery) {
  return supportsGray16Image() && _driver->setGray16Turn(scrubEvery);
}

bool FreeInkDisplay::setGray16Passes(const uint8_t black[3], const uint8_t white[3], uint8_t erase) {
  if (!black || !white || !supportsGray16Image()) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  return _driver->setGray16Passes(_bus, black, white, erase);
}

bool FreeInkDisplay::setGray16Levels(const uint8_t (*paths)[3]) {
  if (!supportsGray16Image()) return false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  return _driver->setGray16Levels(_bus, paths);
}

bool FreeInkDisplay::getGray16Levels(uint8_t (*paths)[3]) const {
  return paths && supportsGray16Image() && _driver->getGray16Levels(paths);
}
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
void FreeInkDisplay::cleanupGrayscaleWithPreviousBuffer() {
  cancelGrayscalePass();
  // The baseline must be the frame that is ON THE PANEL: drivers restore their diff state from it
  // (LgfxEpdDriver writes it into Panel_EPD's buffer, the base the next displayGray() darkens).
  // Handing over a frame that was never displayed makes the next refresh drive the wrong pixels --
  // ghosting, arriving one page later than the cause.
  //
  // frameBufferActive is the ONLY candidate, and only while it is known to be that frame (below).
  // frameBuffer is never a substitute, in either of the two ways the secondary can be away:
  //
  //   LENT      -- borrowSecondaryBuffer() hands the block out without seeding anything, so
  //                frameBuffer is the write buffer: the previously displayed frame, or a
  //                half-rendered page.
  //   released  -- a host that seeds frameBuffer from the displayed frame before freeing (the
  //                CrossPoint HAL does) makes it briefly correct, but that happens upstream of
  //                this call. Every caller of this function is the tail (or the abort point) of
  //                a grayscale plane pass, and those passes clear frameBuffer to 0x00 and render
  //                a plane into it -- twice. By the time we get here the "seeded" frame is an
  //                LSB/MSB PLANE, and handing it over rebases the controller's previous-frame RAM
  //                from the page's own glyph plane.
  //
  // With no baseline, say so instead of inventing one. Each driver then takes a clean refresh or a full sync on its
  // next push: the SSD1677 through the gray state its displayGray() left (_inGrayscaleMode; _needsGrayClear after a
  // factory pass and on the Picco), Uc8253X3 _redRamSynced = false, Uc8179/Uc8279X4 _needFullClear, Uc8279
  // _forceFullSyncNext; the rest diff against a panel buffer of their own or reload wholesale. Returning early would
  // leave a driver believing its RAM still mirrors the panel while it physically holds the two planes this pass wrote.
  //
  // Host tests: test_pro.cpp testGrayCleanupBaseline (released and lent: nothing streamed into controller RAM, the
  // driver left needing a clean sync; it fails if frameBuffer stands in), testReturnedSecondaryNotFrame and
  // test_picco.cpp expectNightGrayCleanupBaseline (a secondary back from a lend, in either polarity).
  syncPendingAsync();  // RAM writes must not race a deferred refresh, as in cleanupGrayscaleBuffers()
  // Nor is the secondary a baseline unless it is known to be the frame on the glass. A lend's return seeds it from
  // the write buffer, which after a refresh holds the frame before: restored into RED, that frame was what the next
  // FAST diffed against, and the Indexing popup came up under the next page (Witch Reader #1067). Such a pass gets
  // none.
  const uint8_t* baseline = displayedFrame();
  if (!_inverted) {
    DisplayPmLock pmLock;
    _driver->cleanupGrayscaleBuffers(_bus, baseline);
    _oldPlaneCurrent = baseline != nullptr;
  } else if (grayAllowed()) {
    DisplayPmLock pmLock;
    invertBytes(const_cast<uint8_t*>(baseline), bufferSize);
    _driver->cleanupGrayscaleBuffers(_bus, baseline);
    invertBytes(const_cast<uint8_t*>(baseline), bufferSize);
    _oldPlaneCurrent = baseline != nullptr;
  }
  // The write buffer holds a plane. The secondary, known or not, holds a B/W frame the host drew, the nearest it has
  // to the glass, and hosts draw over the write buffer as it is (a sleep screen over the page): it takes that frame
  // whether or not the driver could.
  if (frameBuffer != frameBufferActive) syncWriteBufferFromActive();
}
#endif

void FreeInkDisplay::requestResync(uint8_t settlePasses) {
  if (_driver) _driver->requestResync(settlePasses);
}

void FreeInkDisplay::setOverlayFullTone(const bool fullTone) {
  if (_driver) _driver->setOverlayFullTone(fullTone);
}

void FreeInkDisplay::setTextDarkness(const uint8_t level) {
  if (_driver) _driver->setTextDarkness(level <= 2 ? level : 0);
}

void FreeInkDisplay::setRefreshIdleHook(void (*hook)(void* ctx), void* ctx) {
  if (_driver) _driver->setRefreshIdleHook(hook, ctx);
}

void FreeInkDisplay::skipInitialResync() {
  if (_driver) _driver->skipInitialResync();
}

bool FreeInkDisplay::restoreVisibleFrame() {
  if (!_driver || !frameBuffer) return false;
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  const bool invert = _inverted;
  if (invert) invertBytes(frameBuffer, bufferSize);
  const bool restored = _driver->restoreVisibleFrame(_bus, frameBuffer);
  if (invert) invertBytes(frameBuffer, bufferSize);
  if (!restored) return false;
  _inversionDirty = false;
  _shadowValid = false;
  return true;
}

void FreeInkDisplay::setGlassFrame(const uint8_t* bwBuffer) {
  if (_driver && bwBuffer) _driver->setGlassFrame(_bus, bwBuffer, _inverted);
}

void FreeInkDisplay::beginDisplayWork() {
  if (_driver) _driver->beginDisplayWork();
}

void FreeInkDisplay::abortPostRefresh() {
  if (_driver) _driver->abortPostRefresh();
  _oldPlaneCurrent = false;  // the driver may skip its post-refresh sync of the plane
}

bool FreeInkDisplay::postRefreshAborted() const { return _driver && _driver->postRefreshAborted(); }

bool FreeInkDisplay::displayCommitted() const { return !_driver || _driver->displayCommitted(); }

void FreeInkDisplay::runMaintenance() {
  if (!_driver) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _driver->runMaintenance(_bus);
  _oldPlaneCurrent = false;  // maintenance may refresh or rewrite controller RAM
}

bool FreeInkDisplay::hasPendingMaintenance() const { return _driver && _driver->hasPendingMaintenance(); }

bool FreeInkDisplay::needsControllerIdle() const {
  return _driver && !_refreshPending && _driver->needsControllerIdle();
}

void FreeInkDisplay::controllerIdle() {
  if (!_driver) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _driver->controllerIdle(_bus);
}

void FreeInkDisplay::requestCompleteWaveformNextRefresh() {
  if (_driver) _driver->requestCompleteWaveformNextRefresh();
}

void FreeInkDisplay::setFullRefreshCompletesWaveform(bool enabled) {
  if (_driver) _driver->setFullRefreshCompletesWaveform(enabled);
}

void FreeInkDisplay::setAccentPlaneSlot(uint8_t slot, const uint8_t* plane, uint8_t colorCode) {
  if (_driver) _driver->setAccentPlaneSlot(slot, plane, colorCode);
}

void FreeInkDisplay::setFastRefreshCutoffMs(uint16_t ms) {
  if (_driver) _driver->setFastRefreshCutoffMs(ms);
}

uint16_t FreeInkDisplay::fastRefreshCutoffMs() const { return _driver ? _driver->fastRefreshCutoffMs() : 0; }

void FreeInkDisplay::setHoldPeriodicFullRefresh(bool hold) {
  if (_driver) _driver->setHoldPeriodicFull(hold);
}

void FreeInkDisplay::grayscaleRevert() {
  if (_inverted || !_driver) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  forgetDisplayedFrame();  // reverted to the write buffer's frame
  _oldPlaneCurrent = false;
  _driver->grayscaleRevert(_bus, frameBuffer);
}

bool FreeInkDisplay::ramPingPongOn() const { return _driver && _driver->oldPlaneFollowsRefresh(); }

bool FreeInkDisplay::fastRefreshNeedsHostFrame() const { return _panelSel == PanelSel::X4 && !trustsRamPingPong(); }

bool FreeInkDisplay::setTrustRamPingPong(bool on) {
  if (!_driver) return false;
  syncPendingAsync();  // a sync the refresh in flight owes is paid as it was decided
  _driver->setTrustRamPingPong(on);
  return trustsRamPingPong();
}

bool FreeInkDisplay::trustsRamPingPong() const {
  return _driver && _driver->fastBaseline() == PanelDriver::FastBaseline::OldPlaneKept;
}

#if FREEINK_PLANE_DIAGNOSTICS
bool FreeInkDisplay::readControllerPlane(bool previousFrame, PlaneSink sink, void* ctx) {
  PlaneDiagnostics* diagnostics = _driver ? _driver->planeDiagnostics() : nullptr;
  if (!diagnostics || !sink) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  return diagnostics->readPlane(_bus, previousFrame, sink, ctx);
}

// The plane keeps what it holds, so the facade's tracking stands: a FAST given `prev` noted it current only while
// ping-pong read on, and the next one loads it from `prev` again once it reads off.
bool FreeInkDisplay::setRamPingPong(bool on) {
  PlaneDiagnostics* diagnostics = _driver ? _driver->planeDiagnostics() : nullptr;
  if (!diagnostics) return false;
  DisplayPmLock pmLock;
  syncPendingAsync();
  return diagnostics->setRamPingPong(_bus, on);
}

bool FreeInkDisplay::setTrustEvenIfOff(bool on) {
  PlaneDiagnostics* diagnostics = _driver ? _driver->planeDiagnostics() : nullptr;
  if (!diagnostics) return false;
  syncPendingAsync();
  diagnostics->setTrustEvenIfOff(on);
  return true;
}
#else
bool FreeInkDisplay::readControllerPlane(bool, PlaneSink, void*) { return false; }
bool FreeInkDisplay::setRamPingPong(bool) { return false; }
bool FreeInkDisplay::setTrustEvenIfOff(bool) { return false; }
#endif

void FreeInkDisplay::setCustomLUT(bool enabled, const unsigned char* lutData) {
  if (!_driver) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _driver->setCustomLut(_bus, enabled, lutData);
}

void FreeInkDisplay::imageGrayLevels(uint8_t levels[4]) const {
  if (_driver) {
    _driver->imageGrayLevels(levels);
    return;
  }
  levels[0] = 0;
  levels[1] = 85;
  levels[2] = 170;
  levels[3] = 255;
}

void FreeInkDisplay::refreshVcom() {
  if (!_driver) return;
  DisplayPmLock pmLock;
  syncPendingAsync();
  _driver->refreshVcom(_bus);
}

bool FreeInkDisplay::wantsVcomReading() const { return _driver && _driver->wantsVcomReading(); }

void FreeInkDisplay::deepSleep() {
  cancelGrayscalePass();
  DisplayPmLock pmLock;
  syncPendingAsync();
  if (_driver) _driver->deepSleep(_bus);
  _oldPlaneCurrent = false;  // controller RAM need not survive deep sleep
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  _redBaselineAuthoritative = false;  // nor the plane the one-shot would have the next FAST diff against
#endif
}

// ============================================================================
// Desktop/test helper
// ============================================================================

void FreeInkDisplay::saveFrameBufferAsPBM(const char* filename) {
#ifndef ARDUINO
  const uint8_t* buffer = getFrameBuffer();
  std::ofstream file(filename, std::ios::binary);
  if (!file) return;

  // Rotate 90 degrees counterclockwise: 800x480 landscape -> 480x800 portrait.
  if (!buffer) return;
  const int W = displayWidth;
  const int H = displayHeight;
  const int WB = displayWidthBytes;

  file << "P4\n" << H << " " << W << "\n";
  std::vector<uint8_t> rotated((H / 8) * W, 0);
  for (int outY = 0; outY < W; outY++) {
    for (int outX = 0; outX < H; outX++) {
      const int inX = outY;
      const int inY = H - 1 - outX;
      const int inByte = inY * WB + (inX / 8);
      const int inBit = 7 - (inX % 8);
      const bool isWhite = (buffer[inByte] >> inBit) & 1;
      if (!isWhite) {
        const int outByte = outY * (H / 8) + (outX / 8);
        const int outBit = 7 - (outX % 8);
        rotated[outByte] |= (1 << outBit);
      }
    }
  }
  file.write(reinterpret_cast<const char*>(rotated.data()), rotated.size());
#else
  (void)filename;
#endif
}

}  // namespace freeink
