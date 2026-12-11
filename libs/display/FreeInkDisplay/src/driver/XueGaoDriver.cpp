#include "BoardConfig.h"
#if FREEINK_DEVICE_XUEGAO
#include "XueGaoDriver.h"
#include "../lut/XueGaoLuts.h"
#include <esp_heap_caps.h>
#include <esp_rom_sys.h>
#include <cstring>
namespace freeink {
namespace {
constexpr uint8_t CMD_INIT = 0x00, CMD_POWER = 0x01, CMD_BOOST = 0x06, CMD_LUT = 0x20;
constexpr uint8_t CMD_RAM = 0x10, CMD_REFRESH = 0x17, CMD_SLEEP = 0x07;
}
void XueGaoDriver::command(EpdBus& b, uint8_t c, const uint8_t* d, uint16_t n) {
  b.cmd(c);
  if (d && n) b.data(d, n);
}
void XueGaoDriver::loadLut(EpdBus& b, const uint8_t* lut) { command(b, CMD_LUT, lut, 535); }
bool XueGaoDriver::ensurePreviousFrame() {
  if (_previousFrame) return true;
  _previousFrame = static_cast<uint8_t*>(heap_caps_malloc(48000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!_previousFrame) {
    esp_rom_printf("[EPD] ERR: XueGao previous-frame PSRAM allocation failed\n");
    return false;
  }
  memset(_previousFrame, 0xFF, 48000);
  return true;
}
void XueGaoDriver::begin(EpdBus& b) {
  _historyValid = false;
  b.reset(40);
  b.waitBusy("XueGao reset");
  const uint8_t init[] = {0x27, 0x09}; command(b, CMD_INIT, init, sizeof(init));
  const uint8_t p83[] = {0x00, 0x00, 0x03, 0x1F, 0x00, 0xC8, 0x02, 0xA8, 0x01}; command(b, 0x83, p83, sizeof(p83));
  const uint8_t p01[] = {0x07, 0xF0, 0x22, 0x20, 0x78, 0x22}; command(b, CMD_POWER, p01, sizeof(p01));
  const uint8_t p06[] = {0x0F, 0x8B, 0x93, 0xC1}; command(b, CMD_BOOST, p06, sizeof(p06));
  const uint8_t one[] = {0xC1}; command(b, 0xE7, one, 1);
  const uint8_t p50[] = {0x77}; command(b, 0x50, p50, 1);
  const uint8_t p62[] = {0x98,0x98,0x98,0x75,0xCA,0xB2,0x98,0x7E}; command(b, 0x62, p62, sizeof(p62));
  const uint8_t pE0[] = {0x10}; command(b, 0xE0, pE0, 1);
  const uint8_t p65[] = {0,0,0,0}; command(b, 0x65, p65, 4);
  const uint8_t p30[] = {0x02}; command(b, 0x30, p30, 1);
  const uint8_t p82[] = {0x28}; command(b, 0x82, p82, 1);
  const uint8_t pE9[] = {0x01}; command(b, 0xE9, pE9, 1);
  b.waitBusy("XueGao init");
  _initialized = true;
}
void XueGaoDriver::writeImage(EpdBus& b, const uint8_t* oldFb, const uint8_t* newFb) {
  b.cmd(CMD_RAM);
  auto t = b.beginTxn();
  uint8_t row[200];
  for (unsigned y = 0; y < 480; ++y) {
    for (unsigned x = 0; x < 100; ++x) {
      const size_t i = y * 100 + x;
      const uint8_t oldByte = oldFb ? oldFb[i] : 0xFF;
      const uint8_t nextByte = newFb[i];
      uint16_t packed = 0;
      for (int bit = 7; bit >= 0; --bit) {
        packed = static_cast<uint16_t>((packed << 2) | (((oldByte >> bit) & 1) << 1) | ((nextByte >> bit) & 1));
      }
      row[2 * x] = packed >> 8;
      row[2 * x + 1] = packed;
    }
    t.writeBytes(row, sizeof(row));
  }
}
void XueGaoDriver::display(EpdBus& b, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool) {
  _historyValid = false;
  _textPage = false;
  _basePending = false;
  _planesReady = 0;
  if (!_initialized) begin(b);
  if (!ensurePreviousFrame()) return;
  const uint8_t* oldFrame = prev ? prev : _previousFrame;
  const bool gcRefresh = _needsFullRefresh || mode == RefreshMode::Full || ++_duRefreshCount >= 10;
  if (gcRefresh) {
    _duRefreshCount = 0;
    _needsFullRefresh = false;
  }
  writeImage(b, oldFrame, fb);
  loadLut(b, gcRefresh ? XUEGAO_LUT_GC : XUEGAO_LUT_DU);
  const uint8_t trigger = 0xA5;
  command(b, CMD_REFRESH, &trigger, 1);
  b.waitRefreshComplete("XueGao refresh");
  memcpy(_previousFrame, fb, 48000);
}
// Keep the staged target separate from the last committed B/W baseline so a
// cancelled turn cannot affect the next differential menu refresh.
void XueGaoDriver::displayGrayscaleBase(EpdBus& b, const uint8_t* fb, RefreshMode mode, bool turnOff) {
  _textPage = false;
  _planesReady = 0;
  if (!_initialized) begin(b);
  if (!_grayPlanes) {
    // The renderer reuses its framebuffer for both masks. Hold two masks and
    // one B/W target until the single four-gray transfer (144 KB in PSRAM).
    _grayPlanes = static_cast<uint8_t*>(heap_caps_malloc(3 * 48000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (!_grayPlanes || !ensurePreviousFrame() || mode != RefreshMode::Fast) {
    display(b, fb, nullptr, mode, turnOff);
    return;
  }
  memcpy(_grayPlanes + 2 * 48000, fb, 48000);
  _basePending = true;
}
void XueGaoDriver::cleanupGrayscaleBuffers(EpdBus& b, const uint8_t* bw) {
  _textPage = false;
  if (_basePending && bw) display(b, bw, nullptr, RefreshMode::Fast, false);
  _basePending = false;
  _planesReady = 0;
}
void XueGaoDriver::stageGrayPlane(unsigned index, const uint8_t* plane) {
  constexpr size_t planeSize = 48000;
  if (!_grayPlanes) {
    _grayPlanes = static_cast<uint8_t*>(heap_caps_malloc(3 * planeSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (!_grayPlanes || !plane) {
    _planesReady = 0;
    return;
  }
  memcpy(_grayPlanes + index * planeSize, plane, planeSize);
  _planesReady |= 1u << index;
}
void XueGaoDriver::copyGrayscaleLsb(EpdBus&, const uint8_t* plane) { stageGrayPlane(0, plane); }
void XueGaoDriver::copyGrayscaleMsb(EpdBus&, const uint8_t* plane) { stageGrayPlane(1, plane); }

// The reader has already staged both AA masks when it submits the intact B/W page.
void XueGaoDriver::displayGrayFrame(EpdBus& b, const uint8_t* fb, RefreshMode mode, bool turnOff) {
  if (!_initialized) begin(b);
  if (_planesReady != 3 || !ensurePreviousFrame()) {
    display(b, fb, nullptr, mode, turnOff);
    return;
  }
  if (!_textHistory) {
    _textHistory = static_cast<uint8_t*>(heap_caps_malloc(96000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  if (mode != RefreshMode::Fast) _historyValid = false;
  memcpy(_grayPlanes + 2 * 48000, fb, 48000);
  _basePending = true;
  _textPage = true;
  displayGray(b, fb, turnOff, nullptr, false);
}

void XueGaoDriver::displayGray(EpdBus& b, const uint8_t*, bool, const unsigned char*, bool) {
  const bool complete = _planesReady == 3;
  _planesReady = 0;
  if (!complete || !_previousFrame) return;
  const uint8_t* base = _basePending ? _grayPlanes + 2 * 48000 : _previousFrame;
  const bool track = _textPage && _textHistory;
  const bool differential = track && _basePending && _historyValid;
  _historyValid = false;  // The in-place history becomes authoritative only after BUSY completes.
  _textPage = false;
  const unsigned long start = millis();
  b.cmd(0x04);
  delay(2);  // XueGao bench: allow command propagation, then wait for active-low BUSY.
  b.waitBusy(BusyPolarity::ActiveLowReady, "XueGao gray power on");
  const unsigned long uploadStart = millis();
  b.cmd(CMD_RAM);
  {
    auto t = b.beginTxn();
    uint8_t row[200];  // 800 pixels, four 2-bit actions per byte.
    size_t used = 0;
    for (size_t i = 0; i < 48000; ++i) {
      const uint8_t dark = _grayPlanes[i];
      const uint8_t gray = _grayPlanes[48000 + i];
      uint8_t packed = 0;
      uint8_t target = 0;
      for (uint8_t mask = 0x80; mask; mask >>= 1) {
        uint8_t level = (base[i] & mask) ? 3 : 0;
        if (gray & mask) level = (dark & mask) ? 1 : 2;
        if (track && level == 1) level = 2;  // Both AA edge shades use the tested middle tone.
        target = static_cast<uint8_t>((target << 2) | level);
        const unsigned bit = __builtin_ctz(static_cast<unsigned>(mask));
        const size_t index = 2 * i + (bit < 4);
        uint8_t action = level;
        if (differential) {
          const uint8_t old = (_textHistory[index] >> (2 * (bit % 4))) & 3;
          action = old == level ? 3 : (level == 3 ? 1 : level);
        }
        packed = static_cast<uint8_t>((packed << 2) | action);
        if (bit % 4 == 0) {
          row[used++] = packed;
          if (used == sizeof(row)) {
            t.writeBytes(row, sizeof(row));
            used = 0;
          }
          if (track) _textHistory[index] = target;
        }
      }
    }
  }
  loadLut(b, differential ? XUEGAO_LUT_C061 : XUEGAO_LUT_4GRAY);
  const unsigned long refreshStart = millis();
  b.cmd(0x12);
  b.waitRefreshComplete(differential ? "XueGao C061 text" : "XueGao four gray");
  const unsigned long refreshEnd = millis();
  const bool idleAfterRefresh = !b.isBusy();
  b.cmd(0x02);
  delay(2);
  b.waitBusy(BusyPolarity::ActiveLowReady, "XueGao gray power off");
  esp_rom_printf("[EPD] gray ms: powerOn=%lu encodeUpload=%lu waveform=%lu powerOff=%lu\n",
                 uploadStart - start, refreshStart - uploadStart, refreshEnd - refreshStart, millis() - refreshEnd);
  _historyValid = track && idleAfterRefresh && !b.isBusy();
  if (_basePending) memcpy(_previousFrame, base, 48000);
  _basePending = false;
  _needsFullRefresh = true;
}
void XueGaoDriver::deepSleep(EpdBus& b) { _historyValid = false; const uint8_t v = 0xA5; command(b, CMD_SLEEP, &v, 1); }
PanelDriver& xueGaoDriver() { static XueGaoDriver d; return d; }
}

#endif
