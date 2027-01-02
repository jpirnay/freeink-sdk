#pragma once
#include "PanelDriver.h"
#include <cstdint>
namespace freeink {
class XueGaoDriver final : public PanelDriver {
 public:
  const char* controllerName() const override { return "XueGao"; }
  uint32_t spiHz() const override { return 4000000; }
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  PanelGeometry geometry() const override { return {800, 480, 100, 48000}; }
  void begin(EpdBus&) override;
  void deepSleep(EpdBus&) override;
  void display(EpdBus&, const uint8_t*, const uint8_t*, RefreshMode, bool) override;
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined};
  }
  bool supportsOnePassText() const override { return true; }
  bool supportsGrayFrame() const override { return _onePassText; }
  void setOnePassText(bool on) override { _onePassText = on; }
  void displayGrayFrame(EpdBus&, const uint8_t*, RefreshMode, bool) override;
  void displayGrayscaleBase(EpdBus&, const uint8_t*, RefreshMode, bool) override;
  void requestResync(uint8_t) override { _historyValid = false; }
  void cleanupGrayscaleBuffers(EpdBus&, const uint8_t*) override;
  void copyGrayscaleLsb(EpdBus&, const uint8_t*) override;
  void copyGrayscaleMsb(EpdBus&, const uint8_t*) override;
  void displayGray(EpdBus&, const uint8_t*, bool, const unsigned char*, bool) override;
 private:
  void stageGrayPlane(unsigned index, const uint8_t* plane);
  uint8_t* _grayPlanes = nullptr;
  uint8_t* _textHistory = nullptr;  // Packed 2-bit optical targets, 96 KB in PSRAM.
  bool _historyValid = false;
  bool _onePassText = false;
  bool _textPage = false;
  bool _basePending = false;
  uint8_t _planesReady = 0;
  bool ensurePreviousFrame();
  void command(EpdBus&, uint8_t, const uint8_t*, uint16_t);
  void loadLut(EpdBus&, const uint8_t*);
  void writeImage(EpdBus&, const uint8_t*, const uint8_t*);
  bool _initialized = false;
  uint8_t* _previousFrame = nullptr;
  uint8_t _duRefreshCount = 0;
  bool _needsFullRefresh = true;
};
PanelDriver& xueGaoDriver();
}
