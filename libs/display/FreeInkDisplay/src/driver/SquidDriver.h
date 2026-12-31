#pragma once

// Raw-parallel EPD driver backed by Tcenova/squid (LCD_CAM RGB + GDMA + MCPWM).
//
// Ported and adapted from Free-Ink/freeink-sdk#305 (Tcenova/squid) for ESP32-S3
// boards (LilyGo T5 S3 4.7" 960x540 ED047TC2) and extended for Witch Reader's
// single-push grayscale anti-aliasing, Dark Mode polarity hints, 16-gray optical
// canvas linearisation, asynchronous background scan overlap, and NVS-persisted
// TPS65185 VCOM kick-back calibration.

#include <SquidPanel.h>

#include "PanelDriver.h"

namespace freeink {

class SquidDriver : public PanelDriver {
 public:
  explicit SquidDriver(const SquidPanelConfig& cfg);

  const char* controllerName() const override { return "SQUID"; }
  uint32_t spiHz() const override { return 0; }  // SQUID owns LCD_CAM + GDMA + MCPWM
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  // Does nothing while the worker is still busy with the panel (its rest after driven edges, a power-on ahead of a page
  // turn): panelNeedsChip() stays true then, and the host asks again later instead of waiting here.
  void powerOffBetweenFrames(EpdBus& bus) override;
  // The worker drives the panel, or its rails may still be up from the hold, which only a running chip can end.
  bool panelNeedsChip() const override;
  // Has the worker bring the rails up while the page is drawn. They stay up for the hold if no refresh follows.
  void beginPowerOn(EpdBus& bus) override;
  void refreshVcom(EpdBus& bus) override;
  bool wantsVcomReading() const override;

  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  bool supportsAsyncDisplay() const override { return true; }
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;
  bool waveformRunning(EpdBus& bus) override;

  // Combined two-push grayscale AND single-push grayscale (displayGrayFrameStart):
  // text pages and their AA fringe tones go out in one GC16 waveform without an
  // intermediate B/W flash, in both light and Dark Mode.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined, true, false, true};
  }
  bool supportsGrayFrame() const override { return true; }
  bool invertsGrayFrame() const override { return true; }
  bool picturesWantFull() const override { return true; }
  void setBackgroundHint(bool darkBackground) override;
  bool displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;
  void displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;

  void displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  bool displayGrayStart(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                        bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;

  // Host-painted 8-bit grayscale canvas (book pictures, sleep covers), dithered with a 4x4 Bayer matrix onto the 16
  // tone codes: evenly, or by the measured table where there is one (SquidTone.h).
  uint8_t grayLevels() const override;
  uint8_t* borrowGray8Canvas(uint16_t* stride) override;
  bool displayGray8Canvas(EpdBus& bus, RefreshMode mode, bool turnOff) override;

  // Direct 4-bit 16-level image path (0 = white .. 15 = black, high nibble = left pixel).
  bool supportsGray16Image() const override { return true; }
  bool displayGray16Image(EpdBus& bus, const uint8_t* levels, RefreshMode mode, bool turnOff) override;

  void requestResync(uint8_t settlePasses) override;
  void skipInitialResync() override;
  // False when the last refresh did not get its frame onto the glass, the second try included, or there is no display
  // to draw on. The next refresh then drives every pixel, after a clear to white if part of a waveform got through.
  bool displayCommitted() const override;

 private:
  const SquidPanelConfig& _cfg;
};

PanelDriver& squidDriver();

}  // namespace freeink
