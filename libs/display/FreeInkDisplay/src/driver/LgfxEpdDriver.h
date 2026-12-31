#pragma once

// Raw-parallel EPD driver via LovyanGFX (bundled in M5GFX).
//
// For panels with NO on-glass controller/RAM — the MCU clocks every row/column
// over the ESP32-S3 LCD (i80) peripheral and an external PMIC generates the
// waveform rails. The LilyGo T5 S3 4.7" (ED047TC1, 960x540, 16-gray) is the
// reference. This is a different class from the SPI single-chip controllers
// (SSD1677/UC8253/ED2208); it can't use EpdBus, so usesExternalBus() == true and
// LovyanGFX's Panel_EPD/Bus_EPD own the bus (exactly like M5OfficialDriver wraps
// M5GFX for the PaperColor).
//
// The SDK owns the generic Panel_EPD/Bus_EPD wiring; the board owns only its
// power topology (PMIC + any IO-expander control lines), injected through
// LgfxEpdPowerHooks. Geometry comes from BoardProfile (ACTIVE.displayWidth/Height),
// like every other driver.
//
// Selection: linked only when -DFREEINK_DRIVER_LGFX_EPD=1 (derived from
// FREEINK_DEVICE_LILYGO), which also pulls m5stack/M5GFX into lib_deps. The board
// MUST supply a config via -DFREEINK_LGFX_EPD_CONFIG=yourConfig.

#include <LgfxEpdConfig.h>

#include "PanelDriver.h"

namespace freeink {

class LgfxEpdDriver : public PanelDriver {
 public:
  const char* controllerName() const override { return "LovyanGFX EPD"; }
  explicit LgfxEpdDriver(const LgfxEpdConfig& cfg);

  uint32_t spiHz() const override { return 0; }  // LovyanGFX owns the bus
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;

  // Panel_EPD runs refreshes on its own task; this driver used to discard that by
  // settling after every push. See displayStart() in the .cpp for what the
  // overlap buys and why the yield inside it is load-bearing.
  bool supportsAsyncDisplay() const override { return true; }
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;
  // No BUSY pin: the panel task's own flag, which displayStart() has waited to be raised (ingestDisplay()).
  bool waveformRunning(EpdBus& bus) override;
  // Always: LovyanGFX's own task scans the panel and drops its rails, and what a halted chip does to it was not looked
  // at.
  bool panelNeedsChip() const override { return true; }

  // 16-gray path: the facade streams LSB/MSB 1-bpp planes (whole or in strips);
  // displayGray writes the pixels they select over the B/W base in the panel's 4-bpp buffer.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, true, false, false};
  }
  // Single-push grayscale: the page and its AA greys go out as one waveform.
  // Valid because this board's fast bank carries self-normalizing grey columns
  // (see ED047TC2Waveform.cpp); the generic two-push flow stays available for
  // callers that do not use it.
  bool supportsGrayFrame() const override { return true; }
  // Inverted frames keep their anti-aliasing: the panel's buffer is written from the frame as the panel
  // shows it, and on a dark background overlayPanelGray() swaps the two greys (see the .cpp).
  bool invertsGrayFrame() const override { return true; }
  void setBackgroundHint(bool darkBackground) override;
  // Deferred single-push; see the .cpp for why the host framebuffer is free early.
  bool displayGrayFrameStart(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;
  void displayGrayFrame(EpdBus& bus, const uint8_t* fb, RefreshMode mode, bool turnOff) override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;

  // Native multi-level path. The canvas this driver keeps for it is
  // an 8-bit grayscale sprite, and Panel_EPD quantises it to the panel's 4-bpp
  // buffer with a Bayer cell on every write outside the fast modes -- so the
  // levels between the two AA greys cost nothing but a host willing to paint
  // them.
  //
  // How many there are is a property of the WAVEFORM, not the panel: simulating
  // the clean bank shows the vendor tables collapsing the nominal 16 onto 9-14
  // distinct optical positions depending on temperature range, unevenly spaced.
  // buildGrayResponse() measures that at begin() and inverts it; grayLevels()
  // reports what came out.
  uint8_t grayLevels() const override;
  uint8_t* borrowGray8Canvas(uint16_t* stride) override;
  bool displayGray8Canvas(EpdBus& bus, RefreshMode mode, bool turnOff) override;

 private:
  const LgfxEpdConfig& _cfg;
};

PanelDriver& lgfxEpdDriver();

}  // namespace freeink
