#pragma once

// Board-level configuration contract for SquidDriver, adapted from
// Free-Ink/freeink-sdk#305 (Tcenova/squid) by Tcenova.

#include <BoardConfig.h>

#include <cstdint>

#if defined(FREEINK_DRIVER_SQUID) && FREEINK_DRIVER_SQUID
#include <squid/squid_board.h>
#endif

namespace freeink {

// Board-supplied descriptor for SquidDriver (raw-parallel e-paper via Tcenova/squid).
// Includes squid headers only when FREEINK_DRIVER_SQUID is active so host simulators
// and non-SQUID builds compile without squid on the include path.
struct SquidPanelConfig {
#if defined(FREEINK_DRIVER_SQUID) && FREEINK_DRIVER_SQUID
  const squid_board_t* board = nullptr;
#else
  const void* board = nullptr;
#endif
  // Default VCOM magnitude in millivolts (e.g. 1600 -> -1.60 V) when NVS holds no calibrated reading.
  int defaultVcomMillivolts = 1600;
  // How long TPS65185 high-voltage rails stay warm (with VCOM and outputs off) after an update.
  uint32_t powerHoldMs = 30000;
  // Light-mode text/picture anti-aliasing 4-bit levels (0 = black .. 15 = white).
  // Chosen off plateaus in the panel's impulse response (for ED047TC2 at 24 C, L[7]=8/21, L[13]=16/21).
  uint8_t grayDark = 7;
  uint8_t grayLight = 13;
  // Dark-mode (white ink on black background) anti-aliasing 4-bit levels:
  // moreInk sits closer to white ink, lessInk sits closer to the black background.
  uint8_t darkModeGrayMoreInk = 12;
  uint8_t darkModeGrayLessInk = 5;
  // Run TPS65185 kick-back VCOM calibration once when NVS has no stored VCOM yet.
  bool autoCalibrateVcomOnFirstBoot = false;
  // Optional unconditional hardware rail drop invoked on deepSleep() after squid_display_power_off().
  void (*forcePowerOff)() = nullptr;
};

}  // namespace freeink
