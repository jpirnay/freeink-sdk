#pragma once

#include <cstdint>

// TEST BUILD for jpirnay/witchhunt-reader#1180, not for merge: what the X3's VCOM auto-measure and on-chip temperature
// sensor read. Uc8253X3Driver::refreshVcom() fills it and measures only: VCOM_DC stays at the driver's fixed value.
namespace freeink {

struct X3VcomDiag {
  static constexpr uint8_t RUNS = 3;
  bool supported = false;  // an X3 driver has begun
  bool measured = false;
  uint8_t setVcom = 0;  // the VCOM_DC (0x82) the driver writes
  // VV (0x81) after each auto-measure (0x80, AMVT 5 s), and how long BUSY held.
  uint8_t readings[RUNS] = {};
  uint16_t runMs[RUNS] = {};
  // TSC (0x40) bytes with the rails up: before the first run and after the last. Byte 0 is TS[7:0], two's complement
  // degrees Celsius (UC8179c p. 25).
  uint8_t tempBefore[2] = {};
  uint8_t tempAfter[2] = {};
};

const X3VcomDiag& x3VcomDiag();

// VDCS / VV code to millivolts: 00h = -0.10 V, -0.05 V a step (UC8179c p. 35).
constexpr int vcomCodeToMillivolts(const uint8_t code) { return -100 - 50 * static_cast<int>(code & 0x7F); }

}  // namespace freeink
