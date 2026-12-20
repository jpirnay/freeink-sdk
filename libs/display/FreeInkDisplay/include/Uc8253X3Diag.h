#pragma once

#include <cstdint>

// TEST BUILD for jpirnay/witchhunt-reader#1180, not for merge: what the X3's VCOM auto-measure and on-chip temperature
// sensor read, and a VCOM_DC the tester picks. Uc8253X3Driver::refreshVcom() fills it and measures only; the driver
// writes the VCOM_DC x3RequestVcom() asked for, in RAM only: every boot (an X3 wake is one) starts at the stock 0x24.
namespace freeink {

constexpr uint8_t kX3StockVcom = 0x24;  // -1.90 V, what every X3 firmware writes for every unit
// The codes x3RequestVcom() takes, and a measured median must lie in: -0.90 V to -2.60 V. The top reaches 0.7 V
// below a panel that measures near the stock value, to provoke on a matched panel the mismatch a reporter's reading
// suggests (0x15 against 0x24).
constexpr uint8_t kX3VcomMin = 0x10;
constexpr uint8_t kX3VcomMax = 0x32;

struct X3VcomDiag {
  static constexpr uint8_t RUNS = 3;
  bool supported = false;  // an X3 driver has begun
  bool measured = false;
  uint8_t setVcom = kX3StockVcom;  // the VCOM_DC (0x82) the driver writes
  // The VCOM_DC set while the last measurement ran: a panel driven at another level reads differently for a while.
  uint8_t measuredAt = 0;
  // VV (0x81) after each auto-measure (0x80, AMVT 10 s), and how long BUSY held.
  uint8_t readings[RUNS] = {};
  uint16_t runMs[RUNS] = {};
  // The three 10 s readings as one value: their median, usable only when they agree within 2 codes, each run took
  // 9.5-11 s, and the median lies in kX3VcomMin..kX3VcomMax.
  uint8_t median = 0;
  bool agree = false;
  bool timed = false;
  bool inRange = false;
  bool usable() const { return measured && agree && timed && inRange; }
  // One more run at each of two shorter lengths (AMVT 3 s and 5 s), after the 10 s ones: how far the reading still
  // moves with the length, and a 5 s figure to set beside the earlier diagnostic's.
  uint8_t reading3s = 0;
  uint16_t run3sMs = 0;
  uint8_t reading5s = 0;
  uint16_t run5sMs = 0;
  // TSC (0x40) bytes with the rails up: before the first run and after the last. Byte 0 is TS[7:0], two's complement
  // degrees Celsius (UC8179c p. 25).
  uint8_t tempBefore[2] = {};
  uint8_t tempAfter[2] = {};
};

const X3VcomDiag& x3VcomDiag();

// The VCOM_DC the X3 driver writes from its next refresh on, which it makes a full sync. RAM only. A code outside
// kX3VcomMin..kX3VcomMax is ignored. Safe from any task: the render task's refresh picks it up.
void x3RequestVcom(uint8_t code);

// VDCS / VV code to millivolts: 00h = -0.10 V, -0.05 V a step (UC8179c p. 35).
constexpr int vcomCodeToMillivolts(const uint8_t code) { return -100 - 50 * static_cast<int>(code & 0x7F); }

}  // namespace freeink
