#include <cassert>
#include <cstdio>
#include <vector>

#include "EpdBus.h"

// Supply board escape hatches for hosts without ELF weak-reference semantics.
extern "C" void freeink_board_epd_power(bool) {}
extern "C" void freeink_board_epd_reset(bool) {}

using freeink::BusyPolarity;
using freeink::EpdBus;
static unsigned begins, ends, slices;
static void beginWait() { ++begins; }
static void endWait() { ++ends; }
static bool slice(int8_t pin, uint8_t level) {
  assert(pin == 5 && level == busyLevel);
  ++slices;
  delay(1);
  return true;
}
static void schedule(uint64_t start, uint64_t end, int level = LOW) {
  nowUs = 0;
  busyStartUs = start;
  busyEndUs = end;
  busyLevel = level;
  token = false;
  begins = ends = slices = 0;
}

// A plane on the wire is its command under DC low in a CS pulse of its own, then every byte under DC high in one
// CS-low burst (EpdBus.h: a UC8253 loses a DTM write whose CS toggles). How the bytes are grouped into SPI writes is
// the bus's business; their order and number are not.
static void checkPlaneOnWire(const std::vector<uint8_t>& expected) {
  assert(sent.size() == expected.size() + 1);
  assert(sent[0].value == 0x13 && sent[0].dc == LOW && sent[0].cs == LOW);
  for (size_t i = 0; i < expected.size(); ++i) {
    const auto& b = sent[i + 1];
    assert(b.value == expected[i]);
    assert(b.dc == HIGH && b.cs == LOW && b.burst == sent[0].burst + 1);
  }
  assert(pinLevel[CS_PIN] == HIGH);
}

static void checkPlaneWrites(EpdBus& bus, uint16_t height, uint16_t widthBytes) {
  std::vector<uint8_t> plane(static_cast<size_t>(height) * widthBytes);
  for (size_t i = 0; i < plane.size(); ++i) plane[i] = static_cast<uint8_t>((i * 31) ^ (i >> 7));
  std::vector<uint8_t> bottomUp;
  for (int y = height - 1; y >= 0; --y)
    bottomUp.insert(bottomUp.end(), plane.begin() + y * widthBytes, plane.begin() + (y + 1) * widthBytes);

  sent.clear();
  bus.sendPlaneFlipped(0x13, plane.data(), height, widthBytes);
  checkPlaneOnWire(bottomUp);

  sent.clear();
  bus.fillPlane(0x13, 0xA5, height, widthBytes);
  checkPlaneOnWire(std::vector<uint8_t>(plane.size(), 0xA5));
}

int main(int argc, char** argv) {
  assert(argc == 2);
  const bool hooked = !strcmp(argv[1], "hook");
  const bool fallback = !strcmp(argv[1], "fallback");
  allocateSemaphore = !fallback;
  EpdBus bus;
  bus.begin({0, 1, 2, 3, 4, 5}, 20000000, BusyPolarity::ActiveLowReady);
  assert(busyMode == INPUT_PULLUP);
  bus.setBusyWaitHooks(beginWait, endWait);
  if (hooked) bus.setBusyWaitSliceHook(slice);

  // The X3, the 800x480 and 800x600 planes, the A4, a strip, one row, and rows around the 512-byte batch.
  constexpr uint16_t planes[][2] = {{528, 99}, {480, 100}, {600, 100}, {552, 96}, {80, 99}, {1, 99},
                                    {7, 256},  {3, 511},   {3, 512},   {3, 513},  {5, 1}};
  for (const auto& p : planes) checkPlaneWrites(bus, p[0], p[1]);

  schedule(0, 0);
  assert(!bus.isBusy());
  bus.waitBusy();
  assert(millis() == 1 && begins == 0 && ends == 0);
  // Other active-low boards retain their assertion grace.
  schedule(0, 0);
  bus.waitBusy(BusyPolarity::ActiveLow);
  assert(millis() == 100);

  // Catch a BUSY assertion after the command but within its settling guard.
  schedule(500, 45000);
  bus.waitBusy();
  assert(nowUs >= 45000 && nowUs <= 55000);
  assert(begins == 1 && ends == 1);
  assert(!hooked || slices > 0);
  schedule(0, 45000);
  assert(bus.isBusy());
  bus.waitBusy();
  assert(!bus.isBusy() && begins == ends);

  // A stuck controller still has the existing bounded wait and balanced hooks.
  schedule(0, UINT64_MAX);
  bus.waitBusy();
  assert(millis() > 30000 && millis() <= 30011);
  assert(begins == 1 && ends == 1);

  // UC8179/UC8279 UcIdleHigh also bounds a stuck BUSY_N line with balanced hooks.
  schedule(0, UINT64_MAX, LOW);
  bus.waitBusy(BusyPolarity::UcIdleHigh);
  assert(millis() > 30000 && millis() <= 30011);
  assert(begins == 1 && ends == 1);

  // A4 must distinguish a missing pulse from an operation that finished.
  using Result = EpdBus::WaitResult;
  schedule(0, 0);
  assert(bus.waitActiveLow(nullptr, 1200, 3000) == Result::Missing);
  assert(millis() == 1200 && begins == 0 && ends == 0);
  schedule(180000, 550000);
  assert(bus.waitActiveLow(nullptr, 1200, 3000) == Result::Complete);
  assert(millis() >= 550 && millis() <= 560 && begins == 1 && ends == 1);
  schedule(0, UINT64_MAX);
  assert(bus.waitActiveLow(nullptr, 1200, 3000) == Result::Stuck);
  assert(millis() >= 3000 && millis() <= 3010 && begins == 1 && ends == 1);
  schedule(0, 10280000);
  assert(bus.waitActiveLow(nullptr, 11000, 12000) == Result::Complete);
  assert(millis() >= 10280 && millis() <= 10290 && begins == 1 && ends == 1);

  // Refresh assertion is deliberately later than the command settling guard.
  // ISR, hooked polling, and semaphore-allocation fallback must all wait for it.
  schedule(5000, 85000);
  bus.waitRefreshComplete();
  assert(nowUs >= 85000 && nowUs <= 95000);
  assert(begins == 1 && ends == 1 && isr == nullptr);
  assert(!hooked || slices > 0);
  schedule(0, UINT64_MAX);
  bus.waitRefreshComplete();
  assert(millis() >= 30000 && millis() <= 30010);
  assert(begins == 1 && ends == 1 && isr == nullptr);
  schedule(0, 0);
  bus.waitRefreshComplete();
  assert(millis() == (hooked || fallback ? 100 : 20));
  assert(begins == 0 && ends == 0 && isr == nullptr);

  // SSD1677's electrical polarity and immediate ready behavior are unchanged.
  bus.begin({0, 1, 2, 3, 4, 5}, 20000000, BusyPolarity::ActiveHigh);
  assert(busyMode == INPUT);
  schedule(0, 0, HIGH);
  bus.waitBusy();
  assert(millis() == 0 && !bus.isBusy());
  schedule(0, 45000, HIGH);
  assert(bus.isBusy());
  bus.waitBusy();
  assert(millis() == 45 && begins == 1 && ends == 1);

  // A command left running (cmdNoWait): the next write waits it out, no sooner than its minimum interval, and once.
  schedule(0, 80000, HIGH);
  bus.cmdNoWait(0x20, nullptr, 200);
  assert(millis() == 1);  // one tick for BUSY to assert
  bus.cmd(0x22);
  assert(millis() == 200);
  bus.cmd(0x22);
  assert(millis() == 200);
  schedule(0, 250000, HIGH);
  bus.cmdNoWait(0x20, nullptr, 200);
  bus.data(0x03);
  assert(millis() == 250 && begins == ends);
  // A reset ends whatever the controller was busy with.
  schedule(0, UINT64_MAX, HIGH);
  bus.cmdNoWait(0x20);
  bus.reset();
  const unsigned long afterReset = millis();
  bus.cmd(0x22);
  assert(millis() == afterReset && afterReset < 1000);

  // The X3's two-phase BUSY: a power-on whose drop was seen is waited out; a redundant one, which never drops BUSY,
  // leaves nothing to wait for.
  bus.begin({0, 1, 2, 3, 4, 5}, 20000000, BusyPolarity::X3TwoPhase);
  schedule(0, 127000);
  bus.cmdNoWait(0x04);
  assert(millis() == 0);
  bus.cmd(0x12);
  assert(millis() == 127);
  schedule(0, 0);
  bus.cmdNoWait(0x04);
  assert(millis() == 51);
  bus.cmd(0x12);
  assert(millis() == 51);
  std::printf("PASS: production bus command/refresh waits, commands left running (%s)\n", argv[1]);
}
