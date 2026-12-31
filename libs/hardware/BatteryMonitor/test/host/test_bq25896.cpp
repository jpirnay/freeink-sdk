// LilyGo T5S3: the BQ25896 charger @0x6B, its ship mode (REG09 bit 5, bit 3 the 10 s delay) against a register-file
// model of the charger.
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../src/BatteryMonitor.cpp"

namespace {
int checksRun = 0;
int checksFailed = 0;
#define CHECK(condition)                                               \
  do {                                                                 \
    ++checksRun;                                                       \
    if (!(condition)) {                                                \
      ++checksFailed;                                                  \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #condition); \
    }                                                                  \
  } while (0)

uint8_t regs[0x15] = {};
bool present = true;
unsigned writes = 0;
}  // namespace

bool hostI2cWrite(const uint8_t addr, const std::vector<uint8_t>& bytes) {
  if (addr != 0x6B || !present || bytes.size() != 2 || bytes[0] >= sizeof(regs)) return false;
  regs[bytes[0]] = bytes[1];
  ++writes;
  return true;
}
bool hostI2cRead(const uint8_t addr, const uint8_t reg, uint8_t* out, const size_t length) {
  if (addr != 0x6B || !present || length != 1 || reg >= sizeof(regs)) return false;
  *out = regs[reg];
  return true;
}

int main() {
  // Nothing but the battery switch is written, and it opens at once.
  uint8_t before[sizeof(regs)];
  regs[0x09] = 0x4C;  // the datasheet's 0x44 with the delay set
  regs[0x00] = 0x3F;
  std::memcpy(before, regs, sizeof(regs));
  CHECK(BatteryMonitor::hasShipMode());
  CHECK(writes == 0);
  CHECK(BatteryMonitor::enterShipMode());
  CHECK(regs[0x09] == 0x64);
  CHECK(writes == 1);
  before[0x09] = regs[0x09];
  CHECK(std::memcmp(before, regs, sizeof(regs)) == 0);

  present = false;
  CHECK(!BatteryMonitor::enterShipMode());
  CHECK(writes == 1);

  std::printf("%d checks, %d failures\n", checksRun, checksFailed);
  return checksFailed == 0 ? 0 : 1;
}
