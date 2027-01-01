// The T5S3's panel under squid's display object, in the simulator: what the stand-ins report to the model
// (models/SquidModel.h), and the faults a case can ask of them.
//
// Real: SquidDriver.cpp and squid's src/display.c, which decides what each refresh runs, when the panel is powered, and
// what a failure leads to. Stood in for (SquidStandIn.cpp): the drawing engine, the scan, the power supply and the
// board. squid's own tests cover those (libs/display/squid/test).
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace simsquid {

constexpr int kWidth = 960, kHeight = 540;
constexpr size_t kImageBytes = size_t(kWidth) / 2 * kHeight;  // 4 bits a pixel, the left one in the low nibble
// How many pauses (SimRtos.h) the panel's work takes: a refresh outlasts a few calls of the host, the rest more.
constexpr int kScanPauses = 4;

// One pass of the engine over the panel. Images: 4 bits a pixel, 0 = black, 15 = white.
struct Pass {
  const uint8_t* target;
  bool oneRow;            // target is one row, for every row
  const uint8_t* record;  // what the engine takes the panel to show
  bool everyPixel;        // unchanged pixels too
  bool gray;              // a mode that reaches gray levels (GC16), not DU
  int edges;              // the background whose edges it drives too: 0 black, 15 white, -1 neither
  bool breaksOff;         // the scan fails on the way
};
extern std::function<void(const Pass&)> onPass;

// The power supply's outputs.
struct Power {
  bool rails = false, vcom = false, outputs = false;
};
extern Power power;

// Faults: how many of the next scans break off, power-offs are not taken, and starts find no supply.
extern int failingScans, failingPowerOffs, failingStarts;
// What a refresh in flight is reading, null between two: for the self-test that writes to it.
extern const uint8_t* imageInFlight;
// What the panel's supply measures, and what NVS holds (0: nothing yet, as on a device that never ran).
extern int panelVcomMv, savedVcomMv;
extern int panelCelsius;

// What the driver or the display did that the panel does not take.
extern std::vector<std::string> breaches;

// SquidDriver.cpp as after a reset of the chip: its task ended, its display and buffers gone, its variables at their
// first values. The panel and NVS keep what they have. Defined beside the driver (stubs/lilygo/SquidDriver.cpp).
void coldDriver();

}  // namespace simsquid
