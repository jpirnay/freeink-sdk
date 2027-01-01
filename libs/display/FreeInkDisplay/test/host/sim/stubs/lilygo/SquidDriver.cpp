// The real SquidDriver.cpp, compiled here so that its file's own variables can be put back (simsquid::coldDriver()): it
// keeps its state in them and its begin() does nothing the second time. run_sim.py compiles this file in its place and
// stops when the driver has a g_ variable that is not named here.
#include "src/driver/SquidDriver.cpp"

#include "SimRtos.h"
#include "SquidStandIn.h"

namespace simsquid {
void coldDriver() {
  using namespace freeink;
  simrtos::stopTask();
  g_workerTask = nullptr;
  if (g_display) squid_display_destroy(g_display);
  g_display = nullptr;
  for (uint8_t** buffer : {&g_front, &g_lsb, &g_msb, &g_gray8Canvas}) {
    heap_caps_free(*buffer);
    *buffer = nullptr;
  }
  for (SemaphoreHandle_t* semaphore : {&g_jobReadySem, &g_jobDoneSem}) {
    if (*semaphore) vSemaphoreDelete(*semaphore);
    *semaphore = nullptr;
  }
  g_w = g_h = g_wb = 0;
  g_frontBytes = g_planeBytes = 0;
  g_darkBackground = g_forceFullNext = g_baseStaged = g_vcomCalibrated = false;
  g_stagedBaseMode = RefreshMode::Fast;
  g_workerBusy = false;
  g_jobsUnderWay = 0;
  g_panelOff = false;
  g_powerOffFailedMs = 0;
  g_lastFrameShown = true;
  g_jobInFlight = g_jobIsPowerOn = g_jobTurnOff = g_jobDarkBackground = g_jobAllowPartialFallback = false;
  g_jobRefresh = SQUID_REFRESH_FAST;
  g_composeUs = g_jobComposeUs = 0;
  g_board = {};
  g_boardReadTemperature = nullptr;
  g_panelCelsius = squid_tone::kUnknownCelsius;
}
}  // namespace simsquid
