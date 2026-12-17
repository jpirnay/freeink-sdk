// The LEDC light through light sleep (FREEINK_FRONTLIGHT_LS) on the X4 Pro: a 25 kHz / 10 bit PWM
// needs 25.6 MHz, more than RC_FAST has, so it runs from the crystal, and the crystal is held up
// asleep only while the light is lit. Built without the flag too, where a lit light stops.
#include <FrontlightManager.h>

#include <cassert>
#include <cstdio>

#ifdef FREEINK_FRONTLIGHT_LS
#include <driver/ledc.h>

static int crystal() { return sleepModeRefs[ESP_SLEEP_DIG_USE_XTAL_MODE]; }

int main() {
  FrontlightManager light;
  assert(!light.litThroughLightSleep());  // nothing attached yet
  light.begin();
  assert(light.litThroughLightSleep());
  assert(ledcClock == LEDC_USE_XTAL_CLK);
  assert(crystal() == 0);  // the driver's own reference was handed back: dark sleep is at full depth

  light.setBrightness(40);
  assert(crystal() == 1);
  assert(ledcDuty[0] > 0 && ledcDuty[1] > 0);  // both strings at the neutral mix
  light.setBrightness(80);
  light.setColorTemperature(100);
  assert(crystal() == 1);  // one reference however often the lit light changes
  light.off();
  assert(crystal() == 0);
  light.on();
  assert(crystal() == 1);

  light.park();
  assert(crystal() == 0);
  light.park();
  assert(crystal() == 0);                                     // not handed back twice
  assert(sleepModeRefs[ESP_SLEEP_DIG_USE_RC_FAST_MODE] == 0);  // the other clock was never touched
  std::puts("Frontlight through light sleep (FREEINK_FRONTLIGHT_LS) passed");
}
#else
int main() {
  FrontlightManager light;
  light.begin();
  light.setBrightness(40);
  assert(!light.litThroughLightSleep());
  std::puts("Frontlight through light sleep (flag off) passed");
}
#endif
