#pragma once

// The buffers each driver allocates once and keeps for its singleton's life. A device never destroys a driver; the
// simulator does before every run (rebuildDriver()), so it frees them first, as test_pro.cpp does by hand. A buffer a
// driver comes to keep shows up as a LeakSanitizer report at its allocation: list it here. Sim.h includes this with the
// drivers' members public. SIM_DRIVER_<NAME> says the flavour builds that driver (run_sim.py's FLAVOURS).

#include <cstdint>
#include <cstdlib>

#if SIM_DRIVER_SSD1677
#include "src/driver/Ssd1677Driver.h"
#endif
#if SIM_DRIVER_SSD2677
#include "src/driver/Ssd2677Driver.h"
#endif
#if SIM_DRIVER_UC8179
#include "src/driver/Uc8179Driver.h"
#endif
#if SIM_DRIVER_UC8279X4
#include "src/driver/Uc8279X4Driver.h"
#endif
#if SIM_DRIVER_UC8253MURPHY
#include "src/driver/Uc8253MurphyDriver.h"
#endif
#if SIM_DRIVER_UC8279CA4
#include "src/driver/Uc8279cA4Driver.h"
#endif

namespace sim {

template <class... P>
void freeKept(P*&... buffers) {
  ((free(buffers), buffers = nullptr), ...);
}

#if SIM_DRIVER_SSD1677
template <>
struct KeptBuffers<freeink::Ssd1677Driver> {
  static void release(freeink::Ssd1677Driver& d) { freeKept(d._piccoOld, d._piccoGrayMask); }
};
#endif
#if SIM_DRIVER_SSD2677
template <>
struct KeptBuffers<freeink::Ssd2677Driver> {
  static void release(freeink::Ssd2677Driver& d) {
    freeKept(d._textGray, d._textBase, d._textDark, d._lsb, d._gray16, d._canvas, d._old);
  }
};
#endif
#if SIM_DRIVER_UC8179
template <>
struct KeptBuffers<freeink::Uc8179Driver> {
  static void release(freeink::Uc8179Driver& d) { freeKept(d._grayBase, d._gray8Canvas); }
};
#endif
#if SIM_DRIVER_UC8279X4
template <>
struct KeptBuffers<freeink::Uc8279X4Driver> {
  static void release(freeink::Uc8279X4Driver& d) { freeKept(d._grayBase); }
};
#endif
#if SIM_DRIVER_UC8253MURPHY
template <>
struct KeptBuffers<freeink::Uc8253MurphyDriver> {
  static void release(freeink::Uc8253MurphyDriver& d) {
    freeKept(d._lsb, d._msb, d._gray, d._shown, d._textOld, d._textNew);
  }
};
#endif
#if SIM_DRIVER_UC8279CA4
template <>
struct KeptBuffers<freeink::Uc8279cA4Driver> {
  static void release(freeink::Uc8279cA4Driver& d) {
    freeKept(d._grayLsb, d._grayMsb, d._grayBase, d._gray3White, d._gray3Middle, d._gray3Code, d._gray3Light,
             d._gray3Lighten);
  }
};
#endif

}  // namespace sim
