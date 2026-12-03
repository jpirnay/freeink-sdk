#pragma once

#include <cstdint>

// The SPI clock an UltraChip UC81xx part runs at: the board profile's, up to the UC8179c's stated "up to 20MHz"
// (p. 3; its write timing on p. 59 asks for a 100 ns cycle, 10 MHz). The cap matters on the C3 X4, whose 40 MHz
// SSD1677 profile (FREEINK_X4_OVERCLOCK_SPI) also carries the UC8179 and UC8279 panels its probe promotes. On the
// X3 (a UC8179c) 40 MHz gave no refresh on the bench (2026-12-03): BUSY never went low after the refresh command
// in 40 page turns. At 20 MHz the X3's whole AA upload is 56 ms of a 652 ms turn, so 40 MHz could save ~21 ms at most.
namespace freeink {

constexpr uint32_t kUltraChipSpiCapHz = 20000000u;
constexpr uint32_t kUltraChipSpiDefaultHz = 16000000u;  // a profile of 0 asks for the driver's default

inline uint32_t ultraChipSpiHz(const uint32_t profileHz) {
  if (profileHz == 0) return kUltraChipSpiDefaultHz;
  return profileHz < kUltraChipSpiCapHz ? profileHz : kUltraChipSpiCapHz;
}

}  // namespace freeink
