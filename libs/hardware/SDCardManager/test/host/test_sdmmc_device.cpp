// The production SdmmcBlockDevice over a fake ESP-IDF card (stubs/sdmmc_cmd.h).
#include <cassert>
#include <cstdint>
#include <cstdio>

#include <sdmmc_cmd.h>

#include "../../src/SdmmcBlockDevice.h"

int main() {
  freeink::SdmmcBlockDevice device;
  assert(device.begin(BoardConfig::ACTIVE.sdmmc));
  assert(!device.hadReadError());

  uint8_t sector[512];
  assert(device.readSector(3, sector));
  assert(sector[0] == 3 && sector[511] == 3);
  assert(!device.hadReadError());

  // SDCardManager::begin() tells a card that stops answering from a volume that does not mount by this flag, and
  // SdFat mounts through single-sector reads, the ones the read-ahead serves.
  fakeSdmmc::readsFail = true;
  assert(!device.readSector(100, sector));
  assert(device.hadReadError());

  device.clearReadError();
  uint8_t sectors[2 * 512];
  assert(!device.readSectors(200, sectors, 2));
  assert(device.hadReadError());

  // A sector already in the read-ahead window is served without the card.
  fakeSdmmc::readsFail = false;
  device.clearReadError();
  assert(device.readSector(300, sector));
  fakeSdmmc::readsFail = true;
  assert(device.readSector(301, sector) && sector[0] == (301 & 0xFF));
  assert(!device.hadReadError());

  device.end();
  puts("SDMMC block device read-error tests passed");
  return 0;
}
