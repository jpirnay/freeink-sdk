#include <BoardT5S3.h>

#include <I2cBusLock.h>
#include <InputManager.h>
#include <SPI.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <cassert>

namespace BoardT5S3 {
namespace {
constexpr uint8_t PCA_REG_INPUT0 = 0x00;
constexpr uint8_t PCA_REG_OUTPUT0 = 0x02;
constexpr uint8_t PCA_REG_CONFIG0 = 0x06;

bool i2cWriteReg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
  ScopedI2CLock lock;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (data != nullptr && len > 0) {
    Wire.write(data, len);
  }
  return Wire.endTransmission() == 0;
}

bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
  ScopedI2CLock lock;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const uint8_t requested = static_cast<uint8_t>(len);
  if (Wire.requestFrom(addr, requested) != requested) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    data[i] = Wire.read();
  }
  return true;
}

bool updatePca9535Bit(uint8_t baseReg, uint8_t pin, bool high) {
  ScopedI2CLock lock;
  const uint8_t port = pin / 8;
  const uint8_t bit = pin % 8;
  uint8_t value = 0;
  if (!i2cReadReg(T5S3_PCA9535_ADDR, baseReg + port, &value, 1)) {
    return false;
  }
  if (high) {
    value |= static_cast<uint8_t>(1U << bit);
  } else {
    value &= static_cast<uint8_t>(~(1U << bit));
  }
  return i2cWriteReg(T5S3_PCA9535_ADDR, baseReg + port, &value, 1);
}

bool updatePca9535Port1Mask(uint8_t reg, uint8_t mask, uint8_t bits) {
  ScopedI2CLock lock;
  uint8_t value = 0;
  if (!i2cReadReg(T5S3_PCA9535_ADDR, reg, &value, 1)) {
    return false;
  }
  value = static_cast<uint8_t>((value & ~mask) | (bits & mask));
  return i2cWriteReg(T5S3_PCA9535_ADDR, reg, &value, 1);
}

uint8_t inputButtonHook() { return readButton() ? static_cast<uint8_t>(1U << InputManager::BTN_DOWN) : 0; }
}  // namespace

// The SDK's shared I2C lock, not one of this layer's own: the GT911, the battery gauge and the
// RTC are on this bus too, driven from other tasks, and LovyanGFX's panel task reaches the
// PCA9535 and TPS65185 through the EPD power hooks on every refresh. Taken whether or not the
// SDK helpers have been switched on yet, so this layer is serialised from its first transfer.
ScopedI2CLock::ScopedI2CLock() {
  xSemaphoreTakeRecursive(freeink::i2cBusMutex(), portMAX_DELAY);
  locked_ = true;
}

ScopedI2CLock::~ScopedI2CLock() {
  if (locked_) {
    xSemaphoreGiveRecursive(freeink::i2cBusMutex());
    locked_ = false;
  }
}

SemaphoreHandle_t i2cMutexHandle() { return freeink::i2cBusMutex(); }

void beginI2C() {
  // From here on the SDK's I2C helpers (touch, battery gauge, RTC) take the same lock. As for
  // every enableI2cBusLock() caller, this has to run before a second task uses the bus.
  freeink::enableI2cBusLock();
  ScopedI2CLock lock;
  Wire.begin(T5S3_SDA, T5S3_SCL);
  Wire.setClock(T5S3_I2C_FREQ);
  Wire.setTimeOut(50);
}

void prepareSdBus() {
  pinMode(T5S3_LORA_CS, OUTPUT);
  digitalWrite(T5S3_LORA_CS, HIGH);
  pinMode(T5S3_SD_CS, OUTPUT);
  digitalWrite(T5S3_SD_CS, HIGH);
  SPI.begin(T5S3_SPI_SCLK, T5S3_SPI_MISO, T5S3_SPI_MOSI, T5S3_SD_CS);
}

void disableGpsLora() {
  pinMode(T5S3_LORA_CS, OUTPUT);
  digitalWrite(T5S3_LORA_CS, HIGH);
  pinMode(T5S3_LORA_RST, OUTPUT);
  digitalWrite(T5S3_LORA_RST, LOW);
  pinMode(T5S3_LORA_IRQ, INPUT);
  pinMode(T5S3_LORA_BUSY, INPUT);
  pinMode(T5S3_GPS_RXD, INPUT);
  pinMode(T5S3_GPS_TXD, INPUT);

  writePca9535Pin(PCA9535_IO00_LORA_GPS_EN, false);
  setPca9535PinMode(PCA9535_IO00_LORA_GPS_EN, OUTPUT);
}

// The expander keeps its outputs through a reset of the ESP32: after a crash in the middle of a refresh the panel is
// still driven, with what its source driver took last. The display is created about a second later.
static void cutPanelPower() {
  constexpr uint8_t kPanelPower = (1u << (PCA9535_IO10_EP_OE - 8)) | (1u << (PCA9535_IO11_EP_MODE - 8)) |
                                  (1u << (PCA9535_IO13_TPS_PWRUP - 8)) | (1u << (PCA9535_IO14_VCOM_CTRL - 8)) |
                                  (1u << (PCA9535_IO15_TPS_WAKEUP - 8));
  writePca9535Port1Bits(kPanelPower, 0);
}

void begin() {
  beginI2C();
  cutPanelPower();
  pinMode(T5S3_BOOT_BTN, INPUT_PULLUP);
  if (T5S3_PCA9535_INT > 0) {
    pinMode(T5S3_PCA9535_INT, INPUT_PULLUP);
  }

  prepareSdBus();
  disableGpsLora();
  setPca9535PinMode(PCA9535_IO12_BUTTON, INPUT);
  InputManager::setButtonHook(inputButtonHook);
  InputManager::setButtonHookWakePin(T5S3_PCA9535_INT);
}

bool pca9535Present() {
  ScopedI2CLock lock;
  Wire.beginTransmission(T5S3_PCA9535_ADDR);
  return Wire.endTransmission() == 0;
}

bool setPca9535PinMode(uint8_t pin, uint8_t mode) {
  const bool inputMode = mode != OUTPUT;
  return updatePca9535Bit(PCA_REG_CONFIG0, pin, inputMode);
}

bool writePca9535Pin(uint8_t pin, bool high) { return updatePca9535Bit(PCA_REG_OUTPUT0, pin, high); }

bool writePca9535Port1Bits(uint8_t mask, uint8_t levels) {
  return updatePca9535Port1Mask(PCA_REG_OUTPUT0 + 1, mask, levels);
}

bool setPca9535Port1Modes(uint8_t mask, uint8_t mode) {
  const uint8_t configBits = (mode == OUTPUT) ? 0x00 : mask;
  return updatePca9535Port1Mask(PCA_REG_CONFIG0 + 1, mask, configBits);
}

bool readTps65185Reg(uint8_t reg, uint8_t* value) {
  if (!value) return false;
  return i2cReadReg(T5S3_TPS65185_ADDR, reg, value, 1);
}

bool writeTps65185Reg(uint8_t reg, uint8_t value) { return i2cWriteReg(T5S3_TPS65185_ADDR, reg, &value, 1); }

bool readPca9535Pin(uint8_t pin, bool* high) {
  if (!high) {
    return false;
  }
  const uint8_t port = pin / 8;
  const uint8_t bit = pin % 8;
  uint8_t value = 0;
  if (!i2cReadReg(T5S3_PCA9535_ADDR, PCA_REG_INPUT0 + port, &value, 1)) {
    return false;
  }
  *high = (value & (1U << bit)) != 0;
  return true;
}

bool readButton() {
  bool high = true;
  if (!readPca9535Pin(PCA9535_IO12_BUTTON, &high)) {
    return false;
  }
  return !high;
}

}  // namespace BoardT5S3
