// LilyGo T5 S3 4.7" (960x540 ED047TC2 + TPS65185 + PCA9535) board descriptor
// for SquidDriver (Tcenova/squid, Free-Ink/freeink-sdk#305 by Tcenova).

#include <BoardConfig.h>

#if FREEINK_DRIVER_SQUID

#include <BoardT5S3.h>
#include <LilyGoT5S3SquidPanel.h>
#include <squid/squid_board.h>
#include <squid/squid_ed047tc2_waveforms.h>
#include <squid/squid_timing.h>
#include <squid/squid_tps65185.h>
#include <squid/squid_tps65185_power.h>

namespace {

constexpr uint8_t kPort1BitEpOe = 1u << (PCA9535_IO10_EP_OE - 8);
constexpr uint8_t kPort1BitEpMode = 1u << (PCA9535_IO11_EP_MODE - 8);
constexpr uint8_t kPort1BitTpsPwrup = 1u << (PCA9535_IO13_TPS_PWRUP - 8);
constexpr uint8_t kPort1BitVcomCtrl = 1u << (PCA9535_IO14_VCOM_CTRL - 8);
constexpr uint8_t kPort1BitTpsWakeup = 1u << (PCA9535_IO15_TPS_WAKEUP - 8);

constexpr uint8_t kOutputEnableMask = kPort1BitEpOe | kPort1BitEpMode;
constexpr uint8_t kTpsControlMask = kPort1BitTpsPwrup | kPort1BitVcomCtrl | kPort1BitTpsWakeup;
constexpr uint8_t kAllPowerOutputsMask = kOutputEnableMask | kTpsControlMask;
constexpr uint8_t kPort1InputsMask =
    static_cast<uint8_t>((1u << (PCA9535_IO16_TPS_PWR_GOOD - 8)) | (1u << (PCA9535_IO17_TPS_INT - 8)));

constexpr int kDefaultVcomMillivolts = 1600;  // -1.60 V magnitude

squid_err_t tpsReadRegister(void* /*context*/, uint8_t reg, uint8_t* valueOut) {
  return BoardT5S3::readTps65185Reg(reg, valueOut) ? SQUID_OK : SQUID_ERR_IO;
}

squid_err_t tpsWriteRegister(void* /*context*/, uint8_t reg, uint8_t value) {
  return BoardT5S3::writeTps65185Reg(reg, value) ? SQUID_OK : SQUID_ERR_IO;
}

constexpr squid_tps65185_t kTpsChip = {
    .context = nullptr,
    .read_register = tpsReadRegister,
    .write_register = tpsWriteRegister,
};

squid_err_t setControlLines(void* /*context*/, bool wakeup, bool powerUp, bool vcom) {
  uint8_t bits = 0;
  if (wakeup) bits |= kPort1BitTpsWakeup;
  if (powerUp) bits |= kPort1BitTpsPwrup;
  if (vcom) bits |= kPort1BitVcomCtrl;
  return BoardT5S3::writePca9535Port1Bits(kTpsControlMask, bits) ? SQUID_OK : SQUID_ERR_IO;
}

squid_err_t readPowerGood(void* /*context*/, bool* powerGoodOut) {
  if (!powerGoodOut) return SQUID_ERR_ARG;
  return BoardT5S3::readPca9535Pin(PCA9535_IO16_TPS_PWR_GOOD, powerGoodOut) ? SQUID_OK : SQUID_ERR_IO;
}

squid_err_t setOutputEnable(void* /*context*/, bool enabled) {
  return BoardT5S3::writePca9535Port1Bits(kOutputEnableMask, enabled ? kOutputEnableMask : 0) ? SQUID_OK : SQUID_ERR_IO;
}

constexpr squid_tps65185_power_config_t kTpsPowerConfig = {
    .chip = kTpsChip,
    .context = nullptr,
    .set_control_lines = setControlLines,
    .read_power_good = readPowerGood,
    .set_output_enable = setOutputEnable,
    .vcom_millivolts = kDefaultVcomMillivolts,
    .power_on_limit_ms = 0,
    .wakeup_settle_ms = 10,  // TPS65185 I2C wakes within ~2 ms after WAKEUP rises
    .output_disable_us = 12,
    .up_sequence_order = 0,
    .up_sequence_delays = 0,
    .vcom_calibration = nullptr,
};

squid_err_t prepareBoard(void* /*context*/) {
  // Keep SX1262 LoRa CS deasserted on the shared SD SPI bus. Unlike LovyanGFX's
  // i80 driver, SQUID's LCD_CAM RGB mode needs no dummy DC pin and never touches GPIO46.
  pinMode(T5S3_LORA_CS, OUTPUT);
  digitalWrite(T5S3_LORA_CS, HIGH);

  bool ok = true;
  ok &= BoardT5S3::writePca9535Port1Bits(kAllPowerOutputsMask, 0);
  ok &= BoardT5S3::setPca9535Port1Modes(kAllPowerOutputsMask, OUTPUT);
  ok &= BoardT5S3::setPca9535Port1Modes(kPort1InputsMask, INPUT);
  return ok ? SQUID_OK : SQUID_ERR_IO;
}

squid_err_t createPower(void* /*context*/, const squid_power_options_t* options, squid_power_ops_t* powerOut) {
  return squid_tps65185_create_ops(&kTpsPowerConfig, options, powerOut);
}

squid_err_t getWaveforms(void* /*context*/, squid_display_waveforms_t* waveformsOut) {
  if (!waveformsOut) return SQUID_ERR_ARG;
  // epdiy's tables for this panel, LGPL-3.0: squid/third_party/epdiy_waveforms/PROVENANCE.md
  const squid_waveform_t* wf = squid_waveform_ed047tc2();
  if (!wf) return SQUID_ERR_NOT_FOUND;
  waveformsOut->full = wf;
  waveformsOut->partial = wf;
  waveformsOut->fast = wf;
  return SQUID_OK;
}

squid_err_t readTemperature(void* /*context*/, int* celsiusOut) {
  return squid_tps65185_read_temperature(&kTpsChip, celsiusOut);
}

void forcePowerOff() {
  BoardT5S3::writePca9535Port1Bits(kOutputEnableMask | kPort1BitTpsPwrup | kPort1BitVcomCtrl, 0);
  delay(1);
  BoardT5S3::writePca9535Port1Bits(kPort1BitTpsWakeup, 0);
}

const squid_board_t kLilyGoT5S3SquidBoard = {
    .panel = &squid_panel_ED047TC1,
    .pins =
        {
            .data_gpios = {EP_D0, EP_D1, EP_D2, EP_D3, EP_D4, EP_D5, EP_D6, EP_D7, -1, -1, -1, -1, -1, -1, -1, -1},
            .pixel_clock_gpio = EP_CKH,
            .latch_enable_gpio = EP_LEH,
            .start_line_gpio = EP_STH,
            .gate_start_gpio = EP_STV,
            .gate_clock_gpio = EP_CKV,
        },
    .packing = SQUID_PACKING_FIRST_PIXEL_HIGH_BITS,
    .context = nullptr,
    .create_power = createPower,
    .get_waveforms = getWaveforms,
    .prepare = prepareBoard,
    .read_temperature = readTemperature,
};

const freeink::SquidPanelConfig kLilyGoT5S3SquidConfig = {
    .board = &kLilyGoT5S3SquidBoard,
    .defaultVcomMillivolts = kDefaultVcomMillivolts,
    .powerHoldMs = 30000,
    // ED047TC2 room-temperature impulse response L = [0,3,3,5,6,6,7,8,9,9,9,9,12,16,19,21]:
    // pick off-plateau tones for crisp two-gray text/picture anti-aliasing in both polarities.
    .grayDark = 7,
    .grayLight = 13,
    .darkModeGrayMoreInk = 12,
    .darkModeGrayLessInk = 5,
    .autoCalibrateVcomOnFirstBoot = true,
    .forcePowerOff = forcePowerOff,
};

}  // namespace

namespace freeink {

const SquidPanelConfig& lilygoT5S3SquidPanel() { return kLilyGoT5S3SquidConfig; }

}  // namespace freeink

#endif  // FREEINK_DRIVER_SQUID
