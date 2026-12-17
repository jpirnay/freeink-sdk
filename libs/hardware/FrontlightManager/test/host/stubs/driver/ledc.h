#pragma once
// Enough of the IDF's LEDC driver for FREEINK_FRONTLIGHT_LS: which clock the timer asked for, the
// refusal of a rate that clock cannot drive, and the one sleep sub-mode reference the driver takes
// for its first KEEP_ALIVE channel (ledc.c, ledc_glb_clk_set_sleep_mode()).
#include <esp_private/esp_sleep_internal.h>

#include <cstdint>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_FAIL = -1;
enum ledc_mode_t { LEDC_LOW_SPEED_MODE };
enum ledc_timer_t { LEDC_TIMER_0 };
enum ledc_channel_t { LEDC_CHANNEL_0, LEDC_CHANNEL_1 };
enum ledc_intr_type_t { LEDC_INTR_DISABLE };
enum ledc_sleep_mode_t { LEDC_SLEEP_MODE_NO_ALIVE_NO_PD, LEDC_SLEEP_MODE_KEEP_ALIVE };
enum ledc_clk_cfg_t { LEDC_AUTO_CLK, LEDC_USE_RC_FAST_CLK, LEDC_USE_XTAL_CLK };
using ledc_timer_bit_t = unsigned;

struct ledc_timer_config_t {
  ledc_mode_t speed_mode;
  ledc_timer_bit_t duty_resolution;
  ledc_timer_t timer_num;
  uint32_t freq_hz;
  ledc_clk_cfg_t clk_cfg;
};
struct ledc_channel_config_t {
  int gpio_num;
  ledc_mode_t speed_mode;
  ledc_channel_t channel;
  ledc_intr_type_t intr_type;
  ledc_timer_t timer_sel;
  uint32_t duty;
  int hpoint;
  ledc_sleep_mode_t sleep_mode;
};

inline ledc_clk_cfg_t ledcClock = LEDC_AUTO_CLK;
inline bool ledcKeepAliveTaken = false;
inline uint32_t ledcDuty[2] = {};

inline esp_err_t ledc_timer_config(const ledc_timer_config_t* t) {
  const uint64_t source = t->clk_cfg == LEDC_USE_RC_FAST_CLK ? 17500000u : 40000000u;
  if ((static_cast<uint64_t>(t->freq_hz) << t->duty_resolution) > source) return ESP_FAIL;
  ledcClock = t->clk_cfg;
  return ESP_OK;
}
inline esp_err_t ledc_channel_config(const ledc_channel_config_t* c) {
  if (c->sleep_mode == LEDC_SLEEP_MODE_KEEP_ALIVE && !ledcKeepAliveTaken) {
    ledcKeepAliveTaken = true;
    esp_sleep_sub_mode_config(
        ledcClock == LEDC_USE_RC_FAST_CLK ? ESP_SLEEP_DIG_USE_RC_FAST_MODE : ESP_SLEEP_DIG_USE_XTAL_MODE, true);
  }
  return ESP_OK;
}
inline esp_err_t ledc_set_duty(ledc_mode_t, ledc_channel_t ch, uint32_t duty) {
  ledcDuty[ch] = duty;
  return ESP_OK;
}
inline esp_err_t ledc_update_duty(ledc_mode_t, ledc_channel_t) { return ESP_OK; }
inline esp_err_t ledc_stop(ledc_mode_t, ledc_channel_t ch, uint32_t) {
  ledcDuty[ch] = 0;
  return ESP_OK;
}
