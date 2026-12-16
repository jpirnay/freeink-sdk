#pragma once
enum esp_sleep_sub_mode_t { ESP_SLEEP_DIG_USE_RC_FAST_MODE, ESP_SLEEP_DIG_USE_XTAL_MODE, ESP_SLEEP_MODE_MAX };
// The IDF counts references per mode; below zero is the caller's imbalance.
inline int sleepModeRefs[ESP_SLEEP_MODE_MAX] = {};
inline int esp_sleep_sub_mode_config(esp_sleep_sub_mode_t mode, bool on) {
  sleepModeRefs[mode] += on ? 1 : -1;
  return 0;
}
