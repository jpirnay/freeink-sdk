// Host stand-in for <nvs.h>: the one number SquidDriver.cpp keeps, the panel's calibrated VCOM (simsquid::savedVcomMv).
#pragma once
#include <stdint.h>

#include "esp_err.h"
typedef uint32_t nvs_handle_t;
typedef enum { NVS_READONLY, NVS_READWRITE } nvs_open_mode_t;
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t nvs_open(const char* space, nvs_open_mode_t mode, nvs_handle_t* out);
esp_err_t nvs_get_i32(nvs_handle_t handle, const char* key, int32_t* out);
esp_err_t nvs_set_i32(nvs_handle_t handle, const char* key, int32_t value);
esp_err_t nvs_commit(nvs_handle_t handle);
void nvs_close(nvs_handle_t handle);
#ifdef __cplusplus
}
#endif
