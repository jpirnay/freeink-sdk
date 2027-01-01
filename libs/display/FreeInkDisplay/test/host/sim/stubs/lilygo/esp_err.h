// Host stand-in for <esp_err.h>: what SquidDriver.cpp and squid's display.c read. C and C++.
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NVS_NOT_FOUND 0x1102
