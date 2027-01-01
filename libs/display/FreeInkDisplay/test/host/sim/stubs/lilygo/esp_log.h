// Host stand-in for <esp_log.h>: squid's display.c logs its errors; the simulator judges what they say itself.
#pragma once
#define ESP_LOGE(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#define ESP_LOGI(tag, ...) ((void)(tag))
