// Host stand-in for <freertos/task.h>: one task beside the host (SimRtos.h).
#pragma once
#include "FreeRTOS.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct SimTask* TaskHandle_t;
BaseType_t xTaskCreate(void (*body)(void*), const char* name, uint32_t stackBytes, void* arg, UBaseType_t priority,
                       TaskHandle_t* out);
void vTaskDelay(TickType_t ticks);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task);
#ifdef __cplusplus
}
#endif
