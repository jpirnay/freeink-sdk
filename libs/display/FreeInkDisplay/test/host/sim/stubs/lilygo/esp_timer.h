// Host stand-in for <esp_timer.h>, for C too: one-shot timers on the simulator's clock (fakeMillis). A due one runs
// when simulated time passes (simrtos::timePasses(), SimRtos.h), never beside a call.
#pragma once
#include <stdint.h>

#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct SimTimer* esp_timer_handle_t;
typedef struct {
  void (*callback)(void* arg);
  void* arg;
  const char* name;
} esp_timer_create_args_t;
int64_t esp_timer_get_time(void);
esp_err_t esp_timer_create(const esp_timer_create_args_t* args, esp_timer_handle_t* out);
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeoutUs);
esp_err_t esp_timer_stop(esp_timer_handle_t timer);
esp_err_t esp_timer_delete(esp_timer_handle_t timer);
#ifdef __cplusplus
}
#endif
