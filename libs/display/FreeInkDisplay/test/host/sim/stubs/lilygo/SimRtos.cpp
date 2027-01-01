// SimRtos.h: FreeRTOS semaphores, one task and esp_timer on the simulator's clock.
#include "SimRtos.h"

#include <Arduino.h>

#include <condition_variable>
#include <mutex>
#include <thread>

#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

struct SimSemaphore {
  bool mutex;
  unsigned count;
};
struct SimTimer {
  esp_timer_create_args_t args;
  int64_t dueUs;  // -1: not armed
  SimTimer* next;
};
struct SimTask {
  std::thread thread;
  const SimSemaphore* waitsFor = nullptr;
  bool stopping = false;
};

namespace {
struct TaskStopped {};  // unwinds the task's endless loop

std::mutex turnMutex;
std::condition_variable turnChanged;
bool tasksTurn = false;
thread_local bool isTask = false;
SimTask* task = nullptr;
SimTimer* timers = nullptr;

void handOver(bool toTask) {
  std::unique_lock<std::mutex> lock(turnMutex);
  tasksTurn = toTask;
  turnChanged.notify_all();
  turnChanged.wait(lock, [toTask] { return tasksTurn != toTask; });
}
// The host's side: false where the task cannot run on.
bool runTask() {
  if (simrtos::taskIdle() || (task->waitsFor && !task->waitsFor->count)) return false;
  handOver(true);
  return true;
}
// The task's side: the host goes on, until it is the task's turn again.
void yieldToHost() {
  handOver(false);
  if (task->stopping) throw TaskStopped{};
}
}  // namespace

namespace simrtos {
std::vector<std::string> breaches;

bool onTask() { return isTask; }
bool taskIdle() { return !task || (task->waitsFor && !task->waitsFor->mutex && !task->waitsFor->count); }
void pause() {
  if (isTask) yieldToHost();
}
void stepTask() { runTask(); }
void finishTask() {
  while (runTask()) {
  }
}
void stopTask() {
  if (!task) return;
  finishTask();
  task->stopping = true;
  {
    std::lock_guard<std::mutex> lock(turnMutex);
    tasksTurn = true;
  }
  turnChanged.notify_all();
  task->thread.join();
  delete task;
  task = nullptr;
  tasksTurn = false;
}
void timePasses(unsigned long ms) {
  fakeMillis += ms;
  for (bool ran = true; ran;) {
    ran = false;
    for (SimTimer* t = timers; t && !ran; t = t->next) {
      if (t->dueUs < 0 || t->dueUs > esp_timer_get_time()) continue;
      t->dueUs = -1;
      t->args.callback(t->args.arg);  // may change the list
      ran = true;
    }
  }
}
}  // namespace simrtos

extern "C" {

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return new SimSemaphore{true, 1}; }
SemaphoreHandle_t xSemaphoreCreateBinary(void) { return new SimSemaphore{false, 0}; }
void vSemaphoreDelete(SemaphoreHandle_t s) { delete s; }
UBaseType_t uxSemaphoreGetCount(SemaphoreHandle_t s) { return s->count; }

// Any timeout above 0 is a wait to the end: the code under test uses only 0 and portMAX_DELAY.
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks) {
  while (!s->count) {
    if (!ticks) return pdFALSE;
    if (isTask) {
      task->waitsFor = s;
      yieldToHost();
      task->waitsFor = nullptr;
    } else if (!runTask()) {
      simrtos::breaches.push_back("the host waits for the driver's task, which has nothing to do: it hangs here");
      return pdFALSE;
    }
  }
  s->count = 0;
  return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) {
  s->count = 1;
  if (!isTask && !s->mutex) runTask();  // a job: the task has the higher priority and the other core
  return pdTRUE;
}

BaseType_t xTaskCreate(void (*body)(void*), const char*, uint32_t, void* arg, UBaseType_t, TaskHandle_t* out) {
  if (task) {
    simrtos::breaches.push_back("a second task: the simulator has one");
    return pdFALSE;
  }
  task = new SimTask;
  *out = task;
  task->thread = std::thread([body, arg] {
    isTask = true;
    {
      std::unique_lock<std::mutex> lock(turnMutex);
      turnChanged.wait(lock, [] { return tasksTurn; });
    }
    try {
      body(arg);
    } catch (const TaskStopped&) {
    }
  });
  handOver(true);  // as far as its first wait
  return pdPASS;
}
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 1024; }
void vTaskDelay(TickType_t ticks) { simrtos::timePasses(ticks); }

int64_t esp_timer_get_time(void) { return int64_t(fakeMillis) * 1000; }
esp_err_t esp_timer_create(const esp_timer_create_args_t* args, esp_timer_handle_t* out) {
  timers = new SimTimer{*args, -1, timers};
  *out = timers;
  return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t timeoutUs) {
  if (t->dueUs >= 0) return ESP_ERR_INVALID_STATE;  // as ESP-IDF: stop it first
  t->dueUs = esp_timer_get_time() + int64_t(timeoutUs);
  return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t t) {
  t->dueUs = -1;
  return ESP_OK;
}
esp_err_t esp_timer_delete(esp_timer_handle_t t) {
  SimTimer** link = &timers;
  while (*link != t) link = &(*link)->next;
  *link = t->next;
  delete t;
  return ESP_OK;
}

// squid's src/esp32/timer_task.h: waits for timer callbacks that run beside the caller. None does here.
void squid_flush_timer_task(void) {}

}  // extern "C"
