#include "display_task.hpp"

#include "task.h"

namespace fan_controller {

void display_task(void* p_parameter)
{
  auto* const context = static_cast<display_task_context*>(p_parameter);

  if (context == nullptr || context->screen == nullptr ||
      context->refresh_period_ms == 0U) {
    vTaskDelete(nullptr);
    return;
  }

  TickType_t period = pdMS_TO_TICKS(context->refresh_period_ms);
  if (period == 0U) {
    period = 1U;
  }

  // Remember the last value seen from each queue. If another task takes a
  // value out of its queue, the screen keeps showing the previous one instead
  // of blanking out.
  fan_status status{};
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    // Peek with no wait: the screen refreshes on its own schedule and must
    // not block on a slow producer.
    if (context->temperature_queue != nullptr) {
      float temperature = 0.0F;
      if (xQueuePeek(context->temperature_queue, &temperature, 0U) == pdPASS) {
        status.temperature_celsius = temperature;
      }
    }

    if (context->rpm_queue != nullptr) {
      rpm_reading reading{};
      if (xQueuePeek(context->rpm_queue, &reading, 0U) == pdPASS) {
        status.rpm = reading;
      }
    }

    if (context->control_queue != nullptr) {
      fan_control_result result{};
      if (xQueuePeek(context->control_queue, &result, 0U) == pdPASS) {
        status.control = result;
      }
    }

    // A failed update (display unplugged) is retried on the next refresh.
    (void)context->screen->update(status);

    vTaskDelayUntil(&next_wake, period);
  }
}

}  // namespace fan_controller
