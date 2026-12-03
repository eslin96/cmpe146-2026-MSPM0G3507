#include "rpm_task.hpp"

#include "../rpm/mspm0_tachometer.hpp"

#include "task.h"

namespace fan_controller {

void rpm_task(void* p_parameter)
{
  auto* const context = static_cast<rpm_task_context*>(p_parameter);

  if (context == nullptr || context->tachometer == nullptr ||
      context->measurement_window_ms == 0U) {
    vTaskDelete(nullptr);
    return;
  }

  TickType_t period = pdMS_TO_TICKS(context->measurement_window_ms);
  if (period == 0U) {
    period = 1U;
  }

  // Delay first so the first result represents a complete measurement window.
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    vTaskDelayUntil(&next_wake, period);

    fan_controller::rpm_reading const reading =
      context->tachometer->sample(context->measurement_window_ms);

    if (context->output_queue != nullptr) {
      // Keep only the newest RPM result for the control and display tasks.
      (void)xQueueOverwrite(context->output_queue, &reading);
    }
  }
}

}  // namespace fan_controller
