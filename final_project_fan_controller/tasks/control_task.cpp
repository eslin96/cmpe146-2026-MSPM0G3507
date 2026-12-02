#include "control_task.hpp"

#include <cmath>

#include "../pwm/fan_control.hpp"
#include "../rpm/rpm_measurement.hpp"

#include "task.h"

namespace fan_controller {

void control_task(void* p_parameter)
{
  auto* const context = static_cast<control_task_context*>(p_parameter);

  if (context == nullptr || context->controller == nullptr ||
      context->temperature_queue == nullptr || context->rpm_queue == nullptr ||
      context->output_queue == nullptr || context->update_period_ms == 0U) {
    vTaskDelete(nullptr);
    return;
  }

  TickType_t period = pdMS_TO_TICKS(context->update_period_ms);
  if (period == 0U) {
    period = 1U;
  }
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    float temperature = 0.0F;
    fan_controller::rpm_reading rpm{};

    bool const have_temperature =
      xQueuePeek(context->temperature_queue, &temperature, 0U) == pdPASS;
    bool const have_rpm =
      xQueuePeek(context->rpm_queue, &rpm, 0U) == pdPASS;

    // Peeking preserves readings for the display. Queue presence alone does
    // not establish freshness; producer timeout handling is a later step.
    auto const result = context->controller->update(
      temperature,
      rpm.rpm,
      have_temperature && std::isfinite(temperature),
      have_rpm && rpm.valid);

    (void)xQueueOverwrite(context->output_queue, &result);
    vTaskDelayUntil(&next_wake, period);
  }
}

}  // namespace fan_controller
