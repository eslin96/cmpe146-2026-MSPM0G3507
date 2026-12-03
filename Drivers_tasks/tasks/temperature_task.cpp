#include "temperature_task.hpp"

#include <cmath>

#include "../ADC_temperature/lm35.hpp"

#include "task.h"

namespace fan_controller {

void temperature_task(void* p_parameter)
{
  auto* const context = static_cast<temperature_task_context*>(p_parameter);

  if (context == nullptr || context->output_queue == nullptr ||
      context->sample_period_ms == 0U ||
      !std::isfinite(context->vdda_volts) || context->vdda_volts <= 0.0F) {
    vTaskDelete(nullptr);
    return;
  }

  TickType_t period = pdMS_TO_TICKS(context->sample_period_ms);
  if (period == 0U) {
    period = 1U;
  }

  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    auto const adc_code = lm35::read_adc_code();
    float const temperature =
      lm35::adc_code_to_celsius(adc_code, context->vdda_volts);

    (void)xQueueOverwrite(context->output_queue, &temperature);
    vTaskDelayUntil(&next_wake, period);
  }
}

}  // namespace fan_controller
