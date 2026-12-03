#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"

namespace fan_controller {

/// Task parameters; the context and referenced resources must outlive the task.
struct temperature_task_context
{
  // One-element queue containing the latest temperature in Celsius.
  QueueHandle_t output_queue;
  std::uint32_t sample_period_ms;
  float vdda_volts;
};

/**
 * @brief Read the LM35 and publish Celsius readings at the configured interval.
 * @param p_parameter Pointer to a temperature_task_context that remains alive.
 */
void temperature_task(void* p_parameter);

}  // namespace fan_controller
