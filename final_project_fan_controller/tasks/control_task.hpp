#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"

namespace fan_controller {

class fan_control;

/// Task parameters; the context and referenced resources must outlive the task.
struct control_task_context
{
  fan_controller::fan_control* controller;
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t output_queue;
  std::uint32_t update_period_ms;
};

/**
 * @brief Peek sensor queues, update fan control, and publish the result.
 * @param p_parameter Pointer to a control_task_context that remains alive.
 */
void control_task(void* p_parameter);

}  // namespace fan_controller
