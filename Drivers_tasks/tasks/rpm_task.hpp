#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"

namespace fan_controller {

class mspm0_tachometer;

/// Task parameters; the context and referenced resources must outlive the task.
struct rpm_task_context
{
  fan_controller::mspm0_tachometer* tachometer;
  QueueHandle_t output_queue;
  std::uint32_t measurement_window_ms;
};

/**
 * @brief Publish RPM readings after each configured measurement window.
 * @param p_parameter Pointer to a rpm_task_context that remains alive.
 */
void rpm_task(void* p_parameter);

}  // namespace fan_controller
