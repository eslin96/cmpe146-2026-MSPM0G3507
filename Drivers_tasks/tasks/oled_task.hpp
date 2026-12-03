#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"

namespace fan_controller {

inline constexpr std::uint16_t oled_task_stack_words = 256U;

/// Task parameters; the context and referenced resources must outlive the task.
struct oled_task_context
{
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t control_queue;
  std::uint32_t refresh_period_ms;
};

/**
 * @brief Initialize the OLED and display the latest queued readings.
 * @param p_parameter Pointer to a oled_task_context that remains alive.
 */
void oled_task(void* p_parameter);

}  // namespace fan_controller
