#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"

#include "fan_screen.hpp"

namespace fan_controller {

/// Stack depth, in words, to give the display task when creating it.
inline constexpr std::uint16_t display_task_stack_words = 256;

/**
 * @brief Parameters passed to display_task().
 *
 * Each queue has a length of one and is filled with xQueueOverwrite() by the
 * task that produces the data. The display task only peeks at them, so it
 * never steals a value that the control task still needs. A queue pointer may
 * be null if that value is not available yet; the screen then shows "--".
 */
struct display_task_context
{
  /// Screen to draw on. The display task is its only user.
  fan_screen* screen;

  /// Latest temperature in degrees Celsius (float), from the sensor task.
  QueueHandle_t temperature_queue;

  /// Latest tachometer result (rpm_reading), from rpm_task().
  QueueHandle_t rpm_queue;

  /// Latest controller output (fan_control_result), from the control task.
  QueueHandle_t control_queue;

  /// Time between screen refreshes in milliseconds.
  std::uint32_t refresh_period_ms;
};

/**
 * @brief Periodically show the newest sensor and controller data on the OLED.
 *
 * This is the user interface stage of the data flow:
 *
 *   temperature task -> |
 *   rpm task         -> | queues -> display_task -> fan_screen -> OLED (I2C)
 *   control task     -> |
 *
 * The task owns the OLED. It must be the only task that talks to the I2C bus
 * the display is on.
 */
void display_task(void* p_parameter);

}  // namespace fan_controller
