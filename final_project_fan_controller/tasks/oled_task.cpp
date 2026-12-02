#include "oled_task.hpp"

#include <ti/driverlib/driverlib.h>

#include "../display/fan_screen.hpp"
#include "../drivers/msp0g_i2c.hpp"
#include "../drivers/msp0g_iomux.hpp"

#include "task.h"

namespace fan_controller {

void oled_task(void* p_parameter)
{
  auto* const context = static_cast<oled_task_context*>(p_parameter);
  if (context == nullptr || context->refresh_period_ms == 0U) {
    vTaskDelete(nullptr);
    return;
  }

  // Display initialization runs after the scheduler starts so a stalled I2C
  // transaction does not prevent the sensing and control tasks from starting.
  if (!DL_GPIO_isPowerEnabled(GPIOB)) {
    DL_GPIO_enablePower(GPIOB);
    DL_Common_delayCycles(16U);
  }

  // PB2 = PINCM15 = I2C1 SCL; PB3 = PINCM16 = I2C1 SDA.
  static msp0g::msp0g_iomux scl_pin(
    { .pincm = 15U, .pf_sel = 4U, .inena = msp0g::input_enable::enable },
    { .resistor = lab1::pin_resistor::pull_up, .open_drain = true });
  static msp0g::msp0g_iomux sda_pin(
    { .pincm = 16U, .pf_sel = 4U, .inena = msp0g::input_enable::enable },
    { .resistor = lab1::pin_resistor::pull_up, .open_drain = true });

  static msp0g::msp0g_i2c bus(
    { .clock_rate = 400'000U }, msp0g::i2cx::i2c1);

  // Default panel: SSD1306, address 0x3C, 128x64 pixels.
  static fan_controller::ssd1306 display(bus);
  static fan_controller::fan_screen screen(display);

  TickType_t period = pdMS_TO_TICKS(context->refresh_period_ms);
  if (period == 0U) {
    period = 1U;
  }

  // Retain the last value from each queue; missing initial readings show "--".
  fan_controller::fan_status status{};
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    if (context->temperature_queue != nullptr) {
      float temperature = 0.0F;
      if (xQueuePeek(context->temperature_queue, &temperature, 0U) == pdPASS) {
        status.temperature_celsius = temperature;
      }
    }

    if (context->rpm_queue != nullptr) {
      fan_controller::rpm_reading reading{};
      if (xQueuePeek(context->rpm_queue, &reading, 0U) == pdPASS) {
        status.rpm = reading;
      }
    }

    if (context->control_queue != nullptr) {
      fan_controller::fan_control_result result{};
      if (xQueuePeek(context->control_queue, &result, 0U) == pdPASS) {
        status.control = result;
      }
    }

    // Retry failed screen updates on the next refresh.
    (void)screen.update(status);
    vTaskDelayUntil(&next_wake, period);
  }
}

}  // namespace fan_controller
