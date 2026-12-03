// Standalone test for the OLED display module (Person 4).
//
// Wiring (SSD1306 module, 3.3 V logic):
//   VCC -> 3V3, GND -> GND, SCL -> PB2 (I2C1 SCL), SDA -> PB3 (I2C1 SDA)
//
// Nothing else from the fan controller is needed: a simulated data task
// stands in for the temperature, RPM and control tasks and publishes fake
// readings on the same kind of queues the real tasks will use. The data also
// cycles through every fault the screen can report.
//
// This file is only a test harness. The final application should not compile
// it; it should reuse the pin and bus setup in main().

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "../../hal/i2c.hpp"

#include "../drivers/msp0g_i2c.hpp"
#include "../display/fan_screen.hpp"
#include "../display/ssd1306.hpp"
#include "../drivers/msp0g_iomux.hpp"

namespace {

using fan_controller::fan_control_result;
using fan_controller::rpm_reading;

// ---------------------------------------------------------------------------
// Standalone display task (the integrated OLED task lives in Final_proj.cpp)
// ---------------------------------------------------------------------------

constexpr std::uint16_t display_task_stack_words = 256U;

struct display_task_context
{
  fan_controller::fan_screen* screen;
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t control_queue;
  std::uint32_t refresh_period_ms;
};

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
    (void)context->screen->update(status);
    vTaskDelayUntil(&next_wake, period);
  }
}

// ---------------------------------------------------------------------------
// Simulated sensor and controller data
// ---------------------------------------------------------------------------

// How long each simulated situation lasts, and how often data is published.
constexpr std::uint32_t phase_duration_ms = 6000;
constexpr std::uint32_t simulation_step_ms = 250;

// Queues shared by the simulated producers and the display task.
struct simulated_data_context
{
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t control_queue;
};

// Situations the simulation steps through, one every phase_duration_ms.
enum class phase : std::uint8_t
{
  normal_heating,
  fan_stalled,
  temperature_sensor_fault,
  tachometer_fault,
  controller_fault,
  last_phase,
};

// Stand-in for the sensing and control tasks. It publishes with
// xQueueOverwrite() exactly like rpm_task() does.
void simulated_data_task(void* p_parameter)
{
  auto* const context = static_cast<simulated_data_context*>(p_parameter);

  TickType_t next_wake = xTaskGetTickCount();
  std::uint32_t elapsed_ms = 0;

  while (true) {
    auto const current_phase = static_cast<phase>(
      (elapsed_ms / phase_duration_ms) %
      static_cast<std::uint32_t>(phase::last_phase));

    // Triangle wave from 25 C up to 60 C and back, over one phase.
    auto const position = static_cast<float>(elapsed_ms % phase_duration_ms) /
                          static_cast<float>(phase_duration_ms);
    float temperature =
      25.0F + 35.0F * (1.0F - std::fabs(2.0F * position - 1.0F));

    // The controller asks for 800-2000 RPM between 30 C and 60 C.
    float const fraction =
      std::clamp((temperature - 30.0F) / 30.0F, 0.0F, 1.0F);
    auto const target_rpm =
      static_cast<std::uint32_t>(800.0F + 1200.0F * fraction);
    auto const duty_cycle =
      static_cast<std::uint8_t>(30.0F + 70.0F * fraction);

    rpm_reading rpm{ target_rpm, true };
    fan_control_result control{ target_rpm, duty_cycle, true };

    switch (current_phase) {
      case phase::fan_stalled:
        rpm.rpm = 0;
        break;
      case phase::temperature_sensor_fault:
        temperature = std::nanf("");
        break;
      case phase::tachometer_fault:
        rpm.valid = false;
        break;
      case phase::controller_fault:
        control.control_valid = false;
        break;
      case phase::normal_heating:
      case phase::last_phase:
        break;
    }

    (void)xQueueOverwrite(context->temperature_queue, &temperature);
    (void)xQueueOverwrite(context->rpm_queue, &rpm);
    (void)xQueueOverwrite(context->control_queue, &control);

    elapsed_ms += simulation_step_ms;
    vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(simulation_step_ms));
  }
}

}  // namespace

int main()
{
  // Everything handed to a task must have static storage duration: once the
  // scheduler starts, main()'s stack is reused by the interrupt stack.

  // I2C1 pins. Both are open drain with the internal pull-up enabled, which
  // is enough for a short cable to one OLED module. Add external 4.7 k
  // pull-ups to 3.3 V if the display is on a long cable or the bus is noisy.
  // PB2 = PINCM15 = I2C1 SCL, PB3 = PINCM16 = I2C1 SDA, peripheral function 4.
  static msp0g::msp0g_iomux scl_pin(
    msp0g::iomux_config{ 15U, 4U, msp0g::input_enable::enable },
    msp0g::iomux_settings{ lab1::pin_resistor::pull_up, true });
  static msp0g::msp0g_iomux sda_pin(
    msp0g::iomux_config{ 16U, 4U, msp0g::input_enable::enable },
    msp0g::iomux_settings{ lab1::pin_resistor::pull_up, true });

  // The I2C bus driver turns the hardware into the lab4::i2c interface.
  static msp0g::msp0g_i2c bus(
    lab4::i2c::settings{ 400'000 }, msp0g::i2cx::i2c1);

  // The portable display driver only sees the lab4::i2c interface.
  static fan_controller::ssd1306 display(bus);
  static fan_controller::fan_screen screen(display);

  static simulated_data_context simulation{
    xQueueCreate(1, sizeof(float)),
    xQueueCreate(1, sizeof(rpm_reading)),
    xQueueCreate(1, sizeof(fan_control_result)),
  };

  static display_task_context display_context{
    &screen,
    simulation.temperature_queue,
    simulation.rpm_queue,
    simulation.control_queue,
    250U,
  };

  xTaskCreate(simulated_data_task,
              "SimData",
              configMINIMAL_STACK_SIZE,
              &simulation,
              tskIDLE_PRIORITY + 2U,
              nullptr);

  xTaskCreate(display_task,
              "Display",
              display_task_stack_words,
              &display_context,
              tskIDLE_PRIORITY + 1U,
              nullptr);

  vTaskStartScheduler();

  // The scheduler only returns if there was not enough heap for its tasks.
  while (true) {
  }
}
