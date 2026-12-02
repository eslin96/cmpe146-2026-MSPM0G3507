#include <cstdint>
#include <cstdlib>

#include <ti/driverlib/driverlib.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "../final_project_fan_controller/ADC_temperature/lm35.hpp"
#include "../final_project_fan_controller/drivers/mspm0_pwm.hpp"
#include "../final_project_fan_controller/pwm/fan_control.hpp"
#include "../final_project_fan_controller/rpm/mspm0_tachometer.hpp"
#include "../final_project_fan_controller/tasks/control_task.hpp"
#include "../final_project_fan_controller/tasks/heartbeat_task.hpp"
#include "../final_project_fan_controller/tasks/oled_task.hpp"
#include "../final_project_fan_controller/tasks/rpm_task.hpp"
#include "../final_project_fan_controller/tasks/temperature_task.hpp"

namespace {

// Shared hardware instance used by the GPIO interrupt and the RPM task.
fan_controller::mspm0_tachometer tachometer(
  fan_controller::mspm0_tachometer::launchpad_pa12(2U));

// Compensate for the NMOS inversion at the fan's PWM input.
class nmos_pwm : public lab2::pwm
{
public:
  explicit nmos_pwm(lab2::pwm& p_hardware)
    : m_hardware(p_hardware)
  {
  }

private:
  std::uint32_t driver_frequency() override
  {
    return m_hardware.frequency();
  }

  void driver_duty_cycle(std::uint16_t p_duty_cycle) override
  {
    // Fan 100% means gate 0%: MOSFET off, fan PWM input released HIGH.
    m_hardware.duty_cycle(
      static_cast<std::uint16_t>(65535U - p_duty_cycle));
  }

  lab2::pwm& m_hardware;
};

}  // namespace

// ---------------------------------------------------------------------------
// Tachometer interrupt: count falling edges on PA12
// ---------------------------------------------------------------------------

extern "C" void GROUP1_IRQHandler(void)
{
  std::uint32_t const status = DL_Interrupt_getStatusGroup(
    DL_INTERRUPT_GROUP_1, DL_INTERRUPT_GROUP1_GPIOA);

  if ((status & DL_INTERRUPT_GROUP1_GPIOA) != 0U &&
      tachometer.handle_gpio_interrupt()) {
    DL_Interrupt_clearGroup(DL_INTERRUPT_GROUP_1, DL_INTERRUPT_GROUP1_GPIOA);
  }
}

// ---------------------------------------------------------------------------
// Main: hardware initialization and FreeRTOS setup
// ---------------------------------------------------------------------------

int main()
{
  // The adapter keeps controller/display duty values relative to the fan,
  // while the hardware driver generates the opposite duty at the NMOS gate.
  static fan_controller::mspm0_pwm pwm_hardware(25'000U);
  if (pwm_hardware.frequency() == 0U) {
    std::abort();
  }
  static nmos_pwm pwm_output(pwm_hardware);
  static fan_controller::fan_pwm fan(pwm_output);

  // Provisional settings from the standalone controller test; tune on the fan.
  constexpr fan_controller::fan_control_config control_config{
    .minimum_temperature = 20.0F,
    .maximum_temperature = 50.0F,
    .minimum_rpm = 400U,
    .maximum_rpm = 1650U,
    .minimum_duty_cycle = 20U,
    .duty_step = 2U,
    .rpm_deadband = 50U
  };
  static fan_controller::fan_control controller(fan, control_config);

  // Peripheral drivers initialize their own hardware; retain reset clocks.
  lm35::initialize_adc();

  if (!tachometer.initialize()) {
    std::abort();
  }

  // The queue retains the latest reading for the control and display tasks.
  QueueHandle_t temperature_queue = xQueueCreate(1, sizeof(float));
  if (temperature_queue == nullptr) {
    std::abort();
  }

  QueueHandle_t rpm_queue =
    xQueueCreate(1, sizeof(fan_controller::rpm_reading));
  if (rpm_queue == nullptr) {
    std::abort();
  }

  QueueHandle_t control_queue =
    xQueueCreate(1, sizeof(fan_controller::fan_control_result));
  if (control_queue == nullptr) {
    std::abort();
  }

  // FreeRTOS stores this address, so the context must remain alive.
  static fan_controller::temperature_task_context temperature_context{
    temperature_queue,
    1000U,
    3.3F
  };

  if (xTaskCreate(fan_controller::temperature_task,
                  "Temperature",
                  configMINIMAL_STACK_SIZE,
                  &temperature_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static fan_controller::rpm_task_context rpm_context{
    &tachometer,
    rpm_queue,
    500U
  };

  if (xTaskCreate(fan_controller::rpm_task,
                  "RPM",
                  configMINIMAL_STACK_SIZE,
                  &rpm_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static fan_controller::control_task_context control_context{
    &controller,
    temperature_queue,
    rpm_queue,
    control_queue,
    500U
  };

  if (xTaskCreate(fan_controller::control_task,
                  "Control",
                  configMINIMAL_STACK_SIZE,
                  &control_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static fan_controller::oled_task_context display_context{
    .temperature_queue = temperature_queue,
    .rpm_queue = rpm_queue,
    .control_queue = control_queue,
    .refresh_period_ms = 250U
  };

  if (xTaskCreate(fan_controller::oled_task,
                  "Display",
                  fan_controller::oled_task_stack_words,
                  &display_context,
                  tskIDLE_PRIORITY + 1U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  // A visible heartbeat shows that this task is still being scheduled.
  if (xTaskCreate(fan_controller::heartbeat_task,
                  "Heartbeat",
                  configMINIMAL_STACK_SIZE,
                  nullptr,
                  tskIDLE_PRIORITY + 1U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  // Discard edges accumulated during setup before beginning measurement.
  (void)tachometer.take_pulse_count();

  vTaskStartScheduler();

  // Reaching here means the scheduler could not start.
  std::abort();
}
