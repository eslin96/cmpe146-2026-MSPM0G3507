#include <cmath>
#include <cstdint>
#include <cstdlib>

#include <ti/driverlib/driverlib.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "../final_project_fan_controller/ADC_temperature/lm35.hpp"
#include "../final_project_fan_controller/display/fan_screen.hpp"
#include "../final_project_fan_controller/drivers/msp0g_i2c.hpp"
#include "../final_project_fan_controller/drivers/msp0g_iomux.hpp"
#include "../final_project_fan_controller/drivers/mspm0_pwm.hpp"
#include "../final_project_fan_controller/pwm/fan_control.hpp"
#include "../final_project_fan_controller/rpm/mspm0_tachometer.hpp"
#include "../final_project_fan_controller/tasks/heartbeat_task.hpp"

namespace {

// ---------------------------------------------------------------------------
// Temperature task wrapper
// ---------------------------------------------------------------------------

struct temperature_task_context
{
  // One-element queue containing the latest temperature in Celsius.
  QueueHandle_t output_queue;
  std::uint32_t sample_period_ms;
  float vdda_volts;
};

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

// ---------------------------------------------------------------------------
// RPM measurement: shared by the GPIO interrupt and the RPM task
// ---------------------------------------------------------------------------

fan_controller::mspm0_tachometer tachometer(
  fan_controller::mspm0_tachometer::launchpad_pa12(2U));

// ---------------------------------------------------------------------------
// RPM task wrapper
// ---------------------------------------------------------------------------

struct rpm_task_context
{
  fan_controller::mspm0_tachometer* tachometer;
  QueueHandle_t output_queue;
  std::uint32_t measurement_window_ms;
};

void rpm_task(void* p_parameter)
{
  auto* const context = static_cast<rpm_task_context*>(p_parameter);

  if (context == nullptr || context->tachometer == nullptr ||
      context->measurement_window_ms == 0U) {
    vTaskDelete(nullptr);
    return;
  }

  TickType_t period = pdMS_TO_TICKS(context->measurement_window_ms);
  if (period == 0U) {
    period = 1U;
  }

  // Delay first so the first result represents a complete measurement window.
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    vTaskDelayUntil(&next_wake, period);

    fan_controller::rpm_reading const reading =
      context->tachometer->sample(context->measurement_window_ms);

    if (context->output_queue != nullptr) {
      // Keep only the newest RPM result for the control and display tasks.
      (void)xQueueOverwrite(context->output_queue, &reading);
    }
  }
}

// ---------------------------------------------------------------------------
// NMOS interface: compensate for the inverted signal at the fan's PWM input
// ---------------------------------------------------------------------------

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

// ---------------------------------------------------------------------------
// Control task wrapper
// ---------------------------------------------------------------------------

struct control_task_context
{
  fan_controller::fan_control* controller;
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t output_queue;
  std::uint32_t update_period_ms;
};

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

// ---------------------------------------------------------------------------
// OLED task: initialize I2C1 and periodically display the latest queue values
// ---------------------------------------------------------------------------

constexpr std::uint16_t oled_task_stack_words = 256U;

struct oled_task_context
{
  QueueHandle_t temperature_queue;
  QueueHandle_t rpm_queue;
  QueueHandle_t control_queue;
  std::uint32_t refresh_period_ms;
};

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
    .minimum_temperature = 0.0F,
    .maximum_temperature = 60.0F,
    .minimum_rpm = 400U,
    .maximum_rpm = 1500U,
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
  static temperature_task_context temperature_context{
    temperature_queue,
    1000U,
    3.3F
  };

  if (xTaskCreate(temperature_task,
                  "Temperature",
                  configMINIMAL_STACK_SIZE,
                  &temperature_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static rpm_task_context rpm_context{
    &tachometer,
    rpm_queue,
    500U
  };

  if (xTaskCreate(rpm_task,
                  "RPM",
                  configMINIMAL_STACK_SIZE,
                  &rpm_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static control_task_context control_context{
    &controller,
    temperature_queue,
    rpm_queue,
    control_queue,
    500U
  };

  if (xTaskCreate(control_task,
                  "Control",
                  configMINIMAL_STACK_SIZE,
                  &control_context,
                  tskIDLE_PRIORITY + 2U,
                  nullptr) != pdPASS) {
    std::abort();
  }

  static oled_task_context display_context{
    .temperature_queue = temperature_queue,
    .rpm_queue = rpm_queue,
    .control_queue = control_queue,
    .refresh_period_ms = 250U
  };

  if (xTaskCreate(oled_task,
                  "Display",
                  oled_task_stack_words,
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
