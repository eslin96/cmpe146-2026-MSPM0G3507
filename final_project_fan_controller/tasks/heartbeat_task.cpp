#include "heartbeat_task.hpp"

#include <ti/driverlib/driverlib.h>

#include "FreeRTOS.h"
#include "task.h"

namespace fan_controller {

void heartbeat_task(void*)
{
  // Preserve the ADC and tachometer pins already configured on GPIOA.
  if (!DL_GPIO_isPowerEnabled(GPIOA)) {
    DL_GPIO_enablePower(GPIOA);
    DL_Common_delayCycles(16U);
  }

  // LED1 is active-low. Set its output latch HIGH before enabling output.
  DL_GPIO_setPins(GPIOA, DL_GPIO_PIN_0);
  DL_GPIO_initDigitalOutput(IOMUX_PINCM1);
  DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_0);

  TickType_t period = pdMS_TO_TICKS(500U);
  if (period == 0U) {
    period = 1U;
  }
  TickType_t next_wake = xTaskGetTickCount();

  while (true) {
    DL_GPIO_togglePins(GPIOA, DL_GPIO_PIN_0);
    vTaskDelayUntil(&next_wake, period);
  }
}

}  // namespace fan_controller
