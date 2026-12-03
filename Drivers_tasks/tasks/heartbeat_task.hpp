#pragma once

namespace fan_controller {

/**
 * @brief Toggle the LaunchPad red LED every 500 ms while scheduled.
 * @param p_parameter Unused; pass nullptr when creating the task.
 *
 * Uses PA0 (PINCM1). The onboard LED1 jumper must be installed.
 * This task runs indefinitely and blocks between toggles.
 */
void heartbeat_task(void* p_parameter);

}  // namespace fan_controller
