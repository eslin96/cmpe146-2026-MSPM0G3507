#pragma once

#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "../pwm/fan_control.hpp"
#include "../rpm/rpm_measurement.hpp"
#include "ssd1306.hpp"

namespace fan_controller {

/**
 * @brief Latest data from the other tasks, as shown on the screen.
 *
 * An empty optional means that task has not produced a value yet.
 */
struct fan_status
{
  /// Temperature in degrees Celsius, from the temperature sensor task.
  std::optional<float> temperature_celsius;

  /// Measured fan speed, from the RPM task.
  std::optional<rpm_reading> rpm;

  /// Target speed and duty cycle, from the fan control task.
  std::optional<fan_control_result> control;
};

/// The problem, if any, that the screen reports in its status line.
enum class fan_fault : std::uint8_t
{
  none,
  waiting_for_data,  ///< Startup: a task has not produced a value yet.
  no_data,           ///< A task never produced a value, so it is likely dead.
  temperature,       ///< The temperature is missing or outside a sane range.
  tachometer,        ///< The RPM reading was flagged invalid.
  controller,        ///< The control task flagged its own output as invalid.
  fan_stalled,       ///< The fan is being driven but is not turning.
};

/**
 * @brief Tuning for how long a problem must last before it is reported.
 *
 * Both limits are counted in calls to fan_screen::update(), so they scale with
 * the refresh period chosen for the display task.
 */
struct fan_screen_config
{
  /// Updates with a stopped fan (while PWM is on) before reporting a stall.
  /// The fan needs a moment to spin up, so one reading of 0 RPM is normal.
  std::uint8_t stall_updates = 12;

  /// Updates with a missing value before reporting no_data instead of
  /// waiting_for_data.
  std::uint8_t missing_data_updates = 20;
};

/**
 * @brief Turns fan data into text lines and shows them on an SSD1306.
 *
 * This is the "view" for the fan controller: it knows the screen layout and
 * decides which fault to display, but it does not touch the I2C bus itself.
 * Only the lines whose text changed are sent to the display, which keeps the
 * I2C bus quiet and the screen flicker free.
 *
 * Call update() from a single task at a steady rate.
 */
class fan_screen
{
public:
  /**
   * @brief Create the screen on top of an existing display driver.
   *
   * @param p_display Display to draw on. It must outlive this object.
   * @param p_config How long a problem must last before it is reported.
   */
  explicit fan_screen(ssd1306& p_display,
                      fan_screen_config const& p_config = fan_screen_config{});

  /**
   * @brief Redraw the screen from the newest data.
   *
   * @param p_status Latest values from the other tasks.
   * @return true if every changed line was accepted by the display.
   */
  bool update(fan_status const& p_status);

  /// @return The fault shown by the most recent call to update().
  [[nodiscard]] fan_fault fault() const;

private:
  static constexpr std::size_t max_lines = 8;
  using line_text = std::array<char, ssd1306::characters_per_line>;

  fan_fault evaluate_fault(fan_status const& p_status);

  ssd1306& m_display;
  fan_screen_config m_config;
  std::array<line_text, max_lines> m_shown;
  std::bitset<max_lines> m_line_is_current;
  std::uint8_t m_stalled_updates;
  std::uint8_t m_missing_updates;
  fan_fault m_fault;
};

}  // namespace fan_controller
