#include "fan_screen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string_view>

namespace fan_controller {
namespace {

// Temperatures outside this range cannot come from a working sensor, so they
// are shown as a sensor fault instead of as a value.
constexpr float minimum_plausible_celsius = -40.0F;
constexpr float maximum_plausible_celsius = 150.0F;

// A panel with at least this many lines gets the roomy layout with a title.
constexpr std::uint8_t full_layout_lines = 8;

// Layout of the roomy 8 line screen (128x64 panel).
constexpr std::uint8_t title_line = 0;
constexpr std::uint8_t temperature_line_full = 2;
constexpr std::uint8_t fan_line_full = 3;
constexpr std::uint8_t target_line_full = 4;
constexpr std::uint8_t duty_line_full = 5;
constexpr std::uint8_t status_line_full = 7;

// Layout of the compact 4 line screen (128x32 panel).
constexpr std::uint8_t temperature_line_compact = 0;
constexpr std::uint8_t fan_line_compact = 1;
constexpr std::uint8_t duty_line_compact = 2;
constexpr std::uint8_t status_line_compact = 3;

/**
 * @brief Builds one line of text in a fixed buffer.
 *
 * Numbers are converted by hand instead of with printf so the display task
 * needs very little stack and no floating point formatting support. Anything
 * that does not fit on the line is dropped.
 */
class line_builder
{
public:
  void append(std::string_view p_text)
  {
    for (char const character : p_text) {
      append(character);
    }
  }

  void append(char p_character)
  {
    if (m_size < m_text.size()) {
      m_text[m_size++] = p_character;
    }
  }

  void append_unsigned(std::uint32_t p_value)
  {
    // Write the digits backwards into a scratch buffer, then copy them over.
    std::array<char, 10> digits{};
    std::size_t count = 0;
    do {
      digits[count++] = static_cast<char>('0' + p_value % 10U);
      p_value /= 10U;
    } while (p_value != 0U);

    while (count > 0) {
      append(digits[--count]);
    }
  }

  // Append a value given in tenths as "12.3" (with a leading '-' if negative).
  void append_tenths(std::int32_t p_tenths)
  {
    if (p_tenths < 0) {
      append('-');
    }
    auto const magnitude = static_cast<std::uint32_t>(std::abs(p_tenths));
    append_unsigned(magnitude / 10U);
    append('.');
    append_unsigned(magnitude % 10U);
  }

  [[nodiscard]] std::string_view view() const
  {
    return std::string_view(m_text.data(), m_size);
  }

  [[nodiscard]] auto const& text() const
  {
    return m_text;
  }

private:
  std::array<char, ssd1306::characters_per_line> m_text{};
  std::size_t m_size = 0;
};

bool temperature_is_plausible(float p_celsius)
{
  return std::isfinite(p_celsius) && p_celsius >= minimum_plausible_celsius &&
         p_celsius <= maximum_plausible_celsius;
}

line_builder temperature_text(fan_status const& p_status)
{
  line_builder line;
  line.append("Temp:   ");
  if (!p_status.temperature_celsius) {
    line.append("--");
  } else if (!temperature_is_plausible(*p_status.temperature_celsius)) {
    line.append("ERR");
  } else {
    auto const tenths = std::lround(*p_status.temperature_celsius * 10.0F);
    line.append_tenths(static_cast<std::int32_t>(tenths));
    line.append(' ');
    line.append(font_degree_character);
    line.append('C');
  }
  return line;
}

// Measured speed, with "--" before the first reading and "ERR" if invalid.
void append_measured_rpm(line_builder& p_line, fan_status const& p_status)
{
  if (!p_status.rpm) {
    p_line.append("--");
  } else if (!p_status.rpm->valid) {
    p_line.append("ERR");
  } else {
    p_line.append_unsigned(p_status.rpm->rpm);
  }
}

// Requested speed, with "--" before the control task has run.
void append_target_rpm(line_builder& p_line, fan_status const& p_status)
{
  if (!p_status.control) {
    p_line.append("--");
  } else {
    p_line.append_unsigned(p_status.control->target_rpm);
  }
}

line_builder fan_text(fan_status const& p_status)
{
  line_builder line;
  line.append("Fan:    ");
  append_measured_rpm(line, p_status);
  line.append(" RPM");
  return line;
}

// Measured and target speed together, for panels with little room.
line_builder compact_fan_text(fan_status const& p_status)
{
  line_builder line;
  line.append("Fan:");
  append_measured_rpm(line, p_status);
  line.append(" Tgt:");
  append_target_rpm(line, p_status);
  return line;
}

line_builder target_text(fan_status const& p_status)
{
  line_builder line;
  line.append("Target: ");
  append_target_rpm(line, p_status);
  line.append(" RPM");
  return line;
}

line_builder duty_text(fan_status const& p_status)
{
  line_builder line;
  line.append("Duty:   ");
  if (!p_status.control) {
    line.append("--");
  } else {
    line.append_unsigned(p_status.control->duty_cycle);
    line.append(" %");
  }
  return line;
}

line_builder status_text(fan_fault p_fault)
{
  line_builder line;
  switch (p_fault) {
    case fan_fault::none:
      line.append("Status: OK");
      break;
    case fan_fault::waiting_for_data:
      line.append("Status: WAITING");
      break;
    case fan_fault::no_data:
      line.append("FAULT: NO DATA");
      break;
    case fan_fault::temperature:
      line.append("FAULT: TEMP SENSOR");
      break;
    case fan_fault::tachometer:
      line.append("FAULT: TACHOMETER");
      break;
    case fan_fault::controller:
      line.append("FAULT: CONTROLLER");
      break;
    case fan_fault::fan_stalled:
      line.append("FAULT: FAN STALLED");
      break;
  }
  return line;
}

}  // namespace

fan_screen::fan_screen(ssd1306& p_display, fan_screen_config const& p_config)
  : m_display(p_display)
  , m_config(p_config)
  , m_shown{}
  , m_stalled_updates(0)
  , m_missing_updates(0)
  , m_fault(fan_fault::waiting_for_data)
{
}

fan_fault fan_screen::fault() const
{
  return m_fault;
}

fan_fault fan_screen::evaluate_fault(fan_status const& p_status)
{
  // A stall is "PWM is on but the tachometer sees nothing". Count how long it
  // has lasted so the normal spin-up delay is not reported as a fault.
  auto const driven_but_stopped = p_status.rpm && p_status.rpm->valid &&
                                  p_status.control &&
                                  p_status.control->duty_cycle > 0U &&
                                  p_status.rpm->rpm == 0U;
  if (driven_but_stopped) {
    m_stalled_updates = static_cast<std::uint8_t>(
      std::min<unsigned>(m_stalled_updates + 1U, m_config.stall_updates));
  } else {
    m_stalled_updates = 0;
  }

  if (!p_status.temperature_celsius || !p_status.rpm || !p_status.control) {
    m_missing_updates = static_cast<std::uint8_t>(std::min<unsigned>(
      m_missing_updates + 1U, m_config.missing_data_updates));
    return m_missing_updates >= m_config.missing_data_updates
             ? fan_fault::no_data
             : fan_fault::waiting_for_data;
  }
  m_missing_updates = 0;

  if (!temperature_is_plausible(*p_status.temperature_celsius)) {
    return fan_fault::temperature;
  }
  if (!p_status.rpm->valid) {
    return fan_fault::tachometer;
  }
  if (!p_status.control->control_valid) {
    return fan_fault::controller;
  }
  if (m_stalled_updates >= m_config.stall_updates) {
    return fan_fault::fan_stalled;
  }
  return fan_fault::none;
}

bool fan_screen::update(fan_status const& p_status)
{
  m_fault = evaluate_fault(p_status);

  // Lay out every line first, then send only the ones that changed.
  std::array<line_builder, max_lines> lines{};
  auto const full_layout = m_display.lines() >= full_layout_lines;
  if (full_layout) {
    lines[title_line].append("SMART FAN CONTROLLER");
    lines[temperature_line_full] = temperature_text(p_status);
    lines[fan_line_full] = fan_text(p_status);
    lines[target_line_full] = target_text(p_status);
    lines[duty_line_full] = duty_text(p_status);
    lines[status_line_full] = status_text(m_fault);
  } else {
    lines[temperature_line_compact] = temperature_text(p_status);
    lines[fan_line_compact] = compact_fan_text(p_status);
    lines[duty_line_compact] = duty_text(p_status);
    lines[status_line_compact] = status_text(m_fault);
  }

  auto const line_count =
    std::min<std::size_t>(m_display.lines(), max_lines);
  for (std::size_t line = 0; line < line_count; line++) {
    if (m_line_is_current[line] && m_shown[line] == lines[line].text()) {
      continue;
    }

    if (!m_display.write_line(static_cast<std::uint8_t>(line),
                              lines[line].view())) {
      // The display may have lost power, which wipes the screen. Forget
      // everything so the next update redraws every line.
      m_line_is_current.reset();
      return false;
    }
    m_shown[line] = lines[line].text();
    m_line_is_current.set(line);
  }
  return true;
}

}  // namespace fan_controller
