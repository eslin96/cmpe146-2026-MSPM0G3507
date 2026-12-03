#include "ssd1306.hpp"

#include <array>

namespace fan_controller {
namespace {

// The first byte of every SSD1306 I2C transfer says how the rest of the bytes
// are used: as commands for the controller or as pixel data for display RAM.
constexpr std::uint8_t control_commands = 0x00;
constexpr std::uint8_t control_data = 0x40;

// SSD1306 command opcodes used by this driver.
constexpr std::uint8_t command_set_contrast = 0x81;
constexpr std::uint8_t command_resume_from_ram = 0xA4;
constexpr std::uint8_t command_normal_display = 0xA6;
constexpr std::uint8_t command_set_multiplex = 0xA8;
constexpr std::uint8_t command_display_off = 0xAE;
constexpr std::uint8_t command_display_on = 0xAF;
constexpr std::uint8_t command_set_display_offset = 0xD3;
constexpr std::uint8_t command_set_clock_divider = 0xD5;
constexpr std::uint8_t command_set_precharge = 0xD9;
constexpr std::uint8_t command_set_com_pins = 0xDA;
constexpr std::uint8_t command_set_vcom_level = 0xDB;
constexpr std::uint8_t command_charge_pump = 0x8D;
constexpr std::uint8_t command_start_line_zero = 0x40;
constexpr std::uint8_t command_segment_remap = 0xA1;
constexpr std::uint8_t command_com_scan_reversed = 0xC8;

// Page addressing: one "page" is one 8 pixel tall line of text.
constexpr std::uint8_t command_page_address = 0xB0;
constexpr std::uint8_t command_column_low_nibble = 0x00;
constexpr std::uint8_t command_column_high_nibble = 0x10;

constexpr std::uint8_t default_contrast = 0xCF;
constexpr std::uint8_t com_pins_64_pixels = 0x12;
constexpr std::uint8_t com_pins_32_pixels = 0x02;
constexpr std::uint8_t charge_pump_enable = 0x14;
constexpr std::uint8_t default_clock_divider = 0x80;
constexpr std::uint8_t default_precharge = 0xF1;
constexpr std::uint8_t default_vcom_level = 0x40;
constexpr std::uint8_t no_offset = 0x00;

// One data transfer carries the control byte plus a full row of columns.
constexpr std::size_t row_transfer_size = 1 + ssd1306::width;

// Look up the glyph for a character, falling back to '?' for anything the
// font does not contain.
font_glyph const& glyph_for(char p_character)
{
  auto const first = static_cast<unsigned char>(font_first_character);
  auto const code = static_cast<unsigned char>(p_character);
  if (code < first || code - first >= font_5x7.size()) {
    return font_5x7['?' - font_first_character];
  }
  return font_5x7[code - first];
}

}  // namespace

ssd1306::ssd1306(lab4::i2c& p_i2c, ssd1306_config const& p_config)
  : m_i2c(p_i2c)
  , m_config(p_config)
  , m_ready(false)
{
  m_ready = initialize();
}

bool ssd1306::ready() const
{
  return m_ready;
}

std::uint8_t ssd1306::lines() const
{
  return static_cast<std::uint8_t>(m_config.height / 8U);
}

bool ssd1306::clear()
{
  // Bring the display back up if it was missing the last time we tried.
  if (!m_ready) {
    m_ready = initialize();
    return m_ready;
  }
  return blank_all_lines();
}

bool ssd1306::write_line(std::uint8_t p_line, std::string_view p_text)
{
  if (p_line >= lines()) {
    return false;
  }

  // Bring the display back up if it was missing the last time we tried. The
  // initialization blanks the screen, so the line is drawn right after.
  if (!m_ready) {
    m_ready = initialize();
    if (!m_ready) {
      return false;
    }
  }

  return write_row(p_line, p_text);
}

bool ssd1306::write_row(std::uint8_t p_line, std::string_view p_text)
{
  // Point the display's RAM cursor at the start of the requested line.
  auto const column = m_config.column_offset;
  std::array<std::uint8_t, 3> const cursor = {
    static_cast<std::uint8_t>(command_page_address | p_line),
    static_cast<std::uint8_t>(command_column_low_nibble | (column & 0x0FU)),
    static_cast<std::uint8_t>(command_column_high_nibble | (column >> 4U)),
  };
  if (!send_commands(cursor)) {
    m_ready = false;
    return false;
  }

  // Turn the text into pixel columns. The buffer starts zeroed, so unused
  // columns and the gap after each glyph come out blank.
  std::array<std::uint8_t, row_transfer_size> row{};
  row[0] = control_data;
  std::size_t next_column = 1;
  for (char const character : p_text.substr(0, characters_per_line)) {
    for (auto const pixels : glyph_for(character)) {
      row[next_column++] = pixels;
    }
    next_column++;  // one blank column between characters
  }

  if (!m_i2c.transaction(m_config.address, row, {})) {
    m_ready = false;
    return false;
  }
  return true;
}

bool ssd1306::set_contrast(std::uint8_t p_contrast)
{
  std::array<std::uint8_t, 2> const command = { command_set_contrast,
                                                p_contrast };
  return send_commands(command);
}

bool ssd1306::initialize()
{
  auto const is_tall_panel = m_config.height > 32U;

  // Startup sequence from the SSD1306 datasheet. Each comment names the
  // setting; the value after it is its argument.
  std::array<std::uint8_t, 23> const startup = {
    command_display_off,
    command_set_clock_divider,
    default_clock_divider,
    command_set_multiplex,
    static_cast<std::uint8_t>(m_config.height - 1U),
    command_set_display_offset,
    no_offset,
    command_start_line_zero,
    command_charge_pump,
    charge_pump_enable,  // OLED panel voltage comes from the internal pump
    command_segment_remap,
    command_com_scan_reversed,  // together these put (0,0) at the top left
    command_set_com_pins,
    is_tall_panel ? com_pins_64_pixels : com_pins_32_pixels,
    command_set_contrast,
    default_contrast,
    command_set_precharge,
    default_precharge,
    command_set_vcom_level,
    default_vcom_level,
    command_resume_from_ram,
    command_normal_display,
    command_display_on,
  };

  if (!send_commands(startup)) {
    return false;
  }

  // The display RAM powers up with random content, so blank it.
  return blank_all_lines();
}

bool ssd1306::blank_all_lines()
{
  for (std::uint8_t line = 0; line < lines(); line++) {
    if (!write_row(line, {})) {
      return false;
    }
  }
  return true;
}

bool ssd1306::send_commands(std::span<std::uint8_t const> p_commands)
{
  // The longest command sequence is the startup list.
  constexpr std::size_t max_commands = 24;
  if (p_commands.size() > max_commands) {
    return false;
  }

  std::array<std::uint8_t, 1 + max_commands> message{};
  message[0] = control_commands;
  std::size_t size = 1;
  for (auto const command : p_commands) {
    message[size++] = command;
  }

  return m_i2c.transaction(
    m_config.address,
    std::span<std::uint8_t const>(message.data(), size),
    {});
}

}  // namespace fan_controller
