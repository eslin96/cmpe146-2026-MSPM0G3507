#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "../../hal/i2c.hpp"
#include "font_5x7.hpp"

namespace fan_controller {

/**
 * @brief Hardware settings for an SSD1306 (or compatible SH1106) OLED module.
 */
struct ssd1306_config
{
  /// 7-bit I2C address. Most modules use 0x3C; some are strapped to 0x3D.
  std::uint8_t address = 0x3C;

  /// Panel height in pixels. Only 64 and 32 pixel panels are supported.
  std::uint8_t height = 64;

  /// Number of unused columns on the left. Use 0 for an SSD1306 and 2 for an
  /// SH1106 module, which has a 132 column memory behind a 128 column panel.
  std::uint8_t column_offset = 0;
};

/**
 * @brief Text driver for a 128 pixel wide SSD1306 OLED connected over I2C.
 *
 * This driver is portable: it only talks to the display through the
 * lab4::i2c interface, so it contains no MCU register access and works with
 * any I2C implementation.
 *
 * The display is used as a text terminal made of 8 pixel tall lines (21
 * characters per line, 8 lines on a 64 pixel panel). Lines are written
 * straight to the display with no frame buffer, which keeps RAM use small.
 *
 * The display is initialized by the constructor. If the display does not
 * answer, ready() is false and every write retries the initialization, so the
 * screen recovers on its own if it is plugged in or power-cycled later.
 */
class ssd1306
{
public:
  /// Width of the panel in pixels.
  static constexpr std::size_t width = 128;

  /// Number of characters that fit on one line (5 pixel glyph + 1 gap).
  static constexpr std::size_t characters_per_line =
    width / (font_glyph_width + 1);

  /**
   * @brief Configure the display and clear it.
   *
   * @param p_i2c I2C bus the display is connected to. It must outlive this
   * object, and only one task should use it at a time.
   * @param p_config Address, panel height, and column offset of the module.
   */
  explicit ssd1306(lab4::i2c& p_i2c,
                   ssd1306_config const& p_config = ssd1306_config{});

  /// @return true if the display acknowledged the last transaction.
  [[nodiscard]] bool ready() const;

  /// @return Number of text lines the panel can show (height / 8).
  [[nodiscard]] std::uint8_t lines() const;

  /**
   * @brief Blank every pixel on the display.
   *
   * @return true if the display accepted the update.
   */
  bool clear();

  /**
   * @brief Replace the contents of one text line.
   *
   * The whole line is rewritten in a single I2C transfer. Anything after the
   * end of the text is blanked, so a shorter value never leaves old
   * characters behind and the line does not flicker. Text longer than
   * characters_per_line is cut off. Characters outside the printable ASCII
   * range are drawn as '?'.
   *
   * @param p_line Line number, starting at 0 for the top line.
   * @param p_text Text to show, left aligned.
   * @return true if the display accepted the update.
   */
  bool write_line(std::uint8_t p_line, std::string_view p_text);

  /**
   * @brief Set the panel brightness.
   *
   * @param p_contrast 0 (dimmest) to 255 (brightest).
   * @return true if the display accepted the command.
   */
  bool set_contrast(std::uint8_t p_contrast);

private:
  bool initialize();
  bool blank_all_lines();
  bool write_row(std::uint8_t p_line, std::string_view p_text);
  bool send_commands(std::span<std::uint8_t const> p_commands);

  lab4::i2c& m_i2c;
  ssd1306_config m_config;
  bool m_ready;
};

}  // namespace fan_controller
