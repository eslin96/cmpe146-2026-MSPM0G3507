# OLED Display

This module is Person 4's portion of the fan controller. It shows the current
temperature, measured and target fan speed, PWM duty cycle, and any detected
fault on a 128x64 SSD1306 OLED connected over I2C.

## Files

- `ssd1306.hpp/.cpp`: portable device driver for the OLED. It only uses the
  `lab4::i2c` interface from `hal/i2c.hpp`, so it contains no MCU register
  access.
- `font_5x7.hpp`: 5x7 character bitmaps used by the driver.
- `fan_screen.hpp/.cpp`: the screen layout and fault logic. It turns the
  latest temperature, RPM, and controller values into text lines and sends
  only the lines that changed. It has no FreeRTOS or MCU dependencies.
- `display_task.hpp/.cpp`: FreeRTOS task that reads the shared queues and
  refreshes the screen.
- `../display_test/main.cpp`: standalone test with simulated data. It is not
  part of the final application.
- `../drivers/msp0g_iomux.hpp/.cpp`: pin-mux helper copied from the Lab 5
  branch, used to route PB2/PB3 to I2C1.
- `../../hal/mspm0g_i2c.hpp`, `../../hal/nvic.hpp`: the I2C1 bus driver and
  NVIC helper from the Lab 4 branch.

## Software structure

```text
temperature task --\                                       +-> ssd1306 -> lab4::i2c
rpm_task ----------+--> 1-element queues --> display_task -+                  |
control task ------/    (xQueuePeek)         fan_screen                 mspm0g_i2c
```

| Layer | Class / function | Role |
|---|---|---|
| Task | `display_task()` | Every `refresh_period_ms`, peek at the three queues and call `fan_screen::update()` |
| View | `fan_screen` | Lay out the text, decide the fault, skip unchanged lines |
| Device driver | `ssd1306` | Initialize the panel and write one text line per I2C transfer |
| Bus driver | `mspm0g_i2c` | `lab4::i2c` implementation for the MSPM0G3507 |

## Screen

```text
SMART FAN CONTROLLER

Temp:   27.5 °C
Fan:    1450 RPM
Target: 1400 RPM
Duty:   45 %

Status: OK
```

The status line shows `WAITING` at startup and one of `FAULT: NO DATA`,
`TEMP SENSOR`, `TACHOMETER`, `CONTROLLER`, or `FAN STALLED` when something is
wrong. A stall means the PWM duty cycle is above 0 but the RPM has been 0 for
`stall_updates` refreshes (12 refreshes, 3 s, by default) so normal spin-up is
not reported. A 128x32 panel uses a compact four line layout automatically
(`ssd1306_config::height = 32`).

## Hardware connection

| OLED pin | LaunchPad pin |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL | PB2 (PINCM15, I2C1 SCL) |
| SDA | PB3 (PINCM16, I2C1 SDA) |

Use a 3.3 V module. Most modules answer at address `0x3C`; if yours is set to
`0x3D`, or is a 1.3" SH1106 module (set `column_offset` to 2), pass an
`ssd1306_config` to the `ssd1306` constructor. Add 4.7 k pull-ups to 3.3 V if
the bus is unreliable; the internal pull-ups are enabled by default.

## Integration instructions

Create the objects once with static storage duration (FreeRTOS reuses the
`main()` stack after the scheduler starts), as in `display_test/main.cpp`:

```cpp
#define MSPM0G_I2C_IMPLEMENTATION  // in exactly one .cpp file
#include "hal/mspm0g_i2c.hpp"

static mspm0g_i2c bus(mspm0g_i2c::port::i2c1);
static fan_controller::ssd1306 display(bus);
static fan_controller::fan_screen screen(display);

static fan_controller::display_task_context display_context{
  &screen, temperature_queue, rpm_queue, control_queue, 250U
};

xTaskCreate(fan_controller::display_task,
            "Display",
            fan_controller::display_task_stack_words,
            &display_context,
            tskIDLE_PRIORITY + 1U,
            nullptr);
```

Also route PB2/PB3 to I2C1 with two `msp0g::msp0g_iomux` objects (see
`display_test/main.cpp`) before creating the bus. Things the integrator needs
to provide or check:

- **Queues.** The task expects three one-element queues, each updated with
  `xQueueOverwrite()` by its producer: a `float` temperature in Celsius, an
  `rpm_reading` (already published by `rpm_task`), and a `fan_control_result`
  from the control task. The display only peeks, so another task may read the
  same queue. Pass `nullptr` for a queue that does not exist yet.
- **Heap.** `configTOTAL_HEAP_SIZE` was raised from 3 KB to 8 KB in
  `freertos_kernel/FreeRTOSConfig.h`. The display task alone uses 1 KB of
  stack, and the original 3 KB cannot hold the full set of tasks.
- **Single bus owner.** Only `display_task` may use the I2C1 bus.
- **Compile list.** Add `display/*.cpp` and `drivers/msp0g_iomux.cpp` to the
  build, and do not compile `display_test/main.cpp`.

## Status

- Verified on a PC: the driver and screen logic were compiled with Clang
  (`-Wall -Wextra -Wconversion`, C++17 and C++20) against a fake I2C bus. The
  test checked the startup commands, the rendered pixels, that unchanged lines
  cause no I2C traffic, every fault, and recovery after the display is
  unplugged and reconnected.
- **Not yet verified on hardware:** the code has not been built in Code Composer
  Studio and the display has not been run on a LaunchPad. The I2C bus driver
  was previously only exercised with 2-byte writes; the OLED sends 129-byte
  writes per line, so confirm a clean image and capture SCL/SDA on the logic
  analyzer for the presentation. If the image is corrupted, start by lowering
  the clock to 100 kHz in `bus.configure()`.
- There is no CCS project for `display_test`. Create one like `fan_pwm_test`
  (linking `display`, `drivers`, and the Lab 4 `hal` headers, plus the
  `freertos_kernel` project reference used by Lab 5).
