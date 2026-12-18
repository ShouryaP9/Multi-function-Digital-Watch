# Multi-function Digital Watch

A low-cost, standalone multifunction digital watch built for a digital electronics project. It is built around an ESP32-S3, a color TFT display, an accelerometer for wrist-raise wake, and a haptic motor, in a 3D-printed case.

## Problem statement

Commercial smartwatches are expensive, depend on a paired phone, and are hard to repair or customize. This project builds a low-cost, standalone alternative that covers the essential functions: timekeeping, alarms, timers, and discreet haptic alerts. It uses inexpensive off-the-shelf parts, power-saving firmware, and a 3D-printed case that anyone can reprint or modify.

## Features

Planned:
- Watch screen showing the time and date
- Home/app screen with multiple built-in applications
- Alarms, countdown timers, and stopwatch with laps
- Calculator
- Wrist-raise screen wake using the accelerometer (modeled on observed Apple Watch behavior)
- Haptic alerts for alarms and timers
- Wi-Fi time sync (NTP) once or twice a day
- Battery percentage display
- Settings menu with saved preferences

## Hardware

| Part | Purpose |
|---|---|
| Seeed XIAO ESP32-S3 | Microcontroller with Wi-Fi/BLE and a built-in LiPo charger |
| 2" ST7789V IPS TFT (240x320, SPI) | Display |
| LIS3DH accelerometer (I2C) | Wrist-raise detection |
| Coin ERM vibration motor + DRV2605L driver (I2C) | Haptic feedback |
| MAX17048 fuel gauge (I2C) | Battery percentage |
| Rotary encoder with push button, plus a second button | Input |
| LiPo pouch cell with protection circuit (502030 or 503450, TBD) | Power |
| 3D-printed case | Enclosure |

The display, battery size, and some part choices are still being finalized, so this list may change.

## Pin mapping (current plan)

| XIAO pin | Connects to |
|---|---|
| D0 | Shared wake line (accelerometer interrupt + encoder press) |
| D1 | TFT backlight |
| D2 | Second button |
| D3 | Encoder A |
| D4 / D5 | I2C SDA / SCL (accelerometer, haptic driver, fuel gauge) |
| D6 / D7 | TFT DC / RST |
| D8 / D10 | TFT SCK / MOSI |
| D9 | Encoder B |

All 11 usable GPIOs are in use. The TFT's CS pin is tied to ground.

## Wrist-raise logic

Based on testing against an Apple Watch, the detection uses orientation rather than motion:
- **Gate:** the fingers-side end of the watch must not point more than about 30 degrees below horizontal, otherwise the screen stays off or turns off.
- **Trigger:** rolling the forearm so the watch tilts toward the face past about 50-60 degrees, with a small change in roll since the last check.
- The sensor is polled every 0.5-1 s, and the screen times out after 5-10 s.
- Detection is paused during and shortly after a haptic buzz, since the motor's vibration disturbs the accelerometer readings.

Thresholds are starting values and will be tuned on the real hardware.

## Power

The target is several days per charge. The main levers are a short screen timeout, light sleep between sensor checks, a lower CPU clock, and keeping Wi-Fi off except for scheduled syncs. Measured current and battery life will be added here once the prototype is running.

## Status

In progress. The current stage is breadboard prototyping, followed by a custom PCB for the sensor and driver chips and then the case design.

## Software

Written in C++ using the Arduino IDE with the ESP32 board package.

## License

To be decided.
