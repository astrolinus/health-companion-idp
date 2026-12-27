# AI Health Companion

> **Status:** Early developmental / experimental phase (Interdisciplinary Project).  
> Things are actively being prototyped, tested, and changed as we explore hardware sensors and system architecture.

---

## Overview

**AI Health Companion** is an interdisciplinary project (IDP) built around an ESP32 microcontroller. Right now, the repository serves as a sandbox for experimenting with sensor integration, display output, and embedded prototyping before tying everything into the broader health companion system.

## Current Hardware Setup

| Component | Interface / Pin | Notes |
| :--- | :--- | :--- |
| **MCU** | DOIT ESP32 DEVKIT V1 | Arduino framework via PlatformIO |
| **DHT22** (Temp & Humidity) | `GPIO 15` (`D15`) | Data pin |
| **SSD1306 OLED** (128x64) | `GPIO 21` (`D21` / SDA), `GPIO 22` (`D22` / SCL) | I2C address `0x3C` (or `0x3D`) |

## Current Firmware Features

- Reads temperature (°C) and relative humidity (%) from the DHT22 every 2 seconds.
- Displays live readings on the SSD1306 OLED screen.
- Prints readings and sensor/display error messages over Serial at `115200` baud.

## Dependencies

Managed in [platformio.ini](platformio.ini):

- `adafruit/DHT sensor library@^1.4.7`
- `adafruit/Adafruit Unified Sensor@^1.2.0`
- `adafruit/Adafruit GFX Library@^2.0.1`
- `adafruit/Adafruit SSD1306@^2.5.18`

## Getting Started

1. Open the project folder in VS Code with the **PlatformIO IDE** extension installed.
2. Connect your ESP32 via USB.
3. Build and upload using PlatformIO:
   ```bash
   pio run -t upload
   ```
4. Open the Serial Monitor (`115200` baud):
   ```bash
   pio device monitor
   ```

## Project Structure

```text
├── include/        # Project header files
├── lib/            # Private project libraries
├── src/
│   └── main.cpp    # Main ESP32 firmware
├── test/           # Unit tests
└── platformio.ini  # PlatformIO configuration & dependencies
```
