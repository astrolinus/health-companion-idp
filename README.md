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
| **MPU6050** | `GPIO 18` (`D18` / SDA), `GPIO 19` (`D19` / SCL) | Hardware I2C bus |
| **SSD1306 OLED** (128x64) | `GPIO 21` (`D21` / SDA), `GPIO 22` (`D22` / SCL) | Software I2C; address `0x3C` (or `0x3D`) |
| **MAX30102** | `GPIO 23` (`D23` / SDA), `GPIO 4` (`D4` / SCL) | Second hardware I2C bus |

The ESP32 DevKit has two hardware I2C controllers, so the OLED uses U8g2 software I2C to support the three separate pin pairs above.

## Current Firmware Features

- Reads temperature and relative humidity from the DHT22, acceleration from the MPU6050, and heart rate and SpO₂ from the MAX30102.
- Displays live readings and sensor status on the SSD1306 OLED screen.
- Streams readings over ApolloPulse BLE and prints sensor status over Serial at `9600` baud.

## Dependencies

Managed in [platformio.ini](platformio.ini):

- `adafruit/DHT sensor library@^1.4.7`
- `adafruit/Adafruit Unified Sensor@^1.2.0`
- `adafruit/Adafruit MPU6050`
- `sparkfun/SparkFun MAX3010x Pulse and Proximity Sensor Library@1.1.2`
- `olikraus/U8g2@^2.35.30`

## Getting Started

1. Open the project folder in VS Code with the **PlatformIO IDE** extension installed.
2. Connect your ESP32 via USB.
3. Build and upload using PlatformIO:
   ```bash
   pio run -t upload
   ```
4. Open the Serial Monitor (`9600` baud):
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
