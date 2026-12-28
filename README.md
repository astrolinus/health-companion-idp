# AI Health Companion / ApolloPulse

An experimental ESP32 health-monitoring project that combines environmental, motion, and pulse sensors with a local OLED display, BLE notifications, and a browser-based dashboard.

> **Prototype status:** This project is for learning and interdisciplinary experimentation. It is not a medical device and must not be used for diagnosis or emergency decisions.

## Features

- Reads temperature and relative humidity with a DHT22.
- Reads 3-axis acceleration and angular velocity with an MPU6050.
- Measures heart rate and estimated SpO₂ with a MAX30102.
- Displays live readings and sensor status on a 128 x 64 SSD1306 OLED.
- Prints sensor readings and status to the serial monitor.
- Streams data to nearby clients using the ApolloPulse BLE notification service.
- Shows live values, graphs, motion information, demo scenarios, and session reports in the included browser dashboard.
- Runs an experimental classroom motion heuristic for possible-fall alerts.

## Hardware

| Component | ESP32 pin | Purpose |
| --- | --- | --- |
| DHT22 | GPIO 15 (D15) | Temperature and humidity |
| MPU6050 SDA | GPIO 18 (D18) | MPU6050 I2C0 data |
| MPU6050 SCL | GPIO 19 (D19) | MPU6050 I2C0 clock |
| SSD1306 SDA | GPIO 21 (D21) | OLED software I2C data |
| SSD1306 SCL | GPIO 22 (D22) | OLED software I2C clock |
| MAX30102 SDA | GPIO 23 (D23) | MAX30102 I2C1 data |
| MAX30102 SCL | GPIO 4 (D4) | MAX30102 I2C1 clock |

The project uses:

- The ESP32's `Wire` bus at 400 kHz for the MPU6050.
- A software-I2C SSD1306 connection.
- The ESP32's `Wire1` bus at 400 kHz for the MAX30102.

Typical I2C addresses are `0x68` or `0x69` for the MPU6050 and `0x3C` or `0x3D` for the OLED. The firmware detects both supported addresses. Verify sensor voltage requirements and ground all modules to the ESP32.

## Firmware

The main firmware is in [src/main.cpp](src/main.cpp). It initializes all connected modules independently so that a missing sensor does not prevent the rest of the monitor from starting.

Update intervals are:

- DHT22: every 2 seconds
- MPU6050: every 25 ms
- OLED: every 250 ms
- Serial output: every second
- BLE: approximately every 250 ms

MAX30102 measurements are sampled using the SparkFun MAX3010x library and the Maxim heart-rate/SpO₂ algorithm. The firmware resets pulse metrics when a finger is not detected and requires valid algorithm flags plus ranges of 30-220 BPM and 50-100% before treating a reading as valid.

## ApolloPulse BLE protocol

The firmware broadcasts under the BLE device name `ApolloPulse`.

- Service UUID: `b6247020-75ef-48ae-a377-1b47cf1051e0`
- Notify characteristic UUID: `b6247021-75ef-48ae-a377-1b47cf1051e0`

The notification payload is an 18-byte ApolloPulse V3 packet:

- Byte 0: `A`
- Byte 1: protocol version `3`
- Byte 2: status flags
- Byte 3: sequence number
- Bytes 4-17: seven signed 16-bit little-endian values

The values are temperature (`°C x10`), humidity (`% x10`), heart rate (`BPM x10`), acceleration X/Y/Z (`m/s² x100`), and SpO₂ (`whole percent`). Unavailable values use `INT16_MIN`.

Status flag bits are:

- `0`: MAX30102 present
- `1`: finger detected
- `2`: MPU6050 present
- `3`: possible-fall heuristic active
- `4`: fall detector installed

Advertising restarts after a BLE disconnect.

## Browser dashboard

The interactive dashboard is available at [docs/index.html](docs/index.html). It provides:

- Temperature, humidity, heart rate, and SpO₂ cards
- Historical graphs with configurable time ranges
- MPU6050 tilt visualization
- Live event and motion status
- Light/dark themes, graph controls, and full-screen mode
- Optional speech and sound alerts
- CSV/PDF-style session report exports
- A simulation mode with several test scenarios

### Run the dashboard

For the best results, serve the project with a local HTTPS or localhost web server because Web Bluetooth requires a secure context:

```bash
cd "D:\IDP\AI health companion"
python -m http.server 8000
```

Open `http://localhost:8000/docs/` in Chrome or another browser with Web Bluetooth support. Click **Connect ESP32**, select `ApolloPulse`, and enable Bluetooth.

You can also open the included demo directly from the dashboard by selecting **Try demo**. Demo scenarios do not require BLE hardware.

## Build and upload

Requirements:

- Visual Studio Code
- PlatformIO IDE extension
- An ESP32 DOIT DevKit V1
- USB data cable

Open this repository in VS Code, connect the ESP32, and run:

```bash
pio run -t upload
```

The serial monitor is configured for 9600 baud:

```bash
pio device monitor
```

PlatformIO configuration is in [platformio.ini](platformio.ini).

## Dependencies

- `adafruit/DHT sensor library@^1.4.7`
- `adafruit/Adafruit Unified Sensor@^1.2.0`
- `adafruit/Adafruit MPU6050`
- `sparkfun/SparkFun MAX3010x Pulse and Proximity Sensor Library@1.1.2`
- `olikraus/U8g2@^2.35.30`

The PlatformIO environment uses:

- Platform: `espressif32@6.12.0`
- Board: `esp32doit-devkit-v1`
- Framework: Arduino

## Fall detection note

The firmware includes a small state-machine heuristic based on acceleration magnitude and subsequent motion stability. It is explicitly not a validated fall detector. It can report false positives or miss real falls, and the browser dashboard clearly labels its fall alert simulation as non-emergency. No emergency service or contact is notified by this project.

## Project structure

```text
├── docs/
│   └── index.html       # ApolloPulse Web Bluetooth dashboard
├── include/
│   └── PulseBLE.h       # ApolloPulse BLE service and packet encoding
├── lib/                 # Reserved for private project libraries
├── src/
│   └── main.cpp         # Sensor setup, measurements, OLED, serial, and BLE
├── test/                # Reserved for PlatformIO tests
├── platformio.ini       # Board, platform, monitor, and dependency configuration
└── README.md
```
