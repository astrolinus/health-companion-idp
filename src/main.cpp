#include <Arduino.h>
#include "PulseBLE.h"  // ApolloPulse V3 dashboard protocol
#include <Wire.h>
#include <U8g2lib.h>
#include <DHT.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// Serial monitor configuration
constexpr uint32_t SERIAL_BAUD = 9600;

// DHT22 configuration
constexpr uint8_t DHT_PIN = 15; // D15
constexpr uint8_t DHT_TYPE = DHT22;

// MPU6050 configuration (I2C0 / Wire)
constexpr int MPU_SDA_PIN = 18; // D18
constexpr int MPU_SCL_PIN = 19; // D19
constexpr uint8_t MPU_DEFAULT_ADDR = 0x68;
constexpr uint8_t MPU_ALT_ADDR = 0x69;

// MPU6050 registers & scale factors (+/-2g, +/-250 deg/s)
constexpr uint8_t MPU_REG_CONFIG = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;
constexpr float ACCEL_SCALE_2G = 16384.0f;
constexpr float GYRO_SCALE_250DPS = 131.0f;
constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr float DEG_TO_RAD_F = PI / 180.0f;

// SSD1306 OLED configuration (software I2C)
constexpr int OLED_SDA_PIN = 21; // D21
constexpr int OLED_SCL_PIN = 22; // D22
constexpr uint8_t OLED_DEFAULT_ADDR = 0x3C;
constexpr uint8_t OLED_ALT_ADDR = 0x3D;

// MAX30102 configuration (I2C1 / Wire1)
constexpr int MAX_SDA_PIN = 23; // D23
constexpr int MAX_SCL_PIN = 4;  // D4
constexpr uint32_t FINGER_IR_THRESHOLD = 50000;
constexpr uint8_t SLIDE_STEP = 25;

// Polling & output intervals (ms)
constexpr unsigned long DHT_INTERVAL_MS = 2000;
constexpr unsigned long MPU_INTERVAL_MS = 25;
constexpr unsigned long DISPLAY_INTERVAL_MS = 250;
constexpr unsigned long SERIAL_INTERVAL_MS = 1000;

DHT dht(DHT_PIN, DHT_TYPE);
U8G2_SSD1306_128X64_NONAME_F_SW_I2C display(
    U8G2_R0, OLED_SCL_PIN, OLED_SDA_PIN, U8X8_PIN_NONE);
MAX30105 particleSensor;

// Device readiness and detected I2C addresses
bool oledReady = false;
uint8_t oledAddr = OLED_DEFAULT_ADDR;

bool mpuReady = false;
bool mpuValid = false;
uint8_t mpuAddr = MPU_DEFAULT_ADDR;

bool max30102Ready = false;
bool possibleFall = false;

// DHT22 state
float temperatureC = NAN;
float humidityPct = NAN;
bool dhtValid = false;

// MPU6050 state
float accelX = 0.0f;
float accelY = 0.0f;
float accelZ = 0.0f;
float gyroX = 0.0f;
float gyroY = 0.0f;
float gyroZ = 0.0f;

// MAX30102 state
bool fingerDetected = false;
uint32_t latestRed = 0;
uint32_t latestIR = 0;

uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];
uint32_t pendingIR[SLIDE_STEP];
uint32_t pendingRed[SLIDE_STEP];
uint8_t sampleCount = 0;
uint8_t pendingCount = 0;

int32_t spo2 = 0;
int8_t spo2Valid = 0;
int32_t heartRate = 0;
int8_t hrValid = 0;

unsigned long lastDhtMs = 0;
unsigned long lastMpuMs = 0;
unsigned long lastDisplayMs = 0;
unsigned long lastSerialMs = 0;

void oledLineLow(uint8_t pin) {
  pinMode(pin, OUTPUT_OPEN_DRAIN);
  digitalWrite(pin, LOW);
}

void oledLineRelease(uint8_t pin) {
  pinMode(pin, INPUT_PULLUP);
}

bool oledResponds(uint8_t addr) {
  oledLineRelease(OLED_SDA_PIN);
  oledLineRelease(OLED_SCL_PIN);
  delayMicroseconds(5);
  oledLineLow(OLED_SDA_PIN);
  delayMicroseconds(5);
  oledLineLow(OLED_SCL_PIN);

  uint8_t value = static_cast<uint8_t>(addr << 1);
  for (uint8_t bit = 0; bit < 8; bit++) {
    if (value & 0x80) {
      oledLineRelease(OLED_SDA_PIN);
    } else {
      oledLineLow(OLED_SDA_PIN);
    }
    delayMicroseconds(5);
    oledLineRelease(OLED_SCL_PIN);
    delayMicroseconds(5);
    oledLineLow(OLED_SCL_PIN);
    value <<= 1;
  }

  oledLineRelease(OLED_SDA_PIN);
  delayMicroseconds(5);
  oledLineRelease(OLED_SCL_PIN);
  delayMicroseconds(5);
  const bool acknowledged = digitalRead(OLED_SDA_PIN) == LOW;
  oledLineLow(OLED_SCL_PIN);
  oledLineLow(OLED_SDA_PIN);
  delayMicroseconds(5);
  oledLineRelease(OLED_SCL_PIN);
  delayMicroseconds(5);
  oledLineRelease(OLED_SDA_PIN);
  return acknowledged;
}

bool initOled() {
  if (oledResponds(OLED_DEFAULT_ADDR)) {
    oledAddr = OLED_DEFAULT_ADDR;
  } else if (oledResponds(OLED_ALT_ADDR)) {
    oledAddr = OLED_ALT_ADDR;
  } else {
    Serial.println(F("SSD1306 not detected on software I2C pins D21/D22."));
    return false;
  }

  display.setI2CAddress(oledAddr << 1);
  if (!display.begin()) {
    Serial.println(F("SSD1306 initialization failed."));
    return false;
  }

  display.setFont(u8g2_font_5x8_tf);
  display.clearBuffer();
  display.drawStr(0, 8, "AI Health Monitor");
  display.drawStr(0, 18, "Initializing...");
  display.sendBuffer();

  Serial.print(F("SSD1306 initialized at 0x"));
  Serial.println(oledAddr, HEX);
  return true;
}

uint8_t writeMpuRegister(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true);
}

bool readMpuRegister(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  if (Wire.requestFrom(addr, static_cast<uint8_t>(1)) != 1 || Wire.available() < 1) {
    return false;
  }
  val = static_cast<uint8_t>(Wire.read());
  return true;
}

bool tryWakeMpu(uint8_t addr, uint8_t &lastStatus) {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    lastStatus = writeMpuRegister(addr, MPU_REG_PWR_MGMT_1, 0x00);
    if (lastStatus == 0) {
      return true;
    }
    delay(20);
  }
  return false;
}

bool initMpu() {
  if (!Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN)) {
    Serial.println(F("Wire (MPU6050 I2C) init failed."));
    return false;
  }

  // Wake MPU6050 directly without strict WHO_AM_I == 0x68 filtering so compatible clones work
  uint8_t status = 0;
  if (tryWakeMpu(MPU_DEFAULT_ADDR, status)) {
    mpuAddr = MPU_DEFAULT_ADDR;
  } else if (tryWakeMpu(MPU_ALT_ADDR, status)) {
    mpuAddr = MPU_ALT_ADDR;
  } else {
    Serial.print(F("MPU6050 not found on D18/D19 (I2C status="));
    Serial.print(status);
    Serial.println(F(")."));
    return false;
  }

  // Configure +/-2g accel, +/-250 deg/s gyro, and 21 Hz DLPF
  writeMpuRegister(mpuAddr, MPU_REG_CONFIG, 0x04);
  writeMpuRegister(mpuAddr, MPU_REG_ACCEL_CONFIG, 0x00);
  writeMpuRegister(mpuAddr, MPU_REG_GYRO_CONFIG, 0x00);
  delay(20);

  uint8_t whoAmI = 0;
  Serial.print(F("MPU6050 initialized at 0x"));
  Serial.print(mpuAddr, HEX);
  if (readMpuRegister(mpuAddr, MPU_REG_WHO_AM_I, whoAmI)) {
    Serial.print(F(" (WHO_AM_I=0x"));
    Serial.print(whoAmI, HEX);
    Serial.print(F(")"));
  }
  Serial.println();
  return true;
}
bool initMax30102() {
  if (!Wire1.begin(MAX_SDA_PIN, MAX_SCL_PIN)) {
    Serial.println(F("Wire1 (MAX30102 I2C) init failed!"));
    return false;
  }
  Wire1.setClock(400000);

  bool found = particleSensor.begin(Wire1, I2C_SPEED_FAST);
  if (!found) {
    found = particleSensor.begin(Wire1, I2C_SPEED_STANDARD);
  }
  if (!found) {
    Serial.println(F("MAX30102 not found! Check SDA=D23, SCL=D4, and power."));
    return false;
  }

  // 100 Hz sample rate with 4x averaging = 25 sps (matches spo2_algorithm FreqS = 25)
  // ledMode = 2 enables Red + IR LEDs (MAX30102 has no green LED)
  byte ledBrightness = 60;
  byte sampleAverage = 4;
  byte ledMode = 2;
  int sampleRate = 100;
  int pulseWidth = 411;
  int adcRange = 4096;
  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);

  Serial.println(F("MAX30102 initialized on D23/D4."));
  return true;
}

// --- Sensor reading updates ---

void resetMax30102Metrics() {
  fingerDetected = false;
  sampleCount = 0;
  pendingCount = 0;
  spo2 = 0;
  spo2Valid = 0;
  heartRate = 0;
  hrValid = 0;
}

void readDht() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (isnan(h) || isnan(t)) {
    dhtValid = false;
    return;
  }

  humidityPct = h;
  temperatureC = t;
  dhtValid = true;
}

void readMpu() {
  if (!mpuReady) {
    mpuValid = false;
    return;
  }

  Wire.beginTransmission(mpuAddr);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  if (Wire.requestFrom(mpuAddr, static_cast<uint8_t>(14)) != 14 || Wire.available() < 14) {
    mpuValid = false;
    return;
  }

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }

  const int16_t rawAx = static_cast<int16_t>((buf[0] << 8) | buf[1]);
  const int16_t rawAy = static_cast<int16_t>((buf[2] << 8) | buf[3]);
  const int16_t rawAz = static_cast<int16_t>((buf[4] << 8) | buf[5]);
  const int16_t rawGx = static_cast<int16_t>((buf[8] << 8) | buf[9]);
  const int16_t rawGy = static_cast<int16_t>((buf[10] << 8) | buf[11]);
  const int16_t rawGz = static_cast<int16_t>((buf[12] << 8) | buf[13]);

  accelX = (rawAx / ACCEL_SCALE_2G) * GRAVITY_MPS2;
  accelY = (rawAy / ACCEL_SCALE_2G) * GRAVITY_MPS2;
  accelZ = (rawAz / ACCEL_SCALE_2G) * GRAVITY_MPS2;

  gyroX = (rawGx / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;
  gyroY = (rawGy / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;
  gyroZ = (rawGz / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;
  mpuValid = true;
}
void updateMax30102() {
  if (!max30102Ready) {
    return;
  }

  particleSensor.check();
  while (particleSensor.available()) {
    latestRed = particleSensor.getFIFORed();
    latestIR = particleSensor.getFIFOIR();
    particleSensor.nextSample();

    if (latestIR < FINGER_IR_THRESHOLD) {
      resetMax30102Metrics();
      continue;
    }

    fingerDetected = true;

    if (sampleCount < BUFFER_SIZE) {
      redBuffer[sampleCount] = latestRed;
      irBuffer[sampleCount] = latestIR;
      sampleCount++;

      if (sampleCount == BUFFER_SIZE) {
        maxim_heart_rate_and_oxygen_saturation(
            irBuffer, BUFFER_SIZE, redBuffer, &spo2, &spo2Valid, &heartRate, &hrValid);
        pendingCount = 0;
      }
    } else {
      pendingRed[pendingCount] = latestRed;
      pendingIR[pendingCount] = latestIR;
      pendingCount++;

      if (pendingCount >= SLIDE_STEP) {
        for (uint8_t i = SLIDE_STEP; i < BUFFER_SIZE; i++) {
          redBuffer[i - SLIDE_STEP] = redBuffer[i];
          irBuffer[i - SLIDE_STEP] = irBuffer[i];
        }
        for (uint8_t i = 0; i < SLIDE_STEP; i++) {
          redBuffer[BUFFER_SIZE - SLIDE_STEP + i] = pendingRed[i];
          irBuffer[BUFFER_SIZE - SLIDE_STEP + i] = pendingIR[i];
        }
        pendingCount = 0;

        maxim_heart_rate_and_oxygen_saturation(
            irBuffer, BUFFER_SIZE, redBuffer, &spo2, &spo2Valid, &heartRate, &hrValid);
      }
    }
  }
}

bool isValidHeartRate() {
  return hrValid == 1 && heartRate >= 30 && heartRate <= 220;
}

bool isValidSpo2() {
  return spo2Valid == 1 && spo2 >= 50 && spo2 <= 100;
}

// --- Display & Serial reporting ---

void updateDisplay() {
  if (!oledReady) {
    return;
  }

  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_5x8_tf);

  snprintf(line, sizeof(line), "%s",
           PulseBLE::connected.load() ? "AI Health Monitor  BLE" : "AI Health Monitor");
  display.drawStr(0, 8, line);

  if (dhtValid) {
    snprintf(line, sizeof(line), "T %.1fC  H %.1f%%", temperatureC, humidityPct);
  } else {
    snprintf(line, sizeof(line), "DHT22: read error");
  }
  display.drawStr(0, 18, line);

  if (!max30102Ready) {
    snprintf(line, sizeof(line), "MAX30102: not found");
  } else if (!fingerDetected) {
    snprintf(line, sizeof(line), "Pulse: place finger");
  } else if (sampleCount < BUFFER_SIZE) {
    snprintf(line, sizeof(line), "Pulse: sampling %u%%",
             static_cast<unsigned>((sampleCount * 100U) / BUFFER_SIZE));
  } else {
    snprintf(line, sizeof(line), "HR %ld  SpO2 %ld%%",
             isValidHeartRate() ? static_cast<long>(heartRate) : -1L,
             isValidSpo2() ? static_cast<long>(spo2) : -1L);
  }
  display.drawStr(0, 28, line);

  if (mpuReady && mpuValid) {
    snprintf(line, sizeof(line), "A %.1f %.1f %.1f", accelX, accelY, accelZ);
  } else {
    snprintf(line, sizeof(line), "MPU6050: unavailable");
  }
  display.drawStr(0, 38, line);

  if (mpuReady && mpuValid) {
    snprintf(line, sizeof(line), "G %.2f %.2f %.2f", gyroX, gyroY, gyroZ);
  } else {
    line[0] = '\0';
  }
  display.drawStr(0, 48, line);
  display.drawStr(0, 58, possibleFall ? "Possible fall detected" : "Fall check active");
  display.sendBuffer();
}
void printSerial() {
  if (dhtValid) {
    Serial.print(F("Temp: "));
    Serial.print(temperatureC, 1);
    Serial.print(F("C | Hum: "));
    Serial.print(humidityPct, 1);
    Serial.print(F("%"));
  } else {
    Serial.print(F("DHT22: Err"));
  }

  Serial.print(F(" | "));

  if (!mpuReady) {
    Serial.print(F("MPU: Not found"));
  } else if (!mpuValid) {
    Serial.print(F("MPU: Err"));
  } else {
    Serial.print(F("Acc: "));
    Serial.print(accelX, 2);
    Serial.print(F(","));
    Serial.print(accelY, 2);
    Serial.print(F(","));
    Serial.print(accelZ, 2);
    Serial.print(F(" | Gyr: "));
    Serial.print(gyroX, 2);
    Serial.print(F(","));
    Serial.print(gyroY, 2);
    Serial.print(F(","));
    Serial.print(gyroZ, 2);
  }

  Serial.print(F(" | "));

  if (!max30102Ready) {
    Serial.println(F("MAX30102: Not found"));
    return;
  }

  Serial.print(F("IR: "));
  Serial.print(latestIR);
  Serial.print(F(" Red: "));
  Serial.print(latestRed);

  if (!fingerDetected) {
    Serial.println(F(" | No finger"));
  } else if (sampleCount < BUFFER_SIZE) {
    Serial.print(F(" | Meas ("));
    Serial.print(sampleCount);
    Serial.print(F("/"));
    Serial.print(BUFFER_SIZE);
    Serial.println(F(")"));
  } else {
    Serial.print(F(" | HR: "));
    if (isValidHeartRate()) {
      Serial.print(heartRate);
      Serial.print(F(" BPM"));
    } else {
      Serial.print(F("--"));
    }

    Serial.print(F(" | SpO2: "));
    if (isValidSpo2()) {
      Serial.print(spo2);
      Serial.println(F("%"));
    } else {
      Serial.println(F("--"));
    }
  }
}

// Classroom motion heuristic, not a validated fall detector.
// Look for low acceleration, an impact, then a stable vector near 1 g.
bool motionEvent(unsigned long now) {
  static unsigned long previous=0, started=0, quiet=0, triggered=0;
  static int phase=0;
  static float x=0,y=0,z=0;
  if (!mpuValid || now-previous>200) phase=0;
  previous=now;
  if (!mpuValid) return false;
  const float g=sqrtf(accelX*accelX+accelY*accelY+accelZ*accelZ)/GRAVITY_MPS2;
  const float change=fabsf(accelX-x)+fabsf(accelY-y)+fabsf(accelZ-z);
  x=accelX; y=accelY; z=accelZ;
  switch(phase) {
    case 0: if(g<0.55f){ started=now; phase=1; } break;
    case 1:
      if(now-started>1000) phase=0;
      else if(g>1.75f){ started=quiet=now; phase=2; }
      break;
    case 2:
      if(now-started>4000) phase=0;
      else if(fabsf(g-1.0f)>0.18f || change>1.4f) quiet=now;
      else if(now-quiet>=1000){ triggered=now; phase=3; }
      break;
    case 3: if(now-triggered>=5000) phase=0; break;
  }
  return phase==3;
}
// Send seven dashboard channels without polling sensors again.
// PulseBLE encodes NAN as "unavailable" and restarts advertising after disconnect.
void updateBluetooth(unsigned long now) {
  static unsigned long lastBleMs = 0;
  if (now - lastBleMs < 250UL) return;
  lastBleMs = now;

  const bool pulseValid = max30102Ready && fingerDetected &&
                          sampleCount >= BUFFER_SIZE && isValidHeartRate();
  const bool oxygenValid = max30102Ready && fingerDetected &&
                           sampleCount >= BUFFER_SIZE && isValidSpo2();
  const uint8_t flags = (max30102Ready ? 1 : 0) |
                        (fingerDetected ? 2 : 0) |
                        (mpuReady ? 4 : 0) | (possibleFall ? 8 : 0) | 16; // bit 4: detector installed
  PulseBLE::send(dhtValid ? temperatureC : NAN,
                 dhtValid ? humidityPct : NAN,
                 pulseValid ? static_cast<float>(heartRate) : NAN,
                 mpuValid ? accelX : NAN,
                 mpuValid ? accelY : NAN,
                 mpuValid ? accelZ : NAN,
                 oxygenValid ? static_cast<float>(spo2) : NAN, flags);
}

void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(SERIAL_BAUD);
  delay(1000); // Allow ESP32 boot text and all sensors to stabilize
  Serial.println();
  Serial.println(F("Starting AI Health Monitor..."));

  PulseBLE::begin();
  dht.begin();
  oledReady = initOled();
  mpuReady = initMpu();
  max30102Ready = initMax30102();

  readDht();
  readMpu();
  updateMax30102();

  unsigned long now = millis();
  lastDhtMs = now;
  lastMpuMs = now;
  lastDisplayMs = now;
  lastSerialMs = now;

  updateDisplay();
  printSerial();
}

void loop() {
  updateMax30102();

  unsigned long now = millis();

  if (now - lastDhtMs >= DHT_INTERVAL_MS) {
    lastDhtMs = now;
    readDht();
  }

  if (now - lastMpuMs >= MPU_INTERVAL_MS) {
    lastMpuMs = now;
    readMpu();
    possibleFall = motionEvent(now);
  }

  updateBluetooth(now);

  if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    updateDisplay();
  }

  if (now - lastSerialMs >= SERIAL_INTERVAL_MS) {
    lastSerialMs = now;
    printSerial();
  }
}
