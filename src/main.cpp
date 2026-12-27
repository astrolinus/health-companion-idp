#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>

// Serial monitor configuration
constexpr uint32_t SERIAL_BAUD = 9600;

// DHT22 configuration
constexpr uint8_t DHT_PIN = 15; // D15
constexpr uint8_t DHT_TYPE = DHT22;

// MPU6050 configuration (I2C1 / Wire1)
constexpr int MPU_SDA_PIN = 18; // D18
constexpr int MPU_SCL_PIN = 19; // D19
constexpr uint8_t MPU_DEFAULT_ADDR = 0x68;
constexpr uint8_t MPU_ALT_ADDR = 0x69;

// MPU6050 register addresses & scale factors (+/-2g, +/-250 deg/s)
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;
constexpr float ACCEL_SCALE_2G = 16384.0f;
constexpr float GYRO_SCALE_250DPS = 131.0f;
constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr float DEG_TO_RAD_F = PI / 180.0f;

// SSD1306 OLED configuration (I2C0 / Wire)
constexpr int OLED_SDA_PIN = 21; // D21
constexpr int OLED_SCL_PIN = 22; // D22
constexpr uint8_t SCREEN_WIDTH = 128;
constexpr uint8_t SCREEN_HEIGHT = 64;
constexpr int8_t OLED_RESET_PIN = -1;
constexpr uint8_t OLED_DEFAULT_ADDR = 0x3C;
constexpr uint8_t OLED_ALT_ADDR = 0x3D;

// Polling & output intervals (ms)
constexpr unsigned long DHT_INTERVAL_MS = 2000;
constexpr unsigned long MPU_INTERVAL_MS = 250;
constexpr unsigned long DISPLAY_INTERVAL_MS = 250;
constexpr unsigned long SERIAL_INTERVAL_MS = 1000;

DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET_PIN);

// Device readiness and detected I2C addresses
bool oledReady = false;
uint8_t oledAddr = OLED_DEFAULT_ADDR;

bool mpuReady = false;
bool mpuValid = false;
uint8_t mpuAddr = MPU_DEFAULT_ADDR;

// Latest sensor readings
float temperatureC = NAN;
float humidityPct = NAN;
bool dhtValid = false;

float accelX = 0.0f;
float accelY = 0.0f;
float accelZ = 0.0f;
float gyroX = 0.0f;
float gyroY = 0.0f;
float gyroZ = 0.0f;

unsigned long lastDhtMs = 0;
unsigned long lastMpuMs = 0;
unsigned long lastDisplayMs = 0;
unsigned long lastSerialMs = 0;

bool i2cDevicePresent(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return bus.endTransmission() == 0;
}

uint8_t writeMpuRegister(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission(true);
}

bool readMpuRegister(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  Wire1.endTransmission(false);
  if (Wire1.requestFrom(addr, static_cast<size_t>(1)) != 1 || Wire1.available() < 1) {
    return false;
  }
  val = static_cast<uint8_t>(Wire1.read());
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

bool initOled() {
  if (!Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN)) {
    Serial.println(F("Wire (OLED I2C) init failed!"));
    return false;
  }

  if (i2cDevicePresent(Wire, OLED_DEFAULT_ADDR)) {
    oledAddr = OLED_DEFAULT_ADDR;
  } else if (i2cDevicePresent(Wire, OLED_ALT_ADDR)) {
    oledAddr = OLED_ALT_ADDR;
  } else {
    Serial.println(F("SSD1306 not detected at 0x3C or 0x3D (check D21/D22)."));
    return false;
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, oledAddr, true, false)) {
    Serial.println(F("SSD1306 allocation/init failed!"));
    return false;
  }

  display.cp437(true);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("DHT22 + MPU6050"));
  display.println(F("Initializing..."));
  display.display();

  Serial.print(F("SSD1306 initialized at 0x"));
  Serial.println(oledAddr, HEX);
  return true;
}

bool initMpu() {
  if (!Wire1.begin(MPU_SDA_PIN, MPU_SCL_PIN)) {
    Serial.println(F("Wire1 (MPU6050 I2C) init failed!"));
    return false;
  }

  uint8_t status = 0;
  if (tryWakeMpu(MPU_DEFAULT_ADDR, status)) {
    mpuAddr = MPU_DEFAULT_ADDR;
  } else if (tryWakeMpu(MPU_ALT_ADDR, status)) {
    mpuAddr = MPU_ALT_ADDR;
  } else {
    Serial.print(F("MPU6050 not found! Check SDA=D18, SCL=D19, and power. Status="));
    Serial.println(status);
    return false;
  }

  // Configure +/-2g accelerometer and +/-250 deg/s gyroscope full-scale ranges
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

  Wire1.beginTransmission(mpuAddr);
  Wire1.write(MPU_REG_ACCEL_XOUT_H);
  Wire1.endTransmission(false);

  size_t received = Wire1.requestFrom(mpuAddr, static_cast<size_t>(14));
  if (received != 14 || Wire1.available() < 14) {
    mpuValid = false;
    return;
  }

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) {
    buf[i] = static_cast<uint8_t>(Wire1.read());
  }

  int16_t rawAx = static_cast<int16_t>((buf[0] << 8) | buf[1]);
  int16_t rawAy = static_cast<int16_t>((buf[2] << 8) | buf[3]);
  int16_t rawAz = static_cast<int16_t>((buf[4] << 8) | buf[5]);
  // buf[6..7] hold internal temperature; DHT22 provides ambient temperature
  int16_t rawGx = static_cast<int16_t>((buf[8] << 8) | buf[9]);
  int16_t rawGy = static_cast<int16_t>((buf[10] << 8) | buf[11]);
  int16_t rawGz = static_cast<int16_t>((buf[12] << 8) | buf[13]);

  accelX = (rawAx / ACCEL_SCALE_2G) * GRAVITY_MPS2;
  accelY = (rawAy / ACCEL_SCALE_2G) * GRAVITY_MPS2;
  accelZ = (rawAz / ACCEL_SCALE_2G) * GRAVITY_MPS2;

  gyroX = (rawGx / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;
  gyroY = (rawGy / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;
  gyroZ = (rawGz / GYRO_SCALE_250DPS) * DEG_TO_RAD_F;

  mpuValid = true;
}

void updateDisplay() {
  if (!oledReady) {
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // Header
  display.setCursor(0, 0);
  display.println(F("DHT22 + MPU6050"));
  display.drawFastHLine(0, 9, SCREEN_WIDTH, SSD1306_WHITE);

  // DHT22 section
  display.setCursor(0, 11);
  if (dhtValid) {
    display.print(F("Temp: "));
    display.print(temperatureC, 1);
    display.print(F(" "));
    display.write(248); // CP437 degree symbol
    display.println(F("C"));
  } else {
    display.println(F("Temp: Read Err"));
  }

  display.setCursor(0, 20);
  if (dhtValid) {
    display.print(F("Hum : "));
    display.print(humidityPct, 1);
    display.println(F(" %"));
  } else {
    display.println(F("Hum : Read Err"));
  }

  display.drawFastHLine(0, 29, SCREEN_WIDTH, SSD1306_WHITE);

  // MPU6050 section
  if (!mpuReady) {
    display.setCursor(0, 33);
    display.println(F("MPU6050: Not Found"));
    display.setCursor(0, 43);
    display.println(F("Check D18/D19"));
  } else if (!mpuValid) {
    display.setCursor(0, 33);
    display.println(F("MPU6050: Read Err"));
    display.setCursor(0, 43);
    display.println(F("Check D18/D19"));
  } else {
    char lineBuf[24];

    display.setCursor(0, 32);
    display.println(F("Acc(m/s2):"));
    snprintf(lineBuf, sizeof(lineBuf), "%.1f, %.1f, %.1f", accelX, accelY, accelZ);
    display.setCursor(0, 41);
    display.println(lineBuf);

    display.setCursor(0, 49);
    display.println(F("Gyr(rad/s):"));
    snprintf(lineBuf, sizeof(lineBuf), "%.2f, %.2f, %.2f", gyroX, gyroY, gyroZ);
    display.setCursor(0, 57);
    display.println(lineBuf);
  }

  display.display();
}

void printSerial() {
  if (dhtValid) {
    Serial.print(F("Temp: "));
    Serial.print(temperatureC, 1);
    Serial.print(F(" C | Hum: "));
    Serial.print(humidityPct, 1);
    Serial.print(F(" %"));
  } else {
    Serial.print(F("DHT22: Read failed"));
  }

  Serial.print(F(" | "));

  if (!mpuReady) {
    Serial.println(F("MPU6050: Not found"));
    return;
  }

  if (!mpuValid) {
    Serial.println(F("MPU6050: Read failed"));
    return;
  }

  Serial.print(F("Acc[m/s2]: "));
  Serial.print(accelX, 2);
  Serial.print(F(", "));
  Serial.print(accelY, 2);
  Serial.print(F(", "));
  Serial.print(accelZ, 2);

  Serial.print(F(" | Gyro[rad/s]: "));
  Serial.print(gyroX, 2);
  Serial.print(F(", "));
  Serial.print(gyroY, 2);
  Serial.print(F(", "));
  Serial.println(gyroZ, 2);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000); // Allow ESP32 boot text, MPU6050, and DHT22 to stabilize
  Serial.println();
  Serial.println(F("Starting DHT22 + MPU6050 + SSD1306 Monitor..."));

  dht.begin();
  oledReady = initOled();
  mpuReady = initMpu();

  readDht();
  readMpu();

  unsigned long now = millis();
  lastDhtMs = now;
  lastMpuMs = now;
  lastDisplayMs = now;
  lastSerialMs = now;

  updateDisplay();
  printSerial();
}

void loop() {
  unsigned long now = millis();

  if (now - lastDhtMs >= DHT_INTERVAL_MS) {
    lastDhtMs = now;
    readDht();
  }

  if (now - lastMpuMs >= MPU_INTERVAL_MS) {
    lastMpuMs = now;
    readMpu();
  }

  if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    updateDisplay();
  }

  if (now - lastSerialMs >= SERIAL_INTERVAL_MS) {
    lastSerialMs = now;
    printSerial();
  }
}
