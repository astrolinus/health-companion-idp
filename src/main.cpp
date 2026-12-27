#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// Pin definitions
#define DHTPIN 15
#define DHTTYPE DHT22
#define I2C_SDA 21
#define I2C_SCL 22

// SSD1306 OLED configuration (I2C)
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C // Change to 0x3D if your OLED uses 0x3D

// Timing & MAX30102 constants
constexpr unsigned long DHT_INTERVAL_MS = 2000;
constexpr unsigned long UI_INTERVAL_MS = 500;
constexpr unsigned long SERIAL_INTERVAL_MS = 1000;
constexpr uint32_t FINGER_IR_THRESHOLD = 50000;
constexpr uint8_t SLIDE_STEP = 25;

DHT dht(DHTPIN, DHTTYPE);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET, 400000UL, 400000UL);
MAX30105 particleSensor;

// DHT22 state
float temperature = NAN;
float humidity = NAN;
bool dhtValid = false;

// MAX30102 state
bool max30102Ready = false;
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
unsigned long lastUiMs = 0;
unsigned long lastSerialMs = 0;

void resetMax30102Metrics() {
  fingerDetected = false;
  sampleCount = 0;
  pendingCount = 0;
  spo2 = 0;
  spo2Valid = 0;
  heartRate = 0;
  hrValid = 0;
}

void updateDhtReading() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) {
    dhtValid = false;
    return;
  }
  humidity = h;
  temperature = t;
  dhtValid = true;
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

void renderDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // Header
  display.setCursor(0, 0);
  display.println(F("AI Health Monitor"));
  display.drawFastHLine(0, 9, SCREEN_WIDTH, SSD1306_WHITE);

  // DHT22 section
  display.setCursor(0, 13);
  if (dhtValid) {
    display.print(F("Temp: "));
    display.print(temperature, 1);
    display.print(F(" "));
    display.write(248); // CP437 degree symbol
    display.println(F("C"));
  } else {
    display.println(F("Temp: Sensor Err"));
  }

  display.setCursor(0, 24);
  if (dhtValid) {
    display.print(F("Hum : "));
    display.print(humidity, 1);
    display.println(F(" %"));
  } else {
    display.println(F("Hum : Sensor Err"));
  }

  display.drawFastHLine(0, 35, SCREEN_WIDTH, SSD1306_WHITE);

  // MAX30102 section
  if (!max30102Ready) {
    display.setCursor(0, 39);
    display.println(F("MAX30102 Not Found"));
    display.setCursor(0, 50);
    display.println(F("Check SDA=21 SCL=22"));
  } else if (!fingerDetected) {
    display.setCursor(0, 39);
    display.println(F("HR  : -- BPM"));
    display.setCursor(0, 50);
    display.println(F("SpO2: Place finger"));
  } else if (sampleCount < BUFFER_SIZE) {
    uint8_t progress = (sampleCount * 100) / BUFFER_SIZE;
    display.setCursor(0, 39);
    display.println(F("HR  : Measuring..."));
    display.setCursor(0, 50);
    display.print(F("SpO2: "));
    display.print(progress);
    display.println(F("%"));
  } else {
    bool showHr = (hrValid == 1 && heartRate >= 30 && heartRate <= 220);
    bool showSpo2 = (spo2Valid == 1 && spo2 >= 50 && spo2 <= 100);

    display.setCursor(0, 39);
    display.print(F("HR  : "));
    if (showHr) {
      display.print(heartRate);
      display.println(F(" BPM"));
    } else {
      display.println(F("-- BPM"));
    }

    display.setCursor(0, 50);
    display.print(F("SpO2: "));
    if (showSpo2) {
      display.print(spo2);
      display.println(F(" %"));
    } else {
      display.println(F("-- %"));
    }
  }

  display.display();
}

void printSerialReport() {
  if (dhtValid) {
    Serial.print(F("Temp: "));
    Serial.print(temperature, 1);
    Serial.print(F(" C | Hum: "));
    Serial.print(humidity, 1);
    Serial.print(F(" %"));
  } else {
    Serial.print(F("DHT22: Read failed"));
  }

  Serial.print(F(" | "));

  if (!max30102Ready) {
    Serial.println(F("MAX30102: Not found"));
    return;
  }

  Serial.print(F("IR: "));
  Serial.print(latestIR);
  Serial.print(F(" | Red: "));
  Serial.print(latestRed);

  if (!fingerDetected) {
    Serial.println(F(" | No finger detected"));
  } else if (sampleCount < BUFFER_SIZE) {
    Serial.print(F(" | Measuring ("));
    Serial.print(sampleCount);
    Serial.print(F("/"));
    Serial.print(BUFFER_SIZE);
    Serial.println(F(")"));
  } else {
    Serial.print(F(" | HR: "));
    if (hrValid == 1 && heartRate >= 30 && heartRate <= 220) {
      Serial.print(heartRate);
      Serial.print(F(" BPM"));
    } else {
      Serial.print(F("--"));
    }

    Serial.print(F(" | SpO2: "));
    if (spo2Valid == 1 && spo2 >= 50 && spo2 <= 100) {
      Serial.print(spo2);
      Serial.println(F(" %"));
    } else {
      Serial.println(F("--"));
    }
  }
}

void setup() {
  Serial.begin(115200);
  dht.begin();

  Wire.begin(I2C_SDA, I2C_SCL);

  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS, true, false)) {
    Serial.println(F("SSD1306 allocation/init failed! Check wiring and I2C address."));
    while (true) {
      delay(1000);
    }
  }

  display.cp437(true);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("AI Health Monitor"));
  display.println(F("Initializing..."));
  display.display();

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println(F("MAX30102 not found! Check SDA=21, SCL=22, and power."));
    max30102Ready = false;
  } else {
    // 100 Hz sample rate with 4x averaging = 25 sps (matches spo2_algorithm FreqS = 25)
    // ledMode = 2 enables Red + IR LEDs (MAX30102 does not have a green LED)
    byte ledBrightness = 60;
    byte sampleAverage = 4;
    byte ledMode = 2;
    int sampleRate = 100;
    int pulseWidth = 411;
    int adcRange = 4096;
    particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
    max30102Ready = true;
    Serial.println(F("MAX30102 initialized. Place finger gently on the sensor."));
  }

  // Force initial DHT read on startup once 2s interval elapses (or immediately)
  updateDhtReading();
  lastDhtMs = millis();
  renderDisplay();
}

void loop() {
  updateMax30102();

  unsigned long now = millis();
  if (now - lastDhtMs >= DHT_INTERVAL_MS) {
    lastDhtMs = now;
    updateDhtReading();
  }

  if (now - lastUiMs >= UI_INTERVAL_MS) {
    lastUiMs = now;
    renderDisplay();
  }

  if (now - lastSerialMs >= SERIAL_INTERVAL_MS) {
    lastSerialMs = now;
    printSerialReport();
  }
}
