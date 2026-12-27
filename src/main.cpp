#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>

// DHT22 configuration
#define DHTPIN 15
#define DHTTYPE DHT22

// SSD1306 OLED configuration (I2C)
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C // Use 0x3D if your display does not respond at 0x3C
#define OLED_SDA 21
#define OLED_SCL 22

DHT dht(DHTPIN, DHTTYPE);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void setup() {
  Serial.begin(115200);
  dht.begin();

  Wire.begin(OLED_SDA, OLED_SCL);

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
  display.println(F("DHT22 + SSD1306"));
  display.println(F("Initializing..."));
  display.display();
}

void loop() {
  delay(2000);

  float humidity = dht.readHumidity();
  float temperature = dht.readTemperature();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Header
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("DHT22 Monitor"));
  display.drawFastHLine(0, 9, SCREEN_WIDTH, SSD1306_WHITE);

  if (isnan(humidity) || isnan(temperature)) {
    Serial.println(F("Failed to read from DHT22 sensor!"));
    display.setCursor(0, 22);
    display.println(F("Sensor read failed!"));
    display.setCursor(0, 36);
    display.println(F("Check DHT22 wiring."));
    display.display();
    return;
  }

  // Serial output
  Serial.print(F("Humidity: "));
  Serial.print(humidity, 1);
  Serial.print(F("%  Temperature: "));
  Serial.print(temperature, 1);
  Serial.println(F(" C"));

  // Temperature (y = 13..37)
  display.setTextSize(1);
  display.setCursor(0, 13);
  display.println(F("Temperature"));
  display.setTextSize(2);
  display.setCursor(0, 22);
  display.print(temperature, 1);
  display.print(F(" "));
  display.write(248); // CP437 degree symbol
  display.print(F("C"));

  // Humidity (y = 39..63)
  display.setTextSize(1);
  display.setCursor(0, 39);
  display.println(F("Humidity"));
  display.setTextSize(2);
  display.setCursor(0, 48);
  display.print(humidity, 1);
  display.println(F(" %"));

  display.display();
}