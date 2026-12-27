#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <MAX30105.h> // SparkFun uses this class for MAX30102 too
#include <heartRate.h>
#include "PulseBLE.h"

DHT dht(15,DHT22);
Adafruit_SSD1306 display(128,64,&Wire,-1);
Adafruit_MPU6050 imu;
MAX30105 optical;
bool oledOK=false, imuOK=false, opticalOK=false, finger=false;
float tempC=NAN, humidity=NAN, bpm=NAN, ax=NAN, ay=NAN, az=NAN;
uint32_t lastBeat=0, lastSample=0, ir=0;
constexpr uint32_t CONTACT_IR=20000; // Tune for your breakout and finger position

bool responds(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission()==0;
}

void clearPulse(){
  finger=false;
  bpm=NAN;
  lastBeat=0;
}

void pollPulse(){
  if(!opticalOK) return;
  optical.check();
  while(optical.available()){
    ir=optical.getFIFOIR();
    optical.nextSample();
    uint32_t now=millis();
    lastSample=now;
    bool beat=checkForBeat(ir);
    if(ir<CONTACT_IR){clearPulse(); continue;}
    finger=true;
    if(beat){
      uint32_t dt=now-lastBeat;
      if(lastBeat && dt<250) continue;
      if(lastBeat && dt<=2000){
        float rate=60000.f/dt;
        bpm=isfinite(bpm) ? 0.7f*bpm+0.3f*rate : rate;
      }else bpm=NAN;
      lastBeat=now;
    }
  }
  if(millis()-lastSample>500) clearPulse();
  if(millis()-lastBeat>2500) {bpm=NAN; lastBeat=0;}
}

void screen(){
  if(!oledOK) return;
  display.clearDisplay();
  display.setCursor(0,0);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.println(PulseBLE::connected.load() ? "ApolloPulse   linked" : "ApolloPulse   ready");
  display.println();
  if(isfinite(tempC) && isfinite(humidity)) display.printf("%.1f C   %.1f %%\n",tempC,humidity);
  else display.println("DHT22 waiting/error");
  if(isfinite(bpm)) display.printf("Pulse %.0f BPM\n",bpm);
  else display.println(!opticalOK ? "MAX30102 missing" : finger ? "Measuring pulse..." : "Place fingertip");
  if(isfinite(ax)) display.printf("Accel m/s^2\nX%6.2f Y%6.2f\nZ%6.2f",ax,ay,az);
  else display.println("MPU6050 unavailable");
  display.display();
}

void setup(){
  Serial.begin(9600);
  dht.begin();
  Wire.begin(21,22);
  Wire.setClock(400000);
  uint8_t addr=responds(0x3C)?0x3C:0x3D;
  oledOK=responds(addr) && display.begin(SSD1306_SWITCHCAPVCC,addr,true,false);
  imuOK=imu.begin(responds(0x68)?0x68:0x69,&Wire);
  if(imuOK) imu.setAccelerometerRange(MPU6050_RANGE_8_G);
  PulseBLE::begin();
  opticalOK=optical.begin(Wire,I2C_SPEED_FAST);
  if(opticalOK) optical.setup(0x1F,2,2,100,411,4096); // red + IR, 50 FIFO samples/s
  Wire.setClock(400000);
  Serial.printf("OLED=%d MPU6050=%d MAX30102=%d (1=found)\n",oledOK,imuOK,opticalOK);
  screen();
}

void loop(){
  static uint32_t climate=0, report=0, refresh=0;
  pollPulse();
  uint32_t now=millis();
  if(now-climate>=2100){
    climate=now;
    humidity=dht.readHumidity();
    tempC=dht.readTemperature();
  }
  if(now-report>=250){
    report=now;
    sensors_event_t a,g,t;
    if(imuOK && imu.getEvent(&a,&g,&t)){
      ax=a.acceleration.x; ay=a.acceleration.y; az=a.acceleration.z;
    }else ax=ay=az=NAN;
    uint8_t status=(opticalOK?1:0)|(finger?2:0)|(imuOK?4:0);
    PulseBLE::send(tempC,humidity,bpm,ax,ay,az,status);
  }
  if(now-refresh>=1000){
    refresh=now;
    Serial.printf("C %.1f RH %.1f BPM %.1f IR %lu Accel %.2f %.2f %.2f\n",
      tempC,humidity,bpm,(unsigned long)ir,ax,ay,az);
    pollPulse();
    screen();
  }
  delay(1);
}
