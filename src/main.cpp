#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <MAX30105.h> // SparkFun uses this class for MAX30102 too
#include <heartRate.h>
#include "PulseBLE.h"

DHT dht(15,DHT22);
U8G2_SSD1306_128X64_NONAME_F_SW_I2C display(U8G2_R0,22,21,U8X8_PIN_NONE);
Adafruit_MPU6050 imu;
MAX30105 optical;
bool oledOK=false, imuOK=false, opticalOK=false, finger=false;
float tempC=NAN, humidity=NAN, bpm=NAN, ax=NAN, ay=NAN, az=NAN;
uint32_t lastBeat=0, lastSample=0, ir=0;
constexpr uint32_t CONTACT_IR=20000; // Tune for your breakout and finger position

void oledLineLow(uint8_t pin) {
  pinMode(pin,OUTPUT_OPEN_DRAIN);
  digitalWrite(pin,LOW);
}

void oledLineRelease(uint8_t pin) {
  pinMode(pin,INPUT_PULLUP);
}

bool oledResponds(uint8_t addr) {
  constexpr uint8_t SDA_PIN=21, SCL_PIN=22;
  oledLineRelease(SDA_PIN);
  oledLineRelease(SCL_PIN);
  delayMicroseconds(5);
  oledLineLow(SDA_PIN);
  delayMicroseconds(5);
  oledLineLow(SCL_PIN);

  uint8_t value=(addr<<1);
  for(uint8_t bit=0;bit<8;bit++){
    if(value&0x80) oledLineRelease(SDA_PIN);
    else oledLineLow(SDA_PIN);
    delayMicroseconds(5);
    oledLineRelease(SCL_PIN);
    delayMicroseconds(5);
    oledLineLow(SCL_PIN);
    value<<=1;
  }

  oledLineRelease(SDA_PIN);
  delayMicroseconds(5);
  oledLineRelease(SCL_PIN);
  delayMicroseconds(5);
  bool acknowledged=digitalRead(SDA_PIN)==LOW;
  oledLineLow(SCL_PIN);
  oledLineLow(SDA_PIN);
  delayMicroseconds(5);
  oledLineRelease(SCL_PIN);
  delayMicroseconds(5);
  oledLineRelease(SDA_PIN);
  return acknowledged;
}

bool responds(TwoWire &bus,uint8_t addr) {
  bus.beginTransmission(addr);
  return bus.endTransmission()==0;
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
  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_5x8_tf);
  display.drawStr(0,9,PulseBLE::connected.load() ? "ApolloPulse linked" : "ApolloPulse ready");
  if(isfinite(tempC) && isfinite(humidity)) snprintf(line,sizeof(line),"%.1f C  %.1f %%",tempC,humidity);
  else snprintf(line,sizeof(line),"DHT22 waiting/error");
  display.drawStr(0,19,line);
  if(isfinite(bpm)) snprintf(line,sizeof(line),"Pulse %.0f BPM",bpm);
  else snprintf(line,sizeof(line),"%s",!opticalOK ? "MAX30102 missing" : finger ? "Measuring pulse..." : "Place fingertip");
  display.drawStr(0,29,line);
  if(isfinite(ax)) snprintf(line,sizeof(line),"Accel X %5.2f",ax);
  else snprintf(line,sizeof(line),"MPU6050 unavailable");
  display.drawStr(0,39,line);
  if(isfinite(ay)) snprintf(line,sizeof(line),"Y %5.2f m/s^2",ay);
  else line[0]='\0';
  display.drawStr(0,49,line);
  if(isfinite(az)) snprintf(line,sizeof(line),"Z %5.2f m/s^2",az);
  else line[0]='\0';
  display.drawStr(0,59,line);
  display.sendBuffer();
}

void setup(){
  Serial.begin(9600);
  dht.begin();
  Wire.begin(18,19);
  Wire1.begin(23,4);
  Wire.setClock(400000);
  Wire1.setClock(400000);
  uint8_t oledAddr=oledResponds(0x3C)?0x3C:oledResponds(0x3D)?0x3D:0;
  oledOK=oledAddr!=0;
  if(oledOK){
    display.setI2CAddress(oledAddr<<1);
    display.begin();
  }
  imuOK=imu.begin(responds(Wire,0x68)?0x68:0x69,&Wire);
  if(imuOK) imu.setAccelerometerRange(MPU6050_RANGE_8_G);
  PulseBLE::begin();
  opticalOK=optical.begin(Wire1,I2C_SPEED_FAST);
  if(opticalOK) optical.setup(0x1F,2,2,100,411,4096); // red + IR, 50 FIFO samples/s
  Wire.setClock(400000);
  Wire1.setClock(400000);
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
