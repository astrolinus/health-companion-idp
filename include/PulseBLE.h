#pragma once
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <atomic>

namespace PulseBLE {
static const char serviceId[] = "b6247020-75ef-48ae-a377-1b47cf1051e0";
static const char dataId[] = "b6247021-75ef-48ae-a377-1b47cf1051e0";
static BLECharacteristic *out;
static std::atomic<bool> connected(false), restart(false);
class Events : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { connected = true; }
  void onDisconnect(BLEServer*) override { connected = false; restart = true; }
};
inline void begin() {
  BLEDevice::init("ApolloPulse");
  auto server = BLEDevice::createServer();
  server->setCallbacks(new Events());
  auto service = server->createService(serviceId);
  out = service->createCharacteristic(dataId, BLECharacteristic::PROPERTY_NOTIFY);
  out->addDescriptor(new BLE2902());
  service->start();
  auto ad = BLEDevice::getAdvertising();
  ad->addServiceUUID(serviceId);
  ad->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("ApolloPulse BLE ready");
}
// V3: 'A', version, status, sequence, seven signed little-endian values.
// Temp, RH and BPM x10, acceleration XYZ x100, SpO2 in whole percent.
inline void send(float t, float h, float bpm, float x, float y, float z, float oxygen, uint8_t status) {
  if (restart.exchange(false)) BLEDevice::startAdvertising();
  if (!connected) return;
  static uint8_t sequence = 0;
  uint8_t packet[18] = {'A', 3, status, sequence++};
  float values[] = {t,h,bpm,x,y,z,oxygen};
  for (int i=0;i<7;++i) {
    float v = values[i] * (i<3 ? 10.f : i<6 ? 100.f : 1.f);
    int16_t s = isfinite(v) && fabsf(v)<=32767 ? (int16_t)lroundf(v) : INT16_MIN;
    packet[4+2*i] = (uint8_t)s;
    packet[5+2*i] = (uint8_t)((uint16_t)s >> 8);
  }
  out->setValue(packet, sizeof(packet));
  out->notify();
}
}
