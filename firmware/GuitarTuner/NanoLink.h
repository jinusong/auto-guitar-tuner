#pragma once
#include <ArduinoBLE.h>

BLEService service(TUNER_UUID("0000"));
BLECharacteristic commandValue(TUNER_UUID("0001"), BLEWrite, 6, true);
BLECharacteristic statusValue(TUNER_UUID("0002"), BLERead | BLENotify, 14, true);
BLECharacteristic environmentValue(TUNER_UUID("0003"), BLERead | BLENotify, 5, true);

BLECharacteristic journalValue(TUNER_UUID("0004"), BLERead, 95);

bool beginLink() {
  if (!BLE.begin()) return false;
  BLE.setLocalName("SSU Guitar Tuner");
  BLE.setAdvertisedService(service);
  service.addCharacteristic(commandValue);
  service.addCharacteristic(statusValue);
  service.addCharacteristic(environmentValue);
  service.addCharacteristic(journalValue);
  BLE.addService(service);
  return true;
}

void advertiseLink() { BLE.advertise(); }
bool linkConnected() { BLE.poll(); return BLE.connected(); }
bool takeLinkLoss() { return false; } // ArduinoBLE reports the connection in poll().
int nextCommand(uint8_t* data) {
  return commandValue.written() ? commandValue.readValue(data, 6) : -1;
}
void sendStatus(uint8_t* data, size_t size) { statusValue.writeValue(data, size); }
void sendEnvironment(uint8_t* data, size_t size) { environmentValue.writeValue(data, size); }

uint32_t journalBootId() {
  NRF_RNG->EVENTS_VALRDY = 0;
  NRF_RNG->TASKS_START = 1;
  uint32_t id = 0;
  for (int i = 0; i < 4; i++) {
    const uint32_t started = micros();
    while (!NRF_RNG->EVENTS_VALRDY) {
      if (micros() - started >= 20000) {
        NRF_RNG->TASKS_STOP = 1;
        return id ^ micros() ^ NRF_FICR->DEVICEID[0];
      }
    }
    id = (id << 8) | NRF_RNG->VALUE;
    NRF_RNG->EVENTS_VALRDY = 0;
  }
  NRF_RNG->TASKS_STOP = 1;
  return id;
}
void sendJournal(uint8_t* data, size_t size) { journalValue.writeValue(data, size); }
