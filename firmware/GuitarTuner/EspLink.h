#pragma once
#include <atomic>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// The BLE task receives packets. Only the Arduino loop drives pins and updates state.
struct CommandPacket {
  uint8_t size;
  uint8_t bytes[6];
};

static QueueHandle_t commandQueue;
static std::atomic<bool> centralConnected{false};
static std::atomic<bool> disconnected{false};
static std::atomic<bool> queueOverflow{false};
static NimBLECharacteristic* journalValue;
static NimBLECharacteristic* statusValue;
static NimBLECharacteristic* environmentValue;

class LinkCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo&) override {
    centralConnected = true;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    centralConnected = false;
    disconnected = true;
    // The loop stops the motor and discards old commands before advertising again.
  }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) override {
    const auto value = characteristic->getValue();
    CommandPacket packet{};
    if (value.size() == sizeof(packet.bytes)) {
      packet.size = sizeof(packet.bytes);
      memcpy(packet.bytes, value.data(), packet.size);
    }
    if (!xQueueSend(commandQueue, &packet, 0)) queueOverflow = true;
  }
};

bool beginLink() {
  commandQueue = xQueueCreate(8, sizeof(CommandPacket));
  if (!commandQueue || !NimBLEDevice::init("SSU Guitar C3")) return false;
  auto* server = NimBLEDevice::createServer();
  static LinkCallbacks linkCallbacks;
  static CommandCallbacks commandCallbacks;
  server->setCallbacks(&linkCallbacks);
  auto* service = server->createService(TUNER_UUID("0000"));
  auto* command = service->createCharacteristic(TUNER_UUID("0001"), NIMBLE_PROPERTY::WRITE, 6);
  command->setCallbacks(&commandCallbacks);
  const auto readable = NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY;
  statusValue = service->createCharacteristic(TUNER_UUID("0002"), readable, 14);
  environmentValue = service->createCharacteristic(TUNER_UUID("0003"), readable, 5);
  journalValue = service->createCharacteristic(TUNER_UUID("0004"), NIMBLE_PROPERTY::READ, 95);
  service->start();
  auto* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(service->getUUID());
  advertising->enableScanResponse(true);
  advertising->setName("SSU Guitar C3");
  return true;
}

void advertiseLink() {
  xQueueReset(commandQueue);
  queueOverflow = false;
  NimBLEDevice::startAdvertising();
}

bool linkConnected() {
  delay(1); // Yield to the BLE and idle tasks on the single-core C3.
  return centralConnected.load();
}
bool takeLinkLoss() { return disconnected.exchange(false); }

int nextCommand(uint8_t* data) {
  if (queueOverflow.exchange(false)) {
    xQueueReset(commandQueue);
    return 0; // A lost command invalidates the sequence and stops the motor.
  }
  CommandPacket packet{};
  if (!xQueueReceive(commandQueue, &packet, 0)) return -1;
  memcpy(data, packet.bytes, packet.size);
  return packet.size;
}

void sendReading(NimBLECharacteristic* target, uint8_t* data, size_t size) {
  target->setValue(data, size);
  if (centralConnected) target->notify();
}
void sendStatus(uint8_t* data, size_t size) { sendReading(statusValue, data, size); }
void sendEnvironment(uint8_t* data, size_t size) { sendReading(environmentValue, data, size); }

uint32_t journalBootId() { return esp_random(); }
void sendJournal(uint8_t* data, size_t size) { journalValue->setValue(data, size); }
