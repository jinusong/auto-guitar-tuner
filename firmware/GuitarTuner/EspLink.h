#pragma once
#include <atomic>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

constexpr uint8_t CommandBytes = 12;
constexpr uint8_t StatusBytes = 16;
struct CommandPacket {
  uint8_t size;
  uint8_t bytes[CommandBytes];
  uint32_t receivedAt;
  uint32_t epoch;
};
struct StatusPacket { uint8_t bytes[StatusBytes]; };

static QueueHandle_t commandQueue;
static QueueHandle_t statusQueue;
static std::atomic<bool> centralConnected{false};
static std::atomic<bool> disconnected{false};
static std::atomic<bool> queueOverflow{false};
static std::atomic<bool> advertiseRequested{false};
static std::atomic<uint32_t> commandEpoch{1};
static std::atomic<uint32_t> lastHeartbeat{0};
static portMUX_TYPE stopMux = portMUX_INITIALIZER_UNLOCKED;
static bool stopPending = false;
static uint16_t stopSequence = 0;
static NimBLECharacteristic* journalValue;
static NimBLECharacteristic* statusValue;
static NimBLECharacteristic* environmentValue;

void receiveStop(uint16_t sequence) {
  portENTER_CRITICAL(&stopMux);
  commandEpoch.fetch_add(1);
  stopSequence = sequence;
  stopPending = true;
  portEXIT_CRITICAL(&stopMux);
}

bool takeStop(uint16_t& sequence) {
  portENTER_CRITICAL(&stopMux);
  const bool pending = stopPending;
  if (pending) {
    sequence = stopSequence;
    stopPending = false;
  }
  portEXIT_CRITICAL(&stopMux);
  return pending;
}

class LinkCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo&) override {
    lastHeartbeat = millis();
    centralConnected = true;
    advertiseRequested = false;
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    centralConnected = false;
    commandEpoch.fetch_add(1);
    disconnected = true;
    advertiseRequested = true;
  }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) override {
    const auto value = characteristic->getValue();
    // STOP has a separate latch and cannot be delayed by queued commands.
    if (value.size() >= 4 && value[0] == 2 && value[1] == 4) {
      receiveStop(static_cast<uint16_t>(value[2] | (value[3] << 8)));
      return;
    }
    if (value.size() == CommandBytes && value[0] == 2 && value[1] == 3) {
      bool zero = true;
      for (size_t i = 2; i < CommandBytes; ++i) zero = zero && value[i] == 0;
      if (zero) {
        lastHeartbeat = millis();
        return;
      }
    }
    CommandPacket packet{};
    packet.receivedAt = millis();
    packet.epoch = commandEpoch.load();
    if (value.size() == CommandBytes) {
      packet.size = CommandBytes;
      memcpy(packet.bytes, value.data(), CommandBytes);
    }
    if (!xQueueSend(commandQueue, &packet, 0)) queueOverflow = true;
  }
};

bool beginLink() {
  commandQueue = xQueueCreate(8, sizeof(CommandPacket));
  statusQueue = xQueueCreate(16, sizeof(StatusPacket));
  if (!commandQueue || !statusQueue || !NimBLEDevice::init("SSU Guitar C3")) return false;
  auto* server = NimBLEDevice::createServer();
  static LinkCallbacks linkCallbacks;
  static CommandCallbacks commandCallbacks;
  server->setCallbacks(&linkCallbacks);
  auto* service = server->createService(TUNER_UUID("0000"));
  auto* command = service->createCharacteristic(TUNER_UUID("0001"), NIMBLE_PROPERTY::WRITE, CommandBytes);
  command->setCallbacks(&commandCallbacks);
  const auto readable = NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY;
  statusValue = service->createCharacteristic(TUNER_UUID("0002"), readable, StatusBytes);
  environmentValue = service->createCharacteristic(TUNER_UUID("0003"), readable, 5);
  journalValue = service->createCharacteristic(TUNER_UUID("0004"), NIMBLE_PROPERTY::READ, 95);
  service->start();
  auto* advertising = NimBLEDevice::getAdvertising();
  advertising->addServiceUUID(service->getUUID());
  advertising->enableScanResponse(true);
  advertising->setName("SSU Guitar C3");
  return true;
}

void sendReading(NimBLECharacteristic* target, const uint8_t* data, size_t size) {
  target->setValue(data, size);
  if (centralConnected) target->notify();
}
void sendStatus(const uint8_t* data, size_t size) { sendReading(statusValue, data, size); }
void sendEnvironment(const uint8_t* data, size_t size) { sendReading(environmentValue, data, size); }
void sendJournal(const uint8_t* data, size_t size) { journalValue->setValue(data, size); }
uint32_t journalBootId() { return esp_random(); }
