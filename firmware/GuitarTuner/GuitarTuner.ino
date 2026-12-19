#include <DHT.h>
#include "Config.h"

#define TUNER_UUID(suffix) "62d288a0-ba83-4321-b94e-408e27c0" suffix
#include "EspLink.h"
#include "Journal.h"

// Protocol v2 is intentionally incompatible with earlier tuning clients.
enum Status : uint8_t { Idle, Armed, Moving, Ready, Stopped, Fault, Prepared };
enum Command : uint8_t { Arm = 1, Move, Ping, Stop, Prepare, InTune };
enum Problem : uint8_t { Invalid = 1, Blocked, TravelLimit, LinkLost, DriverError, SequenceError, Stale };

DHT dht(DhtPin, DHT11);
bool driverOk = true;
bool linkReady = false;
bool armed = false;
bool wasConnected = false;
bool pulseActive = false;
bool settling = false;
Status currentState = Idle;
Status preparedFrom = Armed;
uint16_t lastSequence = 0;
uint16_t preparedSequence = 0;
uint16_t movingSequence = 0;
int16_t lastSignedMs = 0;
uint16_t lastPwmUs = ServoNeutralUs; // Retained drive command for the event log.
uint16_t outputPwmUs = ServoNeutralUs;
unsigned long verifyOutputAt = 0;
bool outputVerificationPending = false;
unsigned long silenceAt = 0;
bool silencePending = false;
unsigned long wakeEndsAt = 0;
bool waking = false;
uint16_t pendingDriveUs = ServoNeutralUs;
uint16_t lastElapsedMs = 0;
unsigned long pulseStartedAt = 0;
unsigned long pulseEndsAt = 0;
unsigned long settleEndsAt = 0;
unsigned long prepareEndsAt = 0;
int16_t preparedMs = 0;
int16_t preparedCenti = 0;
uint32_t preparedAttack = 0;
uint32_t lastAttack = 0;
uint8_t unprovenCount = 0;
uint16_t unprovenMs = 0;
int8_t provenDirection = 0;
// DHT bit timing masks interrupts briefly. Reserve the servo before a MOVE
// and sample DHT only while no drive pulse is reserved or active.
portMUX_TYPE sensorMux = portMUX_INITIALIZER_UNLOCKED;
bool sensorReading = false;
bool motorReserved = false;
bool reserveMotor() {
  portENTER_CRITICAL(&sensorMux);
  const bool allowed = !sensorReading;
  if (allowed) motorReserved = true;
  portEXIT_CRITICAL(&sensorMux);
  return allowed;
}
void releaseMotor() {
  portENTER_CRITICAL(&sensorMux);
  motorReserved = false;
  portEXIT_CRITICAL(&sensorMux);
}
bool reserveSensor() {
  portENTER_CRITICAL(&sensorMux);
  const bool allowed = !motorReserved;
  if (allowed) sensorReading = true;
  portEXIT_CRITICAL(&sensorMux);
  return allowed;
}
void releaseSensor() {
  portENTER_CRITICAL(&sensorMux);
  sensorReading = false;
  portEXIT_CRITICAL(&sensorMux);
}
int16_t responseBaseline = 0;
int8_t lastDirection = 0;

void storeWord(uint8_t* out, uint16_t value) {
  out[0] = value;
  out[1] = value >> 8;
}
uint16_t wordAt(const uint8_t* data) { return static_cast<uint16_t>(data[0] | (data[1] << 8)); }
uint32_t dwordAt(const uint8_t* data) {
  return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
}
bool newerSequence(uint16_t candidate, uint16_t previous) {
  return candidate != 0 && static_cast<int16_t>(candidate - previous) > 0;
}
uint16_t nextSequence(uint16_t sequence) { return sequence == 65535 ? 1 : sequence + 1; }
bool reached(unsigned long now, unsigned long target) { return static_cast<int32_t>(now - target) >= 0; }
bool heartbeatExpired(unsigned long now) {
  // A BLE callback can update the heartbeat just after this task read now.
  return static_cast<int32_t>(now - lastHeartbeat.load()) >= HeartbeatTimeoutMs;
}

uint32_t pulseDuty(uint16_t microseconds) {
  return (microseconds * (1UL << ServoResolution) + 10000UL) / 20000UL;
}

// Readback is delayed beyond one 50 Hz period. ledcWrite schedules a
// peripheral update and ledcRead can still report the preceding cycle.
// These checks cannot measure the pin, supply, shaft, socket, or string.
void failOutput() {
  driverOk = false;
  ledcDetach(ServoPin);
  pinMode(ServoPin, OUTPUT);
  digitalWrite(ServoPin, LOW);
  outputPwmUs = 0;
  outputVerificationPending = false;
}
bool writePulse(uint16_t microseconds) {
  if (!ledcWrite(ServoPin, pulseDuty(microseconds))) {
    failOutput();
    return false;
  }
  outputPwmUs = microseconds;
  verifyOutputAt = millis() + 22;
  outputVerificationPending = true;
  return true;
}
// No pulses: the pin stays low until the next drive pulse.
bool writeSilence() {
  if (!ledcWrite(ServoPin, 0)) {
    failOutput();
    return false;
  }
  outputPwmUs = 0;
  verifyOutputAt = millis() + 22;
  outputVerificationPending = true;
  return true;
}
bool verifyOutput(unsigned long now) {
  if (!driverOk) return false;
  if (outputVerificationPending && reached(now, verifyOutputAt)) {
    // The core reports a frequency of zero while the duty is zero.
    if (ledcRead(ServoPin) != (outputPwmUs ? pulseDuty(outputPwmUs) : 0) ||
        (outputPwmUs && ledcReadFreq(ServoPin) != ServoFrequency)) {
      failOutput();
      return false;
    }
    outputVerificationPending = false;
  }
  return true;
}

void publish(Status state, uint16_t sequence, uint8_t reason = 0) {
  currentState = state;
  StatusPacket packet{};
  uint8_t* data = packet.bytes;
  data[0] = StatusVersion;
  data[1] = TUNER_MOTOR;
  data[2] = state;
  data[3] = reason;
  storeWord(data + 4, sequence);
  storeWord(data + 6, static_cast<uint16_t>(lastSignedMs));
  storeWord(data + 8, lastPwmUs);
  storeWord(data + 10, lastElapsedMs);
  data[12] = MinMove / 10;
  data[13] = MaxMove / 10;
  data[14] = driverOk ? 1 : 0;
  data[15] = unprovenCount;
  // Publication runs in the Arduino loop. BLE waits never extend a pulse.
  if (!xQueueSend(statusQueue, &packet, 0)) {
    xQueueReset(statusQueue);
    xQueueSend(statusQueue, &packet, 0);
  }
}

// Stop width first, so a servo which holds its last command is told to stop,
// then silence after NeutralHoldMs.
void neutral() {
  if (driverOk && writePulse(ServoNeutralUs)) {
    silenceAt = millis() + NeutralHoldMs;
    silencePending = true;
  }
  releaseMotor();
}

void halt(Status state, uint16_t sequence, uint8_t reason = 0) {
  neutral();
  if (pulseActive && !waking) {
    const unsigned long elapsed = millis() - pulseStartedAt;
    lastElapsedMs = elapsed > 65535UL ? 65535 : elapsed;
  }
  waking = false;
  pulseActive = false;
  settling = false;
  armed = false;
  preparedAttack = 0;
  if (!driverOk) { state = Fault; reason = DriverError; }
  publish(state, sequence, reason);
}

bool validMotion(int16_t ms, int16_t centi, uint32_t attack) {
  const int magnitude = abs(static_cast<int>(ms));
  const int error = abs(static_cast<int>(centi));
  // Either electrical direction can be release. The app learns the mounting
  // polarity from the pitch; the limits below hold for both directions.
  return magnitude >= MinMove && magnitude <= MaxMove && magnitude % 20 == 0 &&
         error > 500 && error <= 10000 && attack != 0 && attack > lastAttack;
}

// Fresh acoustic evidence is compared with the note before the first unproven
// pulse. A change of 3 cents ends the unproven run. Only a change towards the
// target proves the direction of the last pulse.
bool responded(int16_t centi) {
  return unprovenCount && abs(static_cast<int>(centi) - responseBaseline) >= ResponseThresholdCenti;
}
bool progressed(int16_t centi) {
  if (!responded(centi)) return false;
  return responseBaseline > 0 ? centi < responseBaseline : centi > responseBaseline;
}

// In a direction which has not yet moved the pitch towards the target, the
// first pulse is short and each following one may be half as long again, so
// the first pulse that takes effect cannot overshoot by much. Such a run is
// limited in count and total time and keeps one direction.
// Stable-window and direction checks are performed independently by the app.
bool responseAllows(int16_t ms, int16_t centi) {
  const int magnitude = abs(static_cast<int>(ms));
  const int8_t direction = ms > 0 ? 1 : -1;
  const bool fresh = !unprovenCount || responded(centi);
  const int8_t proven = progressed(centi) ? lastDirection : provenDirection;
  if (direction != proven) {
    const int previous = fresh ? 0 : abs(static_cast<int>(lastSignedMs));
    const int ceiling = previous ? previous * 3 / 2 + 20 : FirstUnprovenMax;
    if (magnitude > ceiling) return false;
  }
  if (fresh) return true;
  return unprovenCount < UnprovenPulseLimit && unprovenMs + magnitude <= UnprovenBudgetMs &&
         direction == lastDirection;
}

void acceptResponse(int16_t ms, int16_t centi) {
  if (progressed(centi)) provenDirection = lastDirection;
  if (!unprovenCount || responded(centi)) {
    responseBaseline = centi;
    unprovenCount = 0;
    unprovenMs = 0;
  }
  ++unprovenCount;
  unprovenMs += abs(static_cast<int>(ms));
  lastDirection = ms > 0 ? 1 : -1;
}

void handleCommand(const CommandPacket& packet, unsigned long now) {
  if (packet.epoch != commandEpoch.load()) return;
  if (packet.size != CommandBytes || packet.bytes[0] != 2) { halt(Fault, lastSequence, Invalid); return; }
  const uint8_t* data = packet.bytes;
  const uint8_t op = data[1];
  const uint16_t sequence = wordAt(data + 2);
  const int16_t ms = static_cast<int16_t>(wordAt(data + 4));
  const int16_t centi = static_cast<int16_t>(wordAt(data + 6));
  const uint32_t attack = dwordAt(data + 8);
  // STOP also arrives through a priority latch. Honor a queued one regardless.
  if (op == Stop) {
    if (newerSequence(sequence, lastSequence)) lastSequence = sequence;
    halt(Stopped, sequence);
    return;
  }
  if (!newerSequence(sequence, lastSequence)) { halt(Fault, sequence, SequenceError); return; }
  const uint16_t previousSequence = lastSequence;
  lastSequence = sequence;
  if (now - packet.receivedAt > CommandMaxAgeMs) { halt(Fault, sequence, Stale); return; }
  if (!driverOk) { halt(Fault, sequence, DriverError); return; }
  if (op == Arm) {
    if (armed || pulseActive || settling || ms || centi || attack) { halt(Fault, sequence, Blocked); return; }
    armed = true;
    preparedAttack = 0;
    lastAttack = 0;
    unprovenCount = 0;
    unprovenMs = 0;
    provenDirection = 0;
    responseBaseline = 0;
    lastDirection = 0;
    lastHeartbeat = now;
    neutral();
    if (!driverOk) { halt(Fault, sequence, DriverError); return; }
    publish(Armed, sequence);
    return;
  }
  if (!armed || pulseActive || settling) { halt(Fault, sequence, Blocked); return; }
  if (heartbeatExpired(now)) { halt(Fault, sequence, LinkLost); return; }
  if (op == Prepare) {
    if ((currentState != Armed && currentState != Ready) || !validMotion(ms, centi, attack)) {
      halt(Fault, sequence, Blocked); return;
    }
    if (!responseAllows(ms, centi)) { halt(Fault, sequence, TravelLimit); return; }
    preparedFrom = currentState;
    preparedSequence = sequence;
    preparedMs = ms;
    preparedCenti = centi;
    preparedAttack = attack;
    // The lease begins at BLE receipt, before any command-queue delay.
    prepareEndsAt = packet.receivedAt + PrepareLeaseMs;
    publish(Prepared, sequence);
    return;
  }
  if (op == Move) {
    if (currentState != Prepared || reached(now, prepareEndsAt) ||
        sequence != nextSequence(preparedSequence) || previousSequence != preparedSequence ||
        ms != preparedMs || centi != preparedCenti || attack != preparedAttack ||
        !validMotion(ms, centi, attack)) {
      halt(Fault, sequence, Stale); return;
    }
    if (!responseAllows(ms, centi)) { halt(Fault, sequence, TravelLimit); return; }
    acceptResponse(ms, centi);
    lastAttack = attack;
    preparedAttack = 0;
    lastSignedMs = ms;
    lastElapsedMs = 0;
    movingSequence = sequence;
    // Wake the servo with the stop width first. The drive pulse and its
    // deadline start in advanceMotor when the wake time has passed.
    silencePending = false;
    pendingDriveUs = ServoNeutralUs + (ms > 0 ? ServoOffsetUs : -ServoOffsetUs);
    if (!writePulse(ServoNeutralUs)) {
      halt(Fault, sequence, DriverError); return;
    }
    lastPwmUs = pendingDriveUs;
    waking = true;
    wakeEndsAt = millis() + WakeMs;
    pulseActive = true;
    publish(Moving, sequence);
    journalEvent(1, sequence, ms);
    return;
  }
  if (op == InTune) {
    if ((currentState != Armed && currentState != Ready) || ms || abs(static_cast<int>(centi)) > 500 ||
        !attack || attack <= lastAttack) { halt(Fault, sequence, Blocked); return; }
    lastAttack = attack;
    unprovenCount = 0;
    unprovenMs = 0;
    responseBaseline = centi;
    lastDirection = 0;
    journalEvent(2, sequence, centi);
    publish(Ready, sequence);
    return;
  }
  halt(Fault, sequence, Invalid);
}

void advanceMotor(unsigned long now) {
  if (!verifyOutput(now)) {
    if (currentState != Fault) halt(Fault, pulseActive || settling ? movingSequence : lastSequence, DriverError);
    return;
  }
  if (silencePending && !pulseActive && reached(now, silenceAt)) {
    silencePending = false;
    if (!writeSilence()) {
      if (currentState != Fault) halt(Fault, settling ? movingSequence : lastSequence, DriverError);
      return;
    }
  }
  if (waking) {
    if (!reached(now, wakeEndsAt)) return;
    waking = false;
    // Deadlines precede the peripheral write so bookkeeping cannot lengthen it.
    pulseStartedAt = millis();
    pulseEndsAt = pulseStartedAt + abs(static_cast<int>(lastSignedMs));
    if (!writePulse(pendingDriveUs)) {
      halt(Fault, movingSequence, DriverError);
      return;
    }
    return;
  }
  if (pulseActive) {
    if (reached(now, pulseEndsAt)) {
      neutral();
      const unsigned long stoppedAt = millis();
      const unsigned long elapsed = stoppedAt - pulseStartedAt;
      lastElapsedMs = elapsed > 65535UL ? 65535 : elapsed;
      pulseActive = false;
      if (!driverOk || elapsed > abs(static_cast<int>(lastSignedMs)) + MotorOverrunMs) {
        halt(Fault, movingSequence, DriverError);
        return;
      }
      settling = true;
      settleEndsAt = stoppedAt + SettleMs;
    }
  } else if (settling && reached(now, settleEndsAt)) {
    settling = false;
    publish(Ready, movingSequence);
  } else if (currentState == Prepared && reached(now, prepareEndsAt)) {
    preparedAttack = 0;
    publish(preparedFrom, preparedSequence);
  }
}

// Priority exceeds the Arduino/DHT and BLE publication tasks. This task owns
// all motor writes and deadlines and performs no BLE, serial, or sensor I/O.
void motorTask(void*) {
  CommandPacket packet{};
  bool pendingCommand = false;
  for (;;) {
    const unsigned long now = millis();
    const bool connected = centralConnected.load();
    const bool lost = disconnected.exchange(false);
    if (lost || (wasConnected && !connected)) {
      xQueueReset(commandQueue);
      halt(Stopped, lastSequence, LinkLost);
    }
    if (connected && (!wasConnected || lost)) {
      // Reconnection always requires an explicit ARM from the client.
      lastSequence = 0;
      lastAttack = 0;
      armed = false;
      pulseActive = false;
      settling = false;
      preparedAttack = 0;
      neutral();
      publish(driverOk ? Idle : Fault, 0, driverOk ? 0 : DriverError);
    }
    wasConnected = connected;
    uint16_t sequence;
    if (takeStop(sequence)) {
      if (newerSequence(sequence, lastSequence)) lastSequence = sequence;
      halt(Stopped, sequence);
    }
    if (queueOverflow.exchange(false)) {
      xQueueReset(commandQueue);
      halt(Fault, lastSequence, Invalid);
    }
    if (armed && heartbeatExpired(now)) {
      commandEpoch.fetch_add(1);
      xQueueReset(commandQueue);
      halt(Fault, pulseActive || settling ? movingSequence : lastSequence, LinkLost);
    }
    // Enforce the pulse stop before accepting the next command.
    advanceMotor(millis());
    if (!pendingCommand && connected) pendingCommand = xQueueReceive(commandQueue, &packet, 0);
    if (pendingCommand) {
      if (!connected || packet.epoch != commandEpoch.load()) pendingCommand = false;
      else {
        const bool needsMotor = packet.size == CommandBytes && packet.bytes[0] == 2 && packet.bytes[1] == Move;
        // DHT acquisition normally takes tens of milliseconds. Retain the
        // original receipt time so a delayed command can never renew its lease.
        if (!needsMotor || reserveMotor()) {
          handleCommand(packet, millis());
          pendingCommand = false;
          if (!pulseActive) releaseMotor();
        }
      }
    }
    vTaskDelay(1);
  }
}

bool publishEnvironment(bool readSensor) {
  if (readSensor && !reserveSensor()) return false;
  const float temperature = readSensor ? dht.readTemperature() : NAN;
  const float humidity = readSensor ? dht.readHumidity() : NAN;
  if (readSensor) releaseSensor(); // BLE publication never holds the motor interlock.
  uint8_t packet[5] = {1, 0, 0, 0, 0};
  const bool valid = isfinite(temperature) && isfinite(humidity) &&
                     temperature >= -40 && temperature <= 80 && humidity >= 0 && humidity <= 100;
  storeWord(packet + 1, static_cast<uint16_t>(valid ? lroundf(temperature * 100) : -32768));
  storeWord(packet + 3, static_cast<uint16_t>(valid ? lroundf(humidity * 100) : -32768));
  sendEnvironment(packet, sizeof(packet));
  return true;
}

void setup() {
  // No sweep, homing, or drive pulse on boot.
  driverOk = ledcAttach(ServoPin, ServoFrequency, ServoResolution);
  if (driverOk) {
    neutral();
    delay(25); // Allow the initial neutral PWM to latch before readback.
    verifyOutput(millis());
  } else {
    pinMode(ServoPin, OUTPUT);
    digitalWrite(ServoPin, LOW);
    outputPwmUs = 0;
  }
  dht.begin();
  bootId = journalBootId();
  linkReady = beginLink();
  if (!linkReady) { if (driverOk) writeSilence(); return; }
  publish(driverOk ? Idle : Fault, 0, driverOk ? 0 : DriverError);
  StatusPacket initial;
  if (xQueueReceive(statusQueue, &initial, 0)) sendStatus(initial.bytes, StatusBytes);
  publishEnvironment(false);
  publishJournal();
  if (xTaskCreate(motorTask, "tuner-motor", 4096, nullptr, configMAX_PRIORITIES - 3, nullptr) != pdPASS) {
    halt(Fault, 0, DriverError);
    // No motor task will run to end the stop width, so end it here.
    if (driverOk) writeSilence();
    return;
  }
  NimBLEDevice::startAdvertising();
}

void loop() {
  if (!linkReady) { delay(10); return; }
  // All potentially blocking BLE and DHT work runs below the motor task.
  for (uint8_t count = 0; count < 4; ++count) {
    StatusPacket packet;
    if (!xQueueReceive(statusQueue, &packet, 0)) break;
    sendStatus(packet.bytes, StatusBytes);
  }
  if (journalDirty.load()) publishJournal();
  if (!centralConnected.load() && advertiseRequested.exchange(false)) NimBLEDevice::startAdvertising();
  static unsigned long lastSensor = 0;
  const unsigned long now = millis();
  if (now - lastSensor >= SensorIntervalMs && publishEnvironment(true)) lastSensor = now;
  delay(1);
}
