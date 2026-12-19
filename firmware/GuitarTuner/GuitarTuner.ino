#include <DHT.h>
#include "Config.h"

#define TUNER_UUID(suffix) "62d288a0-ba83-4321-b94e-408e27c0" suffix

#if defined(TUNER_HOST_TEST)
#include <TestLink.h>
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
#include "EspLink.h"
#else
#include <Wire.h>
#include "NanoLink.h"
#endif

#include "Journal.h"

enum Status : uint8_t { Idle, Armed, Moving, Ready, Stopped, Fault };
enum Command : uint8_t { Arm = 1, Move, Ping, Stop, Reference, Complete, BenchDrive, ProgressMove, RenewPeg };
enum Problem : uint8_t { Invalid = 1, Blocked, TravelLimit, LinkLost, DriverError, SequenceError };

DHT dht(DhtPin, DHT11);

bool autoCorrection = false;
bool movedInRun = false;
bool completionAllowed = false;
bool connected = false;
bool armed = false;
bool referenced = TUNER_MOTOR != 1 && TUNER_MOTOR != 4;
bool servoAwake = false;
bool linkReady = false;
bool driverOk = true;
uint16_t lastSequence = 0;
uint16_t movingSequence = 0;
int32_t position = TUNER_MOTOR == 1 ? ServoCenter : 0;
unsigned long lastPing = 0;
unsigned long lastSensor = 0;
unsigned long deadline = 0;
unsigned long nextStepAt = 0;
int remainingSteps = 0;
int stepPhase = 0;
int stepDirection = 1;
bool settling = false;
bool moving = false;
bool benchArmed = false;
unsigned int pegTravel = 0;
int8_t pegSettledDirection = 0;
int8_t pegPendingDirection = 0;
int8_t pegExtendedDirection = 0;
uint8_t pegSettledCount = 0;
// Only the continuous peg servo can start a new pitch-based tuning cycle.
// Physical angle is unknown. STOP, ARM and reconnect never zero the counter.
constexpr unsigned long PegRestMs = 30000;
constexpr uint8_t PegCycles = 32, PegRenewable = 64, PegResting = 128;
uint8_t pegRetry = 0;
unsigned long pegStoppedAt = 0;
unsigned long benchStarted = 0;
constexpr unsigned long BenchLeaseMs = 600;
constexpr unsigned long BenchSessionMs = 45000;

constexpr uint8_t HalfSteps[] = {1, 3, 2, 6, 4, 12, 8, 9};

void storeWord(uint8_t* data, uint16_t value) {
  data[0] = value & 0xff;
  data[1] = value >> 8;
}

void publish(Status state, uint16_t sequence, uint8_t reason = 0) {
  uint8_t data[14] = {1, TUNER_MOTOR, state, reason};
  storeWord(data + 4, sequence);
  // Peg clients compare acknowledged travel with the signed BLE command.
  // Keep the motor's mounting direction internal to the driver.
  uint32_t bits = static_cast<uint32_t>(TUNER_PEG_SERVO ? TuneSign * position : position);
  for (int index = 0; index < 4; index++) data[6 + index] = bits >> (index * 8);
  data[10] = (TUNER_CALIBRATED && driverOk ? 1 : 0) | (referenced ? 2 : 0) |
             (TUNER_MOTOR == 4 && driverOk ? (TUNER_PEG_SERVO ? 8 | 16 | PegCycles | pegRetry : 4) : 0);
  storeWord(data + 11, MinMove);
  data[13] = MaxMove;
  sendStatus(data, sizeof(data));
}

#if TUNER_MOTOR == 1
bool pcaWrite(uint8_t reg, const uint8_t* values, uint8_t size) {
  Wire.beginTransmission(ServoAddress);
  Wire.write(reg);
  Wire.write(values, size);
  return Wire.endTransmission() == 0;
}

bool pcaRegister(uint8_t reg, uint8_t value) {
  return pcaWrite(reg, &value, 1);
}

bool servoOutput(int ticks) {
  uint8_t output[4] = {0, 0, static_cast<uint8_t>(ticks), static_cast<uint8_t>(ticks >> 8)};
  if (!ticks) output[3] = 0x10;
  return pcaWrite(0x06, output, sizeof(output)); // Channel 0
}

#elif TUNER_MOTOR == 4
void servoPulse(int microseconds) {
  // One 50 Hz period is 20,000 us; LEDC has 14 bits on the C3.
  // A successful write confirms only the PWM peripheral, never shaft movement.
  if (!ledcWrite(ServoPin, (microseconds * 16384UL + 10000) / 20000)) driverOk = false;
}
#endif

void disableOutputs() {
#if TUNER_MOTOR == 1
  if (ServoOePin >= 0) digitalWrite(ServoOePin, HIGH);
  if (!servoOutput(0)) driverOk = false;
#elif TUNER_MOTOR == 2
  for (auto pin : StepperPins) digitalWrite(pin, LOW);
#elif TUNER_MOTOR == 3
  analogWrite(PwmPin, 0);
#elif TUNER_MOTOR == 4
  if (servoAwake) servoPulse(ServoNeutralUs);
#else
  ledcWrite(MakerA, 0);
  ledcWrite(MakerB, 0);
#endif
}

void resetPegProgress() {
  pegSettledDirection = 0;
  pegPendingDirection = 0;
  pegExtendedDirection = 0;
  pegSettledCount = 0;
}

void halt(Status status, uint16_t sequence, uint8_t reason = 0) {
  disableOutputs();
  if (!driverOk) {
    status = Fault;
    reason = DriverError;
  }
  if (status != Stopped || reason != 0) completionAllowed = false;
  else if (autoCorrection && movedInRun) {
    completionAllowed = !TUNER_PEG_SERVO || (!moving && !settling && pegSettledCount > 0);
    if (TUNER_PEG_SERVO && completionAllowed && position != 0) {
      pegStoppedAt = millis();
      pegRetry = PegResting;
    }
  }
  autoCorrection = false;
  movedInRun = false;
  armed = false;
  benchArmed = false;
  moving = false;
  settling = false;
  remainingSteps = 0;
  resetPegProgress();
  publish(status, sequence, reason);
}

bool deadlineReached(unsigned long now, unsigned long target) {
  return static_cast<int32_t>(now - target) >= 0;
}

void settle(unsigned long now) {
  settling = true;
  deadline = now + SettleMs;
}

void advanceMotor(unsigned long now) {
  if (benchArmed) {
    if (now - benchStarted >= BenchSessionMs) {
      halt(Stopped, lastSequence);
    } else if (moving && deadlineReached(now, deadline)) {
      disableOutputs();
      if (!driverOk) { halt(Fault, movingSequence, DriverError); return; }
      moving = false;
      publish(Ready, movingSequence);
    }
    return;
  }
  if (!moving) return;
  if (settling) {
    if (deadlineReached(now, deadline)) {
      if (TUNER_PEG_SERVO && autoCorrection && pegPendingDirection) {
        if (pegSettledDirection == pegPendingDirection) {
          if (pegSettledCount < 2) ++pegSettledCount;
        } else {
          pegSettledDirection = pegPendingDirection;
          pegSettledCount = 1;
        }
        pegPendingDirection = 0;
      }
      moving = false;
      settling = false;
      publish(Ready, movingSequence);
    }
    return;
  }
  if (TUNER_MOTOR == 2) {
    if (!deadlineReached(now, nextStepAt)) return;
    stepPhase = (stepPhase + stepDirection + 8) % 8;
    for (int index = 0; index < 4; index++) {
      digitalWrite(StepperPins[index], (HalfSteps[stepPhase] >> index) & 1);
    }
    nextStepAt = now + StepperIntervalMs;
    if (--remainingSteps == 0) settle(nextStepAt);
  } else if (deadlineReached(now, deadline)) {
    disableOutputs();
    if (!driverOk) { halt(Fault, movingSequence, DriverError); return; }
    settle(now);
  }
}

void startMovement(uint16_t sequence, int32_t target, int delta, unsigned long now) {
#if TUNER_MOTOR == 1
  if (!servoOutput(target)) {
    driverOk = false;
    halt(Fault, sequence, DriverError);
    return;
  }
  if (ServoOePin >= 0) digitalWrite(ServoOePin, LOW);
  settle(now);
#elif TUNER_MOTOR == 2
  stepDirection = delta > 0 ? 1 : -1;
  remainingSteps = abs(delta);
  nextStepAt = now;
#else
  #if TUNER_MOTOR == 3
  digitalWrite(DirectionPin, delta > 0 ? HIGH : LOW);
  analogWrite(PwmPin, DcDuty);
  #elif TUNER_MOTOR == 4
  servoPulse(ServoNeutralUs + (delta > 0 ? ServoOffsetUs : -ServoOffsetUs));
  if (!driverOk) { halt(Fault, sequence, DriverError); return; }
  #else
  ledcWrite(delta > 0 ? MakerB : MakerA, 0);
  ledcWrite(delta > 0 ? MakerA : MakerB, DcDuty);
  #endif
  deadline = now + abs(delta);
#endif
  position = target;
  pegRetry = 0;
  if (TUNER_PEG_SERVO && autoCorrection) pegPendingDirection = delta > 0 ? 1 : -1;
  moving = true;
  movingSequence = sequence;
  publish(Moving, sequence);
}

void handleCommand(unsigned long now, const uint8_t* data, int size) {
  if (size != 6 || data[0] != 1) {
    halt(Fault, lastSequence, Invalid);
    return;
  }
  uint16_t sequence = data[2] | (data[3] << 8);
  int16_t amount = static_cast<int16_t>(data[4] | (data[5] << 8));
  if (data[1] == Ping) {
    lastPing = now;
    return;
  }
  if (data[1] == Stop) {
    if (sequence > lastSequence) lastSequence = sequence;
    halt(Stopped, sequence);
    return;
  }
  if (sequence <= lastSequence) {
    halt(Fault, sequence, SequenceError);
    return;
  }
  lastSequence = sequence;

  if (data[1] == Complete) {
    if (!completionAllowed || armed || moving || amount < -500 || amount > 500) {
      halt(Fault, sequence, Blocked);
      return;
    }
    completionAllowed = false;
    if (TUNER_PEG_SERVO) {
      // The web client confirmed E2 after READY and STOP. This is only
      // accounting for the next tune, with no new PWM or shaft movement.
      position = 0;
      pegRetry = 0;
    }
    journalEvent(2, sequence, amount); // App confirmed the final pitch, in hundredths of a cent.
    publish(Stopped, sequence);
    return;
  }
  if (data[1] == Arm) {
    const bool bench = TUNER_MOTOR == 4 && !TUNER_PEG_SERVO && amount == 2;
    const bool peg = TUNER_PEG_SERVO && amount == 3;
    if (!driverOk || moving || benchArmed || (amount != 0 && amount != 1 && !bench && !peg) ||
        (TUNER_PEG_SERVO && armed && (peg || autoCorrection)) ||
        (amount == 1 && (!TUNER_CALIBRATED || !referenced))) {
      halt(Fault, sequence, !driverOk ? DriverError : Blocked);
      return;
    }
    completionAllowed = false;
    resetPegProgress();
    autoCorrection = amount == 1 || peg;
    movedInRun = false;
    armed = true;
    benchArmed = bench;
    if (peg) {
      // Relative motion needs no homing sweep. Limit total motion in either
      // direction, in addition to the existing net travel limit.
      pegTravel = 0;
      servoAwake = true;
      referenced = true;
      disableOutputs();
    }
    if (bench) {
      benchStarted = now;
      // A freely spinning shaft has no usable cumulative tuning position.
      referenced = false;
      position = 0;
      servoAwake = true;
      disableOutputs();
    }
    if (!driverOk) { halt(Fault, sequence, DriverError); return; }
    lastPing = now;
    publish(Armed, sequence);
    return;
  }
#if TUNER_MOTOR == 4
  if (benchArmed && data[1] == BenchDrive && amount >= -1 && amount <= 1 &&
      now - benchStarted < BenchSessionMs) {
    moving = amount != 0;
    movingSequence = sequence;
    deadline = now + BenchLeaseMs;
    servoPulse(ServoNeutralUs + TuneSign * amount * ServoOffsetUs);
    if (!driverOk) { halt(Fault, sequence, DriverError); return; }
    publish(moving ? Moving : Ready, sequence);
    return;
  }
#endif
  if (!armed || moving || benchArmed) {
    halt(Fault, sequence, Blocked);
    return;
  }

  if (data[1] == RenewPeg) {
    // The client verified two separate plucks before the first movement.
    // Require the same nonzero counter it observed before requesting renewal.
    if (!TUNER_PEG_SERVO || !autoCorrection || pegRetry != PegRenewable ||
        pegTravel || movedInRun || position == 0 || amount != TuneSign * position) {
      halt(Fault, sequence, Blocked);
      return;
    }
    pegRetry = 0;
    position = 0;
    publish(Armed, sequence);
    return;
  }

  if (data[1] == Reference) {
    if (TUNER_PEG_SERVO && autoCorrection) {
      halt(Fault, sequence, Blocked);
      return;
    }
    referenced = true;
    pegRetry = 0;
    resetPegProgress();
    if (TUNER_MOTOR == 1) {
      // This explicit command is only for the uncoupled servo.
      startMovement(sequence, ServoCenter, 0, now);
    } else {
#if TUNER_MOTOR == 4
      servoAwake = true;
      servoPulse(ServoNeutralUs);
      if (!driverOk) { halt(Fault, sequence, DriverError); return; }
#endif
      position = 0;
      publish(Ready, sequence);
    }
    return;
  }
  const bool progressMove = TUNER_PEG_SERVO && data[1] == ProgressMove;
  if ((data[1] != Move && !progressMove) || !referenced || abs(static_cast<int>(amount)) < MinMove ||
      abs(static_cast<int>(amount)) > MaxMove) {
    halt(Fault, sequence, Blocked);
    return;
  }
  const int delta = TuneSign * amount;
  const int32_t target = position + delta;
  const int low = TUNER_MOTOR == 1 ? ServoLow : -RelativeLimit;
  const int high = TUNER_MOTOR == 1 ? ServoHigh : RelativeLimit;
  const bool ordinaryLimit = target < low || target > high ||
    (TUNER_PEG_SERVO && autoCorrection && pegTravel + abs(delta) > RelativeLimit);
  const int direction = delta > 0 ? 1 : -1;
  // The board can count completed pulses but cannot measure pitch. Opcode 8
  // means the app independently confirmed fresh progress toward E2. Require
  // two settled pulses in this arm as well, then permit only 40 ms at a time.
  if (progressMove) {
    if (!autoCorrection || !ordinaryLimit || abs(delta) != MinMove ||
        pegSettledCount < 2 || direction != pegSettledDirection ||
        (pegExtendedDirection && direction != pegExtendedDirection) ||
        abs(target) > PegProgressLimit || pegTravel + abs(delta) > PegProgressLimit) {
      halt(Fault, sequence, TravelLimit);
      return;
    }
  } else if (ordinaryLimit || (TUNER_PEG_SERVO && autoCorrection &&
      (pegTravel == 0 && abs(delta) != MinMove)) ||
      (TUNER_PEG_SERVO && autoCorrection && pegExtendedDirection && direction != pegExtendedDirection)) {
    halt(Fault, sequence, TravelLimit);
    return;
  }
  if (progressMove) pegExtendedDirection = direction;
  if (TUNER_PEG_SERVO && autoCorrection) pegTravel += abs(delta);
  startMovement(sequence, target, delta, now);
  if (moving) {
    movedInRun = true;
    journalEvent(1, sequence, amount);
  }
}

void publishEnvironment(bool readSensor) {
  const float temperature = readSensor ? dht.readTemperature() : NAN;
  const float humidity = readSensor ? dht.readHumidity() : NAN;
  uint8_t packet[5] = {1, 0, 0, 0, 0};
  const bool valid = temperature >= -40 && temperature <= 80 && humidity >= 0 && humidity <= 100;
  storeWord(packet + 1, static_cast<uint16_t>(valid ? lroundf(temperature * 100) : -32768));
  storeWord(packet + 3, static_cast<uint16_t>(valid ? lroundf(humidity * 100) : -32768));
  sendEnvironment(packet, sizeof(packet));
}

void setup() {
#if TUNER_MOTOR == 1
  if (ServoOePin >= 0) {
    pinMode(ServoOePin, OUTPUT);
    digitalWrite(ServoOePin, HIGH);
  }
  Wire.begin();
  driverOk = pcaRegister(0x00, 0x30) && pcaRegister(0xfe, 121) &&
             pcaRegister(0x01, 0x04) && servoOutput(0) && pcaRegister(0x00, 0x20);
#elif TUNER_MOTOR == 2
  for (auto pin : StepperPins) pinMode(pin, OUTPUT);
#elif TUNER_MOTOR == 3
  pinMode(DirectionPin, OUTPUT);
  pinMode(PwmPin, OUTPUT);
#elif TUNER_MOTOR == 4
  driverOk = ledcAttach(ServoPin, 50, 14);
#else
  driverOk = ledcAttach(MakerA, 1000, 8) && ledcAttach(MakerB, 1000, 8);
#endif
  disableOutputs();
  dht.begin();
  bootId = journalBootId();
  linkReady = beginLink();
  if (!linkReady) return;
  publish(driverOk ? Idle : Fault, 0, driverOk ? 0 : DriverError);
  publishEnvironment(false);
  publishJournal();
  advertiseLink();
}

void loop() {
  if (!linkReady) return;
  const bool isConnected = linkConnected();
  const unsigned long now = millis();
  if (takeLinkLoss() || (connected && !isConnected)) {
    halt(Stopped, lastSequence, LinkLost);
    connected = false;
#if defined(CONFIG_IDF_TARGET_ESP32C3)
    advertiseLink();
#endif
    return;
  }
  if (!connected && isConnected) {
    lastSequence = 0;
    publish(driverOk ? Idle : Fault, 0, driverOk ? 0 : DriverError);
  }
  connected = isConnected;
  if (!connected) return;
  if (TUNER_PEG_SERVO && !armed && pegRetry == PegResting && now - pegStoppedAt >= PegRestMs) {
    pegRetry = PegRenewable;
    publish(Stopped, lastSequence);
  }
  if (armed && (now - lastPing >= HeartbeatTimeoutMs)) {
    halt(Fault, moving ? movingSequence : lastSequence, LinkLost);
  }
  uint8_t data[6];
  const int size = nextCommand(data);
  if (size >= 0) handleCommand(now, data, size);
  advanceMotor(now);
  if (!moving && now - lastSensor >= 2500) {
    lastSensor = now;
    publishEnvironment(true);
  }
}
