#pragma once

// This sketch drives the fitted MG995 continuous-rotation servo on the C3.
#if !defined(CONFIG_IDF_TARGET_ESP32C3)
#error "Select ESP32C3 Dev Module"
#endif
#ifndef TUNER_MOTOR
#define TUNER_MOTOR 4
#endif
#ifndef TUNER_PEG_SERVO
#define TUNER_PEG_SERVO 1
#endif
#ifndef TUNER_CALIBRATED
#define TUNER_CALIBRATED 0
#endif
static_assert(TUNER_MOTOR == 4 && TUNER_PEG_SERVO == 1 && TUNER_CALIBRATED == 0,
              "Use the C3 MG995 continuous feedback profile");

constexpr uint8_t DhtPin = 3;
constexpr uint8_t ServoPin = 4;
constexpr uint16_t ServoNeutralUs = 1500;
// Far enough from neutral to saturate the servo amplifier. A small offset
// gives an analog servo short power pulses that cannot turn a loaded peg.
constexpr uint16_t ServoOffsetUs = 450;
constexpr uint32_t ServoFrequency = 50;
constexpr uint8_t ServoResolution = 14;
constexpr uint8_t MinMove = 40;
constexpr uint8_t ShortMoveMax = 120;
// This servo ignores a pulse width that lasts only a few periods. A useful
// pulse lasts from a few hundred milliseconds up to a second.
constexpr uint16_t MaxMove = 1000;
// First pulse in a direction which has not yet moved the pitch towards the
// target. Each following unproven pulse may be half as long again.
constexpr uint16_t FirstUnprovenMax = 100;
// Before a drive pulse the servo receives the stop width for this long, so a
// controller that went idle without pulses is listening again.
constexpr uint16_t WakeMs = 200;
// After a pulse the servo receives this many milliseconds of the stop width,
// then no pulses at all. Without pulses it applies no torque, so a unit whose
// stop width is not exactly 1500 µs cannot creep while idle.
constexpr uint16_t NeutralHoldMs = 60;
constexpr int16_t LongMoveMinErrorCenti = 1500;
constexpr uint16_t SettleMs = 400;
constexpr uint16_t PrepareLeaseMs = 450;
constexpr uint16_t HeartbeatTimeoutMs = 750;
constexpr uint16_t CommandMaxAgeMs = 450;
constexpr uint16_t MotorOverrunMs = 20;
constexpr uint16_t SensorIntervalMs = 2500;
constexpr uint16_t ResponseThresholdCenti = 300;
// Short pulses may take up drivetrain slack before the pitch responds.
constexpr uint8_t UnprovenPulseLimit = 12;
constexpr uint16_t UnprovenBudgetMs = 4000;
// Status layout of protocol 2. Version 4 reports its pulse limits in units of
// 10 ms and marks the drive and gate above.
constexpr uint8_t StatusVersion = 4;
