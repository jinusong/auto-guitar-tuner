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
constexpr uint8_t MaxMove = 200;
constexpr int16_t LongMoveMinErrorCenti = 1500;
constexpr uint16_t SettleMs = 400;
constexpr uint16_t PrepareLeaseMs = 450;
constexpr uint16_t HeartbeatTimeoutMs = 750;
constexpr uint16_t CommandMaxAgeMs = 450;
constexpr uint16_t MotorOverrunMs = 20;
constexpr uint16_t SensorIntervalMs = 2500;
constexpr uint16_t ResponseThresholdCenti = 300;
// Short pulses may take up drivetrain slack before the pitch responds.
constexpr uint8_t UnprovenPulseLimit = 6;
constexpr uint16_t UnprovenBudgetMs = 600;
// Status layout of protocol 2. Version 3 marks the drive and gate above.
constexpr uint8_t StatusVersion = 3;
