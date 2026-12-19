#pragma once

// Nano: 1 = positional servo/PCA9685, 2 = 28BYJ-48/ULN2003, 3 = DC/DRI0044.
// ESP32-C3: 5 = FIT0495-B/Maker Drive, 4 = continuous servo, 2 = kit stepper.
#if defined(ARDUINO_ARCH_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32C3)
#error "Select ESP32C3 Dev Module"
#endif
#ifndef TUNER_MOTOR
#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define TUNER_MOTOR 5
#else
#define TUNER_MOTOR 1
#endif
#endif
#ifndef TUNER_CALIBRATED
#define TUNER_CALIBRATED 0
#endif

// Opt-in firmware for a coupled continuous servo. It never accepts the
// detached-shaft drive command. The app must remeasure after every pulse.
#ifndef TUNER_PEG_SERVO
#define TUNER_PEG_SERVO 0
#endif
static_assert(!TUNER_PEG_SERVO || (TUNER_MOTOR == 4 && !TUNER_CALIBRATED), "Choose the C3 feedback servo profile only");

#if defined(CONFIG_IDF_TARGET_ESP32C3)
static_assert(TUNER_MOTOR == 2 || TUNER_MOTOR == 4 || TUNER_MOTOR == 5, "Choose C3 motor 2, 4 or 5");
constexpr int DhtPin = 3;
constexpr int StepperPins[] = {4, 5, 6, 7};
constexpr int ServoPin = 4;
constexpr int MakerA = 5;
constexpr int MakerB = 6;
constexpr int ServoNeutralUs = 1500;  // Find true neutral with socket removed.
// Use a more visible jog for the initial, uncoupled servo test.
constexpr int ServoOffsetUs = TUNER_CALIBRATED ? 100 : 200;
#else
static_assert(TUNER_MOTOR >= 1 && TUNER_MOTOR <= 3, "Choose a motor profile from 1 to 3");

constexpr int DhtPin = 6;
constexpr int DirectionPin = 7;
constexpr int PwmPin = 9;
constexpr int StepperPins[] = {2, 3, 4, 5};
#endif
// Confirm direction unloaded, then under load: a positive command must raise pitch.
constexpr int TuneSign = 1;
static_assert(TuneSign == -1 || TuneSign == 1, "Invalid direction");
// Nano / PCA9685 profile only.
// Leave at -1 until OE wiring has been checked with the driver unpowered.
constexpr int ServoOePin = -1;
constexpr int ServoAddress = 0x40;
constexpr int ServoCenter = 307;
constexpr int ServoLow = 285;
constexpr int ServoHigh = 329;
constexpr int DcDuty = 128;
constexpr unsigned long StepperIntervalMs = 4;
constexpr unsigned long SettleMs = 400;
constexpr unsigned long HeartbeatTimeoutMs = 750;

#if TUNER_MOTOR == 1
constexpr int MinMove = 1, MaxMove = 3;   // PCA9685 ticks
#elif TUNER_MOTOR == 2
constexpr int MinMove = 2, MaxMove = 12;  // half steps
#elif TUNER_PEG_SERVO
constexpr int MinMove = 40, MaxMove = 80;
#elif TUNER_MOTOR == 4 && !TUNER_CALIBRATED
constexpr int MinMove = 160, MaxMove = 160; // unloaded commissioning jog, ms
#elif TUNER_MOTOR == 4
constexpr int MinMove = 40, MaxMove = 80; // calibrated tuning corrections, ms
#else
constexpr int MinMove = 12, MaxMove = 35; // DC motor power, ms
#endif
constexpr int RelativeLimit = TUNER_MOTOR == 2 ? 150 : 350;
// Extra coupled-servo travel requires a separate command after fresh acoustic
// feedback in the app. It never changes the bounds of an ordinary Move.
constexpr int PegProgressLimit = 480;
static_assert(MaxMove <= 255 && MinMove > 0 && MinMove <= MaxMove, "Invalid movement bounds");
static_assert(ServoLow > 0 && ServoHigh < 4096 && ServoLow < ServoCenter && ServoCenter < ServoHigh,
              "Invalid servo travel bounds");
