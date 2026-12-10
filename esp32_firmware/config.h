#pragma once

// I2C
#define I2C_SDA 21
#define I2C_SCL 22

// Encoder
#define PIN_ENC_L_A 27
#define PIN_ENC_L_B 17

#define PIN_ENC_R_A 23
#define PIN_ENC_R_B 16

// TB6612FNG - Motor kanan
#define PIN_AIN1 18
#define PIN_AIN2 19
#define PIN_PWMA 4

// TB6612FNG - Motor kiri
#define PIN_BIN1 25
#define PIN_BIN2 33
#define PIN_PWMB 32

#define PIN_STBY 26

// IMU Robot geometry
constexpr float WHEEL_DIAMETER = 0.06f;
constexpr float WHEEL_RADIUS = WHEEL_DIAMETER / 2.0f;
constexpr float WHEEL_BASE = 0.20f;

constexpr float GEAR_RATIO = 75.0f;
constexpr float CPR_ENCODER = 13.0f;

constexpr float TICKS_PER_REV = CPR_ENCODER * GEAR_RATIO;

// Control
constexpr uint32_t CONTROL_INTERVAL_MS = 50000;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 50;
