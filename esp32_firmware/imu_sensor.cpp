#include "imu_sensor.h"

#include <Arduino.h>
#include <Wire.h>
#include <cmath>

#include <Adafruit_ADXL345_U.h>
#include <Adafruit_Sensor.h>

#include "config.h"

// ADXL345
static Adafruit_ADXL345_Unified accelerometer(12345);

static bool adxl_ready = false;
static bool itg_ready = false;

// ITG3205
static constexpr uint8_t ITG3205_ADDR = 0x68;

static constexpr uint8_t REG_SMPLRT_DIV = 0x15;
static constexpr uint8_t REG_DLPF_FS = 0x16;
static constexpr uint8_t REG_GYRO_XOUT_H = 0x1D;
static constexpr uint8_t REG_PWR_MGM = 0x3E;

static constexpr float GYRO_SCALE = 14.375f;

static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

// I2C HELPERS
static bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

static bool readRegisters(uint8_t reg, uint8_t *buffer, size_t length) {
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received =
      Wire.requestFrom(ITG3205_ADDR, static_cast<uint8_t>(length));

  if (received != length) {
    while (Wire.available()) {
      Wire.read();
    }

    return false;
  }

  for (size_t i = 0; i < length; i++) {
    buffer[i] = Wire.read();
  }

  return true;
}

static int16_t combineBytes(uint8_t high, uint8_t low) {
  return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

// GYROSCOPE READING
static bool readGyroRaw(int16_t &gx, int16_t &gy, int16_t &gz) {
  uint8_t data[6];

  if (!readRegisters(REG_GYRO_XOUT_H, data, sizeof(data))) {
    return false;
  }

  gx = combineBytes(data[0], data[1]);
  gy = combineBytes(data[2], data[3]);
  gz = combineBytes(data[4], data[5]);

  return true;
}

// GYROSCOPE CALIBRATION
// robot harus benar-benar diam ketika fungsi ini berjalan
static bool calibrateGyro() {
  constexpr int SAMPLE_COUNT = 300;

  int64_t sum_x = 0;
  int64_t sum_y = 0;
  int64_t sum_z = 0;

  for (int i = 0; i < SAMPLE_COUNT; i++) {
    int16_t gx, gy, gz;

    if (!readGyroRaw(gx, gy, gz)) {
      return false;
    }

    sum_x += gx;
    sum_y += gy;
    sum_z += gz;

    delay(5);
  }

  gyro_bias_x = static_cast<float>(sum_x) / SAMPLE_COUNT;

  gyro_bias_y = static_cast<float>(sum_y) / SAMPLE_COUNT;

  gyro_bias_z = static_cast<float>(sum_z) / SAMPLE_COUNT;

  return true;
}

// INITIALIZATION
bool imuBegin() {
  Wire.begin(I2C_SDA, I2C_SCL);

  Wire.setClock(400000);

  adxl_ready = accelerometer.begin(ADXL345_DEFAULT_ADDRESS);

  if (!adxl_ready) {
    return false;
  }

  // wake up ITG3205
  if (!writeRegister(REG_PWR_MGM, 0x00)) {
    return false;
  }

  // sample rate: 1000 / (7 + 1) = 125 Hz
  if (!writeRegister(REG_SMPLRT_DIV, 0x07)) {
    return false;
  }

  // full scale 2000 deg/s, DLPF 42 Hz
  if (!writeRegister(REG_DLPF_FS, 0x1B)) {
    return false;
  }

  delay(100);

  itg_ready = true;

  if (!calibrateGyro()) {
    itg_ready = false;
    return false;
  }

  return true;
}

// SENSOR UPDATE
bool imuUpdate(ImuData &data) {
  if (!adxl_ready || !itg_ready) {
    return false;
  }

  sensors_event_t event;

  accelerometer.getEvent(&event);

  int16_t raw_gx, raw_gy, raw_gz;

  if (!readGyroRaw(raw_gx, raw_gy, raw_gz)) {
    return false;
  }

  // ADXL345: m/s²
  data.ax = event.acceleration.x;
  data.ay = event.acceleration.y;
  data.az = event.acceleration.z;

  // ITG3205: raw -> deg/s -> rad/s
  data.gx = ((raw_gx - gyro_bias_x) / GYRO_SCALE) * DEG_TO_RAD;

  data.gy = ((raw_gy - gyro_bias_y) / GYRO_SCALE) * DEG_TO_RAD;

  data.gz = ((raw_gz - gyro_bias_z) / GYRO_SCALE) * DEG_TO_RAD;

  return true;
}
