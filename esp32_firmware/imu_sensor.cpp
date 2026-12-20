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

  const uint8_t result = Wire.endTransmission();

  if (result != 0) {
    Serial.printf(
      "[ITG] Write failed: reg=0x%02X value=0x%02X error=%u\n",
      reg, value, result);

    return false;
  }

  return true;
}

static bool readRegisters(
  uint8_t reg,
  uint8_t *buffer,
  size_t length) {
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(reg);

  const uint8_t result = Wire.endTransmission(false);

  if (result != 0) {
    Serial.printf(
      "[ITG] Register request failed: reg=0x%02X error=%u\n",
      reg, result);

    return false;
  }

  const size_t received = Wire.requestFrom(
    ITG3205_ADDR,
    static_cast<uint8_t>(length));

  if (received != length) {
    Serial.printf(
      "[ITG] Read failed: reg=0x%02X expected=%u received=%u\n",
      reg,
      static_cast<unsigned>(length),
      static_cast<unsigned>(received));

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

static bool probeRegister(
  uint8_t addr,
  uint8_t reg,
  uint8_t &value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);

  const uint8_t result = Wire.endTransmission(false);

  if (result != 0) {
    Serial.printf(
      "[I2C] Probe failed: addr=0x%02X reg=0x%02X error=%u\n",
      addr, reg, result);

    return false;
  }

  const size_t received = Wire.requestFrom(
    addr, static_cast<uint8_t>(1));

  if (received != 1) {
    Serial.printf(
      "[I2C] Probe read failed: addr=0x%02X received=%u\n",
      addr, static_cast<unsigned>(received));

    return false;
  }

  value = Wire.read();

  Serial.printf(
    "[I2C] ADDR=0x%02X REG=0x%02X VALUE=0x%02X\n",
    addr, reg, value);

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
  constexpr int MAX_FAILED_SAMPLES = 15;
  constexpr int MAX_CONSECUTIVE_FAILURES = 5;
  constexpr uint32_t TIMEOUT_MS = 10000;

  int64_t sum_x = 0;
  int64_t sum_y = 0;
  int64_t sum_z = 0;

  int valid_samples = 0;
  int failed_samples = 0;
  int consecutive_failures = 0;

  const uint32_t started_at = millis();

  while (valid_samples < SAMPLE_COUNT) {
    if (millis() - started_at >= TIMEOUT_MS) {
      Serial.println("[CALIBRATION] Timeout");
      return false;
    }

    int16_t gx, gy, gz;

    if (!readGyroRaw(gx, gy, gz)) {
      failed_samples++;
      consecutive_failures++;

      Serial.printf(
        "[CALIBRATION] Read failed: "
        "valid=%d failed=%d consecutive=%d\n",
        valid_samples,
        failed_samples,
        consecutive_failures);

      if (
        failed_samples >= MAX_FAILED_SAMPLES || consecutive_failures >= MAX_CONSECUTIVE_FAILURES) {
        Serial.println(
          "[CALIBRATION] Too many I2C failures");

        return false;
      }

      delay(10);
      continue;
    }

    consecutive_failures = 0;

    sum_x += gx;
    sum_y += gy;
    sum_z += gz;

    valid_samples++;

    if (valid_samples % 50 == 0) {
      Serial.printf(
        "[CALIBRATION] Progress: %d/%d\n",
        valid_samples,
        SAMPLE_COUNT);
    }

    delay(10);
  }

  gyro_bias_x =
    static_cast<float>(sum_x) / valid_samples;

  gyro_bias_y =
    static_cast<float>(sum_y) / valid_samples;

  gyro_bias_z =
    static_cast<float>(sum_z) / valid_samples;

  const float success_rate =
    100.0f * valid_samples / (valid_samples + failed_samples);

  Serial.printf(
    "[CALIBRATION] Completed: valid=%d failed=%d "
    "success_rate=%.2f%%\n",
    valid_samples,
    failed_samples,
    success_rate);

  return true;
}

static void scanI2CBus() {
  Serial.println("[I2C] Scanning bus...");

  uint8_t device_count = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);

    const uint8_t result = Wire.endTransmission();

    if (result == 0) {
      Serial.printf(
        "[I2C] Device found: 0x%02X\n",
        addr);

      device_count++;
    } else if (result == 4) {
      Serial.printf(
        "[I2C] Unknown error at 0x%02X\n",
        addr);
    }
  }

  Serial.printf(
    "[I2C] Total devices: %u\n",
    static_cast<unsigned>(device_count));
}

// INITIALIZATION
bool imuBegin() {
  adxl_ready = false;
  itg_ready = false;
  Serial.println("\n[IMU] Initializing...");

  if (!Wire.begin(I2C_SDA, I2C_SCL)) {
    Serial.println("[I2C] Bus initialization FAILED");
    return false;
  }

  Wire.setClock(400000);
  // Wire.setTimeOut(50);

  Serial.printf(
    "[I2C] SDA=%d SCL=%d CLOCK=%lu Hz\n",
    I2C_SDA,
    I2C_SCL,
    static_cast<unsigned long>(Wire.getClock()));

  delay(500);

  scanI2CBus();

  uint8_t adxl_id = 0;
  uint8_t itg_id = 0;
  uint8_t alternate_id = 0;

  probeRegister(0x53, 0x00, adxl_id);
  probeRegister(0x68, 0x00, itg_id);
  probeRegister(0x68, 0x75, alternate_id);

  Serial.println("[ADXL345] Initializing...");
  adxl_ready = accelerometer.begin(0x53);

  if (!adxl_ready) {
    Serial.println("[ADXL345] Init FAILED");

    uint8_t id = 0;

    Serial.printf(
      "[I2C] Clock after failure: %lu Hz\n",
      static_cast<unsigned long>(Wire.getClock()));

    probeRegister(0x53, 0x00, id);

    return false;
  }

  accelerometer.setRange(ADXL345_RANGE_4_G);
  Serial.println("[ADXL345] Init OK");
  Serial.println("[ITG3205] Initializing...");
  Serial.println("[ITG3205] Setting power management");

  // wake up ITG3205
  if (!writeRegister(REG_PWR_MGM, 0x01)) {
    Serial.println("[ITG] Power management failed");
    return false;
  }

  delay(100);
  Serial.println("[ITG3205] Setting sample rate");

  // sample rate: 1000 / (7 + 1) = 125 Hz
  if (!writeRegister(REG_SMPLRT_DIV, 0x07)) {
    return false;
  }

  Serial.println("[ITG3205] Setting DLPF and full scale");

  // full scale 2000 deg/s, DLPF 42 Hz
  if (!writeRegister(REG_DLPF_FS, 0x18)) {
    Serial.println("[ITG] DLPF configuration failed");
    return false;
  }

  delay(200);

  // Register readback
  Serial.println("[ITG3205] Verifying configuration...");

  uint8_t reg_value = 0;

  if (!probeRegister(0x68, REG_PWR_MGM, reg_value)) {
    return false;
  }

  if (!probeRegister(0x68, REG_SMPLRT_DIV, reg_value)) {
    return false;
  }

  if (!probeRegister(0x68, REG_DLPF_FS, reg_value)) {
    return false;
  }

  // Test raw reading before calibration
  int16_t gx, gy, gz;

  if (!readGyroRaw(gx, gy, gz)) {
    Serial.println("[ITG3205] Initial raw read FAILED");
    return false;
  }

  Serial.println("[ITG3205] Calibrating...");

  if (!calibrateGyro()) {
    Serial.println("[ITG3205] Calibration FAILED");
    return false;
  }

  itg_ready = true;

  Serial.printf(
    "[ITG3205] Bias: X=%.3f Y=%.3f Z=%.3f\n",
    gyro_bias_x,
    gyro_bias_y,
    gyro_bias_z);

  Serial.println("[ITG3205] Init OK");
  Serial.println("[IMU] All sensors initialized successfully");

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
