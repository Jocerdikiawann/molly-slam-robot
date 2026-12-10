#include "firmware_runtime.h"
#include <Arduino.h>

#include "config.h"
#include "differential_drive.h"
#include "encoder.h"
#include "imu_sensor.h"
#include "motor.h"
#include "motor_controller.h"
#include "serial_protocol.h"
#include "velocity_ramp.h"

// IMU
static ImuData imu_data{};

static constexpr uint32_t IMU_INTERVAL_US = 10000;

static uint32_t last_imu_us = 0;

static bool imu_available = false;

static constexpr float MAX_WHEEL_RPM = 45.0f;

// TIMING
// static constexpr uint32_t CONTROL_INTERVAL_US = 50000;
// static constexpr uint32_t TELEMETRY_INTERVAL_MS = 250;

// WATCHDOG
static constexpr uint32_t COMMAND_TIMEOUT_MS = 500;

static uint32_t last_command_ms = 0;
static bool command_received = false;

// VELOCITY LIMITS
// batas perubahan kecepatan linear: m/s²
static VelocityRamp linear_ramp(0.5f);

// batas perubahan kecepatan angular: rad/s²
static VelocityRamp angular_ramp(1.5f);

// SERIAL PROTOCOL
static SerialProtocol serial_protocol;

static DriveCommand requested_command{0.0f, 0.0f};

// RUNTIME STATE
static uint32_t last_control_us = 0;
static uint32_t last_telemetry_ms = 0;

static WheelSpeed current_speed{};

// LIMIT RPM
static float limitRPM(float rpm) {
  return constrain(rpm, -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
}

// UPDATR IMU
static void updateIMU() {
  const uint32_t now = micros();

  if (now - last_imu_us < IMU_INTERVAL_US) {
    return;
  }

  last_imu_us = now;

  if (imu_available) {
    if (!imuUpdate(imu_data)) {
      imu_available = false;
      Serial.println("ERR,IMU_READ_FAILED");
    }
  }
}
// COMMAND WATCHDOG
static bool commandTimedOut() {
  if (!command_received) {
    return true;
  }

  return (millis() - last_command_ms) > COMMAND_TIMEOUT_MS;
}

// SERIAL COMMAND HANDLING
static void receiveSerialCommand() {
  DriveCommand incoming{};

  if (serial_protocol.poll(Serial, incoming)) {
    requested_command = incoming;

    last_command_ms = millis();
    command_received = true;
  }
}

// CONTROL UPDATE
static void updateMotorControl(float dt) {
  const bool timed_out = commandTimedOut();

  const float target_linear =
      timed_out ? 0.0f : requested_command.linear_velocity;

  const float target_angular =
      timed_out ? 0.0f : requested_command.angular_velocity;

  // ramp bekerja pada m/s dan rad/s
  const float linear = linear_ramp.update(target_linear, dt);

  const float angular = angular_ramp.update(target_angular, dt);

  // konversi ke target RPM roda
  WheelTarget target =
      calculateWheelRPM(linear, angular, WHEEL_RADIUS, WHEEL_BASE);

  target.left_rpm = limitRPM(target.left_rpm);
  target.right_rpm = limitRPM(target.right_rpm);

  // ambil kecepatan aktual dari encoder
  current_speed = encoderUpdate(dt);

  // PID mengatur PWM kedua motor
  velocityControllerSetTarget(target.left_rpm, target.right_rpm);

  velocityControllerUpdate(current_speed.left_rpm, current_speed.right_rpm, dt);
}

// TELEMETRY
static void publishDebugTelemetry() {
  if (!imu_available) {
    return;
  }

  Serial.printf("DATA,%.4f,%.4f,%.4f,"
                "%.5f,%.5f,%.5f,"
                "%.2f,%.2f\n",
                imu_data.ax, imu_data.ay, imu_data.az, imu_data.gx, imu_data.gy,
                imu_data.gz, current_speed.left_rpm, current_speed.right_rpm);
}

// PUBLIC RUNTIME API
void firmwareRuntimeBegin() {
  imu_available = imuBegin();
  if (imu_available) {
    Serial.println("IMU initialized and calibrated.");
  } else {
    Serial.println("ERR,IMU_INIT_FAILED");
  }

  last_imu_us = micros();

  requested_command = {0.0f, 0.0f};
  linear_ramp.reset();
  angular_ramp.reset();

  command_received = false;
  last_command_ms = 0;

  last_control_us = micros();
  last_telemetry_ms = millis();

  velocityControllerBegin();

  Serial.println("Firmware runtime initialized.");
}

void firmwareRuntimeUpdate() {
  // selalu proses serial, jangan menunggu control tick
  receiveSerialCommand();
  updateIMU();

  const uint32_t now_us = micros();

  if (now_us - last_control_us >= CONTROL_INTERVAL_MS) {
    const float dt = (now_us - last_control_us) / 1000000.0f;

    last_control_us = now_us;

    updateMotorControl(dt);
  }

  const uint32_t now_ms = millis();

  if (now_ms - last_telemetry_ms >= TELEMETRY_INTERVAL_MS) {
    last_telemetry_ms = now_ms;
    publishDebugTelemetry();
  }
}
