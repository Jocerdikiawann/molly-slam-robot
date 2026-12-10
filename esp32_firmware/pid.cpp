
#include "pid.h"
#include <cmath>

PIDController::PIDController(const PIDConfig &config) : config_(config) {}

// Correction between target and actual
// u(t) = Kp e(t) + Ki integral e(t)dt
//- Kp: memberi respons berdasarkan error saat ini.
//- Ki:mengakumulasi error untuk menghilangkan selisih yang menetap.
//- Kd:bereaksi terhadap perubahan error;
// anti windup mencegah pwm terus membengkak ketika mencapai batas
// 255 atau -255
float PIDController::update(float setpoint, float measurement, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }

  // don't hold integral
  if (std::fabs(setpoint) < 0.1f) {
    reset();
    return 0.0f;
  }

  const float error = setpoint - measurement;

  // proportional
  const float proportional = config_.kp * error;

  // derivative on measurement:
  float derivative = 0.0f;

  if (!first_update_ && config_.kd != 0.0f) {
    derivative = -config_.kd * (measurement - previous_measurement_) / dt;
  }

  previous_measurement_ = measurement;
  first_update_ = false;

  // integral candidate
  const float candidate_integral = integral_ + error * dt;

  const float limited_integral = fminf(
      config_.integral_max, fmaxf(config_.integral_min, candidate_integral));

  const float candidate_output =
      proportional + (config_.ki * limited_integral) + derivative;

  // anti-windup:
  const bool saturating_high =
      candidate_output > config_.output_max && error > 0.0f;

  const bool saturating_low =
      candidate_output < config_.output_min && error < 0.0f;

  if (!saturating_high && !saturating_low) {
    integral_ = limited_integral;
  }

  const float output = proportional + (config_.ki * integral_) + derivative;

  return fminf(config_.output_max, fmaxf(config_.output_min, output));
}

void PIDController::reset() {
  integral_ = 0.0f;
  previous_measurement_ = 0.0f;
  first_update_ = true;
}
