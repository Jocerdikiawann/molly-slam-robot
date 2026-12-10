#include "motor_controller.h"

#include "motor.h"
#include "pid.h"

#include <cmath>

//  initial value (experimental).
// TODO: tuning berdasarkan respons motor.
static const PIDConfig LEFT_PID_CONFIG = {
    2.0f,    // Kp
    4.0f,    // Ki
    0.0f,    // Kd
    -255.0f, // Minimum PWM
    255.0f,  // Maximum PWM
    -100.0f, // Integral minimum
    100.0f   // Integral maximum
};

static const PIDConfig RIGHT_PID_CONFIG = {2.0f,   4.0f,    0.0f,  -255.0f,
                                           255.0f, -100.0f, 100.0f};

static PIDController left_pid(LEFT_PID_CONFIG);
static PIDController right_pid(RIGHT_PID_CONFIG);

static float target_left_rpm = 0.0f;
static float target_right_rpm = 0.0f;

void velocityControllerBegin() {
  left_pid.reset();
  right_pid.reset();

  target_left_rpm = 0.0f;
  target_right_rpm = 0.0f;
}

void velocityControllerSetTarget(
    float left_rpm,
    float right_rpm
) {
    // reset PID jika arah roda berubah.
    if (target_left_rpm * left_rpm < 0.0f) {
        left_pid.reset();
    }

    if (target_right_rpm * right_rpm < 0.0f) {
        right_pid.reset();
    }

    target_left_rpm = left_rpm;
    target_right_rpm = right_rpm;
}

void velocityControllerUpdate(float actual_left_rpm, float actual_right_rpm,
                              float dt) {
  if (dt <= 0.0f) {
    return;
  }

  float left_pwm = 0.0f;
  float right_pwm = 0.0f;

  if (std::fabs(target_left_rpm) >= 0.1f) {
    left_pwm = left_pid.update(target_left_rpm, actual_left_rpm, dt);
  } else {
    left_pid.reset();
  }

  if (std::fabs(target_right_rpm) >= 0.1f) {
    right_pwm = right_pid.update(target_right_rpm, actual_right_rpm, dt);
  } else {
    right_pid.reset();
  }

  motorSetLeft(static_cast<int>(left_pwm));
  motorSetRight(static_cast<int>(right_pwm));
}

void velocityControllerStop() {
  target_left_rpm = 0.0f;
  target_right_rpm = 0.0f;

  left_pid.reset();
  right_pid.reset();

  motorStop();
}
