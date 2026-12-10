#include "velocity_ramp.h"
#include <cmath>

VelocityRamp::VelocityRamp(float acceleration_limit)
    : acceleration_limit_(acceleration_limit) {}

float VelocityRamp::update(float target, float dt) {
  if (dt <= 0.0f) {
    return current_;
  }

  const float max_change = acceleration_limit_ * dt;
  const float difference = target - current_;

  if (std::fabs(difference) <= max_change) {
    current_ = target;
  } else {
    current_ += std::copysign(max_change, difference);
  }

  return current_;
}

void VelocityRamp::reset(float value) { current_ = value; }

float VelocityRamp::current() const { return current_; }
