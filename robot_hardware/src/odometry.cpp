#include "robot_hardware/odometry.hpp"

#include <cmath>
#include <stdexcept>

DifferentialOdometry::DifferentialOdometry(double wheel_radius,
                                           double wheel_base)
    : wheel_radius_(wheel_radius), wheel_base_(wheel_base) {

  if (wheel_radius_ <= 0.0 || wheel_base_ <= 0.0) {
    throw std::invalid_argument("Wheel radius and wheel base must be positive");
  }
}

bool DifferentialOdometry::update(double left_rpm, double right_rpm,
                                  double dt) {
  if (!std::isfinite(left_rpm) || !std::isfinite(right_rpm) ||
      !std::isfinite(dt) || dt <= 0.0 || dt > 0.5) {
    return false;
  }

  constexpr double RPM_TO_RAD_S = 2.0 * M_PI / 60.0;

  const double omega_left = left_rpm * RPM_TO_RAD_S;
  const double omega_right = right_rpm * RPM_TO_RAD_S;

  const double velocity_left = wheel_radius_ * omega_left;
  const double velocity_right = wheel_radius_ * omega_right;

  const double linear_velocity = (velocity_right + velocity_left) / 2.0;

  const double angular_velocity =
      (velocity_right - velocity_left) / wheel_base_;

  // midpoint integration
  const double midpoint_heading = state_.heading + angular_velocity * dt / 2.0;

  state_.x += linear_velocity * std::cos(midpoint_heading) * dt;

  state_.y += linear_velocity * std::sin(midpoint_heading) * dt;

  state_.heading += angular_velocity * dt;

  // normalize heading to [-pi, pi]
  state_.heading =
      std::atan2(std::sin(state_.heading), std::cos(state_.heading));

  state_.linear_velocity = linear_velocity;
  state_.angular_velocity = angular_velocity;

  return true;
}

const OdometryState &DifferentialOdometry::state() const { return state_; }

void DifferentialOdometry::reset() { state_ = OdometryState{}; }
