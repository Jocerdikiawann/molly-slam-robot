#pragma once

struct OdometryState {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;

  double linear_velocity = 0.0;
  double angular_velocity = 0.0;
};

class DifferentialOdometry {
public:
  DifferentialOdometry(double wheel_radius, double wheel_base);

  bool update(double left_rpm, double right_rpm, double dt);

  const OdometryState &state() const;

  void reset();

private:
  double wheel_radius_;
  double wheel_base_;

  OdometryState state_;
};
