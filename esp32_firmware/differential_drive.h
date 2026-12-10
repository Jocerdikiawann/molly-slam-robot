#pragma once

struct WheelTarget {
  float left_rpm;
  float right_rpm;
};

WheelTarget calculateWheelRPM(float linear_velocity, float angular_velocity,
                              float wheel_radius, float wheel_base);
