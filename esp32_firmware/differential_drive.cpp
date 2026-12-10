#include "differential_drive.h"

constexpr float PI = 3.14159265358979323846f;

WheelTarget calculateWheelRPM(float linear_velocity, float angular_velocity,
                              float wheel_radius, float wheel_base) {
  const float left_velocity =
      linear_velocity - (angular_velocity * wheel_base / 2.0f);

  const float right_velocity =
      linear_velocity + (angular_velocity * wheel_base / 2.0f);

  constexpr float RAD_TO_RPM = 60.0f / (2.0f * PI);

  return {left_velocity / wheel_radius * RAD_TO_RPM,
          right_velocity / wheel_radius * RAD_TO_RPM};
}
