
#pragma once

struct PIDConfig {
  float kp;
  float ki;
  float kd;

  float output_min;
  float output_max;

  float integral_min;
  float integral_max;
};

class PIDController {
public:
  explicit PIDController(const PIDConfig &config);

  float update(float setpoint, float measurement, float dt);

  void reset();

private:
  PIDConfig config_;

  float integral_ = 0.0f;
  float previous_measurement_ = 0.0f;

  bool first_update_ = true;
};
