#pragma once

class VelocityRamp {
public:
  explicit VelocityRamp(float acceleration_limit);

  float update(float target, float dt);

  void reset(float value = 0.0f);

  float current() const;

private:
  float acceleration_limit_;
  float current_ = 0.0f;
};
