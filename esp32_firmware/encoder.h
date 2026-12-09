
#pragma once

#include <Arduino.h>

struct WheelSpeed {
  float left_rpm;
  float right_rpm;

  float left_rad_s;
  float right_rad_s;
};

void encoderBegin();

WheelSpeed encoderUpdate(float dt);

int32_t encoderGetLeftTicks();
int32_t encoderGetRightTicks();
