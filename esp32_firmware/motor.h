#pragma once

#include <Arduino.h>

void motorBegin();

void motorSetLeft(int pwm);
void motorSetRight(int pwm);

void motorStop();
