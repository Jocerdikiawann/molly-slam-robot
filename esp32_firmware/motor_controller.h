#pragma once

void velocityControllerBegin();

void velocityControllerSetTarget(float left_rpm, float right_rpm);

void velocityControllerUpdate(float actual_left_rpm, float actual_right_rpm,
                              float dt);

void velocityControllerStop();
