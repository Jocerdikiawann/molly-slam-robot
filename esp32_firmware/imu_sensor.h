#pragma once

struct ImuData {
  float ax;
  float ay;
  float az;

  float gx;
  float gy;
  float gz;
};

bool imuBegin();
bool imuUpdate(ImuData &data);
