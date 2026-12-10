#pragma once

#include <Arduino.h>

struct DriveCommand {
  float linear_velocity;
  float angular_velocity;
};

class SerialProtocol {
public:
  bool poll(HardwareSerial &serial, DriveCommand &command);

private:
  static constexpr size_t BUFFER_SIZE = 80;

  char buffer_[BUFFER_SIZE]{};
  size_t buffer_index_ = 0;
  bool overflow_ = false;

  bool parseLine(const char *line, DriveCommand &command);
};
