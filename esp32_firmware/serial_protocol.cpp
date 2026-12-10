#include "serial_protocol.h"

#include <cctype>
#include <cmath>
#include <cstdio>

bool SerialProtocol::poll(HardwareSerial &serial, DriveCommand &command) {
  bool command_ready = false;

  while (serial.available() > 0) {
    const char c = static_cast<char>(serial.read());

    if (c == '\n') {
      if (!overflow_) {
        buffer_[buffer_index_] = '\0';

        if (parseLine(buffer_, command)) {
          command_ready = true;
        }
      }

      buffer_index_ = 0;
      overflow_ = false;
      continue;
    }

    if (overflow_) {
      continue;
    }

    if (buffer_index_ < BUFFER_SIZE - 1) {
      buffer_[buffer_index_++] = c;
    } else {
      // takeout satu baris yang kepanjangan
      overflow_ = true;
    }
  }

  return command_ready;
}

bool SerialProtocol::parseLine(const char *line, DriveCommand &command) {
  float linear = 0.0f;
  float angular = 0.0f;
  int consumed = 0;

  const int parsed =
      std::sscanf(line, "CMD,%f,%f%n", &linear, &angular, &consumed);

  if (parsed != 2) {
    return false;
  }

  while (line[consumed] != '\0') {
    if (!std::isspace(static_cast<unsigned char>(line[consumed]))) {
      return false;
    }

    consumed++;
  }

  if (!std::isfinite(linear) || !std::isfinite(angular)) {
    return false;
  }

  command.linear_velocity = linear;
  command.angular_velocity = angular;

  return true;
}
