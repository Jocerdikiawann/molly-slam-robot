#pragma once

#include <string>
#include <vector>

class SerialTransport {
public:
  SerialTransport() = default;
  ~SerialTransport();

  SerialTransport(const SerialTransport &) = delete;
  SerialTransport &operator=(const SerialTransport &) = delete;

  bool openPort(const std::string &port, int baudrate);
  void closePort();

  bool isOpen() const;

  // mengambil semua baris lengkap yang tersedia
  std::vector<std::string> readLines();

  // mengirim satu baris command
  bool writeLine(const std::string &line);

private:
  int fd_ = -1;
  std::string buffer_;

  static constexpr std::size_t MAX_BUFFER_SIZE = 4096;
  static constexpr std::size_t MAX_LINE_SIZE = 256;

  bool configurePort(int baudrate);
};
