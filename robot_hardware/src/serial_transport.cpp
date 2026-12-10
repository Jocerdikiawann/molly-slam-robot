#include "robot_hardware/serial_transport.hpp"

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

SerialTransport::~SerialTransport() { closePort(); }

bool SerialTransport::openPort(const std::string &port, int baudrate) {
  closePort();

  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);

  if (fd_ < 0) {
    return false;
  }

  if (!configurePort(baudrate)) {
    closePort();
    return false;
  }

  buffer_.clear();
  return true;
}

void SerialTransport::closePort() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }

  buffer_.clear();
}

bool SerialTransport::isOpen() const { return fd_ >= 0; }

bool SerialTransport::configurePort(int baudrate) {
  speed_t speed;

  switch (baudrate) {
  case 115200:
    speed = B115200;
    break;

  case 921600:
    speed = B921600;
    break;

  default:
    return false;
  }

  termios tty{};

  if (tcgetattr(fd_, &tty) != 0) {
    return false;
  }

  cfmakeraw(&tty);

  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;

  tty.c_cflag &= ~CRTSCTS;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
    return false;
  }

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    return false;
  }

  return true;
}

std::vector<std::string> SerialTransport::readLines() {
  std::vector<std::string> lines;

  if (fd_ < 0) {
    return lines;
  }

  char chunk[256];

  while (true) {
    const ssize_t count = ::read(fd_, chunk, sizeof(chunk));

    if (count > 0) {
      buffer_.append(chunk, static_cast<std::size_t>(count));

      if (buffer_.size() > MAX_BUFFER_SIZE) {
        // data terlalu besar dianggap tidak valid
        buffer_.clear();
        continue;
      }

      std::size_t newline_pos;

      while ((newline_pos = buffer_.find('\n')) != std::string::npos) {

        std::string line = buffer_.substr(0, newline_pos);
        buffer_.erase(0, newline_pos + 1);

        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }

        if (line.size() <= MAX_LINE_SIZE) {
          lines.push_back(std::move(line));
        }
      }

      continue;
    }

    if (count == 0) {
      break;
    }

    if (errno == EINTR) {
      continue;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      break;
    }

    // error serial lainnya
    closePort();
    break;
  }

  return lines;
}

bool SerialTransport::writeLine(const std::string &line) {
  if (fd_ < 0) {
    return false;
  }

  std::string message = line;

  if (message.empty() || message.back() != '\n') {
    message.push_back('\n');
  }

  std::size_t written = 0;

  while (written < message.size()) {
    const ssize_t count =
        ::write(fd_, message.data() + written, message.size() - written);

    if (count > 0) {
      written += static_cast<std::size_t>(count);
      continue;
    }

    if (count < 0 && errno == EINTR) {
      continue;
    }

    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {

      pollfd descriptor{};
      descriptor.fd = fd_;
      descriptor.events = POLLOUT;

      if (::poll(&descriptor, 1, 20) > 0) {
        continue;
      }
    }

    return false;
  }

  return true;
}
