#include "io/serial.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace io
{
namespace
{
speed_t baud_to_speed(int baud)
{
  switch (baud) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 500000:
      return B500000;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    case 2000000:
      return B2000000;
    default:
      throw std::runtime_error("unsupported serial baudrate: " + std::to_string(baud));
  }
}
}  // namespace

Serial::Serial(const std::string & port, int baud) { open(port, baud); }

Serial::~Serial() { close(); }

void Serial::open(const std::string & port, int baud)
{
  close();

  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY);
  if (fd < 0) {
    throw std::runtime_error("failed to open serial '" + port + "': " + std::strerror(errno));
  }

  termios tty{};
  if (tcgetattr(fd, &tty) != 0) {
    ::close(fd);
    throw std::runtime_error("tcgetattr failed for '" + port + "': " + std::strerror(errno));
  }

  cfmakeraw(&tty);
  tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  tty.c_cflag |= CS8 | CLOCAL | CREAD;
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cc[VMIN] = 0;   // 读超时由 VTIME 控制
  tty.c_cc[VTIME] = 1;  // 100 ms

  const speed_t speed = baud_to_speed(baud);
  if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
    ::close(fd);
    throw std::runtime_error("cfsetispeed/cfsetospeed failed for '" + port + "'");
  }

  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    ::close(fd);
    throw std::runtime_error("tcsetattr failed for '" + port + "': " + std::strerror(errno));
  }

  tcflush(fd, TCIOFLUSH);

  fd_ = fd;
  port_ = port;
  baud_ = baud;
}

void Serial::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool Serial::is_open() const { return fd_ >= 0; }

int Serial::read(std::uint8_t * buffer, std::size_t size)
{
  if (fd_ < 0) return -1;
  if (size == 0) return 0;

  while (true) {
    const ssize_t ret = ::read(fd_, buffer, size);
    if (ret >= 0) return static_cast<int>(ret);
    if (errno == EINTR) continue;
    return -1;
  }
}

bool Serial::read_exact(std::uint8_t * buffer, std::size_t size, int timeout_ms)
{
  if (fd_ < 0) return false;

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  std::size_t received = 0;

  while (received < size) {
    if (std::chrono::steady_clock::now() >= deadline) return false;

    const int ret = read(buffer + received, size - received);
    if (ret < 0) return false;
    if (ret == 0) continue;
    received += static_cast<std::size_t>(ret);
  }
  return true;
}

bool Serial::write(const std::uint8_t * data, std::size_t size)
{
  if (fd_ < 0) return false;

  std::size_t sent = 0;
  while (sent < size) {
    const ssize_t ret = ::write(fd_, data + sent, size - sent);
    if (ret < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    sent += static_cast<std::size_t>(ret);
  }
  return true;
}

void Serial::flush_input()
{
  if (fd_ >= 0) tcflush(fd_, TCIFLUSH);
}
}  // namespace io
