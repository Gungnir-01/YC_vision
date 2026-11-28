// io/serial.hpp — POSIX termios 串口封装（不依赖第三方 serial 库）
#ifndef IO__SERIAL_HPP
#define IO__SERIAL_HPP

#include <cstddef>
#include <cstdint>
#include <string>

namespace io
{
class Serial
{
public:
  Serial() = default;
  Serial(const std::string & port, int baud);
  ~Serial();

  Serial(const Serial &) = delete;
  Serial & operator=(const Serial &) = delete;

  void open(const std::string & port, int baud);
  void close();
  bool is_open() const;

  // 返回读取到的字节数，0 表示超时，-1 表示错误
  int read(std::uint8_t * buffer, std::size_t size);

  // 在 timeout_ms 内读满 size 字节
  bool read_exact(std::uint8_t * buffer, std::size_t size, int timeout_ms);

  bool write(const std::uint8_t * data, std::size_t size);

  void flush_input();

private:
  int fd_ = -1;
  std::string port_;
  int baud_ = 0;
};
}  // namespace io

#endif  // IO__SERIAL_HPP
