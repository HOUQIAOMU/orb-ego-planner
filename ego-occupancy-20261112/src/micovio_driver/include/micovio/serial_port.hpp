#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <termios.h>

namespace micovio {
class SerialPort {
 public:
  SerialPort(const std::string& path, int baud);
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;
  // Returns zero after a timeout or signal, throws on a disconnect.
  std::size_t receive(uint8_t* data, std::size_t capacity);

 private:
  int fd_;
  termios saved_{};
};
}  // namespace micovio
