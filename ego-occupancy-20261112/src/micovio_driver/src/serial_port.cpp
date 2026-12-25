#include "micovio/serial_port.hpp"
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <system_error>
#include <unistd.h>

namespace micovio {
namespace {
speed_t lineSpeed(int baud) {
  switch (baud) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("Unsupported baud rate");
  }
}
[[noreturn]] void fail(const std::string& operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}
}  // namespace

SerialPort::SerialPort(const std::string& path, int baud) {
  const auto speed = lineSpeed(baud);
  fd_ = open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) fail(path);
  try {
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0) fail("serial lock");
    if (tcgetattr(fd_, &saved_) < 0) fail("tcgetattr");
    termios cfg = saved_;
    cfmakeraw(&cfg);
    cfg.c_iflag &= ~(IXON | IXOFF | IXANY);
    cfg.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    cfg.c_cflag |= CS8 | CREAD | CLOCAL;
    cfg.c_cc[VMIN] = 1;
    cfg.c_cc[VTIME] = 0;
    if (cfsetispeed(&cfg, speed) || cfsetospeed(&cfg, speed) ||
        tcsetattr(fd_, TCSANOW, &cfg)) fail("configure UART");
  } catch (...) {
    close(fd_);
    throw;
  }
}

SerialPort::~SerialPort() {
  tcsetattr(fd_, TCSANOW, &saved_);
  close(fd_);
}

std::size_t SerialPort::receive(uint8_t* data, std::size_t capacity) {
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = poll(&pfd, 1, 100);
  if (ready == 0 || (ready < 0 && errno == EINTR)) return 0;
  if (ready < 0) fail("poll");
  if (!(pfd.revents & POLLIN)) throw std::runtime_error("UART disconnected");
  const ssize_t n = read(fd_, data, capacity);
  if (n < 0 && (errno == EAGAIN || errno == EINTR)) return 0;
  if (n < 0) fail("read");
  if (!n) throw std::runtime_error("UART EOF");
  return static_cast<std::size_t>(n);
}
}  // namespace micovio
