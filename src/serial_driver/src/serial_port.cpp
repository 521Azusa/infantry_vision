// POSIX termios 串口实现
#include "serial_driver/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace serial_driver
{

namespace
{

// 波特率映射 (仅常用档位)
speed_t to_speed_t(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::configure()
{
  struct termios tty {};
  if (tcgetattr(fd_, &tty) != 0) {
    return false;
  }

  const speed_t speed = to_speed_t(baud_);
  cfsetospeed(&tty, speed);
  cfsetispeed(&tty, speed);

  // 8N1, 无奇偶校验, 1 停止位
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  // 关闭硬件流控
  tty.c_cflag &= ~CRTSCTS;
  // 忽略载波检测, 打开即就绪
  tty.c_cflag |= CLOCAL | CREAD;

  // 原始模式: 不回显, 不处理特殊字符
  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR);
  tty.c_oflag &= ~OPOST;

  // 非阻塞 read: 无数据立即返回 0
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    return false;
  }
  tcflush(fd_, TCIOFLUSH);  // 清空残留数据
  return true;
}

bool SerialPort::open(const std::string & port, int baud)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }

  // 非阻塞打开, 避免打开设备时阻塞
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }

  port_ = port;
  baud_ = baud;
  if (!configure()) {
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  // 配置完成后恢复为阻塞语义由 VMIN/VTIME 控制; 读仍走 O_NONBLOCK 由 poll 驱动
  return true;
}

void SerialPort::close()
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void SerialPort::close_threadsafe()
{
  close();
}

bool SerialPort::is_open() const
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  return fd_ >= 0;
}

ssize_t SerialPort::read(std::uint8_t * buf, std::size_t max_len)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ < 0) {
    return -1;
  }
  const ssize_t n = ::read(fd_, buf, max_len);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;  // 无数据
    }
    return -1;  // 真实错误(如设备被拔出)
  }
  return n;
}

int SerialPort::poll_readable(int timeout_ms)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ < 0) {
    return -1;
  }
  struct pollfd pfd {};
  pfd.fd = fd_;
  pfd.events = POLLIN;
  const int ret = ::poll(&pfd, 1, timeout_ms);
  if (ret < 0) {
    if (errno == EINTR) {
      return 0;
    }
    return -1;
  }
  if (ret == 0) {
    return 0;  // 超时
  }
  if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    return -1;  // 设备被拔出等
  }
  return (pfd.revents & POLLIN) ? 1 : 0;
}

bool SerialPort::write_all(const std::uint8_t * buf, std::size_t len)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ < 0) {
    return false;
  }
  std::size_t off = 0;
  while (off < len) {
    const ssize_t n = ::write(fd_, buf + off, len - off);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        // 缓冲区满, 短暂等待后重试
        usleep(1000);
        continue;
      }
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    off += static_cast<std::size_t>(n);  // 处理 partial write
  }
  return true;
}

}  // namespace serial_driver
