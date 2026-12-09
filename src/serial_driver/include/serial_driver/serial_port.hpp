// POSIX termios 串口封装: 打开/配置/读写/重连, 不依赖 libserial
#pragma once

#include <cstdint>
#include <mutex>
#include <string>

namespace serial_driver
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // 打开并配置串口 (8N1, 无流控, 非阻塞)。失败返回 false, 不抛异常。
  bool open(const std::string & port, int baud);

  // 关闭串口
  void close();

  // 是否已成功打开
  bool is_open() const;

  // 读取至多 max_len 字节, 返回实际读到的字节数; 出错/未打开返回 -1
  // 非阻塞: 无数据返回 0
  ssize_t read(std::uint8_t * buf, std::size_t max_len);

  // 全量写出(处理 partial write), 返回是否全部成功
  bool write_all(const std::uint8_t * buf, std::size_t len);

  // poll 等待可读, timeout_ms 超时返回 0; 出错/未打开返回 -1; 可读返回 1
  int poll_readable(int timeout_ms);

  // 线程安全地关闭(供重连/退出时调用)
  void close_threadsafe();

private:
  bool configure();  // 应用 termios 配置

  int fd_ = -1;
  std::string port_;
  int baud_ = 115200;
  mutable std::mutex io_mutex_;  // 保护 fd_ 的读写/开关
};

}  // namespace serial_driver
