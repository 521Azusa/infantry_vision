// 串口协议 v1.0 视觉端: 帧格式定义 + 逐字节状态机解析
// 依据 docs/serial_protocol.md 逐字节实现, 小端字节序。
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "serial_driver/crc16.hpp"

namespace serial_driver
{

// ---- 帧常量 ----
constexpr std::uint8_t FRAME_HEADER_VISION2MCU = 0x5A;  // 视觉 -> 电控
constexpr std::uint8_t FRAME_HEADER_MCU2VISION = 0xA5;  // 电控 -> 视觉
constexpr std::uint8_t CMD_GIMBAL_STATE = 0x01;         // 云台状态 / 瞄准指令共用命令字
constexpr std::uint8_t MAX_DATA_LEN = 64;               // 协议规定 data_len 上限
constexpr std::size_t FRAME_OVERHEAD = 6;               // header+len+seq+cmd+crc16(2)
constexpr std::size_t GIMBAL_STATE_PAYLOAD_LEN = 20;    // GimbalStatePacket 字节数
constexpr std::size_t AIM_COMMAND_PAYLOAD_LEN = 20;     // AimCommandPacket 字节数

// ---- 电控 -> 视觉: 云台状态 payload (packed, 小端) ----
struct __attribute__((packed)) GimbalStatePacket
{
  float yaw;                    // 云台绝对 yaw, rad, odom 系, 向左为正
  float pitch;                  // 云台绝对 pitch, rad, 向下为正
  float roll;                   // IMU roll, rad
  float bullet_speed;           // 实测弹速 m/s; 无效置 0
  std::uint8_t detect_color;    // 敌方颜色: 0=红 1=蓝
  std::uint8_t control_mode;    // 0=自瞄 1=能量机关 2=手动
  std::uint8_t shoot_ready;     // 摩擦轮就绪: 0/1
  // 注意: 协议文档此处写 reserved[5], 但 data_len=20 (文档两处明确) 与
  // "4*4 + 4 = 20 字节" 要求 u8 区共 4 字节, 故取 reserved[1]; 联调需与电控核对。
  std::uint8_t reserved[1];     // 保留, 置 0
};
static_assert(sizeof(GimbalStatePacket) == GIMBAL_STATE_PAYLOAD_LEN, "GimbalStatePacket 必须 20 字节");

// ---- 视觉 -> 电控: 瞄准指令 payload (packed, 小端) ----
struct __attribute__((packed)) AimCommandPacket
{
  float yaw;                 // 瞄准绝对 yaw, rad, odom 系
  float pitch;               // 瞄准绝对 pitch, rad
  float yaw_speed;           // yaw 前馈角速度 rad/s
  float pitch_speed;         // pitch 前馈角速度 rad/s
  std::uint8_t shoot;        // 1=开火 0=停火
  std::uint8_t strategy;     // 0=无 1=平动 2=跟随 3=反陀螺 4=能量机关
  std::uint8_t reserved[2];  // 置 0
};
static_assert(sizeof(AimCommandPacket) == AIM_COMMAND_PAYLOAD_LEN, "AimCommandPacket 必须 20 字节");

// 解析成功的一帧
struct ParsedFrame
{
  std::uint8_t header = 0;
  std::uint8_t seq = 0;
  std::uint8_t cmd = 0;
  std::array<std::uint8_t, MAX_DATA_LEN> payload{};
  std::uint8_t data_len = 0;
};

// 逐字节状态机: 搜帧头 0xA5 -> 长度 -> 收满 -> CRC16 校验
// 校验失败回退: 从当前缓冲区重新逐字节搜帧头(不整块丢弃, 防止帧头落在已收数据中)
class FrameParser
{
public:
  // 每成功解析一帧调用 cb; crc_err_cb 为 CRC/长度校验失败回调(用于统计)
  using FrameCallback = std::function<void(const ParsedFrame &)>;
  using ErrorCallback = std::function<void()>;

  void set_frame_callback(FrameCallback cb) { frame_cb_ = std::move(cb); }
  void set_error_callback(ErrorCallback cb) { error_cb_ = std::move(cb); }

  // 喂入原始字节, 内部驱动状态机
  void feed(const std::uint8_t * data, std::size_t len)
  {
    for (std::size_t i = 0; i < len; ++i) {
      feed_byte(data[i]);
    }
  }

  void reset() { state_ = State::kHeader; buf_.clear(); }

private:
  enum class State
  {
    kHeader,  // 搜帧头
    kLen,     // 收 data_len
    kSeq,     // 收 seq
    kCmd,     // 收 cmd
    kPayload, // 收 payload
    kCrcH,    // 收 CRC 高字节
    kCrcL,    // 收 CRC 低字节
  };

  // CRC 校验失败/长度非法: 回退重新搜帧头
  // 已收数据(不含当前字节)保留在 buf_ 中, 从第 1 字节起重新扫描, 避免丢掉嵌套帧头
  void fail_and_rescan()
  {
    if (error_cb_) {
      error_cb_();
    }
    std::vector<std::uint8_t> prev = std::move(buf_);
    buf_.clear();
    payload_.clear();
    state_ = State::kHeader;
    // 从原帧头的下一个字节(prev[1])开始重扫:
    // prev[0] 正是导致本次失败的帧头, 重复喂入同一字节序列会再次失败 -> 无限递归;
    // 丢弃它后, 后续字节中若嵌有新的 0xA5 帧仍可被完整解析。
    for (std::size_t i = 1; i < prev.size(); ++i) {
      feed_byte(prev[i]);
    }
  }

  void feed_byte(std::uint8_t b)
  {
    switch (state_) {
      case State::kHeader:
        if (b == FRAME_HEADER_MCU2VISION) {
          buf_.clear();
          buf_.push_back(b);
          state_ = State::kLen;
        }
        break;
      case State::kLen:
        if (b > MAX_DATA_LEN) {  // 长度非法, 丢弃
          if (error_cb_) {
            error_cb_();
          }
          buf_.clear();
          state_ = State::kHeader;
          // 当前字节可能就是帧头
          if (b == FRAME_HEADER_MCU2VISION) {
            buf_.push_back(b);
            state_ = State::kLen;
          }
          break;
        }
        data_len_ = b;
        buf_.push_back(b);
        state_ = State::kSeq;
        break;
      case State::kSeq:
        buf_.push_back(b);
        state_ = State::kCmd;
        break;
      case State::kCmd:
        buf_.push_back(b);
        payload_.clear();
        state_ = (data_len_ == 0) ? State::kCrcH : State::kPayload;
        break;
      case State::kPayload:
        buf_.push_back(b);
        payload_.push_back(b);
        if (payload_.size() == data_len_) {
          state_ = State::kCrcH;
        }
        break;
      case State::kCrcH:
        crc_lo_ = b;
        buf_.push_back(b);
        state_ = State::kCrcL;
        break;
      case State::kCrcL: {
        buf_.push_back(b);
        // 小端: 第 1 个 CRC 字节为低字节, 第 2 个为高字节
        const std::uint16_t rx_crc =
          static_cast<std::uint16_t>((static_cast<std::uint16_t>(b) << 8) | crc_lo_);
        // CRC 覆盖 header 起始到 payload 结束 = 前 4+N 字节
        const std::size_t covered = 4 + static_cast<std::size_t>(data_len_);
        const std::uint16_t calc = crc16(buf_.data(), covered);
        if (calc == rx_crc) {
          ParsedFrame f;
          f.header = buf_[0];
          f.seq = buf_[2];
          f.cmd = buf_[3];
          f.data_len = data_len_;
          for (std::size_t i = 0; i < data_len_; ++i) {
            f.payload[i] = payload_[i];
          }
          buf_.clear();
          state_ = State::kHeader;
          if (frame_cb_) {
            frame_cb_(f);
          }
        } else {
          fail_and_rescan();
        }
        break;
      }
    }
  }

  State state_ = State::kHeader;
  std::vector<std::uint8_t> buf_;       // 当前帧已收字节(header..payload+crc)
  std::vector<std::uint8_t> payload_;   // 仅 payload 部分
  std::uint8_t data_len_ = 0;
  std::uint8_t crc_lo_ = 0;
  FrameCallback frame_cb_;
  ErrorCallback error_cb_;
};

// 组一帧视觉->电控帧并计算 CRC, 写入 out(至少 4+N+2 字节), 返回总长度
inline std::size_t build_frame(
  std::uint8_t header, std::uint8_t seq, std::uint8_t cmd,
  const std::uint8_t * payload, std::uint8_t data_len,
  std::vector<std::uint8_t> & out)
{
  out.resize(FRAME_OVERHEAD + data_len);
  out[0] = header;
  out[1] = data_len;
  out[2] = seq;
  out[3] = cmd;
  for (std::uint8_t i = 0; i < data_len; ++i) {
    out[4 + i] = payload[i];
  }
  const std::uint16_t crc = crc16(out.data(), 4 + static_cast<std::size_t>(data_len));
  out[4 + data_len] = static_cast<std::uint8_t>(crc & 0xFF);  // 小端: 低字节在前
  out[5 + data_len] = static_cast<std::uint8_t>(crc >> 8);
  return out.size();
}

}  // namespace serial_driver
