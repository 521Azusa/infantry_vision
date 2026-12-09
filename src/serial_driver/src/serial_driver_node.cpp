// serial_driver: 串口节点 (协议 v1.0 视觉端)
// - 接收线程: 每 10ms poll, 逐字节状态机解析 0xA5 帧 -> /gimbal_state + TF
// - 发送: 订阅 /aim_command, 100Hz 限频发送 0x5A 瞄准帧
// - 失联: >100ms 无有效帧 -> 停止广播 TF 并 WARN (fire_control 侧自行超时停火)
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include "infantry_interfaces/msg/aim_command.hpp"
#include "infantry_interfaces/msg/gimbal_state.hpp"
#include "serial_driver/protocol.hpp"
#include "serial_driver/serial_port.hpp"

using namespace std::chrono_literals;
using serial_driver::AimCommandPacket;
using serial_driver::FrameParser;
using serial_driver::GimbalStatePacket;
using serial_driver::ParsedFrame;

class SerialDriverNode : public rclcpp::Node
{
public:
  SerialDriverNode()
  : Node("serial_driver")
  {
    // ---- 参数声明 (默认值 + serial.yaml 覆盖) ----
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);
    timestamp_offset_ = declare_parameter<double>("timestamp_offset", 0.004);  // s
    publish_rate_limit_ = declare_parameter<double>("publish_rate_limit", 100.0);  // Hz
    flip_yaw_ = declare_parameter<bool>("flip_yaw", false);
    flip_pitch_ = declare_parameter<bool>("flip_pitch", false);
    frame_id_ = declare_parameter<std::string>("frame_id", "odom");
    child_frame_id_ = declare_parameter<std::string>("child_frame_id", "gimbal_link");
    reconnect_interval_ = declare_parameter<double>("reconnect_interval", 2.0);  // s
    link_timeout_ = declare_parameter<double>("link_timeout", 0.1);  // s, 协议约定 100ms

    // ---- 发布/订阅/TF ----
    gimbal_state_pub_ = create_publisher<infantry_interfaces::msg::GimbalState>(
      "/gimbal_state", rclcpp::QoS(10));
    aim_cmd_sub_ = create_subscription<infantry_interfaces::msg::AimCommand>(
      "/aim_command", rclcpp::QoS(10),
      [this](infantry_interfaces::msg::AimCommand::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lk(cmd_mutex_);
        latest_cmd_ = *msg;  // 取最新瞄准指令
        has_cmd_ = true;
      });
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // ---- 发送限频定时器 (100Hz 上限) ----
    const double period = 1.0 / (publish_rate_limit_ > 0.0 ? publish_rate_limit_ : 100.0);
    send_timer_ = create_wall_timer(
      std::chrono::duration<double>(period),
      std::bind(&SerialDriverNode::send_timer_cb, this));

    // ---- 接收线程 ----
    rx_thread_ = std::thread(&SerialDriverNode::rx_loop, this);

    RCLCPP_INFO(
      get_logger(), "serial_driver 启动: %s @ %d, 发送上限 %.0f Hz",
      port_.c_str(), baud_, publish_rate_limit_);
  }

  ~SerialDriverNode() override
  {
    running_ = false;
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    serial_.close();
  }

private:
  // ================= 接收线程 =================
  void rx_loop()
  {
    // 解析回调: 在接收线程中执行
    parser_.set_frame_callback(
      [this](const ParsedFrame & f) { on_frame(f); });
    parser_.set_error_callback([this]() { ++crc_err_count_; });

    std::uint8_t rbuf[256];
    auto last_open_attempt = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    bool open_failed_logged = false;

    while (running_) {
      // ---- 打开/重连: 失败每 reconnect_interval 秒重试并 WARN ----
      if (!serial_.is_open()) {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_open_attempt >= std::chrono::duration<double>(reconnect_interval_)) {
          last_open_attempt = now;
          if (serial_.open(port_, baud_)) {
            open_failed_logged = false;
            parser_.reset();
            RCLCPP_INFO(get_logger(), "串口已打开: %s @ %d", port_.c_str(), baud_);
          } else if (!open_failed_logged) {
            RCLCPP_WARN(
              get_logger(), "打开串口失败: %s (%s), 每 %.1fs 重试",
              port_.c_str(), std::strerror(errno), reconnect_interval_);
            open_failed_logged = true;
          } else {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), static_cast<int>(reconnect_interval_ * 1000),
              "打开串口失败: %s, 重试中", port_.c_str());
          }
        }
        std::this_thread::sleep_for(50ms);
        continue;
      }

      // ---- 每 10ms poll 一次串口, 可读则读空 ----
      const int pr = serial_.poll_readable(10);  // 10ms 超时节拍
      if (pr < 0) {
        RCLCPP_WARN(get_logger(), "串口 poll 失败, 关闭并准备重连");
        serial_.close();
        link_alive_ = false;
        continue;
      }
      if (pr > 0) {
        const ssize_t n = serial_.read(rbuf, sizeof(rbuf));
        if (n < 0) {
          RCLCPP_WARN(get_logger(), "串口读错误, 关闭并准备重连: %s", std::strerror(errno));
          serial_.close();
          link_alive_ = false;
          continue;
        }
        if (n > 0) {
          parser_.feed(rbuf, static_cast<std::size_t>(n));
        }
      }

      check_link_timeout();
    }
  }

  // 校验通过的 0xA5 帧 -> 填 GimbalState 广播
  void on_frame(const ParsedFrame & f)
  {
    if (f.cmd != serial_driver::CMD_GIMBAL_STATE ||
      f.data_len != serial_driver::GIMBAL_STATE_PAYLOAD_LEN)
    {
      return;  // 非云台状态帧 (协议 v1.0 只定义 cmd=0x01)
    }

    GimbalStatePacket pkt;
    std::memcpy(&pkt, f.payload.data(), sizeof(pkt));  // 小端平台直接 memcpy

    // 丢帧统计: seq 回退/跳跃 = 丢帧; 每 100 帧打印一次
    if (has_last_seq_) {
      const auto expect = static_cast<std::uint8_t>(last_seq_ + 1);
      if (f.seq != expect) {
        const auto lost = static_cast<std::uint8_t>(f.seq - expect);  // mod 256
        lost_frames_ += lost;
      }
      ++frames_since_report_;
      if (frames_since_report_ >= 100) {
        RCLCPP_INFO(
          get_logger(), "串口接收统计: 近 100 帧, 累计丢帧 %u, CRC/长度错误 %u",
          lost_frames_, crc_err_count_);
        frames_since_report_ = 0;
        crc_err_count_ = 0;  // 周期清零
      }
    }
    last_seq_ = f.seq;
    has_last_seq_ = true;

    // ---- 填 GimbalState ----
    infantry_interfaces::msg::GimbalState msg;
    // 时间戳 = 主机收到时刻 - timestamp_offset (补偿传输延迟)
    msg.header.stamp = now() - rclcpp::Duration::from_seconds(timestamp_offset_);
    msg.header.frame_id = frame_id_;
    msg.yaw = pkt.yaw;
    msg.pitch = pkt.pitch;
    msg.roll = pkt.roll;
    msg.bullet_speed = pkt.bullet_speed;
    msg.detect_color = pkt.detect_color;
    msg.control_mode = pkt.control_mode;
    msg.shoot_ready = pkt.shoot_ready != 0;

    last_valid_time_ = std::chrono::steady_clock::now();

    gimbal_state_pub_->publish(msg);
    publish_tf(msg);
  }

  // 广播 odom -> gimbal_link (协议 yaw 向左正/pitch 向下正, 直接作 RPY)
  void publish_tf(const infantry_interfaces::msg::GimbalState & msg)
  {
    if (!link_alive_) {
      link_alive_ = true;
      RCLCPP_INFO(get_logger(), "电控链路恢复, 恢复 TF 广播");
    }

    double roll = msg.roll;
    double pitch = msg.pitch;
    double yaw = msg.yaw;
    if (flip_yaw_) {
      yaw = -yaw;
    }
    if (flip_pitch_) {
      pitch = -pitch;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg.header.stamp;
    tf.header.frame_id = frame_id_;
    tf.child_frame_id = child_frame_id_;
    tf.transform.translation.x = 0.0;
    tf.transform.translation.y = 0.0;
    tf.transform.translation.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);  // 四元数由 RPY 得到
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
  }

  // >link_timeout 未收到有效帧: 停止 TF + WARN (fire_control 侧自行超时停火)
  void check_link_timeout()
  {
    if (!link_alive_) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_valid_time_).count();
    if (dt > link_timeout_) {
      link_alive_ = false;
      RCLCPP_WARN(
        get_logger(),
        "电控失联 %.0fms 无有效帧, 停止 TF 广播 (fire_control 应自行超时停火)",
        link_timeout_ * 1000.0);
    }
  }

  // ================= 发送 =================
  void send_timer_cb()
  {
    if (!serial_.is_open()) {
      return;
    }

    infantry_interfaces::msg::AimCommand cmd;
    {
      std::lock_guard<std::mutex> lk(cmd_mutex_);
      if (!has_cmd_) {
        return;  // 还没收到瞄准指令, 不发
      }
      cmd = latest_cmd_;  // 取最新一条
    }

    // packed 结构体逐字段填充 (小端平台直接赋值)
    AimCommandPacket pkt{};
    pkt.yaw = cmd.yaw;
    pkt.pitch = cmd.pitch;
    pkt.yaw_speed = cmd.yaw_speed;
    pkt.pitch_speed = cmd.pitch_speed;
    pkt.shoot = cmd.shoot ? 1u : 0u;
    pkt.strategy = cmd.strategy;
    pkt.reserved[0] = 0;
    pkt.reserved[1] = 0;

    // 组 0x5A 帧: CRC 覆盖 header 到 payload
    std::vector<std::uint8_t> frame;
    std::vector<std::uint8_t> payload(serial_driver::AIM_COMMAND_PAYLOAD_LEN);
    std::memcpy(payload.data(), &pkt, sizeof(pkt));
    const std::size_t total = serial_driver::build_frame(
      serial_driver::FRAME_HEADER_VISION2MCU, tx_seq_++,
      serial_driver::CMD_GIMBAL_STATE, payload.data(),
      static_cast<std::uint8_t>(serial_driver::AIM_COMMAND_PAYLOAD_LEN), frame);

    // 全量写出 (write_all 内部处理 partial write)
    if (!serial_.write_all(frame.data(), total)) {
      RCLCPP_WARN(get_logger(), "串口写错误, 关闭并准备重连");
      serial_.close();
    }
  }

  // ---- 成员 ----
  std::string port_;
  int baud_ = 115200;
  double timestamp_offset_ = 0.004;
  double publish_rate_limit_ = 100.0;
  bool flip_yaw_ = false;
  bool flip_pitch_ = false;
  std::string frame_id_;
  std::string child_frame_id_;
  double reconnect_interval_ = 2.0;
  double link_timeout_ = 0.1;

  serial_driver::SerialPort serial_;
  FrameParser parser_;
  std::thread rx_thread_;
  std::atomic<bool> running_{true};

  rclcpp::Publisher<infantry_interfaces::msg::GimbalState>::SharedPtr gimbal_state_pub_;
  rclcpp::Subscription<infantry_interfaces::msg::AimCommand>::SharedPtr aim_cmd_sub_;
  rclcpp::TimerBase::SharedPtr send_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // 最新瞄准指令
  std::mutex cmd_mutex_;
  infantry_interfaces::msg::AimCommand latest_cmd_;
  bool has_cmd_ = false;
  std::uint8_t tx_seq_ = 0;

  // 接收统计
  std::uint8_t last_seq_ = 0;
  bool has_last_seq_ = false;
  std::uint32_t lost_frames_ = 0;
  std::uint32_t crc_err_count_ = 0;
  int frames_since_report_ = 0;

  // 链路状态
  std::chrono::steady_clock::time_point last_valid_time_;
  std::atomic<bool> link_alive_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialDriverNode>());
  rclcpp::shutdown();
  return 0;
}
