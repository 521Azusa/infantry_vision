// 火控节点: 订阅 /tracker/target、/gimbal_state、/buff_target,
// 经 迭代预测 -> 弹道解算 -> 策略状态机, 以 100Hz 上限发布 /aim_command;
// debug 时另发 /fire_control/debug_marker (预测点 + 瞄准点)。
#pragma once

#include <memory>
#include <optional>
#include <string>

#include "Eigen/Core"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "infantry_interfaces/msg/aim_command.hpp"
#include "infantry_interfaces/msg/buff_target.hpp"
#include "infantry_interfaces/msg/gimbal_state.hpp"
#include "infantry_interfaces/msg/target.hpp"

#include "fire_control/predictor.hpp"
#include "fire_control/strategy.hpp"

namespace fire_control {

/// 能量机关瞄准结果 (odom 系)
struct BuffAim {
  double yaw{0.0};    ///< 瞄准 yaw (odom, 向左为正)
  double pitch{0.0};  ///< 瞄准 pitch (odom, 向下为正, 已含弹道补偿)
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};  ///< 反投影得到的目标点 (odom, 调试用)
};

class FireControlNode : public rclcpp::Node {
public:
  explicit FireControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Target = infantry_interfaces::msg::Target;
  using GimbalState = infantry_interfaces::msg::GimbalState;
  using BuffTarget = infantry_interfaces::msg::BuffTarget;
  using AimCommand = infantry_interfaces::msg::AimCommand;

  // ---- 参数 ----
  void declareParameters();

  // ---- 话题回调 (Humble 推荐 shared_ptr<const MessageT>) ----
  void onTarget(const Target::ConstSharedPtr msg);
  void onGimbal(const GimbalState::ConstSharedPtr msg);
  void onBuff(const BuffTarget::ConstSharedPtr msg);
  /// 100Hz 定时器: 用最新缓存数据计算并发布一帧 AimCommand (只发最新, 不排队)
  void onTimer();

  // ---- 辅助 ----
  /// 实测弹速优先 (bullet_speed > 0), 否则用参数默认值
  double currentBulletSpeed() const;
  /// 云台位姿: yaw/pitch 来自 GimbalState, 位置来自 TF (odom->gimbal_link, 失败回退原点)
  GimbalPose currentGimbalPose();
  /// 把某坐标系下的点变换到 odom (TF 不可用返回 false)
  bool transformToOdom(const std::string & frame, const Eigen::Vector3d & p_in,
                       Eigen::Vector3d & p_out);
  /// 能量机关: 像素 -> 相机系射线 -> TF 转 odom -> 弹道补偿 (简化实现, 后续改真 PnP)
  std::optional<BuffAim> computeBuffAim(const GimbalPose & gp);
  /// debug 标记: 预测点 (绿) + 瞄准点 (红)
  void publishMarkers(const PredictionOutput & pred, const GimbalPose & gp,
                      const rclcpp::Time & stamp);
  void publishBuffMarkers(const BuffAim & aim, const GimbalPose & gp,
                          const rclcpp::Time & stamp);
  /// 前馈角速度: 连续两帧瞄准角差 / dt, 一阶低通 (alpha = 0.5)
  void updateFeedforward(AimCommand & cmd, const rclcpp::Time & stamp);

  // ---- 参数值 (declare_parameter 带默认值, yaml 中显式给出) ----
  double bullet_speed_{23.0};        ///< 默认弹速 (m/s)
  double g_{9.81};                   ///< 重力加速度 (m/s^2)
  double detect_latency_{0.02};      ///< 检测延迟 (s)
  double send_latency_{0.005};       ///< 发送延迟 (s)
  double control_latency_{0.015};    ///< 控制延迟 (s)
  double fire_latency_{0.01};        ///< 击发延迟 (s)
  int predict_iterations_{3};        ///< 迭代预测次数
  double shoot_angle_thres_{0.03};   ///< 平动开火残差角门限 (rad)
  double follow_angle_thres_{0.06};  ///< 跟随开火残差角门限 (rad)
  double anti_spin_window_{0.05};    ///< 反陀螺开火窗口 (rad/s 同值, 见 README)
  double anti_spin_hysteresis_{0.02};///< 反陀螺窗口时间滞回 (s)
  double min_follow_distance_{1.0};  ///< 跟随开火最小距离 (m)
  double max_follow_distance_{4.0};  ///< 跟随开火最大距离 (m)
  double buff_distance_{3.5};        ///< 能量机关默认深度 (m)
  double cam_fx_{1807.0};            ///< 相机内参 (与 camera_info.yaml 同值, 必须标定)
  double cam_fy_{1807.0};
  double cam_cx_{720.0};
  double cam_cy_{540.0};
  int lost_timeout_ms_{100};         ///< gimbal_state/buff_target 失联超时 (ms)
  int target_timeout_ms_{500};       ///< tracker/target 新鲜度超时 (ms); 目标话题为低频, 不能沿用 100ms
  double publish_rate_{100.0};       ///< AimCommand 发布频率 (Hz, 上限 100)
  bool debug_{false};                ///< 是否发布 debug_marker

  // ---- 输入缓存 ----
  std::optional<Target> target_;
  std::optional<Target> last_good_target_;  ///< 最近一次 tracking==true 的目标 (回瞄用)
  std::optional<GimbalState> gimbal_;
  std::optional<BuffTarget> buff_;
  rclcpp::Time target_rx_time_;   ///< /tracker/target 最近收到时刻
  rclcpp::Time gimbal_rx_time_;   ///< /gimbal_state 最近收到时刻
  rclcpp::Time buff_rx_time_;     ///< /buff_target 最近收到时刻

  // ---- 计算组件 ----
  Predictor predictor_;
  Strategy strategy_;

  // ---- TF ----
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // ---- 通信 ----
  rclcpp::Subscription<Target>::SharedPtr target_sub_;
  rclcpp::Subscription<GimbalState>::SharedPtr gimbal_sub_;
  rclcpp::Subscription<BuffTarget>::SharedPtr buff_sub_;
  rclcpp::Publisher<AimCommand>::SharedPtr aim_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // ---- 前馈状态 ----
  bool ff_init_{false};
  bool ff_freeze_{false};   ///< 静止目标/无目标时冻结前馈 (防瞄准抖动放大成假前馈)
  double aim_smooth_tau_{0.1};   ///< 瞄准角输出低通时间常数 (s), 0=禁用
  bool have_smooth_{false};
  double smoothed_yaw_{0.0};
  double smoothed_pitch_{0.0};
  double last_smooth_stamp_{0.0};
  double prev_cmd_yaw_{0.0};
  double prev_cmd_pitch_{0.0};
  rclcpp::Time prev_ff_stamp_;
  double ff_yaw_speed_{0.0};
  double ff_pitch_speed_{0.0};

  // ---- 上次发布的瞄准角 (云台失联时保持输出) ----
  double last_aim_yaw_{0.0};
  double last_aim_pitch_{0.0};
};

}  // namespace fire_control
