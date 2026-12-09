// 迭代预测模块: 延迟链 + 车体/装甲外推 + 选点 + 弹道解算 (julyfun/Z_LION 思路简化版)
//
// 核心思路:
//   总预测时间 t_pred = detect_latency + send_latency + control_latency
//                      + fire_latency + fly_time
//   由当前目标点算 t_pred -> 外推车心与各装甲位置 -> 重新选点并解弹道得到新的
//   fly_time -> 再算 t_pred ... 迭代若干次 (默认 3 次) 直至 fly_time 收敛。
#pragma once

#include <limits>
#include <vector>

#include "Eigen/Core"
#include "rclcpp/time.hpp"

#include "infantry_interfaces/msg/gimbal_state.hpp"
#include "infantry_interfaces/msg/target.hpp"

namespace fire_control {

/// 固定延迟链 (单位 s), 从图像时刻到击发指令执行各环节的延迟
struct DelayChain {
  double detect{0.02};    ///< 检测延迟 (图像时刻 -> 检测完成)
  double send{0.005};     ///< 发送延迟 (视觉发出指令 -> 串口/下位机收到)
  double control{0.015};  ///< 控制延迟 (下位机收到 -> 云台开始响应)
  double fire{0.01};      ///< 击发延迟 (开火指令 -> 摩擦轮打出弹丸)
  /// 固定延迟合计 (不含 fly_time)
  double fixed() const { return detect + send + control + fire; }
};

/// 云台位姿 (odom 系), 预测选点与弹道解算的基准
struct GimbalPose {
  bool valid{false};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 云台位置 (odom, m)
  double yaw{0.0};    ///< 云台指向 yaw (odom, 向左为正)
  double pitch{0.0};  ///< 云台指向 pitch (odom, 向下为正)
};

/// 单块装甲在 t_pred 时刻的预测信息
struct ArmorPrediction {
  int index{0};           ///< 装甲相位索引 i (0 .. armors_num-1)
  double armor_yaw{0.0};  ///< 该装甲朝向角 (odom, = 车体朝向 + 2*pi*i/n)
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 装甲中心位置 (odom, m)
};

/// 选点模式
enum class SelectMode {
  kAngular,   ///< 角误差最小且距离近 (平动/跟随)
  kAntiSpin,  ///< 反陀螺: 选下一次最先进入"朝向云台"窗口的装甲
};

/// 预测输出 (一次完整迭代收敛后的结果)
struct PredictionOutput {
  bool valid{false};
  double t_pred{0.0};    ///< 总预测时间 (s) = 固定延迟链 + fly_time
  double fly_time{0.0};  ///< 弹道飞行时间 (s)
  double distance{0.0};  ///< 云台到目标点的空间距离 (m, 跟随策略距离门限用)
  double height_diff{0.0};  ///< 目标点相对云台的高度差 (m, 目标 - 云台)
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};  ///< 车心预测位置 (odom, m)
  double vehicle_yaw{0.0};  ///< 车体朝向预测值 (odom, rad)
  std::vector<ArmorPrediction> armors;  ///< 各块装甲的预测位置
  int selected{0};        ///< 选中装甲的下标
  Eigen::Vector3d aim_point{Eigen::Vector3d::Zero()};  ///< 目标点 = 选中装甲预测位置
  double aim_yaw{0.0};    ///< 瞄准 yaw (odom, 向左为正, 已含弹道方向)
  double aim_pitch{0.0};  ///< 瞄准 pitch (odom, 向下为正, 已含弹道补偿)
  double residual{0.0};   ///< 瞄准角与云台当前指向的角误差 (rad)
  /// 反陀螺专用: 选中装甲下一次进入"朝向云台"窗口的绝对时刻 (s, 节点时钟);
  /// 无效为 +infinity
  double anti_window_start{std::numeric_limits<double>::infinity()};
};

/// 预测器 (无内部可变状态, 线程不安全但单线程节点内安全)
class Predictor {
public:
  /// 配置延迟链、迭代次数、重力加速度与反陀螺角度窗
  /// @param anti_window 反陀螺角度窗 (rad), 同时用于计算入窗时刻
  void setParams(const DelayChain & delays, int iterations, double g, double anti_window);

  /// 对一帧 Target 做迭代预测
  /// @param target     跟踪器输出 (odom 系, tracking 必须为 true)
  /// @param gimbal     云台当前位姿 (选点的角误差基准)
  /// @param v0         弹速 (m/s, > 0)
  /// @param now        当前节点时钟 (反陀螺窗口绝对时刻用)
  /// @param mode       选点模式
  PredictionOutput predict(const infantry_interfaces::msg::Target & target,
                           const GimbalPose & gimbal,
                           double v0,
                           const rclcpp::Time & now,
                           SelectMode mode) const;

private:
  /// 把车心 + 车体朝向展开为 n 块装甲的位置
  /// 高度简化: 全部取车心高度 (Target 无 za 字段; dz 预留 i 奇偶 +/- dz/2 交替)
  std::vector<ArmorPrediction> expandArmors(const Eigen::Vector3d & center,
                                            double vehicle_yaw,
                                            const infantry_interfaces::msg::Target & target,
                                            int n) const;

  /// 选目标装甲
  int selectArmor(const std::vector<ArmorPrediction> & armors,
                  const GimbalPose & gimbal,
                  SelectMode mode,
                  const infantry_interfaces::msg::Target & target,
                  double t0, double now_s, int n) const;

  /// 反陀螺: 计算装甲 index 下一次进入 |朝向 - 云台指向| < anti_window 的绝对时刻 (s)
  /// 只统计"正在接近"的一侧 (相位角速度方向朝向云台当前指向)
  double nextWindowStart(const infantry_interfaces::msg::Target & target,
                         int index, int n,
                         double gimbal_yaw,
                         double t0, double now_s) const;

  DelayChain delays_;
  int iterations_{3};
  double g_{9.81};
  double anti_window_{0.05};
};

}  // namespace fire_control
