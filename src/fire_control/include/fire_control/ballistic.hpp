// 弹道解算模块: 真空弹道 + 牛顿迭代求解发射仰角 (简化版, 暂不带空气阻力)
//
// 约定 (见 docs/architecture.md):
//   - odom 系 yaw 向左为正, pitch 向下为正;
//   - 本模块内部的 pitch 一律为"仰角" (向上为正), 与串口/Odom 的
//     "向下为正" 相差一个负号, 由调用方转换 (fire_control 中取负)。
#pragma once

#include <cmath>

namespace fire_control {

/// 弹道解算结果
struct BallisticResult {
  bool valid{false};         ///< 是否有解 (超出射程等情况下为 false)
  double pitch{0.0};         ///< 发射仰角 θ (rad, 向上为正)
  double fly_time{0.0};      ///< 弹丸飞行时间 (s)
};

/// 把角度归一化到 [-pi, pi]
double wrapAngle(double angle);

/// 水平方向角 (yaw): odom 系向左为正, atan2(y, x)
/// @param dx 目标相对发射点的 x 分量 (m)
/// @param dy 目标相对发射点的 y 分量 (m)
inline double directionYaw(double dx, double dy)
{
  return std::atan2(dy, dx);
}

/// 真空弹道解算: 由水平距离与高度差求发射仰角和飞行时间。
///
/// 公式 (无空气阻力):
///   t     = d / (v0 * cos θ)               水平方向匀速
///   h'    = v0 * sin θ * t - 0.5 * g * t²  竖直方向上抛
///   即 f(θ) = d·tanθ - g·d² / (2·v0²·cos²θ) - h = 0
/// 以几何瞄准角 atan2(h, d) 为初值做牛顿迭代 (最多 10 次), 收敛后校验高度残差。
///
/// @param d  水平距离 (m, >= 0)
/// @param h  高度差 (m, 目标点 z - 发射点 z)
/// @param v0 弹速 (m/s, > 0); gimbal_state.bullet_speed 有效时应传实测值
/// @param g  重力加速度 (m/s^2, 默认 9.81)
/// @return 仰角 (向上为正) 与飞行时间; 无解时 valid=false
BallisticResult solveBallistic(double d, double h, double v0, double g);

}  // namespace fire_control
