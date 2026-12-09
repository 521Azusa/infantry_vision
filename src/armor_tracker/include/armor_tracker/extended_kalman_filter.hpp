// extended_kalman_filter.hpp
// 9 维 EKF: 车体中心匀速直线 + 车体匀角速 + 装甲板回转半径
// 状态向量 x = [xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r]^T
// 观测向量 z = [xa, ya, za, yaw]^T
// 观测模型: xa = xc - r*cos(yaw), ya = yc - r*sin(yaw), za = za, yaw = yaw
#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace armor_tracker
{

// 状态维数
constexpr int kStateDim = 9;
// 观测维数
constexpr int kObsDim = 4;

// 状态分量下标
enum StateIndex : int
{
  kXc = 0,   // 车体中心 x (odom)
  kVxc,      // 车体中心 x 速度
  kYc,       // 车体中心 y (odom)
  kVyc,      // 车体中心 y 速度
  kZa,       // 当前装甲板高度 (z)
  kVza,      // 装甲板高度速度
  kYaw,      // 车体朝向角 (yaw)
  kVyaw,     // 车体角速度
  kR         // 当前装甲板回转半径
};

// 观测分量下标
enum ObsIndex : int
{
  kObsXa = 0,
  kObsYa,
  kObsZa,
  kObsYaw
};

// 角度归一化到 [-pi, pi]
inline double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// 把观测 yaw 解缠到离当前状态 yaw 最近的 2*pi 等价角上 (连续化)
inline double unwrapTo(double obs_yaw, double ref_yaw)
{
  return obs_yaw + 2.0 * M_PI * std::round((ref_yaw - obs_yaw) / (2.0 * M_PI));
}

// EKF 参数 (由 tracker.yaml 提供)
struct EkfParams
{
  // 过程噪声: 位置/速度 (x, y) 均方加速度 (m^2/s^3 量级, 按 dt 幂次构造)
  double sigma2_q_xyz = 0.05;
  // 过程噪声: yaw 角加速度 (rad^2/s^3 量级)
  double sigma2_q_yaw = 5.0;
  // 过程噪声: 半径随机游走 (m^2/s)
  double sigma2_q_r = 80.0;
  // 观测噪声: xyz 对角项 = r_xyz_factor * |z| (距离越远噪声越大)
  double r_xyz_factor = 4e-4;
  // 观测噪声: yaw 对角项 (rad^2)
  double r_yaw = 5e-3;
  // 半径钳位上下限 (m)
  double radius_min = 0.12;
  double radius_max = 0.40;
};

class ExtendedKalmanFilter
{
public:
  using Vec9 = Eigen::Matrix<double, kStateDim, 1>;
  using Mat9 = Eigen::Matrix<double, kStateDim, kStateDim>;
  using Vec4 = Eigen::Matrix<double, kObsDim, 1>;
  using Mat4 = Eigen::Matrix<double, kObsDim, kObsDim>;
  // 观测雅可比 H: 4×9 (观测维 × 状态维)
  using Mat49 = Eigen::Matrix<double, kObsDim, kStateDim>;
  // 卡尔曼增益 K: 9×4 (状态维 × 观测维)
  using Mat94 = Eigen::Matrix<double, kStateDim, kObsDim>;

  ExtendedKalmanFilter() { reset(Vec9::Zero()); }

  // 用给定状态重置 (x, P)
  void reset(const Vec9 & x0);

  // 初始化协方差 (默认对角)
  void setInitCovariance(double pos_var, double vel_var, double yaw_var,
                         double vyaw_var, double r_var);

  // 过程模型预测: 匀速直线 (x,y,z) + 匀角速 (yaw) + 半径随机游走
  // dt: 距上次预测的时间步 (s)
  void predict(double dt, const EkfParams & p);

  // 观测更新: z = [xa, ya, za, yaw], R 由调用方按距离缩放给出
  // 内部对 yaw 残差做 unwrap (观测 yaw 与状态 yaw 差超过 pi 时换到最近等价角)
  void update(const Vec4 & z, const Mat4 & R);

  // 换面处理: 直接改写 yaw 状态为观测值 (unwrap 连续化), 并钳位半径
  // 由 tracker 在判定换面后调用
  void overwriteYaw(double obs_yaw);

  const Vec9 & state() const { return x_; }
  const Mat9 & covariance() const { return P_; }
  Vec9 & mutableState() { return x_; }

  // 半径钳位 [radius_min, radius_max]
  void clampRadius(const EkfParams & p);

private:
  Vec9 x_;
  Mat9 P_;
};

}  // namespace armor_tracker
