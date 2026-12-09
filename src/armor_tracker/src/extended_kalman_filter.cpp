// extended_kalman_filter.cpp
// EKF 实现: predict/update 分离, 过程模型按 chenjunnn 的 Q 构造 (dt 幂次),
// 观测模型 xa = xc - r*cos(yaw), ya = yc - r*sin(yaw)
#include "armor_tracker/extended_kalman_filter.hpp"

namespace armor_tracker
{

void ExtendedKalmanFilter::reset(const Vec9 & x0)
{
  x_ = x0;
  P_ = Mat9::Identity();
  // 初始不确定度: 位置 0.1, 速度 1.0, 高度 0.05, yaw 0.1, 角速度 1.0, 半径 0.01
  P_.diagonal() << 0.1, 1.0, 0.1, 1.0, 0.05, 1.0, 0.1, 1.0, 0.01;
}

void ExtendedKalmanFilter::setInitCovariance(double pos_var, double vel_var,
                                             double yaw_var, double vyaw_var,
                                             double r_var)
{
  P_.setZero();
  P_(kXc, kXc) = pos_var;
  P_(kYc, kYc) = pos_var;
  P_(kZa, kZa) = pos_var * 0.5;
  P_(kVxc, kVxc) = vel_var;
  P_(kVyc, kVyc) = vel_var;
  P_(kVza, kVza) = vel_var;
  P_(kYaw, kYaw) = yaw_var;
  P_(kVyaw, kVyaw) = vyaw_var;
  P_(kR, kR) = r_var;
}

void ExtendedKalmanFilter::predict(double dt, const EkfParams & p)
{
  if (dt <= 0.0) {
    return;
  }
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;

  // ---- 状态转移: 匀速直线 + 匀角速 + 半径随机游走 ----
  x_(kXc) += x_(kVxc) * dt;
  x_(kYc) += x_(kVyc) * dt;
  x_(kZa) += x_(kVza) * dt;
  // yaw 不做 [-pi,pi] 归一化: 保持连续 (跨 ±pi 不跳变), 为反陀螺提供干净的
  // v_yaw/yaw 输出; 角度差在残差计算时再归一化
  x_(kYaw) += x_(kVyaw) * dt;
  // r 状态本身不随时间变化 (随机游走只体现在 Q)

  // ---- 过程噪声 Q (chenjunnn 构造: 连续白噪声加速度离散化) ----
  Mat9 Q = Mat9::Zero();
  // x, y: 匀速直线模型, Q = sigma2 * [[dt^3/3, dt^2/2], [dt^2/2, dt]]
  const double q_xyz = p.sigma2_q_xyz;
  Q(kXc, kXc) = q_xyz * dt3 / 3.0;
  Q(kXc, kVxc) = q_xyz * dt2 / 2.0;
  Q(kVxc, kXc) = q_xyz * dt2 / 2.0;
  Q(kVxc, kVxc) = q_xyz * dt;
  Q(kYc, kYc) = q_xyz * dt3 / 3.0;
  Q(kYc, kVyc) = q_xyz * dt2 / 2.0;
  Q(kVyc, kYc) = q_xyz * dt2 / 2.0;
  Q(kVyc, kVyc) = q_xyz * dt;
  // z (装甲高度): 同构, 用同一 sigma2
  Q(kZa, kZa) = q_xyz * dt3 / 3.0;
  Q(kZa, kVza) = q_xyz * dt2 / 2.0;
  Q(kVza, kZa) = q_xyz * dt2 / 2.0;
  Q(kVza, kVza) = q_xyz * dt;
  // yaw: 匀角速模型, 同构
  const double q_yaw = p.sigma2_q_yaw;
  Q(kYaw, kYaw) = q_yaw * dt3 / 3.0;
  Q(kYaw, kVyaw) = q_yaw * dt2 / 2.0;
  Q(kVyaw, kYaw) = q_yaw * dt2 / 2.0;
  Q(kVyaw, kVyaw) = q_yaw * dt;
  // r: 随机游走
  Q(kR, kR) = p.sigma2_q_r * dt;

  // ---- 协方差传播: P = F P F^T + Q ----
  // F = I + A*dt (A 为连续时间系统矩阵的离散近似, 对本模型精确)
  Mat9 F = Mat9::Identity();
  F(kXc, kVxc) = dt;
  F(kYc, kVyc) = dt;
  F(kZa, kVza) = dt;
  F(kYaw, kVyaw) = dt;

  P_ = F * P_ * F.transpose() + Q;

  // 半径物理约束
  clampRadius(p);
}

void ExtendedKalmanFilter::update(const Vec4 & z, const Mat4 & R)
{
  // ---- 观测模型 h(x) 与雅可比 H ----
  const double xc = x_(kXc);
  const double yc = x_(kYc);
  const double yaw = x_(kYaw);
  const double r = x_(kR);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  Vec4 h;
  h(kObsXa) = xc - r * c;
  h(kObsYa) = yc - r * s;
  h(kObsZa) = x_(kZa);
  h(kObsYaw) = yaw;

  Mat49 H = Mat49::Zero();  // 4×9 观测雅可比
  H(kObsXa, kXc) = 1.0;
  H(kObsXa, kYaw) = r * s;     // d(-r*cos(yaw))/d(yaw) = r*sin(yaw)
  H(kObsXa, kR) = -c;
  H(kObsYa, kYc) = 1.0;
  H(kObsYa, kYaw) = -r * c;    // d(-r*sin(yaw))/d(yaw) = -r*cos(yaw)
  H(kObsYa, kR) = -s;
  H(kObsZa, kZa) = 1.0;
  H(kObsYaw, kYaw) = 1.0;

  // ---- 新息 (yaw 分量 unwrap 到最近等价角, 避免 ±2pi 跳变) ----
  Vec4 y = z - h;
  y(kObsYaw) = unwrapTo(z(kObsYaw), h(kObsYaw)) - h(kObsYaw);

  // ---- 卡尔曼增益与更新 ----
  const Mat4 S = H * P_ * H.transpose() + R;   // 新息协方差 4×4
  const Mat94 PHt = P_ * H.transpose();        // 9×4
  const Mat94 K = PHt * S.ldlt().solve(Mat4::Identity());  // 增益 9×4

  x_ += K * y;
  // yaw 保持连续, 不归一化 (残差已 unwrap)

  // Joseph 形式保证 P 对称半正定
  const Mat9 IKH = Mat9::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
  // 数值对称化
  P_ = 0.5 * (P_ + P_.transpose());
}

void ExtendedKalmanFilter::overwriteYaw(double obs_yaw)
{
  // 换面: 直接把 yaw 状态改写为观测值, 并 unwrap 到离当前状态最近的等价角,
  // 保持时间连续 (不跳 ±2pi)
  x_(kYaw) = unwrapTo(obs_yaw, x_(kYaw));
}

void ExtendedKalmanFilter::clampRadius(const EkfParams & p)
{
  if (x_(kR) < p.radius_min) {
    x_(kR) = p.radius_min;
  } else if (x_(kR) > p.radius_max) {
    x_(kR) = p.radius_max;
  }
}

}  // namespace armor_tracker
