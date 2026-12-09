// 弹道解算实现: 真空弹道 + 牛顿迭代 (简化版, 暂不带空气阻力)
#include "fire_control/ballistic.hpp"

#include <algorithm>
#include <cmath>

namespace fire_control {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kNewtonIters = 10;   // 牛顿迭代最大次数
constexpr double kConvergeEps = 1e-6;  // 迭代收敛阈值 (rad)
constexpr double kVerifyTol = 0.05;    // 高度残差校验容差 (m)
constexpr double kMinCos = 1e-6;       // cos 下限, 防止除零
}  // namespace

double wrapAngle(double angle)
{
  // 归一化到 [-pi, pi]
  double a = std::fmod(angle + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

BallisticResult solveBallistic(double d, double h, double v0, double g)
{
  BallisticResult res;
  if (!(v0 > 1e-3) || !(g > 0.0)) {
    return res;
  }
  d = std::max(0.0, d);

  // 水平距离近似为 0: 竖直上抛/下落特解
  if (d < 1e-6) {
    if (h >= 0.0) {
      // 竖直上抛: h = v0*t - 0.5*g*t^2 -> t = (v0 - sqrt(v0^2 - 2*g*h)) / g (先到达的根)
      const double disc = v0 * v0 - 2.0 * g * h;
      if (disc < 0.0) {
        return res;  // 打不到该高度
      }
      res.valid = true;
      res.pitch = kPi / 2.0;
      res.fly_time = (v0 - std::sqrt(disc)) / g;
      if (!(res.fly_time > 0.0)) {
        res.fly_time = (v0 + std::sqrt(disc)) / g;
      }
    } else {
      // 竖直下落 (向下为正的落点): |h| = v0*t + 0.5*g*t^2 -> t = (sqrt(v0^2 + 2*g*|h|) - v0)/g
      res.valid = true;
      res.pitch = -kPi / 2.0;
      res.fly_time = (std::sqrt(v0 * v0 + 2.0 * g * std::fabs(h)) - v0) / g;
      if (!(res.fly_time > 0.0)) {
        res.fly_time = 1e-3;
      }
    }
    return res;
  }

  // 目标方程 f(θ) = d·tanθ - g·d²/(2·v0²·cos²θ) - h = 0
  // 导数     f'(θ) = d·sec²θ · (1 - (g·d/v0²)·tanθ)
  // 初值取几何瞄准仰角 atan2(h, d), 牛顿迭代最多 10 次
  double theta = std::atan2(h, d);
  for (int i = 0; i < kNewtonIters; ++i) {
    // 仰角限制在接近竖直但不越界, 防止 sec² 发散
    theta = std::min(std::max(theta, -kPi / 2.0 + 0.02), kPi / 2.0 - 0.02);
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double tan_t = s / c;
    const double sec2 = 1.0 / (c * c);
    const double f = d * tan_t - g * d * d * sec2 / (2.0 * v0 * v0) - h;
    const double fp = d * sec2 * (1.0 - (g * d / (v0 * v0)) * tan_t);
    if (std::fabs(fp) < 1e-12) {
      break;
    }
    const double step = f / fp;
    theta -= step;
    if (std::fabs(step) < kConvergeEps) {
      break;
    }
  }
  theta = std::min(std::max(theta, -kPi / 2.0 + 0.02), kPi / 2.0 - 0.02);
  if (!std::isfinite(theta)) {
    return res;
  }

  // 飞行时间与高度校验 (超出射程等无解情况在此剔除)
  const double c = std::cos(theta);
  if (std::fabs(c) < kMinCos) {
    return res;
  }
  const double fly = d / (v0 * c);
  const double h_check = v0 * std::sin(theta) * fly - 0.5 * g * fly * fly;
  if (!(fly > 0.0) || std::fabs(h_check - h) > kVerifyTol) {
    return res;  // 无解 (弹丸打不到目标点)
  }
  res.valid = true;
  res.pitch = theta;
  res.fly_time = fly;
  return res;
}

}  // namespace fire_control
