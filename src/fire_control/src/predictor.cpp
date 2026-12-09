// 迭代预测实现: 延迟链 + 车体/装甲外推 + 选点 + 弹道解算
#include "fire_control/predictor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "rclcpp/time.hpp"

#include "fire_control/ballistic.hpp"

namespace fire_control {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kConvergeEps = 1e-4;  ///< fly_time 迭代收敛阈值 (s)
constexpr double kAngleTieEps = 1e-3;  ///< 选点角误差并列容差 (rad)
constexpr double kMinOmega = 1e-6;     ///< 判定旋转的最小角速度 (rad/s)

/// 目标点相对云台指向的角误差 (odom: yaw 左正, pitch 下正)
[[maybe_unused]] double angularError(const Eigen::Vector3d & p, const GimbalPose & g)
{
  const Eigen::Vector3d dp = p - g.position;
  const double dyaw = wrapAngle(std::atan2(dp.y(), dp.x()) - g.yaw);
  const double horiz = std::hypot(dp.x(), dp.y());
  // 方向俯仰角 (odom 向下为正): 点在云台上方时为负
  const double pitch_dir = -std::atan2(dp.z(), std::max(horiz, 1e-6));
  return std::hypot(dyaw, pitch_dir - g.pitch);
}

/// 装甲相位索引相对锁定 id 参考相位的循环距离 (0..n/2)
[[maybe_unused]] int phaseDist(int index, int ref, int n)
{
  const int diff = std::abs(index - ref);
  return std::min(diff, n - diff);
}
}  // namespace

void Predictor::setParams(const DelayChain & delays, int iterations, double g, double anti_window)
{
  delays_ = delays;
  iterations_ = std::max(1, iterations);
  g_ = g;
  anti_window_ = anti_window;
}

PredictionOutput Predictor::predict(const infantry_interfaces::msg::Target & target,
                                    const GimbalPose & gimbal,
                                    double v0,
                                    const rclcpp::Time & now,
                                    SelectMode mode) const
{
  PredictionOutput out;

  // ---- 输入有效性检查 ----
  if (!target.tracking || !(v0 > 1.0)) {
    return out;
  }
  const int n = static_cast<int>(target.armors_num);
  if (n < 1 || n > 8) {
    return out;
  }
  if (!std::isfinite(target.position.x) || !std::isfinite(target.position.y) ||
      !std::isfinite(target.position.z) || !std::isfinite(target.velocity.x) ||
      !std::isfinite(target.velocity.y) || !std::isfinite(target.velocity.z) ||
      !std::isfinite(target.yaw) || !std::isfinite(target.v_yaw)) {
    return out;
  }
  const double rr1 = target.radius_1 > 0.0f ? static_cast<double>(target.radius_1) : 0.0;
  const double rr2 = target.radius_2 > 0.0f ? static_cast<double>(target.radius_2) : 0.0;
  if (rr1 <= 0.0 && rr2 <= 0.0) {
    return out;  // 半径无效, 无法展开装甲
  }

  const double t0 = rclcpp::Time(target.header.stamp).seconds();  // 图像时刻 (绝对)
  const double now_s = now.seconds();
  // 数据年龄: tracker 消息是逐帧低频发布的 (仿真 ~1Hz), 位置/朝向是 t0 时刻的估计.
  // 外推必须补上 (now - t0) 这段年龄, 否则瞄准点冻结在旧位置, 新消息来了才跳变
  // ("平移不跟随, 停一段时间再动"的根因)
  const double t_age = std::max(0.0, now_s - t0);
  const Eigen::Vector3d c0(target.position.x, target.position.y, target.position.z);
  const Eigen::Vector3d vel(target.velocity.x, target.velocity.y, target.velocity.z);

  // ---- 初始 fly_time 猜测: 云台到当前车心的距离 / 弹速 ----
  double fly = std::max(0.02, (c0 - gimbal.position).norm() / v0);

  double t_pred = delays_.fixed() + fly;
  Eigen::Vector3d center = c0;
  double veh_yaw = target.yaw;
  std::vector<ArmorPrediction> armors;
  int sel = 0;
  double d_horiz = 0.0;
  double h_diff = 0.0;
  BallisticResult br;

  // ---- 迭代: t_pred <-> fly_time 互相迭代, 收敛即止 (默认 3 次) ----
  for (int it = 0; it < iterations_; ++it) {
    t_pred = t_age + delays_.fixed() + fly;
    center = c0 + vel * t_pred;
    veh_yaw = target.yaw + target.v_yaw * t_pred;
    armors = expandArmors(center, veh_yaw, target, n);
    sel = selectArmor(armors, gimbal, mode, target, t0, now_s, n);

    const Eigen::Vector3d dp = armors[sel].position - gimbal.position;
    d_horiz = std::hypot(dp.x(), dp.y());
    h_diff = dp.z();
    br = solveBallistic(d_horiz, h_diff, v0, g_);
    // 无解 (超射程) 时用 d/v0 兜底, 保证迭代可继续
    const double fly_new = br.valid ? br.fly_time : std::max(0.02, d_horiz / v0);
    if (std::fabs(fly_new - fly) < kConvergeEps) {
      fly = fly_new;
      break;
    }
    fly = fly_new;
  }

  // ---- 最终一致化: 用收敛后的 fly_time 再展开一次, 输出瞄准量 ----
  t_pred = t_age + delays_.fixed() + fly;
  center = c0 + vel * t_pred;
  veh_yaw = target.yaw + target.v_yaw * t_pred;
  armors = expandArmors(center, veh_yaw, target, n);
  sel = selectArmor(armors, gimbal, mode, target, t0, now_s, n);

  const Eigen::Vector3d dp = armors[sel].position - gimbal.position;
  d_horiz = std::hypot(dp.x(), dp.y());
  h_diff = dp.z();
  br = solveBallistic(d_horiz, h_diff, v0, g_);

  // 几何仰角 (目标点方向) 与弹道仰角之差即重力补偿量
  const double elev_geo = std::atan2(h_diff, std::max(d_horiz, 1e-6));
  const double elev = br.valid ? br.pitch : elev_geo;

  out.valid = true;
  out.t_pred = t_pred;
  out.fly_time = fly;
  out.center = center;
  out.vehicle_yaw = veh_yaw;
  out.armors = armors;
  out.selected = sel;
  out.aim_point = armors[sel].position;
  out.distance = (out.aim_point - gimbal.position).norm();
  out.height_diff = h_diff;
  out.aim_yaw = directionYaw(dp.x(), dp.y());
  out.aim_pitch = -elev;  // odom 约定 pitch 向下为正, 仰角取负
  // 瞄准角与云台当前指向的残差 (策略开火门限用)
  out.residual = std::hypot(wrapAngle(out.aim_yaw - gimbal.yaw),
                            out.aim_pitch - gimbal.pitch);

  // 反陀螺: 计算选中装甲下一次入窗的绝对时刻
  if (mode == SelectMode::kAntiSpin) {
    out.anti_window_start = nextWindowStart(target, sel, n, gimbal.yaw, t0, now_s);
  }
  return out;
}

std::vector<ArmorPrediction> Predictor::expandArmors(
    const Eigen::Vector3d & center, double vehicle_yaw,
    const infantry_interfaces::msg::Target & target, int n) const
{
  std::vector<ArmorPrediction> armors;
  armors.reserve(static_cast<size_t>(n));
  // 对侧装甲同半径: 偶数相位用 radius_1, 奇数相位用 radius_2 (缺失时互相兜底)
  const double r_even = target.radius_1 > 0.0f ? target.radius_1 : target.radius_2;
  const double r_odd = target.radius_2 > 0.0f ? target.radius_2 : target.radius_1;
  for (int i = 0; i < n; ++i) {
    const double r = (i % 2 == 0) ? static_cast<double>(r_even) : static_cast<double>(r_odd);
    // 装甲展开角: yaw_i = yaw + pi + 2*pi*i/n
    // tracker 观测模型 xa = xc - r*cos(yaw) 表明当前跟踪装甲位于方向 yaw+pi,
    // 故基准加 pi 使 i=0 恰为当前跟踪装甲 (n=2/3/4 均自洽, n=3 不再偏 60°)
    const double yaw_i = vehicle_yaw + M_PI +
      kTwoPi * static_cast<double>(i) / static_cast<double>(n);
    ArmorPrediction a;
    a.index = i;
    a.armor_yaw = yaw_i;
    // 装甲位置 = 车心 + r*(cos(yaw_i), sin(yaw_i), 0)
    // 高度简化: 直接用车心高度 (Target 无 za 字段; dz 预留 i 奇偶 +/- dz/2 高度切换)
    a.position = center + Eigen::Vector3d(r * std::cos(yaw_i), r * std::sin(yaw_i), 0.0);
    armors.push_back(a);
  }
  return armors;
}

int Predictor::selectArmor(const std::vector<ArmorPrediction> & armors,
                           const GimbalPose & gimbal,
                           SelectMode mode,
                           const infantry_interfaces::msg::Target & target,
                           double t0, double now_s, int n) const
{
  if (armors.empty()) {
    return 0;
  }

  // 反陀螺: 选下一次最先进入"朝向云台"窗口的装甲 (即将转到朝向相机一侧)
  if (mode == SelectMode::kAntiSpin && std::fabs(target.v_yaw) > kMinOmega) {
    int best = -1;
    double best_t = std::numeric_limits<double>::infinity();
    for (const auto & a : armors) {
      const double ts = nextWindowStart(target, a.index, n, gimbal.yaw, t0, now_s);
      if (ts < best_t) {
        best_t = ts;
        best = a.index;
      }
    }
    if (best >= 0 && std::isfinite(best_t)) {
      return best;
    }
    // 窗口计算失败时退化为角误差选点
  }

  // 默认选点: 固定选 i=0 —— 即当前跟踪装甲 (expandArmors 基准 yaw+pi 所指那块).
  // 不再按"离云台指向最近"挑选: 相邻展开装甲在云台视角只差几度,
  // 瞄准抖动会让选点在相邻装甲间反复翻转, 瞄准点瞬时跳 ~0.4m (打装甲两侧的元凶).
  // 跟踪器锁定的就是 i=0, 换面后 yaw 状态已改写, i=0 自动跟随新装甲;
  // 反陀螺模式的选择逻辑在上方 kAntiSpin 分支, 不受影响
  (void)gimbal;
  return 0;
}

double Predictor::nextWindowStart(const infantry_interfaces::msg::Target & target,
                                  int index, int n,
                                  double gimbal_yaw,
                                  double t0, double now_s) const
{
  const double omega = static_cast<double>(target.v_yaw);
  if (std::fabs(omega) < kMinOmega || n < 1) {
    return std::numeric_limits<double>::infinity();
  }
  // 该装甲在图像时刻 t0 的朝向相位 (与 expandArmors 的 yaw_i 一致, 基准含 pi)
  const double base = static_cast<double>(target.yaw) + M_PI +
                      kTwoPi * static_cast<double>(index) / static_cast<double>(n);
  const double abs_omega = std::fabs(omega);
  const double period = kTwoPi / abs_omega;  // 对齐周期
  const double half_win = anti_window_ / abs_omega;

  // 入窗时刻必须不早于 now: 需要对齐时刻 >= now + 角度窗/|omega|
  const double need = now_s + half_win;
  // 距 t0 最近的一次对齐: base + omega*(t - t0) = gimbal_yaw + 2*pi*k
  double t_align = t0 + wrapAngle(gimbal_yaw - base) / omega;
  if (t_align < need) {
    // 按周期推进到满足条件的第一次对齐 (此时该装甲正从一侧接近朝向,属于"即将入窗")
    t_align += std::ceil((need - t_align) / period) * period;
  }
  // 窗口起点 = 对齐时刻 - 角度窗/|omega| (相位进入 +/-anti_window 的时刻)
  return t_align - half_win;
}

}  // namespace fire_control
