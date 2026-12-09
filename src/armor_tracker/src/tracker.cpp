// tracker.cpp
// 跟踪器实现: 异常过滤 -> SORT 式状态机 -> 数据关联 -> EKF predict/update
// 以及反陀螺关键的换面处理 handleArmorJump
#include "armor_tracker/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace armor_tracker
{

Tracker::Tracker(const TrackerParams & params)
: params_(params)
{
  reset();
}

void Tracker::reset()
{
  ekf_.reset(ExtendedKalmanFilter::Vec9::Zero());
  state_ = TrackState::LOST;
  id_ = 0;
  armors_num_ = 4;
  hits_ = 0;
  last_match_stamp_ = 0.0;
  last_stamp_ = 0.0;
  has_stamp_ = false;
  radius_1_ = params_.radius_init;
  radius_2_ = params_.radius_init;
  dz_ = 0.0;
}

std::vector<ArmorObservation> Tracker::filter(
  const std::vector<ArmorObservation> & observations) const
{
  std::vector<ArmorObservation> valid;
  valid.reserve(observations.size());
  for (const auto & o : observations) {
    // 异常过滤: 高度越界
    if (std::abs(o.za) > params_.za_max) {
      continue;
    }
    // 异常过滤: 水平距离过远 (odom 原点即车体位置)
    if (std::hypot(o.xa, o.ya) > params_.max_armor_distance) {
      continue;
    }
    valid.push_back(o);
  }
  return valid;
}

uint8_t Tracker::inferArmorsNum(const ArmorObservation & obs)
{
  // 大装甲 + 编号 3/4/5 → 2 (平衡步兵只有上下两块大装甲)
  if (obs.type == 1 && (obs.number == 3 || obs.number == 4 || obs.number == 5)) {
    return 2;
  }
  // 编号 7 → 3 (前哨站三块装甲)
  if (obs.number == 7) {
    return 3;
  }
  // 其余 → 4 (常规步兵/英雄/工程等)
  return 4;
}

void Tracker::createTrack(const ArmorObservation & obs, double stamp_sec)
{
  // 初始目标选离图像中心最近的装甲 (调用方已选好, 此处直接用)
  const double r0 = params_.radius_init;
  ExtendedKalmanFilter::Vec9 x = ExtendedKalmanFilter::Vec9::Zero();
  // 观测模型 xa = xc - r*cos(yaw) 反解车心
  x(kXc) = obs.xa + r0 * std::cos(obs.yaw);
  x(kYc) = obs.ya + r0 * std::sin(obs.yaw);
  x(kZa) = obs.za;
  x(kYaw) = obs.yaw;
  x(kR) = r0;
  // 位置/速度/角速度初值: 速度默认置 0, 由后续帧收敛;
  // 若是原位附近重捕获 (<1m), 沿用上次速度估计 —— 目标多半仍在平移,
  // 速度从 0 重新收敛期间预测持续落后, 0.5m/s 级速度会再次丢失
  if (has_last_track_) {
    const double cdx = obs.xa - last_track_x_;
    const double cdy = obs.ya - last_track_y_;
    const double cdz = obs.za - last_track_z_;
    if (cdx * cdx + cdy * cdy + cdz * cdz < 1.0) {
      x(kVxc) = last_track_vx_;
      x(kVyc) = last_track_vy_;
      x(kVza) = last_track_vz_;
    }
  }
  ekf_.reset(x);

  state_ = TrackState::DETECTING;
  hits_ = 1;
  id_ = obs.number;
  armors_num_ = inferArmorsNum(obs);
  last_match_stamp_ = stamp_sec;
  radius_1_ = r0;
  radius_2_ = r0;
  dz_ = 0.0;
  last_track_x_ = obs.xa;
  last_track_y_ = obs.ya;
  last_track_z_ = obs.za;
  last_track_vx_ = x(kVxc);
  last_track_vy_ = x(kVyc);
  last_track_vz_ = x(kVza);
  has_last_track_ = true;
}

int Tracker::associate(
  const std::vector<ArmorObservation> & observations, bool & need_jump,
  double dt_gap) const
{
  need_jump = false;
  if (state_ == TrackState::LOST || observations.empty()) {
    return -1;
  }

  // 由当前状态预测当前装甲板位置与 yaw
  const auto & x = ekf_.state();
  const double pred_x = x(kXc) - x(kR) * std::cos(x(kYaw));
  const double pred_y = x(kYc) - x(kR) * std::sin(x(kYaw));
  const double pred_z = x(kZa);
  const double pred_yaw = x(kYaw);

  int best_normal = -1;
  double best_normal_dist = std::numeric_limits<double>::max();
  int best_jump = -1;
  double best_jump_dist = std::numeric_limits<double>::max();

  // 速度自适应匹配门限: EKF 预测已含速度外推, 门限只需覆盖速度估计误差.
  // 低帧率(仿真 1Hz)下快速目标帧间位移很大, 固定 0.5m 门限必然失配
  const double speed = std::sqrt(
    x(kVxc) * x(kVxc) + x(kVyc) * x(kVyc) + x(kVza) * x(kVza));
  const double gate = std::min(
    1.5, params_.max_match_distance + speed * std::min(dt_gap, 1.0) * 0.5);

  // 换面几何先验: 装甲对称布局下换面 yaw 跳变接近 2π/n 的整数倍
  const double sector =
    6.283185307179586 / static_cast<double>(std::max(2, static_cast<int>(armors_num_)));
  const double r_cur = std::max(x(kR), 0.1);

  for (size_t i = 0; i < observations.size(); ++i) {
    const auto & o = observations[i];

    // 条件1: number 相同; 任一方为 0 (未知) 时放宽为任意
    const bool num_ok =
      (o.number == id_) || (o.number == 0) || (id_ == 0);
    if (!num_ok) {
      continue;
    }

    // 条件2: 预测装甲位置 L2 距离 < 自适应门限
    const double dist = std::sqrt(
      (o.xa - pred_x) * (o.xa - pred_x) +
      (o.ya - pred_y) * (o.ya - pred_y) +
      (o.za - pred_z) * (o.za - pred_z));
    if (dist >= gate) {
      continue;
    }

    // 条件3: yaw 差
    const double yaw_diff = std::abs(normalizeAngle(o.yaw - pred_yaw));
    if (yaw_diff > kJumpYawDiff) {
      // yaw 差 > 1.0 rad: 位置匹配但朝向突变 → 换面候选.
      // 真实换面的跳变角接近 2π/n 整数倍, 且新装甲必在回转半径上;
      // PnP 朝向离群值两条都不满足 → 拒绝, 防止误换面造成瞄准点大跳
      const double nearest = std::round(yaw_diff / sector) * sector;
      const bool angle_ok =
        nearest > 0.5 && std::fabs(yaw_diff - nearest) < 0.25 * sector;
      const double dist_center = std::sqrt(
        (o.xa - x(kXc)) * (o.xa - x(kXc)) +
        (o.ya - x(kYc)) * (o.ya - x(kYc)));
      const bool radius_ok = std::fabs(dist_center - r_cur) < 0.4 * r_cur;
      if (!angle_ok || !radius_ok) {
        continue;  // 离群观测, 整条拒绝
      }
      if (dist < best_jump_dist) {
        best_jump = static_cast<int>(i);
        best_jump_dist = dist;
      }
    } else if (yaw_diff <= params_.max_match_yaw_diff) {
      // 正常匹配
      if (dist < best_normal_dist) {
        best_normal = static_cast<int>(i);
        best_normal_dist = dist;
      }
    }
    // yaw 差落在 (max_match_yaw_diff, kJumpYawDiff] 之间 → 拒绝该关联
  }

  // ---- 第二阶段 (仅当一阶段全部失配): 放宽门限再扫一遍 ----
  // 目标加减速/换向时速度估计滞后 → 预测位置偏离真值, 严格门限持续失配;
  // 若不放宽就死锁: 速度错 → 匹配不上 → 速度永远得不到修正 →
  // 准心沿旧方向越走越远. 放宽后取最近观测即可 —— 匹配上任意一块装甲,
  // EKF 新息几帧内就把位置/速度拉回; 误配到同车另一块装甲由换面逻辑消化.
  // 状态过期时半径校验无意义, 换面候选这里只做角度合理性校验
  if (best_normal < 0 && best_jump < 0) {
    const double gate2 = std::min(3.0, gate * 4.0);
    for (size_t i = 0; i < observations.size(); ++i) {
      const auto & o = observations[i];
      const bool num_ok =
        (o.number == id_) || (o.number == 0) || (id_ == 0);
      if (!num_ok) {
        continue;
      }
      const double dist = std::sqrt(
        (o.xa - pred_x) * (o.xa - pred_x) +
        (o.ya - pred_y) * (o.ya - pred_y) +
        (o.za - pred_z) * (o.za - pred_z));
      if (dist >= gate2) {
        continue;
      }
      const double yaw_diff = std::abs(normalizeAngle(o.yaw - pred_yaw));
      if (yaw_diff <= params_.max_match_yaw_diff) {
        if (dist < best_normal_dist) {
          best_normal = static_cast<int>(i);
          best_normal_dist = dist;
        }
      }
      // 注: 放宽阶段不接受换面候选 —— 失配期间状态已过期, 换面几何校验
      // 不可靠; 接受侧装甲会造成瞄准点在装甲间反复跳变 (乱飘)
    }
  }

  // 优先普通匹配 (同一面朝向一致), 无普通匹配时才接受换面候选
  if (best_normal >= 0) {
    need_jump = false;
    return best_normal;
  }
  if (best_jump >= 0) {
    need_jump = true;
    return best_jump;
  }
  return -1;
}

void Tracker::handleArmorJump(const ArmorObservation & obs)
{
  const double old_za = ekf_.state()(kZa);
  const double old_yaw = ekf_.state()(kYaw);

  // 1. yaw 改写 = 旧 yaw + 最近的合法换面跳变 (2π/n 整数倍), 并保持连续.
  //    不直接采用观测 yaw: 观测含 PnP 朝向噪声, 直接改写会引入与
  //    装甲对称布局不符的偏角, 造成瞄准点漂移
  const double sector =
    6.283185307179586 / static_cast<double>(std::max(2, static_cast<int>(armors_num_)));
  const double delta = normalizeAngle(obs.yaw - old_yaw);
  const double snapped = std::round(delta / sector) * sector;
  if (std::fabs(snapped) > 0.5) {
    ekf_.overwriteYaw(old_yaw + snapped);
  } else {
    ekf_.overwriteYaw(obs.yaw);  // 兜底 (正常不会走到)
  }

  // 2. 换面: 交换两组回转半径标签, 双板高度差取反
  //    (radius_1 恒为"当前装甲组", radius_2 为"对面组")
  std::swap(radius_1_, radius_2_);
  if (std::abs(dz_) < 1e-3) {
    // dz 尚无有效初值: 用本次换面造成的高度跳变初始化
    // 新 dz (对面−当前) = 旧当前高度 − 新当前高度
    const double measured = old_za - obs.za;
    if (std::abs(measured) > kDzInitThreshold) {
      dz_ = measured;
    }
  } else {
    dz_ = -dz_;  // 常规路径: 换面后对面/当前互换, 符号翻转
  }

  // 3. 当前装甲回转半径切到新面 (swap 后 radius_1_ 即新当前面的半径)
  ekf_.mutableState()(kR) = radius_1_;
  ekf_.clampRadius(params_.ekf);
}

TrackerOutput Tracker::process(
  const std::vector<ArmorObservation> & raw_observations, double stamp_sec)
{
  const auto observations = filter(raw_observations);

  // ---- 丢失超时: 距上次匹配超过 lost_time_thres → 放弃目标 ----
  if (state_ != TrackState::LOST && has_stamp_ &&
    (stamp_sec - last_match_stamp_) > params_.lost_time_thres)
  {
    reset();
  }

  // ---- 无目标: 尝试从本帧创建 ----
  // 重捕获优先选离"上次跟踪装甲位置"最近的观测 (目标平移后, 离图像中心
  // 最近的可能是侧面装甲 —— 投影小、PnP 噪声大、难命中); 从未跟踪过
  // 才退回"离图像中心最近"准则
  if (state_ == TrackState::LOST) {
    if (!observations.empty()) {
      size_t best = 0;
      double best_cost = std::numeric_limits<double>::max();
      // 历史位置只在"目标基本还在原地"(<1m)时信任 (短丢失/灭灯闪烁);
      // 目标已走远则退回图像中心准则, 防止在旧位置附近锁到任意装甲
      bool use_last = has_last_track_;
      if (use_last) {
        for (size_t i = 0; i < observations.size(); ++i) {
          const double dx = observations[i].xa - last_track_x_;
          const double dy = observations[i].ya - last_track_y_;
          const double dz2 = observations[i].za - last_track_z_;
          const double cost = std::sqrt(dx * dx + dy * dy + dz2 * dz2);
          if (cost < best_cost) {
            best_cost = cost;
            best = i;
          }
        }
        if (best_cost > 1.0) {
          use_last = false;
        }
      }
      if (!use_last) {
        best = 0;
        best_cost = std::numeric_limits<double>::max();
        for (size_t i = 0; i < observations.size(); ++i) {
          if (observations[i].dist_to_image_center < best_cost) {
            best_cost = observations[i].dist_to_image_center;
            best = i;
          }
        }
      }
      createTrack(observations[best], stamp_sec);
    }
    last_stamp_ = stamp_sec;
    has_stamp_ = true;
    return makeOutput();
  }

  // ---- EKF 预测 (匀速直线 + 匀角速) ----
  if (has_stamp_ && stamp_sec > last_stamp_) {
    ekf_.predict(stamp_sec - last_stamp_, params_.ekf);
  }

  // ---- 数据关联 ----
  bool need_jump = false;
  const int idx = associate(
    observations, need_jump,
    has_stamp_ ? std::max(0.0, stamp_sec - last_stamp_) : 0.5);

  if (idx >= 0) {
    const auto & o = observations[idx];

    // 换面处理 (匹配上但 yaw 差 > 1.0 rad): 改写 yaw + swap 双板参数
    if (need_jump) {
      handleArmorJump(o);
    }

    // 构造 4 维观测与观测噪声 R (对角: r_xyz_factor*|z| 距离缩放 + r_yaw)
    ExtendedKalmanFilter::Vec4 z;
    z << o.xa, o.ya, o.za, o.yaw;
    const double range = std::sqrt(
      o.xa * o.xa + o.ya * o.ya + o.za * o.za);
    double r_xyz = params_.ekf.r_xyz_factor * range;
    // 大新息 (放宽阶段从 2~3m 外抓回的观测) 时放大观测噪声, 让修正渐进;
    // 否则速度状态会被一次性踢飞, 预测过冲后来回震荡 (乱飘)
    {
      const auto & xs = ekf_.state();
      const double px = xs(kXc) - xs(kR) * std::cos(xs(kYaw));
      const double py = xs(kYc) - xs(kR) * std::sin(xs(kYaw));
      const double innov = std::sqrt(
        (o.xa - px) * (o.xa - px) + (o.ya - py) * (o.ya - py) +
        (o.za - xs(kZa)) * (o.za - xs(kZa)));
      const double scale = std::min(
        2.0, std::max(1.0, innov / params_.max_match_distance));
      r_xyz *= scale;
    }
    ExtendedKalmanFilter::Mat4 R = ExtendedKalmanFilter::Mat4::Zero();
    R(kObsXa, kObsXa) = r_xyz;
    R(kObsYa, kObsYa) = r_xyz;
    R(kObsZa, kObsZa) = r_xyz;
    R(kObsYaw, kObsYaw) = params_.ekf.r_yaw;
    ekf_.update(z, R);

    // 当前装甲组半径与 EKF r 状态同步 (换面时作为"离开面"的半径存入 radius_2)
    radius_1_ = ekf_.state()(kR);

    // 更新跟踪属性
    id_ = o.number;
    armors_num_ = inferArmorsNum(o);
    ++hits_;
    last_match_stamp_ = stamp_sec;
    last_track_x_ = o.xa;
    last_track_y_ = o.ya;
    last_track_z_ = o.za;
    last_track_vx_ = ekf_.state()(kVxc);
    last_track_vy_ = ekf_.state()(kVyc);
    last_track_vz_ = ekf_.state()(kVza);
    has_last_track_ = true;

    // 状态机推进
    if (state_ == TrackState::DETECTING &&
      hits_ >= params_.tracking_thres)
    {
      state_ = TrackState::TRACKING;  // 连续命中达到阈值, 确认目标
    } else if (state_ == TrackState::TEMP_LOST) {
      state_ = TrackState::TRACKING;  // 丢失后重新匹配, 恢复跟踪
    }
  } else {
    // 未匹配: 状态机丢失分支
    if (state_ == TrackState::DETECTING) {
      // 间歇丢帧 (命中灭灯闪烁/远距漏检) 时衰减确认计数而不是清零,
      // 有净证据积累就能确认; 计数归零才放弃回 LOST
      hits_ = (hits_ > 0) ? hits_ - 1 : 0;
      if (hits_ == 0) {
        reset();  // 未确认即丢失 → 回 LOST
      }
    } else if (state_ == TrackState::TRACKING) {
      state_ = TrackState::TEMP_LOST;  // 短暂丢失, 继续预测
      hits_ = 0;
    }
    // TEMP_LOST 未匹配: 保持滑行, 超时由下次进入时的 lost_time_thres 检查
  }

  last_stamp_ = stamp_sec;
  has_stamp_ = true;
  return makeOutput();
}

TrackerOutput Tracker::makeOutput() const
{
  TrackerOutput out;
  if (state_ == TrackState::LOST) {
    return out;  // has_track = false
  }

  const auto & x = ekf_.state();
  out.has_track = true;
  // TEMP_LOST (短暂丢帧) 也视为跟踪中: 命中灭灯/漏检造成的瞬时丢帧
  // 不应立即停火, 由 lost_time_thres 兜底真正的丢失
  out.tracking = (state_ == TrackState::TRACKING || state_ == TrackState::TEMP_LOST);
  out.id = id_;
  out.armors_num = armors_num_;
  out.x = x(kXc);
  out.y = x(kYc);
  out.z = x(kZa);
  out.vx = x(kVxc);
  out.vy = x(kVyc);
  out.vz = x(kVza);
  out.yaw = x(kYaw);      // 连续化输出, 未 wrap 到 [-pi,pi]
  out.v_yaw = x(kVyaw);   // 反陀螺判断用角速度
  out.radius_1 = radius_1_;
  out.radius_2 = radius_2_;
  out.dz = dz_;
  return out;
}

}  // namespace armor_tracker
