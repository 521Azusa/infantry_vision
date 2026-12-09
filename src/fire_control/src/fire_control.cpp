// 火控节点实现: 延迟链迭代预测 -> 弹道解算 -> 策略状态机 -> AimCommand
#include "fire_control/fire_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "Eigen/Geometry"

#include "fire_control/ballistic.hpp"

namespace fire_control {

namespace {
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kMaxPublishHz = 100.0;   ///< 协议约定瞄准指令上限 100Hz
constexpr double kFeedforwardAlpha = 0.5; ///< 前馈一阶低通系数
constexpr double kMaxFeedforward = 10.0;  ///< 前馈角速度跳变阈值 (rad/s), 超过视为目标切换
constexpr double kFfStaticSpeed = 0.05;   ///< 目标静止判定阈值 (m/s 与 rad/s 共用)
constexpr float kMarkerSize = 0.08f;      ///< debug 标记球直径 (m)
constexpr double kMarkerLifetime = 0.15;  ///< debug 标记存活时间 (s)

/// 构造一个球形 debug 标记
visualization_msgs::msg::Marker makeSphere(const rclcpp::Time & stamp,
                                           const std::string & ns, int id,
                                           const Eigen::Vector3d & p,
                                           float r, float g, float b)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "odom";
  m.header.stamp = stamp;
  m.ns = ns;
  m.id = id;
  m.type = visualization_msgs::msg::Marker::SPHERE;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.x = p.x();
  m.pose.position.y = p.y();
  m.pose.position.z = p.z();
  m.pose.orientation.w = 1.0;
  m.scale.x = kMarkerSize;
  m.scale.y = kMarkerSize;
  m.scale.z = kMarkerSize;
  m.color.r = r;
  m.color.g = g;
  m.color.b = b;
  m.color.a = 0.9f;
  m.lifetime = rclcpp::Duration::from_seconds(kMarkerLifetime);
  return m;
}

/// odom 系瞄准方向向量 (yaw 左正, pitch 下正)
Eigen::Vector3d aimDirection(double yaw, double pitch)
{
  return Eigen::Vector3d(std::cos(pitch) * std::cos(yaw),
                         std::cos(pitch) * std::sin(yaw),
                         -std::sin(pitch));
}
}  // namespace

FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("fire_control", options)
{
  declareParameters();

  // ---- 预测器与策略配置 ----
  DelayChain delays;
  delays.detect = detect_latency_;
  delays.send = send_latency_;
  delays.control = control_latency_;
  delays.fire = fire_latency_;
  predictor_.setParams(delays, predict_iterations_, g_, anti_spin_window_);

  StrategyParams sp;
  sp.shoot_angle_thres = shoot_angle_thres_;
  sp.follow_angle_thres = follow_angle_thres_;
  sp.anti_spin_window = anti_spin_window_;
  sp.anti_spin_hysteresis = anti_spin_hysteresis_;
  sp.min_follow_distance = min_follow_distance_;
  sp.max_follow_distance = max_follow_distance_;
  strategy_.setParams(sp);

  // 失联计时与前馈计时基准 (与节点时钟一致, 保证相减不跨时钟类型)
  target_rx_time_ = this->now();
  gimbal_rx_time_ = target_rx_time_;
  buff_rx_time_ = target_rx_time_;
  prev_ff_stamp_ = target_rx_time_;

  // ---- TF (odom -> gimbal_link -> camera_link -> camera_optical_frame) ----
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  // ---- 订阅/发布 (默认 QoS, 见 docs/architecture.md 第 2 节) ----
  target_sub_ = create_subscription<Target>(
      "/tracker/target", rclcpp::QoS(10),
      std::bind(&FireControlNode::onTarget, this, std::placeholders::_1));
  gimbal_sub_ = create_subscription<GimbalState>(
      "/gimbal_state", rclcpp::QoS(10),
      std::bind(&FireControlNode::onGimbal, this, std::placeholders::_1));
  // energy_buff 以 SensorDataQoS(BestEffort) 发布, 订阅端必须同为 BestEffort 才兼容
  buff_sub_ = create_subscription<BuffTarget>(
      "/buff_target", rclcpp::SensorDataQoS(),
      std::bind(&FireControlNode::onBuff, this, std::placeholders::_1));
  aim_pub_ = create_publisher<AimCommand>("/aim_command", rclcpp::QoS(10));
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/fire_control/debug_marker", rclcpp::QoS(10));

  // ---- 发布定时器: 限频 min(publish_rate, 100)Hz, 每次只发最新计算结果 ----
  const double rate = std::min(std::max(publish_rate_, 1.0), kMaxPublishHz);
  const auto period = std::chrono::microseconds(static_cast<int64_t>(1e6 / rate));
  timer_ = create_wall_timer(period, [this]() {onTimer();});

  RCLCPP_INFO(get_logger(),
              "fire_control 就绪: %.1f Hz, 固定延迟链合计 %.3f s (不含 fly_time)",
              rate, delays.fixed());
}

void FireControlNode::declareParameters()
{
  bullet_speed_ = declare_parameter<double>("bullet_speed", 23.0);
  g_ = declare_parameter<double>("g", 9.81);
  detect_latency_ = declare_parameter<double>("detect_latency", 0.02);
  send_latency_ = declare_parameter<double>("send_latency", 0.005);
  control_latency_ = declare_parameter<double>("control_latency", 0.015);
  fire_latency_ = declare_parameter<double>("fire_latency", 0.01);
  predict_iterations_ = declare_parameter<int>("predict_iterations", 3);
  shoot_angle_thres_ = declare_parameter<double>("shoot_angle_thres", 0.03);
  follow_angle_thres_ = declare_parameter<double>("follow_angle_thres", 0.06);
  anti_spin_window_ = declare_parameter<double>("anti_spin_window", 0.05);
  anti_spin_hysteresis_ = declare_parameter<double>("anti_spin_hysteresis", 0.02);
  min_follow_distance_ = declare_parameter<double>("min_follow_distance", 1.0);
  max_follow_distance_ = declare_parameter<double>("max_follow_distance", 4.0);
  buff_distance_ = declare_parameter<double>("buff_distance", 3.5);
  cam_fx_ = declare_parameter<double>("cam.fx", 1807.0);
  cam_fy_ = declare_parameter<double>("cam.fy", 1807.0);
  cam_cx_ = declare_parameter<double>("cam.cx", 720.0);
  cam_cy_ = declare_parameter<double>("cam.cy", 540.0);
  lost_timeout_ms_ = declare_parameter<int>("lost_timeout_ms", 100);
  target_timeout_ms_ = declare_parameter<int>("target_timeout_ms", 2500);
  aim_smooth_tau_ = declare_parameter<double>("aim_smooth_tau", 0.1);
  publish_rate_ = declare_parameter<double>("publish_rate", 100.0);
  debug_ = declare_parameter<bool>("debug", false);
}

void FireControlNode::onTarget(const Target::ConstSharedPtr msg)
{
  target_ = *msg;
  target_rx_time_ = this->now();
  // 只缓存确认跟踪过的目标: LOST 时 tracker 发的位置是全零, 不能拿来当回瞄点
  if (msg->tracking) {
    last_good_target_ = *msg;
  }
}

void FireControlNode::onGimbal(const GimbalState::ConstSharedPtr msg)
{
  gimbal_ = *msg;
  gimbal_rx_time_ = this->now();
}

void FireControlNode::onBuff(const BuffTarget::ConstSharedPtr msg)
{
  buff_ = *msg;
  buff_rx_time_ = this->now();
}

void FireControlNode::onTimer()
{
  const rclcpp::Time now_t = this->now();
  const double now_s = now_t.seconds();

  // 默认: 保持上次瞄准角 (首次启动为 0)
  double aim_yaw = last_aim_yaw_;
  double aim_pitch = last_aim_pitch_;
  PredictionOutput pred;
  bool has_pred = false;
  std::optional<BuffAim> buff_aim;

  // ---- 1) 云台状态失联判断: 超时必须停火 (协议约定) ----
  const bool gimbal_alive = gimbal_.has_value() &&
      (now_t - gimbal_rx_time_).seconds() * 1000.0 <= static_cast<double>(lost_timeout_ms_);

  if (!gimbal_alive) {
    // 失联: strategy=0, shoot=false; 仍按 publish_rate 发布心跳,
    // 电控 50ms 收不到视觉帧也会自行停火 (双保险)
    AimCommand cmd;
    cmd.header.stamp = now_t;
    cmd.header.frame_id = "odom";
    cmd.yaw = static_cast<float>(aim_yaw);
    cmd.pitch = static_cast<float>(aim_pitch);
    cmd.strategy = 0;
    cmd.shoot = false;
    updateFeedforward(cmd, now_t);
    aim_pub_->publish(cmd);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "gimbal_state 失联 (> %d ms), 火控强制停火", lost_timeout_ms_);
    return;
  }

  // ---- 2) 云台位姿与数据新鲜度 ----
  const GimbalPose gp = currentGimbalPose();

  StrategyInput in;
  in.gimbal_alive = true;
  in.control_mode = gimbal_->control_mode;
  in.shoot_ready = gimbal_->shoot_ready;
  const bool target_ok = target_.has_value() && target_->tracking &&
      (now_t - target_rx_time_).seconds() * 1000.0 <= static_cast<double>(target_timeout_ms_);
  const bool buff_ok = buff_.has_value() && buff_->valid &&
      (now_t - buff_rx_time_).seconds() * 1000.0 <= static_cast<double>(lost_timeout_ms_);
  in.buff_valid = buff_ok;
  // 静止目标判定: 打固定靶时瞄准角的微小抖动经差分会放大成假前馈,
  // 引起云台左右震荡 (弹着散布在装甲两侧的元凶之一)
  ff_freeze_ = !(target_.has_value() &&
      (std::fabs(static_cast<double>(target_->velocity.x)) > kFfStaticSpeed ||
      std::fabs(static_cast<double>(target_->velocity.y)) > kFfStaticSpeed ||
      std::fabs(static_cast<double>(target_->velocity.z)) > kFfStaticSpeed ||
      std::fabs(static_cast<double>(target_->v_yaw)) > kFfStaticSpeed));
  // RPM = |v_yaw| (rad/s) -> 转/分
  in.rpm = target_.has_value()
      ? std::fabs(static_cast<double>(target_->v_yaw)) * 60.0 / kTwoPi : 0.0;

  // ---- 3) 迭代预测 (仅自瞄模式) ----
  const bool auto_mode = (gimbal_->control_mode != 1 && gimbal_->control_mode != 2);
  if (auto_mode && target_ok) {
    // RPM >= 60 走反陀螺选点, 否则按角误差选点
    const SelectMode mode = (in.rpm >= 60.0) ? SelectMode::kAntiSpin : SelectMode::kAngular;
    pred = predictor_.predict(*target_, gp, currentBulletSpeed(), now_t, mode);
    has_pred = pred.valid;
    if (has_pred) {
      in.aim_valid = true;
      in.residual = pred.residual;
      in.distance = pred.distance;
      if (mode == SelectMode::kAntiSpin && std::isfinite(pred.anti_window_start)) {
        in.anti_valid = true;
        // 开火窗口经过时长 = now + fly_time - 窗口起始 (fly_time 对齐, 见 README)
        in.anti_fire_delta = now_s + pred.fly_time - pred.anti_window_start;
      }
    }
  } else if (gimbal_->control_mode == 1 && buff_ok) {
    // ---- 能量机关: 像素反投影 + 弹道补偿 (简化实现) ----
    buff_aim = computeBuffAim(gp);
  }

  // ---- 4) 策略状态机 ----
  const StrategyOutput so = strategy_.evaluate(in);

  // ---- 5) 瞄准角选择 ----
  if (has_pred) {
    aim_yaw = pred.aim_yaw;
    aim_pitch = pred.aim_pitch;
  } else if (buff_aim.has_value()) {
    aim_yaw = buff_aim->yaw;
    aim_pitch = buff_aim->pitch;
  } else if (auto_mode && last_good_target_.has_value()) {
    // 无有效目标但有历史目标: 回瞄最后一次确认跟踪的位置 (重新捕获).
    // 目标丢失时若保持云台不动, 目标可能一直在视场外 → 死锁;
    // 回瞄让检测器有机会重新看到目标. 策略层已保证此时 shoot=false.
    // 注意用 last_good_target_ (tracking==true 时缓存), 而不是 LOST 时的全零 Target.
    const PredictionOutput re = predictor_.predict(
      *last_good_target_, gp, currentBulletSpeed(), now_t, SelectMode::kAngular);
    if (re.valid) {
      aim_yaw = re.aim_yaw;
      aim_pitch = re.aim_pitch;
    } else {
      aim_yaw = static_cast<double>(gimbal_->yaw);
      aim_pitch = static_cast<double>(gimbal_->pitch);
    }
  } else {
    // 连历史目标都没有: 保持云台当前指向 (继续发心跳)
    aim_yaw = static_cast<double>(gimbal_->yaw);
    aim_pitch = static_cast<double>(gimbal_->pitch);
  }

  // ---- 5.5) 瞄准角输出一阶低通 (tau=0 禁用) ----
  // 低帧率下每次观测更新都"踢"瞄准角一下 (PnP 噪声), 准星表现为乱飘;
  // 平滑输出把台阶圆滑化. 对快速目标引入 tau 量级滞后, tau 不宜调大
  if (aim_smooth_tau_ > 1e-3) {
    if (!have_smooth_) {
      smoothed_yaw_ = aim_yaw;
      smoothed_pitch_ = aim_pitch;
      have_smooth_ = true;
    } else {
      const double dt_s = std::min(std::max(now_s - last_smooth_stamp_, 1e-3), 0.5);
      const double alpha = 1.0 - std::exp(-dt_s / aim_smooth_tau_);
      smoothed_yaw_ += alpha * wrapAngle(aim_yaw - smoothed_yaw_);
      smoothed_pitch_ += alpha * (aim_pitch - smoothed_pitch_);
      aim_yaw = smoothed_yaw_;
      aim_pitch = smoothed_pitch_;
    }
    last_smooth_stamp_ = now_s;
  }

  AimCommand cmd;
  cmd.header.stamp = now_t;
  cmd.header.frame_id = "odom";
  cmd.yaw = static_cast<float>(aim_yaw);
  cmd.pitch = static_cast<float>(aim_pitch);
  cmd.strategy = so.strategy;
  cmd.shoot = so.shoot;

  // ---- 6) 前馈角速度 (连续两帧瞄准角差 / dt, 一阶低通) ----
  updateFeedforward(cmd, now_t);

  // ---- 7) 发布 (限频定时器, 只发最新) ----
  aim_pub_->publish(cmd);

  if (debug_) {
    if (has_pred) {
      publishMarkers(pred, gp, now_t);
    } else if (buff_aim.has_value()) {
      publishBuffMarkers(*buff_aim, gp, now_t);
    }
  }

  last_aim_yaw_ = aim_yaw;
  last_aim_pitch_ = aim_pitch;
}

double FireControlNode::currentBulletSpeed() const
{
  // 实测弹速有效 (>0) 时优先, 否则用参数默认值
  if (gimbal_.has_value() && gimbal_->bullet_speed > 0.0f) {
    return static_cast<double>(gimbal_->bullet_speed);
  }
  return bullet_speed_;
}

GimbalPose FireControlNode::currentGimbalPose()
{
  GimbalPose gp;
  gp.valid = true;
  gp.yaw = static_cast<double>(gimbal_->yaw);
  gp.pitch = static_cast<double>(gimbal_->pitch);
  gp.position = Eigen::Vector3d::Zero();
  try {
    // 云台位置来自 TF (serial_driver 广播 odom->gimbal_link); 失败回退原点
    const auto tf = tf_buffer_->lookupTransform("odom", "gimbal_link", tf2::TimePointZero);
    gp.position = Eigen::Vector3d(tf.transform.translation.x,
                                  tf.transform.translation.y,
                                  tf.transform.translation.z);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "TF odom->gimbal_link 不可用, 云台位置回退原点: %s", e.what());
  }
  return gp;
}

bool FireControlNode::transformToOdom(const std::string & frame,
                                      const Eigen::Vector3d & p_in,
                                      Eigen::Vector3d & p_out)
{
  try {
    const auto tf = tf_buffer_->lookupTransform("odom", frame, tf2::TimePointZero);
    const auto & q = tf.transform.rotation;
    const Eigen::Quaterniond eq(q.w, q.x, q.y, q.z);
    const auto & t = tf.transform.translation;
    p_out = eq * p_in + Eigen::Vector3d(t.x, t.y, t.z);
    return true;
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "TF odom->%s 不可用: %s", frame.c_str(), e.what());
    return false;
  }
}

std::optional<BuffAim> FireControlNode::computeBuffAim(const GimbalPose & gp)
{
  if (!buff_.has_value() || !buff_->valid) {
    return std::nullopt;
  }
  const double u = static_cast<double>(buff_->hit_point_x);
  const double v = static_cast<double>(buff_->hit_point_y);
  if (!std::isfinite(u) || !std::isfinite(v) ||
      !(buff_distance_ > 0.0) || !(cam_fx_ > 0.0) || !(cam_fy_ > 0.0)) {
    return std::nullopt;
  }

  // 1) 像素 -> 相机光学系 (x 右 y 下 z 前) 射线上的点, 深度取默认 buff_distance
  const Eigen::Vector3d p_cam((u - cam_cx_) / cam_fx_ * buff_distance_,
                              (v - cam_cy_) / cam_fy_ * buff_distance_,
                              buff_distance_);

  // 2) 经 TF 转 odom (odom->camera_optical_frame 链路含云台位姿)
  const std::string frame = buff_->header.frame_id.empty()
      ? std::string("camera_optical_frame") : buff_->header.frame_id;
  Eigen::Vector3d p_odom = gp.position;
  const bool ok = transformToOdom(frame, p_cam, p_odom);

  double aim_yaw = 0.0;
  double pitch_geo = 0.0;  // 几何瞄准 pitch (odom 向下为正)
  double d = buff_distance_;
  double h = 0.0;
  if (ok) {
    const Eigen::Vector3d dp = p_odom - gp.position;
    d = std::hypot(dp.x(), dp.y());
    h = dp.z();
    aim_yaw = directionYaw(dp.x(), dp.y());
    pitch_geo = -std::atan2(h, std::max(d, 1e-6));
  } else {
    // TF 不可用时的退化实现: 云台指向 + 像素角偏移 (简化, 忽略安装偏置)
    // 相机 x 向右而 odom yaw 向左为正 -> 取负; 相机 y 向下与 odom pitch 同向 -> 取正
    aim_yaw = gp.yaw - std::atan((u - cam_cx_) / cam_fx_);
    pitch_geo = gp.pitch + std::atan((v - cam_cy_) / cam_fy_);
    d = buff_distance_;
    h = 0.0;
  }

  // 3) 弹道补偿: 在几何瞄准角上叠加重力下坠修正
  const double elev_geo = std::atan2(h, std::max(d, 1e-6));
  const BallisticResult br = solveBallistic(d, h, currentBulletSpeed(), g_);
  const double elev = br.valid ? br.pitch : elev_geo;

  BuffAim aim;
  aim.yaw = aim_yaw;
  aim.pitch = pitch_geo - (elev - elev_geo);  // odom 向下为正
  // 调试点: TF 可用为反投影点, 否则为几何方向近似点
  aim.point = ok ? p_odom
                 : gp.position + buff_distance_ * aimDirection(aim_yaw, pitch_geo);
  return aim;
}

void FireControlNode::publishMarkers(const PredictionOutput & pred, const GimbalPose & gp,
                                     const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray arr;
  // 预测点: 选中装甲的预测位置 (绿)
  arr.markers.push_back(makeSphere(stamp, "predict", 0, pred.aim_point, 0.1f, 0.9f, 0.2f));
  // 瞄准点: 沿瞄准方向、目标距离处 (红); 与预测点的偏差即弹道补偿量
  const double range = std::max(1e-3, (pred.aim_point - gp.position).norm());
  const Eigen::Vector3d aim_pt = gp.position + range * aimDirection(pred.aim_yaw, pred.aim_pitch);
  arr.markers.push_back(makeSphere(stamp, "aim", 0, aim_pt, 0.9f, 0.1f, 0.1f));
  marker_pub_->publish(arr);
}

void FireControlNode::publishBuffMarkers(const BuffAim & aim, const GimbalPose & gp,
                                         const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray arr;
  // 预测点: 像素反投影目标点 (绿)
  arr.markers.push_back(makeSphere(stamp, "predict", 0, aim.point, 0.1f, 0.9f, 0.2f));
  // 瞄准点: 沿瞄准方向、目标距离处 (红)
  const double range = std::max(1e-3, (aim.point - gp.position).norm());
  const Eigen::Vector3d aim_pt = gp.position + range * aimDirection(aim.yaw, aim.pitch);
  arr.markers.push_back(makeSphere(stamp, "aim", 0, aim_pt, 0.9f, 0.1f, 0.1f));
  marker_pub_->publish(arr);
}

void FireControlNode::updateFeedforward(AimCommand & cmd, const rclcpp::Time & stamp)
{
  if (!ff_init_) {
    // 首帧: 只记录基准
    ff_init_ = true;
    prev_cmd_yaw_ = static_cast<double>(cmd.yaw);
    prev_cmd_pitch_ = static_cast<double>(cmd.pitch);
    prev_ff_stamp_ = stamp;
    cmd.yaw_speed = 0.0f;
    cmd.pitch_speed = 0.0f;
    return;
  }

  const double dt = (stamp - prev_ff_stamp_).seconds();
  double ys = 0.0;
  double ps = 0.0;
  if (ff_freeze_) {
    // 静止目标/无目标: 前馈强制为 0, 只用位置误差项伺服
    ys = 0.0;
    ps = 0.0;
  } else if (dt > 1e-4 && dt < 0.5) {
    // 连续两帧瞄准角差 / dt
    const double raw_ys = wrapAngle(static_cast<double>(cmd.yaw) - prev_cmd_yaw_) / dt;
    const double raw_ps = (static_cast<double>(cmd.pitch) - prev_cmd_pitch_) / dt;
    if (std::fabs(raw_ys) <= kMaxFeedforward && std::fabs(raw_ps) <= kMaxFeedforward) {
      // 一阶低通 (alpha = 0.5)
      ys = kFeedforwardAlpha * raw_ys + (1.0 - kFeedforwardAlpha) * ff_yaw_speed_;
      ps = kFeedforwardAlpha * raw_ps + (1.0 - kFeedforwardAlpha) * ff_pitch_speed_;
    } else {
      // 瞄准角跳变 (目标切换/首次捕获): 前馈清零, 不注入尖峰
      ys = 0.0;
      ps = 0.0;
    }
  }
  ff_yaw_speed_ = ys;
  ff_pitch_speed_ = ps;
  cmd.yaw_speed = static_cast<float>(ys);
  cmd.pitch_speed = static_cast<float>(ps);
  prev_cmd_yaw_ = static_cast<double>(cmd.yaw);
  prev_cmd_pitch_ = static_cast<double>(cmd.pitch);
  prev_ff_stamp_ = stamp;
}

}  // namespace fire_control
