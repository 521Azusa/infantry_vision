// tracker.hpp
// 跟踪器主体: 9 维车体中心 EKF + 装甲板换面处理 (handleArmorJump) + SORT 式状态机
// 状态机: LOST -> DETECTING -> TRACKING -> TEMP_LOST -> LOST
#pragma once

#include <cstdint>
#include <vector>

#include "armor_tracker/extended_kalman_filter.hpp"

namespace armor_tracker
{

// SORT 式跟踪状态
enum class TrackState
{
  LOST,        // 无目标
  DETECTING,   // 已创建目标, 连续命中中, 未达确认帧数
  TRACKING,    // 稳定跟踪 (tracking_thres 帧确认后进入)
  TEMP_LOST    // 跟踪中短暂丢失, 在 lost_time_thres 内允许恢复
};

// 单帧观测 (已转换到 odom 系, 未做异常过滤)
struct ArmorObservation
{
  double xa = 0.0;               // 装甲板中心 x (odom, m)
  double ya = 0.0;               // 装甲板中心 y (odom, m)
  double za = 0.0;               // 装甲板高度 (odom, m)
  double yaw = 0.0;              // 车体朝向观测 (odom, rad, 见 README 约定)
  uint8_t number = 0;            // 装甲板编号 (0=未知)
  uint8_t type = 0;              // 0=小装甲 1=大装甲
  double dist_to_image_center = 0.0;  // 到图像中心像素距离 (初始目标选择用)
};

// 跟踪器输出 (由节点转成 Target 消息)
struct TrackerOutput
{
  bool has_track = false;        // 是否存在目标 (非 LOST)
  bool tracking = false;         // 是否稳定跟踪 (TRACKING)
  uint8_t id = 0;                // 当前锁定装甲板编号
  uint8_t armors_num = 4;        // 推断的装甲板数量: 2/3/4
  double x = 0.0, y = 0.0, z = 0.0;      // 车体中心位置 (odom)
  double vx = 0.0, vy = 0.0, vz = 0.0;   // 车体中心速度
  double yaw = 0.0;              // 车体朝向 (连续, 未 wrap 到 [-pi,pi])
  double v_yaw = 0.0;            // 车体角速度 (反陀螺用)
  double radius_1 = 0.26;        // 当前装甲组回转半径 (m)
  double radius_2 = 0.26;        // 相对面装甲组回转半径 (m)
  double dz = 0.0;               // 双板高度差 (对面组 − 当前组, m)
};

// 跟踪器参数 (节点从 yaml 读入)
struct TrackerParams
{
  double max_match_distance = 0.5;   // 匹配最大位置距离 (m)
  double max_match_yaw_diff = 1.0;    // 匹配最大 yaw 差 (rad)
  int tracking_thres = 5;            // 确认跟踪所需连续命中帧数
  double lost_time_thres = 1.0;      // TEMP_LOST 允许的最大丢失时长 (s)
  double max_armor_distance = 10.0;  // 观测水平距离上限 (m), 超过丢弃
  double za_max = 1.2;               // 观测 |za| 上限 (m), 超过丢弃
  double radius_init = 0.26;         // 回转半径初始值 (m)
  double radius_min = 0.12;          // 回转半径下限 (m)
  double radius_max = 0.40;          // 回转半径上限 (m)
  EkfParams ekf;                     // EKF 的 Q/R 参数
};

// 换面判定阈值: 观测 yaw 与预测 yaw 差超过该值视为换面 (rad)
constexpr double kJumpYawDiff = 1.0;
// dz 初始化的高度跳变门限 (m): 换面时高度差估计过小则视为同高组
constexpr double kDzInitThreshold = 0.03;

class Tracker
{
public:
  explicit Tracker(const TrackerParams & params);

  // 清空全部状态 (reset 服务)
  void reset();

  // 处理一帧观测: 内部完成异常过滤 -> 状态机推进 -> EKF predict/update
  // stamp_sec: 输入装甲帧的 header.stamp (秒)
  // 含 handleArmorJump 换面处理
  TrackerOutput process(const std::vector<ArmorObservation> & observations,
                        double stamp_sec);

  const TrackerParams & params() const { return params_; }

private:
  // 异常过滤: |za|>za_max 或水平距离>max_armor_distance 的观测丢弃
  std::vector<ArmorObservation> filter(
    const std::vector<ArmorObservation> & observations) const;

  // 从观测创建新目标 (LOST -> DETECTING), 初始目标选离图像中心最近的装甲
  void createTrack(const ArmorObservation & obs, double stamp_sec);

  // 数据关联: 返回最佳匹配观测下标, 无匹配返回 -1
  // 条件: number 相同 (任一为 0 时放宽为任意) + 预测位置 L2 距离
  // < max_match_distance + yaw 差 < max_match_yaw_diff
  // yaw 差 > kJumpYawDiff (1.0 rad) 的合法位置匹配视为换面候选, 由调用方处理
  // dt_gap: 距上一观测的时间间隔 (s), 用于速度自适应匹配门限
  int associate(const std::vector<ArmorObservation> & observations,
                bool & need_jump, double dt_gap) const;

  // 换面处理 (反陀螺关键): 改写 yaw 状态并 unwrap 连续化,
  // swap(radius_1, radius_2) 与 dz, 当前半径切到新面
  void handleArmorJump(const ArmorObservation & obs);

  // armors_num 推断: 大装甲+number∈{3,4,5}→2 (平衡步兵), number==7→3 (前哨), 否则 4
  static uint8_t inferArmorsNum(const ArmorObservation & obs);

  // 由当前 EKF 状态填出车心/装甲预测位置等
  TrackerOutput makeOutput() const;

  TrackerParams params_;
  ExtendedKalmanFilter ekf_;
  TrackState state_ = TrackState::LOST;

  // 跟踪属性
  uint8_t id_ = 0;                 // 当前锁定装甲编号
  uint8_t armors_num_ = 4;         // 装甲数量推断结果
  int hits_ = 0;                   // 连续命中帧数
  double last_match_stamp_ = 0.0;  // 最近一次匹配成功时间 (s)
  // 最近一次跟踪到的装甲位置 (odom), 丢失重捕获时优先选离它最近的观测.
  // 不随 reset() 清空 —— 目标移动后"离图像中心最近"的可能是侧面装甲,
  // 锁上后投影小/位姿噪声大, 难命中
  double last_track_x_ = 0.0;
  double last_track_y_ = 0.0;
  double last_track_z_ = 0.0;
  bool has_last_track_ = false;
  // 上次速度估计: 丢失重捕获时沿用 (目标多半仍在运动, 速度从 0 重新
  // 收敛期间预测持续落后, 高速时会再次丢失)
  double last_track_vx_ = 0.0;
  double last_track_vy_ = 0.0;
  double last_track_vz_ = 0.0;
  double last_stamp_ = 0.0;        // 最近一次处理时间 (s)
  bool has_stamp_ = false;

  // 双板几何参数 (随换面维护)
  double radius_1_ = 0.26;  // 当前装甲组回转半径 (与 EKF r 同步)
  double radius_2_ = 0.26;  // 相对面装甲组回转半径
  double dz_ = 0.0;         // 双板高度差 (对面 − 当前)
};

}  // namespace armor_tracker
