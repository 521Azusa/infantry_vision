// 火控策略状态机 (Z_LION 思路简化版)
//
// 由 |v_yaw| 换算的 RPM 与 control_mode 决定 strategy 与 shoot:
//   - gimbal 失联 (>lost_timeout_ms) 或 control_mode==2(手动) -> 0, 停火 (失联必须停火)
//   - control_mode==1(能量机关)                             -> 4, buff 有效且摩擦轮就绪才开火
//   - RPM < 7                                               -> 1 平动
//   - 7 <= RPM < 60                                         -> 2 跟随 (距离门限)
//   - RPM >= 60                                             -> 3 反陀螺 (开火窗口 + 滞回)
#pragma once

#include <cstdint>

namespace fire_control {

/// 策略可调参数 (与 src/infantry_bringup/config/fire_control.yaml 对应)
struct StrategyParams {
  double shoot_angle_thres{0.03};     ///< 平动开火残差角门限 (rad)
  double follow_angle_thres{0.06};    ///< 跟随开火残差角门限 (rad)
  double anti_spin_window{0.05};      ///< 反陀螺开火窗口: 角度窗 (rad) 与时间窗 (s) 同值
  double anti_spin_hysteresis{0.02};  ///< 反陀螺窗口时间滞回 (s), 防止边界抖动
  double min_follow_distance{1.0};    ///< 跟随开火最小距离 (m)
  double max_follow_distance{4.0};    ///< 跟随开火最大距离 (m)
};

/// 策略输入 (由 fire_control 节点每周期组装)
struct StrategyInput {
  bool gimbal_alive{false};  ///< gimbal_state 是否在超时时间内
  std::uint8_t control_mode{0};  ///< 0=自瞄 1=能量机关 2=手动
  bool shoot_ready{false};   ///< 摩擦轮就绪 (gimbal_state.shoot_ready)
  double rpm{0.0};           ///< |v_yaw| 换算的转速 (RPM)
  bool aim_valid{false};     ///< 自瞄预测是否有效
  double residual{0.0};      ///< 瞄准角与云台指向的角误差 (rad)
  double distance{0.0};      ///< 目标距离 (m)
  bool buff_valid{false};    ///< 能量机关目标有效且未超时
  /// 反陀螺: 开火窗口经过时长 = now + fly_time - 窗口起始时刻 (s);
  /// 落在 [0, anti_spin_window] 内才允许开火 (fly_time 对齐)
  double anti_fire_delta{0.0};
  bool anti_valid{false};    ///< 反陀螺窗口计算是否有效
};

/// 策略输出
struct StrategyOutput {
  std::uint8_t strategy{0};  ///< 0=无 1=平动 2=跟随 3=反陀螺 4=能量机关
  bool shoot{false};         ///< 是否允许开火
};

class Strategy {
public:
  void setParams(const StrategyParams & params) { params_ = params; }

  /// 每个控制周期调用一次 (内部维护反陀螺窗口滞回状态)
  StrategyOutput evaluate(const StrategyInput & in);

private:
  StrategyParams params_;
  bool anti_active_{false};  ///< 反陀螺开火窗口滞回状态
};

}  // namespace fire_control
