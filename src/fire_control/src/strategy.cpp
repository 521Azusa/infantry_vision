// 火控策略状态机实现 (Z_LION 思路简化版)
#include "fire_control/strategy.hpp"

namespace fire_control {

StrategyOutput Strategy::evaluate(const StrategyInput & in)
{
  StrategyOutput out;

  // 1) 云台失联 或 手动模式 -> 无条件停火 (协议: 失联必须停火)
  if (!in.gimbal_alive || in.control_mode == 2) {
    anti_active_ = false;
    return out;  // strategy = 0, shoot = false
  }

  // 2) 能量机关模式: 由 /buff_target 决定, 摩擦轮就绪才允许开火
  if (in.control_mode == 1) {
    anti_active_ = false;
    out.strategy = 4;
    out.shoot = in.buff_valid && in.shoot_ready;
    return out;
  }

  // 3) 自瞄: 需要有效预测, 否则视为无目标
  if (!in.aim_valid) {
    anti_active_ = false;
    return out;  // strategy = 0, shoot = false
  }

  if (in.rpm < 7.0) {
    // ---- 平动: 瞄预测点, 残差角小于门限连续开火 ----
    anti_active_ = false;
    out.strategy = 1;
    out.shoot = (in.residual < params_.shoot_angle_thres) && in.shoot_ready;
  } else if (in.rpm < 60.0) {
    // ---- 跟随: 残差门限放宽, 且目标距离需在 [min, max] 内 ----
    anti_active_ = false;
    out.strategy = 2;
    out.shoot = (in.residual < params_.follow_angle_thres) && in.shoot_ready &&
                in.distance >= params_.min_follow_distance &&
                in.distance <= params_.max_follow_distance;
  } else {
    // ---- 反陀螺: 开火窗口 (fly_time 对齐) + 时间滞回防抖 ----
    out.strategy = 3;
    bool window = false;
    if (in.anti_valid) {
      const double d = in.anti_fire_delta;
      if (anti_active_) {
        // 滞回: 进入后保持到 delta > window + hysteresis (或异常回跳 < -hysteresis),
        // 防止窗口边界因 fly_time 估计抖动而反复通断
        if (d > params_.anti_spin_window + params_.anti_spin_hysteresis ||
            d < -params_.anti_spin_hysteresis) {
          anti_active_ = false;
        }
      } else {
        // 进入条件: delta 落在 [0, anti_spin_window] (差值 ∈ [0, 0.05s])
        if (d >= 0.0 && d <= params_.anti_spin_window) {
          anti_active_ = true;
        }
      }
      window = anti_active_;
    } else {
      anti_active_ = false;
    }
    out.shoot = window && in.shoot_ready;
  }
  return out;
}

}  // namespace fire_control
