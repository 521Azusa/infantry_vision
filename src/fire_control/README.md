# fire_control（火控）

把 `Target` 变成 `AimCommand` 的模块：**迭代预测（延迟链） + 弹道解算 + 火控策略状态机**（自瞄 / 反陀螺 / 能量机关）。

- 节点名：`fire_control`（可执行文件同名）
- 构建：`colcon build --packages-select infantry_interfaces fire_control`
- 配置：`src/infantry_bringup/config/fire_control.yaml`（节点 `/fire_control` 分节）

## 1. 数据流

```
/tracker/target (Target)  ─┐
/gimbal_state (GimbalState)─┼─> [延迟链迭代预测] ─> [选点] ─> [弹道解算] ─┐
/buff_target (BuffTarget) ─┘                                              │
                          [策略状态机 RPM 分档] <─────────────────────────┘
                                     │
                                     ▼
        /aim_command (AimCommand, ≤100Hz, 只发最新)   /fire_control/debug_marker (debug 时)
```

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/tracker/target` | `Target` | 跟踪器输出（odom 系车心状态） |
| 订阅 | `/gimbal_state` | `GimbalState` | 云台角/实测弹速/control_mode/shoot_ready |
| 订阅 | `/buff_target` | `BuffTarget` | 能量机关打击点（相机光学系像素） |
| 发布 | `/aim_command` | `AimCommand` | 瞄准指令，定时器限频 `publish_rate`（≤100Hz），每周期只算最新、不排队 |
| 发布 | `/fire_control/debug_marker` | `MarkerArray` | `debug: true` 时发布：`predict` 绿球=预测点，`aim` 红球=瞄准点（frame: `odom`） |

坐标系与话题约定见 `docs/architecture.md`；`AimCommand` 语义见 `docs/serial_protocol.md`。
`yaw` 一律 odom 向左为正，`pitch` 向下为正（串口协议约定）。

## 2. 延迟链与迭代预测

总预测时间：

```
t_pred = detect_latency + send_latency + control_latency + fire_latency + fly_time
```

| 段 | 参数 | 默认 (s) | 含义 |
|---|---|---|---|
| 检测 | `detect_latency` | 0.02 | 图像曝光 → 检测+跟踪完成 |
| 发送 | `send_latency` | 0.005 | 视觉发出 → 串口/下位机收到 |
| 控制 | `control_latency` | 0.015 | 下位机收到 → 云台开始响应 |
| 击发 | `fire_latency` | 0.01 | 开火指令 → 摩擦轮打出弹丸 |
| 飞行 | `fly_time` | 弹道解出 | 出膛 → 命中目标 |

迭代过程（`predict_iterations` 次，默认 3，`fly_time` 变化 < 1e-4 s 视为收敛即止）：

1. 由当前目标点与上一轮 `fly_time` 得 `t_pred`；
2. 用 `Target` 的 `position/velocity/yaw/v_yaw` 外推车心 `p + v·t_pred`、车体朝向 `yaw + v_yaw·t_pred`；
3. 展开装甲：`yaw_i = yaw + π + 2π·i/armors_num`，装甲位置 = 车心 + `r·(cos yaw_i, sin yaw_i, 0)`；
   - **基准含 π 的原因**：tracker 观测模型 `xa = xc − r·cos(yaw)` 使 `Target.yaw` 对应的方向是"车心→当前跟踪装甲"再转 π，加 π 后 i=0 恰为当前跟踪装甲（n=2/3/4 均自洽，n=3 前哨不再偏 60°）；
   - 回转半径按相位奇偶取 `radius_1`（偶数相位）/ `radius_2`（奇数相位），缺失时互相兜底；
   - 高度简化：全部用车心 `position.z`（`Target` 无 `za` 字段；`dz` 预留 i 奇偶 ±dz/2 高度切换，后续接入）；
   - 相位参考：i=0（当前跟踪装甲）用于选点并列时的仲裁；
4. 选点 → 解弹道得到新 `fly_time` → 回到 1。

**选点**（平动/跟随）：预测后取相对当前云台指向（`gimbal_state.yaw/pitch`）**角误差最小**的装甲；角误差并列（1e-3 rad 内）时取**距离近**者，仍并列取 i=0（当前跟踪装甲）。

**反陀螺选点**（RPM≥60）：按相位 `φ_i(t) = yaw + π + v_yaw·(t−t0) + 2π·i/n` 预测各装甲，选**下一次最先进入** `|φ_i − 云台指向| < anti_spin_window` 的装甲（入窗时相位正接近云台指向，即"即将转到朝向相机一侧"）。

## 3. 策略状态机（RPM 分档）

RPM = `|v_yaw| · 60 / 2π`。`shoot` 还必须满足附加条件：`gimbal_state.shoot_ready == true` 且 `control_mode != 2`；**云台失联（> `lost_timeout_ms` 没收到）时无条件 `strategy=0, shoot=false`（失联必须停火）**。

| 条件 | strategy | 行为 |
|---|---|---|
| 云台失联 >100ms，或 `control_mode==2`（手动） | 0 无 | 停火，瞄准角保持上次值（仍发心跳） |
| `control_mode==1`（能量机关） | 4 能量机关 | `/buff_target.valid==true` 才 `shoot=true`；false 则停火 |
| RPM < 7（平动） | 1 平动 | 瞄预测点；残差角 < `shoot_angle_thres`(0.03 rad) → 连续开火 |
| 7 ≤ RPM < 60（跟随） | 2 跟随 | 残差角 < `follow_angle_thres`(0.06 rad) **且** 距离 ∈ [`min_follow_distance`, `max_follow_distance`]（1~4 m）→ 开火 |
| RPM ≥ 60（反陀螺） | 3 反陀螺 | 选"即将朝向云台"的装甲；开火窗口：该装甲朝向与云台指向差 < `anti_spin_window`(0.05 rad) 的时间段。用 `fly_time` 对齐到指令时刻：`delta = now + fly_time − 窗口起始`，`delta ∈ [0, 0.05 s]` 才 `shoot=true`；退出阈值放宽 `anti_spin_hysteresis`(0.02 s) 滞回防抖 |
| 目标丢失 / 未 `tracking` | 0 无 | 停火，瞄准角保持云台指向 |

**能量机关（简化实现，需后续改真解算）**：像素 `(u,v)` 用内参 `cam.fx/fy/cx/cy` 与默认深度 `buff_distance` 反投影为相机系点 → 经 TF（`odom → camera_optical_frame`）转到 odom 得几何瞄准方向 → 弹道解算叠加重力补偿得瞄准角。TF 不可用时退化为「云台指向 + 像素角偏移」。
> ⚠️ 这是**简化实现**：`buff_distance` 是假设深度，打符点实际深度/姿态变化时误差明显，**需改成能量机关位姿的真 PnP 解算**（见【你需要做的改动】）。

**前馈角速度**：连续两帧瞄准角差 / dt（yaw 差先归一化到 [-π,π]），一阶低通 `α=0.5` 后填入 `yaw_speed/pitch_speed`；帧间跳变 > 10 rad/s 视为目标切换，前馈清零防尖峰。

## 4. 弹道解算（`ballistic.hpp/cpp`，真空弹道，无空气阻力）

输入：水平距离 `d`、高度差 `h`（目标 − 发射点）、弹速 `v0`（`gimbal_state.bullet_speed > 0` 用实测，否则参数 `bullet_speed` 默认 23 m/s）、`g = 9.81`。

```
t  = d / (v0 · cos θ)                  水平匀速
h' = v0 · sin θ · t − 0.5 · g · t²     竖直上抛
⟹ f(θ) = d·tanθ − g·d²/(2·v0²·cos²θ) − h = 0
```

- 初值 `θ₀ = atan2(h, d)`，**牛顿迭代 10 次**：`θ ← θ − f(θ)/f'(θ)`，`f'(θ) = d·sec²θ·(1 − (g·d/v0²)·tanθ)`，步长 < 1e-6 提前收敛；
- 输出**仰角 θ（向上为正）**与 `fly_time = d/(v0·cos θ)`；高度残差 > 0.05 m 判无解（超射程），调用方退化为几何俯仰 + `d/v0`；
- **`AimCommand.pitch` 按串口约定向下为正，因此取 `pitch = −θ`**；
- 水平方向角 `yaw = atan2(dy, dx)`（`directionYaw()`）。

## 5. 参数表（`src/infantry_bringup/config/fire_control.yaml`）

| 参数 | 默认 | 单位 | 说明 |
|---|---|---|---|
| `publish_rate` | 100.0 | Hz | AimCommand 发布频率，代码内封顶 100 |
| `debug` | false | — | 发布 `/fire_control/debug_marker` |
| `bullet_speed` | 23.0 | m/s | 默认弹速；实测弹速 >0 时自动优先 |
| `g` | 9.81 | m/s² | 重力加速度 |
| `detect_latency` | 0.02 | s | 检测延迟 |
| `send_latency` | 0.005 | s | 发送延迟 |
| `control_latency` | 0.015 | s | 控制延迟 |
| `fire_latency` | 0.01 | s | 击发延迟 |
| `predict_iterations` | 3 | — | 迭代预测次数（≥1） |
| `shoot_angle_thres` | 0.03 | rad | 平动开火残差角门限 |
| `follow_angle_thres` | 0.06 | rad | 跟随开火残差角门限 |
| `anti_spin_window` | 0.05 | rad / s | 反陀螺开火窗口：角度窗与时间窗同值 |
| `anti_spin_hysteresis` | 0.02 | s | 反陀螺窗口时间滞回 |
| `min_follow_distance` | 1.0 | m | 跟随开火最小距离 |
| `max_follow_distance` | 4.0 | m | 跟随开火最大距离 |
| `buff_distance` | 3.5 | m | 能量机关默认深度（简化反投影） |
| `cam.fx` / `cam.fy` | 1807.0 | pixel | 相机内参，与 `camera_info.yaml` 同值 |
| `cam.cx` / `cam.cy` | 720.0 / 540.0 | pixel | 主点 |
| `lost_timeout_ms` | 100 | ms | gimbal_state / buff_target 失联超时（超时停火） |

## 6. 【你需要做的改动】

1. **实测各段延迟填参数**：用示波器/高速相机或打靶对时，分别测 `detect_latency`（图像时刻→检测完成）、`send_latency`、`control_latency`、`fire_latency`，写入 `fire_control.yaml`；注意 `Target.header.stamp` 是图像帧时间，链路里没覆盖的传输耗时要折算进 `detect_latency`。调完后打静止靶验证 `t_pred` 无系统性超前/滞后。
2. **弹速来源**：确认 `gimbal_state.bullet_speed`（裁判系统/电控实测）可用且单位 m/s；不可用时按实测摩擦轮调 `bullet_speed`（默认 23）。弹速波动大时可考虑在预测里对 `fly_time` 再做一层滤波。
3. **能量机关改真解算**：当前 `computeBuffAim()` 是「固定深度 `buff_distance` + 内参反投影」的简化版，只适合打符点深度基本不变的场合。应改为：在 `energy_buff` 里解出打符点的 3D 位姿（相机系 PnP / 已知符面模型），直接发布 3D 点或位姿，火控端用 TF 转 odom 后按真实位置做弹道解算；并把 `cam.*` 换成重新标定后的内参。
4. **按实弹调开火门限**：`shoot_angle_thres`（平动）与 `follow_angle_thres`（跟随）按弹着散布实测调整——门限太小会等不到开火窗口，太大会打偏；建议从 0.03 / 0.06 rad 起步，打 3~5 m 靶统计命中后收紧。反陀螺的 `anti_spin_window`/`anti_spin_hysteresis` 也建议按实际转速与弹着相位统计微调。
5. **空气阻力扩展点**：`src/ballistic.cpp` 的 `solveBallistic()` 目前是真空弹道。扩展时在同函数内把运动方程换成带阻力模型（如 `m·a = −k·v·|v| − m·g` 或分段阻力系数），用龙格-库塔积分代替闭式 `f(θ)`，并把阻力系数做成参数（`declare_parameter` + yaml）；`fly_time` 与仰角的牛顿迭代结构可保持不变，只需替换 `f/f'` 的计算方式（或改用对 `θ` 的数值微分）。

## 7. 文件结构

```
fire_control/
├── CMakeLists.txt / package.xml / README.md
├── include/fire_control/
│   ├── fire_control.hpp   # 节点：订阅/发布/定时器/TF/参数/前馈
│   ├── predictor.hpp      # 延迟链 + 车体/装甲外推 + 选点 + 反陀螺入窗时刻
│   ├── ballistic.hpp      # 真空弹道牛顿迭代 + 角度工具
│   └── strategy.hpp       # 策略状态机 (RPM 分档 + 滞回)
└── src/
    ├── fire_control_node.cpp  # main()
    ├── fire_control.cpp
    ├── predictor.cpp
    ├── ballistic.cpp
    └── strategy.cpp
```
