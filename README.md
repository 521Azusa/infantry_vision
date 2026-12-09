# infantry_vision — 2027 赛季步兵视觉项目模板

面向 **RoboMaster 2027** 的步兵自瞄视觉完整模板：ROS2 Humble 组件化架构，
检测方案为 **YOLO 粗定位 + 灯条 ROI 精修融合**（保留纯传统路径兜底），
包含自瞄主链路、反陀螺、火控策略状态机、能量机关四大功能。

**硬件**：海康 MV-CS016-10UC 相机（USB3, 1440×1080）+ MVL-MF0824M-5MPE 镜头（8mm 定焦），
MVS SDK（/opt/MVS）、OpenCV 4.5.4、Eigen、Ceres 均已就绪。

## 快速开始

```bash
cd infantry_vision
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 实车（相机 + 串口）
ros2 launch infantry_bringup vision.launch.py
# 无硬件调试（rosbag 回放图像）
ros2 launch infantry_bringup no_hardware.launch.py use_sim_time:=true
# 带 RViz
ros2 launch infantry_bringup vision.launch.py use_rviz:=true
```

## 数据流

```
mv_camera ──/image_raw + /camera_info──> armor_detector
                                             │ /detector/armors (Armors, 相机光学系)
serial_driver ──/gimbal_state──> armor_tracker │
        │                        │ /tracker/target (Target, odom 系)
        │                        ▼
        │                  fire_control ──/aim_command──> serial_driver ──串口──> 电控
        │                        ▲
energy_buff ──/buff_target───────┘ (control_mode=1 能量机关接管)
```

TF：`odom → gimbal_link → camera_link → camera_optical_frame`
（odom→gimbal 由串口 IMU 动态广播；后两段在 bringup 里静态发布，外参用 launch 参数改）

## 各包功能

| 包 | 功能 | 详见 |
|---|---|---|
| **infantry_interfaces** | 消息定义：Armor/Armors/Target/GimbalState/AimCommand/BuffTarget | `src/infantry_interfaces/` |
| **mv_camera** | 海康 MVS SDK 相机驱动：取帧→BGR8→/image_raw+/camera_info，曝光/增益运行时动态可调，连续 5 次取帧失败自杀 | `src/mv_camera/README.md` |
| **armor_detector** | 检测：YOLO(ONNX/OpenCV-DNN) 粗定位 + 左右灯条 ROI 亚像素精修 + IPPE PnP；`use_yolo=false` 时纯传统灯条路径（无模型也能跑）；敌方颜色过滤 | `src/armor_detector/README.md` |
| **armor_tracker** | 跟踪：9 维车心 EKF（位置/速度/朝向/角速度/半径）+ SORT 式状态机 + 换面处理（yaw 跳变→swap 双半径/高度差），输出整车 Target 与 v_yaw（反陀螺依据） | `src/armor_tracker/README.md` |
| **fire_control** | 火控：四段延迟链 + 3 次迭代预测 + 真空弹道牛顿迭代；策略状态机：失联停火 / 平动(<7RPM) / 跟随(7-60) / 反陀螺(≥60, 相位窗口开火) / 能量机关 | `src/fire_control/README.md` |
| **energy_buff** | 能量机关：高亮灯条检测 + 大小符判定 + 打击点估计（**简化模板**，需按规则完善） | `src/energy_buff/README.md` |
| **serial_driver** | 串口：协议 v1.0 视觉端（帧头 0x5A/0xA5 + CRC16-CCITT），收云台状态发瞄准指令，广播 odom→gimbal TF，100ms 失联告警 | `src/serial_driver/README.md`、`docs/serial_protocol.md` |
| **infantry_bringup** | 总 launch（use_camera/use_serial/use_buff/use_rviz 开关）、静态 TF、RViz 配置、no_hardware 调试 | `src/infantry_bringup/README.md` |

架构与约定：[`docs/architecture.md`](docs/architecture.md)
串口协议（给电控）：[`docs/serial_protocol.md`](docs/serial_protocol.md)

## 你要做的改动（按优先级）

### 1. 上电前必做
1. **相机内参标定**（占位内参不可用）：
   ```bash
   ros2 launch infantry_bringup vision.launch.py   # 起相机
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
     --camera_name mv_camera --no-service-check --ros-args -r image:=/image_raw
   ```
   标定板占画面 >1/2、多角度 20 张以上；保存后替换 `src/mv_camera/config/camera_info.yaml`。
2. **相机外参**：按机械图纸改 `vision.launch.py` 的 `camera_offset_x/y/z/roll/pitch/yaw`（默认 0.06/0/0.05/0/0/0）。
3. **与电控联调串口**：把 `docs/serial_protocol.md` 发给电控；确认端口号（`serial.yaml` 的 `port`，默认 /dev/ttyACM0）、核对 yaw/pitch 方向（反了改 `flip_yaw/flip_pitch`）、实测 `timestamp_offset`（默认 0.004s）。
4. **曝光调参**：`camera.yaml` 的 `exposure_time`/`gain`——原则：不误识别前提下尽量高（参考 HUST 调参 PDF）；`ros2 param set /camera_node exposure_time 5000` 现场热调。

### 2. 检测器（跑通后立刻做）
5. **训练 YOLO 模型**：按 `src/armor_detector/config/models/README.md` 标注导出 ONNX，放到 `models/` 下（`detector.yaml` 的 `model_path`）；类别表必须与 README 的 10 类映射一致。没有模型时自动回退传统路径，可先跑通链路。
6. **按场地光调** `detector.yaml`：`binary_thres`（默认 80）、灯条几何阈值；先给严约束再逐步放宽。
7. **核对 2027 装甲尺寸**：PnP 模型点小 135×55 / 大 225×55 mm（`pnp_solver`），规则变了要改。

### 3. 跟踪与火控（实车调试）
8. **Q/R 调参**（`tracker.yaml`）：先让滤波曲线穿过噪声均值，再用"预测 0.3s 曲线 vs 实际曲线"同图对比调 Q（方法论见 AutoAim_HUST 调参 PDF）。
9. **半径/高度**：`radius` 初始 0.26m、钳位 [0.12,0.40] 按你们底盘实际改。
10. **延迟链实测**（`fire_control.yaml`）：四段延迟 detect/send/control/fire 默认 0.02/0.005/0.015/0.01 是估计值，用高速摄像或弹着统计实测。
11. **开火门限**：`shoot_angle_thres=0.03` / `follow_angle_thres=0.06` 按弹着散布调；反陀螺窗口 `anti_spin_window=0.05` 按转速统计微调。
12. **弹速**：电控回传 `bullet_speed` 生效前用参数 `bullet_speed=23` 兜底。

### 4. 能量机关（简化模板，需要重做核心）
13. `energy_buff` 的打击点是**占位实现**（亮区中心偏移），必须按官方规则文档核对打击点定义，后续接入扇叶几何拟合与旋转预测；`fire_control` 侧的像素反投影（默认深度 3.5m）也要改成真 PnP。

### 5. 可选扩展
- 弹道加空气阻力（`fire_control/src/ballistic.cpp`，参考 julyfun 线性阻力模型）
- 检测器加 OpenVINO/TensorRT 后端提速（环境目前只有 OpenCV-DNN）
- 反陀螺升级 LMTD 统一滤波（读 `open source/julyfun_rm.cv.fans`）
- 延迟链自适应估计（julyfun `docs/auto_aim/latency.md` 思路）

## 调试技巧

```bash
ros2 topic hz /image_raw            # 帧率
ros2 topic echo /tracker/target --once
ros2 run rqt_image_view rqt_image_view /detector/debug_image   # detector debug:=true
ros2 service call /tracker/reset std_srvs/srv/Trigger           # 重置跟踪
ros2 param set /armor_detector use_yolo false                  # 切传统路径
```

---

# 仿真速查（rm_aim_sim）

仿真器在 `rm/rm_vision/open source/rm_aim_sim`，完整流程见 [docs/simulation.md](docs/simulation.md)。

## 启动命令

```bash
# ===== 终端 A：仿真器（图形模式，出图必须图形）=====
cd ~/visual\ framework/rm/rm_vision/open\ source/rm_aim_sim
./run.sh -- --remote                    # 开外部控制（= 界面"本机自瞄控制"开关）
./run.sh --headless -- --remote         # 无图形（仅真值/理想角点，不出图）

# ===== 终端 B：视觉链路（三种模式）=====
cd ~/visual\ framework/rm/rm_vision/infantry_vision
source /opt/ros/humble/setup.bash && source install/setup.bash

# 模式 1: 真实图像全链路（检测→跟踪→火控→射击）
ros2 launch infantry_bringup sim.launch.py

# 模式 2: 理想角点（绕过检测，60Hz 观测，专测跟踪/火控，不吃渲染性能）
ros2 launch infantry_bringup sim.launch.py ideal_armors:=true use_detector:=false

# 模式 3: 无仿真器空跑（验证启动）
ros2 launch infantry_bringup sim.launch.py use_camera:=false use_serial:=false
```

> **模式选择**：调跟踪/火控/调参用模式 2（实时、可复现）；调检测器/曝光用模式 1；
> 三种模式的命中率**不能互相比较**。仿真卡顿（llvmpipe 软渲染）只影响模式 1。

## sim.launch.py 启动参数

| 参数 | 默认 | 作用 |
|---|---|---|
| `channel` | default | IPC 通道，须与仿真 `[ipc].channel` 一致；同通道只能一个客户端 |
| `ideal_armors` | false | true=用仿真 60Hz 理想角点替代检测（配 `use_detector:=false`） |
| `use_detector` | false 的场景设 false | 是否启动检测节点 |
| `use_buff` | false | 能量机关节点（仿真暂无打符场景） |
| `use_rviz` | false | 启动 RViz |

## 仿真场景（rm_aim_sim/configs/，复制后修改）

| 文件 | 场景 | 验证点 |
|---|---|---|
| `default.cfg` | 4m 静止步兵 | 检测/PnP 静态精度 |
| `translate.cfg` | 1.5 m/s 平移 + 端点换向 | 速度估计/延迟链/平移预测 |
| `spin.cfg` | 自转 omega=4 rad/s（≈38 RPM） | 换面处理、跟随档 |
| `combined.cfg` | 平移+自转 | 综合 |
| 改 `spin.cfg` 的 `omega=7~10` | ≈67~96 RPM | **反陀螺策略（≥60 RPM 档）** |

```bash
# 加载指定场景（在仿真界面"场景操作"里选，或命令行）
./run.sh -- --remote --config=res://configs/combined.cfg
```

场景内常用项：`[camera].brightness_gain`（曝光，0.13~0.4 调检测难度）、
`[weapon].speed/rate/delay`（弹速/射频/出膛延迟，对齐 fire_control 延迟链）、
`[target]` 运动（translate/rotate 开关、速度、omega）。

## sim_bridge 测试工具（src/sim_bridge/tools/）

```bash
python3 src/sim_bridge/tools/grab_frame.py /image_raw /tmp/f.png 30   # 抓一帧存 PNG 看检测输入
python3 src/sim_bridge/tools/fake_sim_state.py testchan 2             # 假仿真状态源(2Hz), 测桥接不用开 Godot
```

## 现场观察命令

```bash
ros2 topic echo /detector/armors --once   # 检测结果（pose/number/color）
ros2 topic echo /tracker/target --once    # 跟踪状态（tracking/position/velocity/v_yaw）
ros2 topic hz /gimbal_state               # ≈100Hz（桥接平滑转发）
grep "\[sim\]" 终端B日志                    # 每 5s 打印仿真 hit_rate/hit/fired
```

---

# 参数调优速查（src/infantry_bringup/config/）

> 改完 **重启终端 B** 生效（参数启动时读取）。运行中可用 `ros2 param set` 热调个别参数。

## camera.yaml（相机）

| 参数 | 默认 | 调大 → | 调小 → |
|---|---|---|---|
| `exposure_time` (µs) | 3000 | 灯条更亮更粗、远距可检，但数字/背景变亮易误检 | 画面暗、灯条变细易漏检 |
| `gain` (dB) | 0 | 同上（噪点更多） | 更暗 |
| `frame_rate` (Hz) | 50 | 覆盖更快（占带宽） | 延迟变大 |
| `width/height` | 1440×1080 | — | 灯条变小变细，检测更难（内参自动适配） |

**曝光调参原则**：不误识别前提下尽量高（灯条饱和、数字不过曝）。

## detector.yaml（检测）

| 参数 | 默认 | 作用 |
|---|---|---|
| `binary_thres` | 80 | 灰度二值化阈值；漏检调小、误检调大 |
| `use_yolo` / `model_path` | true / 空 | 有 ONNX 走融合路径，无模型自动回退传统路径 |
| `light.min_ratio` | 0.04 | 灯条宽长比下限；远距细灯条（~0.05）不能高过它 |
| `light.max_angle` | 40° | 灯条相对竖直最大倾角 |
| `armor.center_dist_max` | 4.5 | 配对中心距上限；**打装甲两侧**时调小（防跨装甲误配） |
| `armor.max_tilt_diff` | 20° | 两灯条方向夹角上限（防跨装甲误配对的主防线） |
| `armor.max_rect_diff` | 0.5 | 上/下端距相对差（矩形一致性） |
| `debug` | false | true → 发 `/detector/debug_image`（二值图+框+四角） |

## tracker.yaml（跟踪）

| 参数 | 默认 | 调大 → | 调小 → |
|---|---|---|---|
| `ekf.sigma2_q_xyz` | 0.2 | 跟得快但抖（**移动靶拖尾→调大**） | 平滑但滞后 |
| `ekf.sigma2_q_yaw` | 5.0 | 旋转目标跟得快 | 旋转滞后 |
| `ekf.r_yaw` | 2e-2 | yaw 更平滑（防乱飘） | 更信单帧朝向（细灯条噪声大会游走） |
| `tracking_thres` | 3 | 锁定更稳但更慢 | 快锁但易误锁 |
| `lost_time_thres` | 2.0s | 容忍更长丢帧（实车 50fps 可回 1.0） | 快速放弃目标 |
| `radius.init/min/max` | 0.26/0.12/0.40 | 按**你们底盘实际尺寸**改 | |

## fire_control.yaml（火控）

| 参数 | 默认 | 作用 |
|---|---|---|
| `detect/send/control/fire_latency` | 0.02/0.005/0.015/0.01 | 延迟链四段（s），提前量补偿的依据，**实测后填** |
| `bullet_speed` | 23 | 默认弹速；电控回传实测值后自动覆盖 |
| `shoot_angle_thres` | 0.03 rad | 平动开火门限；打不到目标收紧、不开火放宽 |
| `follow_angle_thres` | 0.06 rad | 跟随档开火门限 |
| `anti_spin_window` | 0.05 | 反陀螺开火窗口（角度 rad/时间 s 同值） |
| `aim_smooth_tau` | 0.05 | 瞄准角平滑（0=禁用）；**准星乱飘→调大，移动靶拖尾→调小** |
| `lost_timeout_ms` | 100 | 云台状态失联停火（安全项，勿调大） |
| `target_timeout_ms` | 2500 | 目标话题新鲜度（低帧率用，真丢失由 tracker 兜底） |

**弹着偏差方向速查**：
- 固定靶**弹着偏高** → `fire_latency` 调大（反之调小）
- 移动靶**弹着落在目标后方** → `fire_latency`↑ 或 `sigma2_q_xyz`↑ 或 `aim_smooth_tau`↓（前方则反向）

## serial.yaml（串口，实车用）

| 参数 | 默认 | 作用 |
|---|---|---|
| `port` / `baud` | /dev/ttyACM0 / 115200 | 按电控实际改 |
| `timestamp_offset` | 0.004s | 传输延迟补偿，实测 |
| `flip_yaw` / `flip_pitch` | false | 实车安装方向反了置 true |
| `link_timeout` | 0.1s | 失联停发 TF（安全项） |

## buff.yaml（能量机关，简化模板）

`binary_thres`(200) 按场地光调；`hit_offset_ratio`(0.35) 打击点偏移——**核心算法需按官方规则重做**，参数只是占位。

## 按症状查表

| 症状 | 先调 |
|---|---|
| 检测不到/时有时无 | 曝光↑ → `binary_thres`↓ → `light.min_ratio`↓ |
| 打装甲板两侧/乱配对 | `armor.max_tilt_diff`↓ → `center_dist_max`↓ |
| 准星缓慢乱飘 | `aim_smooth_tau`↑ → `ekf.r_yaw`↑ |
| 移动靶拖尾/跟不上 | `aim_smooth_tau`↓ → `sigma2_q_xyz`↑ → `fire_latency`↑ |
| 固定靶弹着偏高/低 | `fire_latency`（偏高调大，偏低调小） |
| 阵发开火（打打停停） | 检查灭灯闪烁 + `lost_time_thres`↑ / `tracking_thres`↓ |
| 反陀螺不进窗 | `sigma2_q_yaw`↑ → `anti_spin_window` 按转速调 |
