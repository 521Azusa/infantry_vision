# 系统架构约定（所有模块必须遵守）

ROS2 Humble，C++17，ament_cmake。工作空间: `infantry_vision/`。

## 1. 包划分与数据流

```
mv_camera ──/image_raw + /camera_info──> armor_detector
                                              │ /detector/armors (Armors, 相机光学系)
                                              ▼
serial_driver ──/gimbal_state (GimbalState)──> armor_tracker
                              │                     │ /tracker/target (Target, odom系)
                              │                     ▼
                              │              fire_control ──/aim_command (AimCommand)──> serial_driver
                              │                     ▲
                              └─────────────────────┘
energy_buff ──/buff_target (BuffTarget)──> fire_control (control_mode=1 时接管)
```

TF 树: `odom -> gimbal_link -> camera_link -> camera_optical_frame`
- `odom -> gimbal_link`: serial_driver 用 GimbalState 的 yaw/pitch/roll 广播（static? 否，动态 TF）
- `camera_link -> camera_optical_frame`: 固定变换 (REP-103: RPY(-90°, 0, -90°))
- `gimbal_link -> camera_link`: bringup 里 static_transform_publisher，参数 `camera_offset`（默认 x=0.06, y=0, z=0.05, rpy 全 0，需按实车改）

## 2. 节点、话题、服务一览

| 包名 | 节点名 | 订阅 | 发布 | 服务 |
|---|---|---|---|---|
| mv_camera | `camera_node` | — | `/image_raw` (sensor_msgs/Image), `/camera_info` (sensor_msgs/CameraInfo) | — |
| armor_detector | `armor_detector` | /image_raw, /camera_info, /gimbal_state | `/detector/armors` (Armors), `/detector/debug_image` (Image, debug=true时) | — |
| armor_tracker | `armor_tracker` | /detector/armors, /gimbal_state, TF | `/tracker/target` (Target), `/tracker/marker` (MarkerArray) | `/tracker/reset` (std_srvs/Trigger) |
| fire_control | `fire_control` | /tracker/target, /gimbal_state, /buff_target | `/aim_command` (AimCommand), `/fire_control/debug_marker` (MarkerArray) | — |
| energy_buff | `energy_buff` | /image_raw, /camera_info, /gimbal_state | `/buff_target` (BuffTarget) | — |
| serial_driver | `serial_driver` | /aim_command | `/gimbal_state` (GimbalState), TF odom->gimbal_link | — |

QoS: 图像与检测结果用 SensorDataQoS；其余默认 QoS + transient_local 不用。
Armors/Target/AimCommand 的 header.stamp = 图像帧时间戳（串口数据用收到时的主机时间）。

## 3. 坐标系与符号约定

- **odom**: IMU 上电归零的惯性系，yaw 向左为正，pitch 向下为正（与串口协议一致）。
- **camera_optical_frame**: x 右 y 下 z 前（REP-103）。
- 单位: SI（m, rad, s）。角度一律弧度。
- PnP 输出在 camera_optical_frame；tracker 用 TF 转到 odom。
- 装甲板 3D 模型（PnP 物点，中心为原点）:
  - 小装甲: 135mm × 55mm → (±0.0675, ±0.0275)
  - 大装甲: 225mm × 55mm → (±0.1125, ±0.0275)
  - 注意灯条中心距与装甲板外沿不同，模型点用灯条发光中心，见 `armor_detector/config` 中 `armor.*` 参数可调。

## 4. 配置文件

- bringup/config/ 下按节点分 yaml: `camera.yaml`, `detector.yaml`, `tracker.yaml`, `fire_control.yaml`, `buff.yaml`, `serial.yaml`。
- 所有可调参数必须 `declare_parameter` 带默认值 + 在 yaml 中显式给出，注释写单位与范围。
- 标定: `bringup/config/camera_info.yaml`（camera_info_manager 格式，1440×1080）。模板里给占位内参（fx=fy=1807.0, cx=720, cy=540, plumb_bob 零畸变 —— **必须重新标定**）。

## 5. 相机硬件参数（模板事实依据）

- 相机: 海康 MV-CS016-10UC（USB3.0, 1.6MP 彩色, 1440×1080, 最高 72fps?按 50fps 配）
- 镜头: MVL-MF0824M-5MPE（8mm 定焦, 5MP, C 口）
- MVS SDK 路径: /opt/MVS（include/, lib/64/）
- 像素格式: BayerRG8 → RGB8 转换后发布（或 BGR8，全仓库统一 **BGR8**，cv_bridge 兼容）
- 默认曝光 3000µs、增益 0（调参见 detector 注释：不误识别前提下尽量高）

## 6. 代码规范

- 中文注释；参数、话题名英文 snake_case。
- 每个包: package.xml + CMakeLists.txt + README.md（该模块功能、参数表、你要做的改动）。
- 不引入 OpenVINO/TensorRT（环境无），YOLO 用 cv::dnn::readNetFromONNX。
- 检测器必须支持 `use_yolo` 开关：false 时纯传统灯条路径仍可工作（无模型文件也能跑）。
