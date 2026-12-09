# energy_buff — 能量机关（打符）检测节点（简化模板）

`energy_buff` 是 RoboMaster 能量机关检测的**模板级**实现：结构完整、可直接编译运行，
检测算法为简化版传统 CV，重点在于打通 `/image_raw → /buff_target` 链路并留出清晰扩展点。

> ⚠️ 本包**不是**可用于实战的打符算法，局限见下文【明确局限】。上线前必须按
> 【你需要做的改动】完成标定与算法替换。

---

## 1. 能量机关规则简述（2026 大小符）

RoboMaster 裁判系统中的能量机关（Buff）分为两种模式（具体以当年官方规则文档为准）：

- **小符（Saver/静止符）**：机构静止，叶片上的固定打击区暴露，直接瞄准即可。
- **大符（Spinner/旋转符）**：扇叶状机构绕中心旋转，打击点随叶片运动，需要检测
  当前叶片上的打击区并做运动预测（角速度外推 + 弹道延迟补偿）后解算射击提前量。

打击区在图中表现为**高亮灯条**（发光条带），本模板按**灰度**处理：

- 能量机关本身是**中立灰色**，发光条带颜色**不随敌方颜色切换**（与装甲板不同），
  因此**不使用** `/gimbal_state` 的 `detect_color`（0=红 1=蓝）做颜色过滤，
  该字段仅在回调中缓存、留作后续扩展（如按条带色温微调阈值）。
- 节点仍订阅 `/gimbal_state`，与 `docs/architecture.md` 的接口约定保持一致。

---

## 2. 当前简化算法流程

```
/image_raw ──► 灰度化
          ──► 高阈值二值化 (binary_thres, 默认 200)
          ──► findContours (RETR_EXTERNAL)
          ──► 按 面积 [min_area, max_area] + 长宽比 [min_aspect, max_aspect] 筛灯条
          ──► 大小符判定 (buff_mode)
                自动: ≥2 个长条亮区 且 中心分布跨越图像短边 30% → 大符, 否则小符
          ──► 打击点估计
                大符: 最大亮区 minAreaRect 中心, 沿长轴偏移 hit_offset_ratio×长轴长度
                      (方向取"远离图像中心"一侧, 简化假设)
                小符: 直接用最大亮区 minAreaRect 中心
          ──► confidence = clamp(最大亮区面积 / confidence_area_ref, 0, 1)
          ──► 连续 30 帧无有效检测 → valid=false (期间保留最后一次结果)
          ──► /buff_target (header.stamp = 图像时间戳)
          ──► debug=true 时叠加绘制 → /buff_debug_image
```

- **去畸变**：已订阅 `/camera_info` 并缓存内参 K 与畸变系数 d，但模板**直接用像素坐标**
  输出 `hit_point_x/y`（README 注明）。需要时在 `cameraInfoCallback` 后用
  `cv::undistortPoints` 即可接入。
- **detect_color**：见第 1 节，灰度处理，不参与检测。

## 3. 接口

| 方向 | 话题 | 类型 | QoS |
|---|---|---|---|
| 订阅 | `/image_raw` | `sensor_msgs/Image` | SensorDataQoS |
| 订阅 | `/camera_info` | `sensor_msgs/CameraInfo` | SensorDataQoS |
| 订阅 | `/gimbal_state` | `infantry_interfaces/GimbalState` | 默认 |
| 发布 | `/buff_target` | `infantry_interfaces/BuffTarget` | SensorDataQoS |
| 发布 | `/buff_debug_image` | `sensor_msgs/Image`（debug=true 时） | SensorDataQoS |

`BuffTarget` 字段：`header`（=图像时间戳）、`valid`、`buff_type`（0=小符 1=大符）、
`hit_point_x/y`（像素 u/v）、`confidence`（0~1）。

## 4. 明确局限（模板 ≠ 实战）

1. **未做扇叶几何建模**：大/小符判定只是"亮区个数 + 分布范围"的启发式，
   不识别扇叶轮廓、旋转中心、叶片数；旋转中的大符会因曝光/拖影导致灯条断裂或合并，
   判定结果可能抖动。
2. **未做打击点精确标定**：打击点 = 最大亮区中心沿长轴偏移 `hit_offset_ratio`，
   偏移方向取"远离图像中心"一侧，是**几何猜测**，与官方规则定义的打击区真实位置
   存在偏差；小符直接用亮区中心，也未标定该中心与实际打击点的偏差。
3. **未做运动预测**：`/buff_target` 只给单帧打击点，**没有**旋转角速度估计、
   弹道延迟补偿、提前量解算——`fire_control` 侧接收 `buff_target` 的解算同样有简化，
   两端都需补全后才能实战打大符。
4. **未做去畸变**：直接用原始像素坐标（内参已缓存，接入点见第 2 节）。
5. **颜色通道未利用**：全场按灰度处理，强反光/过曝场地易误检；
   `detect_color` 未参与任何判断。
6. **单亮区假设脆弱**：打击点只取"最大亮区"，多亮区共存时（背景灯、反光）
   可能选错目标，也未做帧间关联/跟踪。

## 5. 参数表（`src/infantry_bringup/config/buff.yaml`，节点 `/energy_buff`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `binary_thres` | 200 | 灰度二值化阈值（0~255），灯条高亮提取；场地光变化需重调 |
| `min_area` | 50.0 | 灯条候选最小面积（像素²） |
| `max_area` | 20000.0 | 灯条候选最大面积（像素²） |
| `min_aspect` | 3.0 | 长宽比下限（长边/短边） |
| `max_aspect` | 15.0 | 长宽比上限 |
| `buff_mode` | 0 | 0=自动判定 1=强制小符 2=强制大符 |
| `hit_offset_ratio` | 0.35 | 大符打击点沿长轴偏移比例（×长轴长度）；小符不偏移 |
| `confidence_area_ref` | 2000.0 | 置信度面积参考值（像素²），confidence=面积/该值 clamp 0~1 |
| `debug` | false | 是否发布 `/buff_debug_image` |

运行示例：

```bash
ros2 run energy_buff energy_buff --ros-args \
  --params-file src/infantry_bringup/config/buff.yaml
```

## 6. 【你需要做的改动】

1. **按官方规则文档核对打击点定义**：对照当年 RoboMaster 官方裁判系统/规则文档，
   确认大小符打击区的几何定义（叶片位置、打击区形状与朝向），
   替换 `estimateHitPoint()` 中的偏移启发式；大符偏移方向目前取
   "远离图像中心"，仅为占位假设。
2. **阈值按场地光调参**：不同场馆光照/相机曝光差异大，上场前用实际图像
   重调 `binary_thres`、`min_area/max_area`、`min_aspect/max_aspect`；
   建议先固定曝光再调二值化阈值（参考 `armor_detector` 的调参思路）。
3. **后续接入叶片拟合与旋转预测**：用扇叶轮廓/多灯条几何拟合旋转中心与角速度，
   输出打击点时附带角速度，或直接在 `fire_control` 侧做提前量解算；
   同时补充帧间关联，避免"最大亮区"在多目标间跳变。
4. **小符静止打击点标定**：标定小符亮区中心 → 实际打击点的固定偏移
   （可用已知距离靶纸打几发记录弹着点），写入配置参数。
5. **接入去畸变**：用已缓存的 `camera_info` 内参对 `hit_point` 做
   `cv::undistortPoints`，再交给 `fire_control`。
6. **与 fire_control 联调**：确认 `control_mode=1`（能量机关）时
   `fire_control` 正确接管 `/buff_target`，并核对弹道延迟补偿参数。

## 7. 结构

```
energy_buff/
├── CMakeLists.txt            # ament_cmake_auto + OpenCV
├── package.xml
├── README.md
├── include/energy_buff/
│   └── buff_detector.hpp     # BuffParams / BuffResult / BuffDetector（与 ROS 解耦）
└── src/
    ├── buff_detector.cpp     # 灰度→二值化→轮廓→大小符判定→打击点（扩展点在注释中标注）
    └── buff_node.cpp         # ROS 节点: 订阅/发布/丢帧计数/参数声明
```
