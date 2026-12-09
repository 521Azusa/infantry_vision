# mv_camera — 海康工业相机驱动节点

`mv_camera` 是 RM 步兵视觉系统中的相机驱动包，驱动 **海康 MV-CS016-10UC** 工业相机
（USB3.0 / 1.6MP 彩色 / 全幅 1440×1080，镜头 **MVL-MF0824M-5MPE** 8mm 定焦），
通过海康 **MVS SDK**（`/opt/MVS`）取流，发布 BGR8 图像与相机内参，供
`armor_detector` / `energy_buff` 使用。

## 1. 功能说明

- 节点名：`camera_node`（与 `docs/architecture.md` 约定一致）
- 发布话题：
  | 话题 | 类型 | QoS | 说明 |
  |---|---|---|---|
  | `/image_raw` | `sensor_msgs/Image` | SensorData（best effort） | **BGR8**，由 BayerRG8 转换而来 |
  | `/camera_info` | `sensor_msgs/CameraInfo` | SensorData | 内参来自 `camera_info.yaml`，与图像同时间戳 |
- 图像时间戳 = **拿到帧那一刻的主机时间**（`now()`），下游检测/跟踪的 `header.stamp` 直接沿用
- `header.frame_id` 默认 `camera_optical_frame`（REP-103：x 右、y 下、z 前）
- 取流流程（MVS SDK 标准流程）：
  `MV_CC_Initialize → MV_CC_EnumDevices → MV_CC_CreateHandle → MV_CC_OpenDevice →
  设置曝光/增益/像素格式(BayerRG8) → MV_CC_StartGrabbing →
  MV_CC_GetImageBuffer → MV_CC_ConvertPixelTypeEx(BGR8) → cv_bridge 发布 → MV_CC_FreeImageBuffer`
- 独立取帧线程，不阻塞 executor；**连续 5 次取帧失败 → `RCLCPP_FATAL` 并 `shutdown()`**
- `exposure_time`、`gain` 支持运行时动态修改（`on_set_parameters_callback` → `MV_CC_SetFloatValue`），
  每次参数变化都会打印日志（含相机实际生效值与范围）
- 分辨率/帧率/像素格式启动时写入相机，并**回读实际生效值**（相机可能对齐到步进）

## 2. 硬件与依赖

| 项目 | 版本/路径 |
|---|---|
| 相机 | 海康 MV-CS016-10UC（USB3.0，1440×1080，彩色） |
| 镜头 | 海康 MVL-MF0824M-5MPE（8mm 定焦，C 口，5MP） |
| MVS SDK | `/opt/MVS`（头文件 `/opt/MVS/include/MvCameraControl.h`，库 `/opt/MVS/lib/64/libMvCameraControl.so`） |
| OpenCV | 4.5.4（系统版） |
| ROS2 | Humble，C++17 |

依赖的 ROS 包：`rclcpp`、`sensor_msgs`、`cv_bridge`、`image_transport`、`camera_info_manager`。

## 3. 构建与运行

```bash
cd /home/chen/visual\ framework/rm/rm_vision/infantry_vision
colcon build --packages-select mv_camera
source install/setup.bash

# 启动（默认读取 config/camera.yaml）
ros2 launch mv_camera camera.launch.py

# 指定参数文件
ros2 launch mv_camera camera.launch.py params_file:=/path/to/my_camera.yaml
```

查看输出：

```bash
ros2 topic hz /image_raw          # 应约为 50 Hz
ros2 topic echo /camera_info --once
ros2 run rqt_image_view rqt_image_view /image_raw   # 需先 source 本工作空间
```

## 4. 参数表

全部参数均在节点内 `declare_parameter`（带默认值），并在 `config/camera.yaml` 中显式给出。

| 参数 | 类型 | 默认值 | 单位/范围 | 运行时可改 | 说明 |
|---|---|---|---|---|---|
| `device_sn` | string | `""` | — | 否（需重启） | 设备序列号；**空 = 取第一台** |
| `width` | int | `1440` | px | 否（需重启） | 图像宽度，全幅 1440 |
| `height` | int | `1080` | px | 否（需重启） | 图像高度，全幅 1080 |
| `exposure_time` | double | `3000.0` | µs（>0） | **是** | 曝光时间，运行时 `ros2 param set` 即时生效 |
| `gain` | double | `0.0` | dB（≥0） | **是** | 模拟增益，运行时即时生效 |
| `frame_rate` | double | `50.0` | Hz | 否（需重启） | 帧率；全幅下建议 ≤ 50 |
| `pixel_format` | string | `"bayer_rg8"` | 见下 | 否（需重启） | 采集像素格式，节点内部统一转 BGR8 |
| `camera_info_url` | string | `package://mv_camera/config/camera_info.yaml` | — | 否（需重启） | camera_info_manager URL |
| `frame_id` | string | `"camera_optical_frame"` | — | 是 | 图像/内参的 `header.frame_id` |

`pixel_format` 可选值：`bayer_rg8` / `bayer_gb8` / `bayer_gr8` / `bayer_bg8` / `bayer_rg10` / `mono8`。

运行时改参数：

```bash
ros2 param set /camera_node exposure_time 1500.0   # 单位 µs
ros2 param set /camera_node gain 4.0               # 单位 dB
```

> 改 `width`/`height`/`frame_rate`/`pixel_format`/`device_sn`/`camera_info_url` 会被拒绝
> （原因：`需要重启节点后才能生效`），避免参数值与相机实际状态不一致。

## 5. 内参与标定

`config/camera_info.yaml` 当前是 **占位内参**（fx=fy=1807.0, cx=720, cy=540, plumb_bob 零畸变），
文件头已写明标定命令，装车前必须重新标定：

```bash
ros2 launch mv_camera camera.launch.py
ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.025 \
  --camera_name mv_camera \
  --no-service-check \
  --ros-args -r image:=/image_raw
```

采满帧后点 **SAVE**，用生成的 yaml 覆盖 `config/camera_info.yaml`。

## 6. 你需要做的改动

1. **标定内参（必做）**
   `config/camera_info.yaml` 里的 1440×1080 内参是占位值，**必须**用第 5 节命令重新标定后覆盖，
   否则 PnP 解算出的距离/位姿全错。标定前先按第 2、3 条把曝光和对焦调好。

2. **按实车改曝光/增益**
   `config/camera.yaml` 中 `exposure_time: 3000.0`（µs）、`gain: 0.0`（dB）是模板默认值。
   实车要在**目标不误识别、灯条不饱和**的前提下尽量提高（先增曝光、再补增益），
   调试时可直接 `ros2 param set /camera_node exposure_time ...` 实时试。
   同时注意 `frame_rate` 与曝光的约束：曝光过长会拉低实际帧率。

3. **填入设备 SN**
   多相机同接一台机器时，把 `device_sn` 从 `""` 改成目标相机的序列号（启动日志会打印
   `发现相机[i]: 序列号=...`），避免选错设备。

4. **镜头对焦与光圈（实物操作）**
   MVL-MF0824M-5MPE 为手动镜头：
   - **对焦**：先固定在实际作战距离（如 2~4 m）处，拧动对焦环使灯条边缘最锐利；
   - **光圈**：光圈环调到场地光线下曝光合适（光圈越小景深越大，远处越不易虚）；
   - 调完后重新做一次标定（第 1 条），因为对焦/光圈变化会改变内参。

5. **（可选）分辨率与帧率**
   若算力吃紧可降低 `width`/`height` 或 `frame_rate`，但需同步更新
   `config/camera_info.yaml` 的 `image_width`/`image_height` 与内参。

## 7. 目录结构

```
mv_camera/
├── package.xml
├── CMakeLists.txt          # 链接 /opt/MVS/lib/64/libMvCameraControl.so
├── README.md
├── config/
│   ├── camera.yaml         # 节点参数
│   └── camera_info.yaml    # 内参（占位，必须重新标定）
├── launch/
│   └── camera.launch.py
└── src/
    ├── hik_camera.hpp      # MVS SDK 封装
    ├── hik_camera.cpp
    └── hik_camera_node.cpp # camera_node 节点 + 取帧线程 + 动态参数
```
