# infantry_bringup —— 系统启动 / TF / RViz（总 README 的 bringup 部分）

本包是 `infantry_vision` 工作空间的**总入口**：负责 launch 编排、TF 外参、RViz 配置与文档骨架。
算法与驱动各自在独立包中（`mv_camera`、`armor_detector`、`armor_tracker`、`fire_control`、`energy_buff`、`serial_driver`），
参数 yaml 统一放在本包 `config/` 下，**按节点分文件**，改动参数后重新 `colcon build --packages-select infantry_bringup`（或 `--symlink-install`）再启动。

## 1. 文件结构

```
infantry_bringup/
├── package.xml / CMakeLists.txt
├── launch/
│   ├── vision.launch.py        # 主 launch: 全系统 + TF + 可选 RViz
│   └── no_hardware.launch.py   # 无硬件调试: 只起 检测/跟踪/瞄准, 配 rosbag
├── config/                     # 各节点参数 (按节点分文件, 见下表)
│   ├── camera.yaml             # mv_camera        (由相机模块维护)
│   ├── detector.yaml           # armor_detector   (由检测模块维护)
│   ├── tracker.yaml            # armor_tracker    (由跟踪模块维护)
│   ├── fire_control.yaml       # fire_control     (由解算模块维护)
│   ├── buff.yaml               # energy_buff      (由打符模块维护)
│   └── serial.yaml             # serial_driver    (由串口模块维护)
├── rviz/vision.rviz            # 基础可视化: Image / TF / MarkerArray / Grid
└── urdf/                       # 预留 (当前不用 robot_state_publisher, 见 §4)
```

> 相机内参 `camera_info.yaml` **不在本包**，由 `mv_camera` 自带：
> `src/mv_camera/config/camera_info.yaml`（camera_info_manager 格式，模板内参必须重新标定）。

## 2. 启动命令

```bash
# 进入工作空间根目录 (含 src/ docs/ 的那一层)
cd "/home/chen/visual framework/rm/rm_vision/infantry_vision"
colcon build --symlink-install
source install/setup.bash

# 全系统 (相机 + 串口 + 检测/跟踪/解算 + 打符 + TF)
ros2 launch infantry_bringup vision.launch.py

# 带 RViz
ros2 launch infantry_bringup vision.launch.py use_rviz:=true

# 常用开关组合
ros2 launch infantry_bringup vision.launch.py use_buff:=false        # 不起打符
ros2 launch infantry_bringup vision.launch.py use_serial:=false      # 无电控 (不发 /gimbal_state)
ros2 launch infantry_bringup vision.launch.py use_camera:=false      # 图像用 rosbag 回放
ros2 launch infantry_bringup vision.launch.py use_rviz:=true use_buff:=false
```

### vision.launch.py 参数表

| 参数 | 默认值 | 说明 |
|---|---|---|
| `use_camera` | `true` | 是否启动 `mv_camera/camera_node`（`config/camera.yaml`） |
| `use_serial` | `true` | 是否启动 `serial_driver`（`config/serial.yaml`）；false 时无 `/gimbal_state` 与 `odom→gimbal_link` TF |
| `use_rviz` | `false` | 是否启动 `rviz2`（加载 `rviz/vision.rviz`） |
| `use_buff` | `true` | 是否启动 `energy_buff`（`config/buff.yaml`） |
| `camera_offset_x` | `0.06` | `gimbal_link→camera_link` 外参 x 平移 (m)，前为正 |
| `camera_offset_y` | `0.0` | 同上 y 平移 (m)，左为正 |
| `camera_offset_z` | `0.05` | 同上 z 平移 (m)，上为正 |
| `camera_offset_roll` | `0.0` | 相机安装 roll (rad) |
| `camera_offset_pitch` | `0.0` | 相机安装 pitch (rad) |
| `camera_offset_yaw` | `0.0` | 相机安装 yaw (rad) |

不受开关控制、始终启动的节点：`armor_detector`、`armor_tracker`、`fire_control`，以及两个
`tf2_ros/static_transform_publisher`（见 §4）。

`config/` 下另有 `camera_info.yaml` 的话（若相机模块选择放这里）也由本包 install，
但当前约定内参文件在 `mv_camera/config/camera_info.yaml`，本包不放重复文件。

## 3. 无硬件调试（no_hardware + rosbag）

不接相机、不接电控时，只跑「检测 → 跟踪 → 解算」处理链，图像用录包回放：

```bash
# 终端 1: 启动处理链 (use_sim_time 透传给三个节点)
ros2 launch infantry_bringup no_hardware.launch.py use_sim_time:=true

# 终端 2: 回放录包 (--clock 提供 /clock, 必须与 use_sim_time:=true 配套)
ros2 bag play <bag_dir> --clock

# 终端 3 (可选): 另开 RViz 看调试图/Marker
rviz2 -d $(ros2 pkg prefix infantry_bringup)/share/infantry_bringup/rviz/vision.rviz
```

**录包建议**（有硬件时先录一次，之后离线调参）：

```bash
ros2 bag record /image_raw /camera_info /gimbal_state /tf /tf_static \
  /detector/armors /tracker/target /aim_command
```

注意：

- `use_sim_time:=true` 时 bag 必须 `--clock` 回放，否则时间戳对不上、TF 会超时报错；
- 若 bag **不含** `/gimbal_state` 和 TF，`armor_tracker` 拿不到 `odom→gimbal_link`，
  无法把目标转到 odom 系。两种解决办法：
  1. 录包时带上 `/tf /tf_static /gimbal_state`（推荐）；
  2. 或手动补发静态 TF（云台静止假设）：

     ```bash
     ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 \
       --roll 0 --pitch 0 --yaw 0 \
       --frame-id odom --child-frame-id gimbal_link
     ros2 launch infantry_bringup vision.launch.py use_camera:=false use_serial:=false \
       use_buff:=false   # 仅补两个相机外参 static TF (或直接用下面 §4 的命令)
     ```

- `no_hardware.launch.py` **不**启动相机/串口/打符，也不启动 TF；三个节点的参数仍读
  本包 `config/detector.yaml`、`tracker.yaml`、`fire_control.yaml`。

## 4. TF 树（文字版）

```
odom                                  ← serial_driver 动态广播 (GimbalState yaw/pitch/roll)
 └── gimbal_link                      ← 同上, 失联(>100ms)时停止广播
      └── camera_link                 ← 本包 static_transform_publisher, 外参可调:
           │                            ros2 launch ... camera_offset_x:=... (默认 0.06, 0, 0.05, rpy=0)
           └── camera_optical_frame   ← 本包 static_transform_publisher, 固定:
                                         平移 0, RPY(-π/2, 0, -π/2)  (REP-103: x右 y下 z前)
```

对应两个节点（`vision.launch.py` 中始终启动）：

| 节点名 | 变换 | 来源 |
|---|---|---|
| `gimbal_link_to_camera_link` | `gimbal_link → camera_link` | launch 参数 `camera_offset_*`（按机械图改） |
| `camera_link_to_camera_optical_frame` | `camera_link → camera_optical_frame` | 固定 RPY(-π/2, 0, -π/2)，平移 0 |

**为什么不用 robot_state_publisher**：当前没有完整机器人 URDF（只有相机外参两段固定变换），
用两个 `tf2_ros/static_transform_publisher` 即可覆盖；`urdf/` 目录预留，若日后加入整机
URDF 再改回 `robot_state_publisher`。`package.xml` 中已声明 `robot_state_publisher` 依赖备用。

手动复现两个静态 TF（不走 launch 时）：

```bash
ros2 run tf2_ros static_transform_publisher --x 0.06 --y 0 --z 0.05 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id gimbal_link --child-frame-id camera_link

ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 \
  --roll -1.57079632679 --pitch 0 --yaw -1.57079632679 \
  --frame-id camera_link --child-frame-id camera_optical_frame
```

## 5. RViz（rviz/vision.rviz）

默认 Fixed Frame = `odom`，包含四个显示：

| 显示 | 话题 | 说明 |
|---|---|---|
| Image | `/image_raw` | 原始图像；看检测结果改为 `/detector/debug_image`（`detector.yaml` 中 `debug:=true` 时才有） |
| TF | — | 校验 §4 的 TF 树是否连通 |
| Tracker Marker | `/tracker/marker` | 跟踪目标 3D MarkerArray |
| Grid | — | 地面参考网格 |

手动打开：`rviz2 -d $(ros2 pkg prefix infantry_bringup)/share/infantry_bringup/rviz/vision.rviz`
（或 `vision.launch.py use_rviz:=true`）。

## 6. 【你需要做的改动】

1. **相机外参（必改）**：按机械装配图量出相机相对云台的安装位姿，改
   `vision.launch.py` 里的 `camera_offset_*` 默认值，或启动时传参
   `camera_offset_x:=... camera_offset_yaw:=...`。默认 `x=0.06, y=0, z=0.05, rpy=0` 只是模板占位。
2. **RViz 视图**：`rviz/vision.rviz` 中把 Image 的 `Topic` 按需改为 `/detector/debug_image`；
   调好视角/布局后保存即可（文件在本包 `rviz/` 下）。
3. **按需开关节点**：比赛/调试时用 `use_camera / use_serial / use_buff / use_rviz` 四个开关
   裁剪启动集合；新增节点（如新传感器）在 `vision.launch.py` 里加一个 `Node` + 对应
   `DeclareLaunchArgument` 开关，并在 `config/` 增加同名 yaml。
4. **参数调整**：所有可调参数在 `config/*.yaml`（按节点分文件），改完重新 build 后重启 launch。
5. **相机内参**：改 `src/mv_camera/config/camera_info.yaml`（**必须重新标定**，模板值
   fx=fy=1807.0, cx=720, cy=540 只是占位）。
