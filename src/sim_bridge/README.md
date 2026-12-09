# sim_bridge — rm_aim_sim 仿真桥接

在仿真中**顶替 `mv_camera` + `serial_driver` 两个硬件角色**，把 rm_aim_sim 的
本机共享内存协议（`/dev/shm/rm_aim_sim_<channel>/`）翻译成 ROS2 话题。
检测/跟踪/火控三个算法包**一行不改**，与实车跑同一套代码。

```
rm_aim_sim (Godot)                        sim_bridge                     infantry_vision
state.json ──60Hz──>  ┌───────────────────┐
frame-*.raw ─握手──>  │   sim_bridge_node │──/image_raw+/camera_info──> armor_detector
command.json <─100Hz─ │                   │──/gimbal_state+TF──────────> armor_tracker
                      │                   │<─/aim_command──────────────  fire_control
                      └───────────────────┘
```

## 功能

| 通道 | 方向 | 说明 |
|---|---|---|
| `state.json` → `/gimbal_state` + TF | 100Hz 轮询 | yaw/pitch/弹速/敌方颜色；TF `odom→gimbal_link`（平移 gimbal.origin、旋转 quaternion_wxyz） |
| `frame-*.raw` → `/image_raw` + `/camera_info` | 请求式 | RGB→BGR8；内参用 **sim 标定**（fx≈1303.675），不是实车值 |
| `/aim_command` → `command.json` | 100Hz 心跳 | seq 严格递增、session/publisher 从最新 state 复制、满足 250ms 看门狗 |
| `state.camera.armors` → `/detector/armors` | 可选 | `ideal_armors:=true` 时发布理想角点 PnP 结果，**绕过检测**专测后端 |

三条铁律（来自协议文档，违反会被仿真拒绝指令）：
1. **250ms 看门狗**：即使瞄准角不变也持续发送；AimCommand 超时 200ms 强制 `fire=false`；
2. **session/publisher 变化**（暂停/重置/仿真重启）：序号归零 + 自动调用 `/tracker/reset` 清跟踪；
3. **时间戳全用主机时钟**，不与 sim_time 混用；暂停期间不发指令不发图。

## 启动

```bash
# 终端 A: 仿真器（图形模式，出图必须图形）
cd "rm/rm_vision/open source/rm_aim_sim"
./run.sh -- --remote

# 终端 B: 完整链路（真实图像 → 检测 → 跟踪 → 火控 → 命中）
cd infantry_vision && source install/setup.bash
ros2 launch infantry_bringup sim.launch.py

# 无图像调试：仿真 headless + 理想角点（绕过检测，专测 PnP/跟踪/火控）
# 终端 A: ./run.sh --headless -- --remote
ros2 launch infantry_bringup sim.launch.py ideal_armors:=true use_detector:=false
```

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `channel` | default | IPC 通道，须与仿真 `[ipc].channel` 一致；同通道只允许一个客户端 |
| `ideal_armors` | false | true=发理想角点到 /detector/armors（配合 use_detector:=false） |
| `detect_color` | -1 | -1=按仿真靶车 appearance.team 自动；0=红 1=蓝 可强制 |
| `control_mode` | 0 | 写入 GimbalState.control_mode（0=自瞄） |
| `aim_timeout` | 0.2 s | AimCommand 超时强制停火 |
| `state_timeout` | 0.5 s | state.json 失联判定，失联即停止下发 |
| `image_rate` | 0 | 图像请求限速，0=不限（协议允许最快一帧在途） |

## 与实车的差异（调试时注意）

1. **内参**：sim 是 fx=fy≈1303.675 的 45° 垂直 FOV 针孔模型（零畸变），与你的 8mm 镜头实车标定无关——仿真的 PnP 结论只验证逻辑；
2. **外参**：sim 的相机安装偏移是 `t_camera2gimbal=(0.08,0,0.04)`，已硬编码进 `sim.launch.py` 的静态 TF（与协议默认一致）；
3. **roll** 恒 0（sim 无横滚轴）；`shoot_ready` 恒真（无摩擦轮）；
4. **序号续接**：bridge 自身重启但仿真场景未重置时，会从 `state.ipc.last_seq+1` 继续序号（协议允许）；
5. 命中率统计看 sim_bridge 每 5s 打印的 `[sim] hit_rate=...` 日志，或仿真界面 stats；**三种验证模式（真实图像/理想角点/真值）的命中率不能混比**。

## 你需要做的改动

- 通道名与电控无关，但如果同时开多组仿真，各组用不同 `channel`；
- 若改了仿真的 `[camera].offset` 或分辨率，同步改 `sim.launch.py` 的静态 TF（分辨率不用改，内参由 frame 自动带出）；
- 想在仿真里调实车参数（延迟链、开火门限），直接改 `config/fire_control.yaml` 重新 launch，命中率对比即调参依据。
