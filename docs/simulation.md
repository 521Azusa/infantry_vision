# 仿真验证流程（rm_aim_sim × infantry_vision）

整车未就绪时，用 `open source/rm_aim_sim`（Godot 自瞄闭环仿真器）离线验证整条视觉链路：
取图 → 检测 → PnP → 跟踪 → 预测/弹道 → 下发 → 云台响应 → 弹道命中 → 统计命中率。

**两进程模型**：仿真器（Godot）+ 我们的 ROS2 节点，通过 `/dev/shm/rm_aim_sim_default/` 共享内存 JSON 协议（`docs/../open source/rm_aim_sim/docs/protocol.md`）交换数据。仿真器不内置检测/跟踪，正好替我们"相机+电控"两个硬件：
- 它的 `frame-*.raw` = 我们的 `/image_raw`（MV-Camera 由 sim_bridge 顶替）
- 它的 `state.json` 云台姿态/弹速 = 我们的 `/gimbal_state`（serial_driver 顶替）
- 我们的 `/aim_command` = 它的 `command.json`

**坐标系天然一致**：仿真与本项目都用 RM 右手系（x 前 y 左 z 上、yaw 左正 pitch 下正），弹速 23 m/s、重力 9.78 也与 `fire_control.yaml` 默认值接近，可以直接对接。

---

## 阶段 0：仿真器环境准备（一次性）

```bash
cd "/home/chen/visual framework/rm/rm_vision/open source/rm_aim_sim"
python3 tools/setup_godot.py                       # 下载固定版本 Godot 4.7.2 到 .tools/
./run.sh --headless --editor --import --quit        # 首次导入资源
./run.sh --headless --script res://tests/run_tests.gd   # 核心测试应全过
python3 tests/integration.py --godot "$PWD/.tools/godot"  # 共享内存闭环集成测试
```

## 阶段 1：仿真自检（不接我们的代码）

两个终端（**取图必须图形模式**，`--headless` 无像素输出）：

```bash
# 终端 A：仿真窗口 + 打开外部控制（--remote = 开放 command.json 接口）
./run.sh -- --remote

# 终端 B：验证控制闭环（命令行角度单位是度，协议里是弧度）
python3 tools/control_demo.py --yaw=5 --pitch=3 --duration=3
# 期望: 输出实际姿态向设定值收敛。退出后再测取图:
python3 tools/camera_demo.py --frames=30            # 去掉 --no-display 可看图
# 期望: 打印 1440x1080、编码、字节数、仿真时间
```

> 同一通道（默认 `default`）只能有一个控制端；demo 和自瞄要交替运行。两个都要跑完再进阶段 2。

## 阶段 2：搭建 sim_bridge（唯一需要新写的代码）

写一个 ROS2 包 `sim_bridge`，把共享内存协议翻译成我们的 6 个话题，**其余 5 个包一行不改**：

```
/dev/shm/rm_aim_sim_default/          sim_bridge                    infantry_vision
state.json  ──60Hz──> ┌──────────────┐
frame-*.raw ─按请求──>│ sim_bridge   │──/image_raw(BGR8)+/camera_info──> armor_detector
command.json <─100Hz─│              │──/gimbal_state + TF odom→gimbal_link──> tracker/serial角色
                      └──────────────┘──订阅 /aim_command────────────── <── fire_control
```

实现要点（照 `rm_aim_sim/docs/protocol.md`）：
1. **取图**：往 `request.json` 原子写 `{publisher_id, request_id}` → 等 `frame.json` 匹配 → 读 `frame-<id>.raw`（RGB 转 BGR8）发布；**相机内参用 frame/state 里的 sim 标定（fx≈1303.675）生成 `/camera_info`**，不是你的 1807 占位值。
2. **状态**：60Hz 读 `state.json` → `/gimbal_state`（yaw/pitch/roll、`weapon.speed`→bullet_speed、detect_color 用桥参数配、control_mode=0）+ 广播 odom→gimbal_link TF（等价 serial_driver 的角色）。
3. **指令**：订阅 `/aim_command` → 组 `command.json`（**session_id 从最新 state 复制、seq 严格递增**，yaw/pitch 弧度，shoot→fire），100Hz 定时发最新值。
4. **三条铁律**：
   - **250ms 看门狗**：必须持续发送（哪怕瞄准角不变），否则仿真器取消控制并停火；
   - **session 变化**（仿真暂停/重置/切模式后 session_id 变）：seq 归零重新开始、**调用 `/tracker/reset` 清空跟踪状态**、丢弃旧帧；
   - **时间戳**：图像 header.stamp 用主机时间即可（暂停期间不要发布图像），tracker 内部 dt 由消息时间戳差分，不受 `sim_time` 影响——但**不要**把 sim_time 和主机时间混用。

## 阶段 3：分层验收（六步，逐步放行）

先选验证模式（**三种模式的命中率不能互相比较**）：

| 模式 | 输入 | 启动 | 验证什么 |
|---|---|---|---|
| 真实图像 | frame-*.raw → 我们检测器 | `./run.sh -- --remote`（图形） | 全链路 |
| 理想角点 | `state.camera.armors` 直接当 Armors | 可 `--headless -- --remote` | 绕过检测专测 PnP/跟踪/火控 |
| 世界真值 | `state.truth` | 可无界面 | 只测控制/弹道评分 |

验收顺序（`rm_aim_sim/docs/integration.md` 的六步法）：

1. **通信**：sim_bridge 起来 → `ros2 topic hz /gimbal_state` ≈ 60Hz，回发 `aim_command` 后仿真云台动；
2. **相机**：`rqt_image_view` 看 `/image_raw`，与仿真窗口画面一致、无撕裂；
3. **PnP**：静止目标（`configs/default.cfg` 4m 处），`ros2 topic echo /detector/armors --once` 的 pose 与 `state.truth` 距离差 < 5cm；
4. **跟踪**：平移场景（`translate.cfg` 1.5m/s），`/tracker/target` 的 velocity 与 truth 一致，换面（spin）不丢目标；
5. **射击**：全闭环 `combined.cfg`，看仿真界面 `stats.hit_rate/damage/first_hit_time`（或 state.json 的 stats 字段）；
6. **异常**：暂停仿真→桥 session 变化→`/tracker/reset` 生效；停仿真进程→250ms 看门狗停火；重开→自动恢复。

## 阶段 4：场景递进与调参

场景文件在 `rm_aim_sim/configs/`（复制成自己的再改）：

| 场景 | 内容 | 验证点 |
|---|---|---|
| default.cfg | 4m 静止步兵 | 检测/PnP 静态精度 |
| translate.cfg | 1.5m/s 平移+端点换向 | 速度估计/平移预测/延迟链 |
| spin.cfg | 4 rad/s 自转（≈38 RPM） | 换面处理、跟随档策略 |
| combined.cfg | 平移+自转 | 综合 |
| **改 spin.cfg `omega=7~10`** | **≈67~96 RPM** | **反陀螺策略（≥60RPM 档）** |

调参回路（每改一参重新跑同一场景，命中率对比）：
- `fire_control.yaml`：延迟链四段、`shoot_angle_thres`（命中率低且弹着偏早→调大）；
- `tracker.yaml`：Q/R——目标转速跟踪滞后调大 `sigma2_q_yaw`；
- 反陀螺：`anti_spin_window`/`anti_spin_hysteresis` 按不同 omega 调到稳定入窗。

## 已知局限（仿真结论 ≠ 实车结论）

1. **检测必须另用实拍数据验证**：仿真无运动模糊/噪声/真遮挡/光照突变，YOLO+灯条在仿真里好≠实车好；仿真只验证"算法逻辑对不对"，识别率留到实拍数据集；
2. 弹道无空气阻力/散布，云台是理想二阶伺服——预测/滤波的调参趋势可参考，绝对值不可直接平移；
3. 规则参数（装甲尺寸/血量/伤害）按 RMUL 2026 写死，2027 规则变了要改 cfg；
4. 帧率非硬实时（渲染→读回→tmpfs），链路延迟实测后仍要实车复核。

## 常见坑速查

| 现象 | 原因 | 处理 |
|---|---|---|
| camera_demo 无图 | `--headless` 无像素 | 图形模式运行 |
| 仿真不响应指令 | seq 重复/倒序、session 过期、250ms 超时 | 严格递增 seq、session 变化重置、100Hz 持续发送 |
| 多端抢通道 | 同 channel 已有控制端 | demo 与自瞄交替跑，或换 channel |
| 跟踪在暂停后乱跳 | session 变化没清状态 | 桥检测到 session 变化调 `/tracker/reset` |
| 命中率三模式对不上 | 混比 | 分模式记录，不要横向比 |
