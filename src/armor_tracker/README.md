# armor_tracker

步兵自瞄跟踪节点：**9 维车体中心 EKF + 装甲板换面处理 + SORT 式状态机**（chenjunnn / Ericsii 方案），
并为反陀螺提供干净、连续的 `yaw` / `v_yaw` 输出。

- 订阅：`/detector/armors`（SensorDataQoS，相机光学系装甲检测）、`/gimbal_state`
- 发布：`/tracker/target`（Target，odom 系，`header.stamp` = 输入装甲帧时间戳）、`/tracker/marker`（MarkerArray，debug 时）
- 服务：`/tracker/reset`（std_srvs/Trigger，清空全部跟踪状态）
- TF：`camera_optical_frame -> odom`，超时 **0.1s 丢帧并 WARN**

---

## 1. 状态与观测模型

### 1.1 EKF 状态（9 维）

| 下标 | 符号 | 含义 | 单位 |
|---|---|---|---|
| 0 | xc | 车体中心 x（odom） | m |
| 1 | v_xc | 车体中心 x 速度 | m/s |
| 2 | yc | 车体中心 y（odom） | m |
| 3 | v_yc | 车体中心 y 速度 | m/s |
| 4 | za | 当前装甲板高度 | m |
| 5 | v_za | 装甲板高度速度 | m/s |
| 6 | yaw | 车体朝向角（连续化，不 wrap 到 [-π,π]） | rad |
| 7 | v_yaw | 车体角速度（反陀螺核心输出） | rad/s |
| 8 | r | **当前**装甲板回转半径 | m |

### 1.2 过程模型（匀速直线 + 匀角速）

文字化描述，每个状态按其物理模型推进：

- 车体中心位置：新位置 = 旧位置 + 速度 × dt（x、y、z 三个方向同构）。
- 车体中心速度：匀速假设，本身不变。
- 装甲高度 za：同匀速直线（补偿车体上下起伏/坡道）。
- 车体朝向 yaw：新朝向 = 旧朝向 + 角速度 × dt；**不在预测/更新中做 ±π 归一化**，
  yaw 全程连续，跨 ±π 不跳变 —— 这就是反陀螺拿到的"干净 yaw"。
- 角速度 v_yaw、半径 r：均值不变（r 的随机游走只体现在过程噪声 Q 里）。

过程噪声 Q 按 chenjunnn 的构造（连续白噪声加速度离散化，按 dt 幂次）：

- x/y/z 与 yaw 各为一组「位置-速度」二元组：`Q = σ² · [[dt³/3, dt²/2], [dt²/2, dt]]`，
  其中位置对用 `σ²·dt³/3`、速度对用 `σ²·dt`、交叉项用 `σ²·dt²/2`。
- 半径 r 为随机游走：`Q_rr = σ²_r · dt`。

### 1.3 观测模型（4 维）

观测向量 `z = [xa, ya, za, yaw]`，即当前命中装甲板在 odom 系的位置与由此解算的车体朝向：

- `xa = xc − r · cos(yaw)`：车体中心沿朝向反方向回退一个回转半径就是当前装甲板中心 x；
- `ya = yc − r · sin(yaw)`：同理 y；
- `za = za`：装甲高度直接观测；
- `yaw = yaw`：由装甲板面法线解算的朝向直接观测。

更新时：yaw 残差先 **unwrap 到离预测值最近的等价角**（差超过 π 时换到 ±2π 另一侧），
避免残差出现 ±2π 跳变；协方差用 Joseph 形式更新保证对称半正定。

观测噪声 R 为对角阵：xyz 三项 = `r_xyz_factor × |z|`（|z| 为观测点到 odom 原点的距离，
**距离越远噪声越大**），yaw 一项 = `r_yaw`。

### 1.4 异常过滤

每帧观测先过滤：`|za| > 1.2m`（高度越界）或水平距离 `√(xa²+ya²) > max_armor_distance(10m)` 的直接丢弃。

---

## 2. 状态机（SORT 式）

```
                 命中                连续命中 ≥ tracking_thres(5帧)
   ┌──────┐  首帧观测   ┌───────────┐ ───────────────────────────► ┌──────────┐
   │ LOST │ ──────────► │ DETECTING │                              │ TRACKING │
   └──────┘  (选离图像   └───────────┘                              └──────────┘
      ▲      中心最近          │                                        │
      │      的装甲创建)       │ 未命中(未确认即丢)                       │ 未命中
      │                       ▼                                        ▼
      │                     reset                                   ┌───────────┐
      │                                                            │ TEMP_LOST │
      │                     ┌──────────────────────────────────────┤           │
      │                     │ 丢失超过 lost_time_thres(1.0s)        └───────────┘
      └─────────────────────┘          重新命中(1.0s 内) ◄──────────────┘
                                       → 直接回 TRACKING
```

- **LOST**：无目标。来帧观测时创建新目标，初始目标选 `distance_to_image_center` 最小（离图像中心最近）的装甲；
- **DETECTING**：确认期。连续命中 `tracking_thres=5` 帧才进入 TRACKING；期间任何一帧未命中直接回 LOST；
- **TRACKING**：稳定跟踪，`Target.tracking=true`；未命中进 TEMP_LOST，继续用 EKF 滑行预测并发布；
- **TEMP_LOST**：`lost_time_thres=1.0s` 内重新匹配 → 直接回 TRACKING；超时 → LOST。

**数据关联条件**（三者同时满足才算匹配）：

1. `number` 相同（任一方为 0=未知时放宽为任意）；
2. 预测装甲位置与观测的 3D L2 距离 < `max_match_distance`（0.5m）；
3. yaw 差 < `max_match_yaw_diff`（1.0rad）——若 yaw 差 **> 1.0rad** 而位置匹配，则判为**换面**（见 §3）。

多候选时优先取普通匹配（yaw 一致）中位置最近者；无普通匹配才接受换面候选。

---

## 3. 换面处理 handleArmorJump（反陀螺关键）

车体快速旋转（陀螺）时，相机看到的装甲板会在相邻帧间**跳到另一面**，
观测 yaw 突变（约 π/2、π 量级），直接做 EKF 更新会把 yaw/速度带飞。处理流程：

1. **判定**：关联成功但观测 yaw 与预测 yaw 差 > 1.0rad；
2. **改写 yaw**：把 EKF 的 yaw 状态**直接置为观测值**，并 unwrap 到离原状态最近的等价角
   （`overwriteYaw`），保持时间连续、不产生 ±2π 跳变；
3. **双板参数换面**：`swap(radius_1, radius_2)`、`dz = −dz`；
   其中 `radius_1` 恒为**当前**装甲组回转半径（与 EKF 的 r 状态同步），`radius_2` 为对面组，
   `dz` 为两组装甲的高度差（对面组 − 当前组）；
   - dz 初值为 0 时，若本次换面观测到 > 3cm 的高度跳变，则用该跳变初始化 dz；
4. **半径切换**：EKF 的 r 状态置为换面后的 `radius_1`，并钳位到 `[radius.min, radius.max]`
   （默认 `[0.12, 0.40]m`，初始 `0.26m`）；
5. 换面改写完成后，本帧观测仍正常进入 EKF update（此时 yaw 残差≈ 0，位置/高度残差把状态拉齐）。

**输出给火控**：`Target.yaw`（连续车体朝向）、`Target.v_yaw`（车体角速度，反陀螺判据）、
`radius_1 / radius_2 / dz`（双板几何，用于反陀螺提前量与高度补偿）。

---

## 4. 参数表（tracker.yaml，节点 /armor_tracker）

| 参数 | 默认 | 含义 | 调大 → | 调小 → |
|---|---|---|---|---|
| `target_frame` | odom | 输出坐标系 | — | — |
| `camera_frame` | camera_optical_frame | 检测结果坐标系 | — | — |
| `max_match_distance` | 0.5 | 匹配位置距离上限 (m) | 关联更宽松，易误跟 | 更严格，易丢目标 |
| `max_match_yaw_diff` | 1.0 | 匹配 yaw 差上限 (rad) | 同面但 yaw 偏差大时仍匹配 | 更严格；与 1.0rad 换面阈值间的窗口变宽 |
| `tracking_thres` | 5 | 确认帧数 (帧) | 确认更稳、响应更慢 | 确认快、易被噪声骗 |
| `lost_time_thres` | 1.0 | 允许丢失时长 (s) | 短遮挡不丢目标，但误跟持续更久 | 更快放弃，重新捕获更频繁 |
| `max_armor_distance` | 10.0 | 观测水平距离上限 (m) | 接受更远目标（远距噪声大） | 只跟近处，远距直接丢 |
| `ekf.sigma2_q_xyz` | 0.05 | x/y/z **匀速模型过程噪声强度**（连续白噪声加速度谱密度，Q 按 dt³/dt²/dt 幂次构造） | 状态更信观测、跟踪更敏捷，但轨迹更抖 | 更信匀速模型、更平滑，但快速机动时滞后增大 |
| `ekf.sigma2_q_yaw` | 5.0 | **yaw 匀角速模型过程噪声强度**（同上按 dt 幂次构造） | 能跟上更猛的角加速度（陀螺/急转），yaw 抖动变大 | yaw 更平滑，但急转时预测发散、换面/丢跟踪概率升 |
| `ekf.sigma2_q_r` | 80.0 | **回转半径 r 随机游走噪声**（Q_rr=σ²·dt） | r 能快速收敛到真实半径，但抖动、受观测噪声污染 | r 几乎恒定在初值，换到不同半径的面时收敛慢 |
| `ekf.r_xyz_factor` | 4e-4 | 观测 xyz 噪声 = 系数 × 距离（`R_ii = 系数·|z|`，距离缩放） | 远处观测权重降低、更信模型，位置更平滑但更钝 | 更信观测，位置灵敏但噪声直接进状态 |
| `ekf.r_yaw` | 5e-3 | 观测 yaw 噪声 (rad²) 对角项 | yaw 更平滑，但对真实朝向变化响应变慢 | yaw 跟得紧但抖，v_yaw 噪声增大 |
| `radius.init` | 0.26 | 回转半径初值 (m) | 新目标初始预测装甲位置更靠外 | 更靠内；仅影响建track 首帧 |
| `radius.min` / `radius.max` | 0.12 / 0.40 | r 钳位上下限 (m) | 允许 r 更大（大底盘） | 限制 r 范围防发散 |
| `debug` | true | 发布 `/tracker/marker` | — | — |

> 高度过滤 `|za|>1.2m` 为代码固定值（`tracker.hpp` 的 `za_max`）。

---

## 5. 结构

```
armor_tracker/
├── CMakeLists.txt                # ament_cmake_auto + Eigen3
├── package.xml
├── README.md
├── include/armor_tracker/
│   ├── extended_kalman_filter.hpp  # 9 维 EKF (Eigen 自实现, predict/update 分离)
│   └── tracker.hpp                 # 状态机 / 关联 / 换面 / 参数结构
└── src/
    ├── extended_kalman_filter.cpp
    ├── tracker.cpp
    └── tracker_node.cpp            # ROS I/O: 订阅/发布/服务/TF/marker
```

依赖：`rclcpp`、`sensor_msgs`、`infantry_interfaces`、`tf2`、`tf2_ros`、`tf2_geometry_msgs`、
`std_srvs`、`visualization_msgs`、Eigen3。

---

## 6. 【你需要做的改动】

1. **Q/R 按实车调**：
   - 先固定 `r_xyz_factor / r_yaw`，从小到大加 `sigma2_q_xyz / sigma2_q_yaw`
     直到车心轨迹既跟得上机动又不明显发抖；
   - 陀螺场景若 yaw 跟不上，优先加大 `sigma2_q_yaw`（过程噪声）而不是减小 `r_yaw`；
   - `sigma2_q_r` 决定换到不同半径的面时 r 收敛速度，平衡步兵（双板半径差异大）建议保持较大。
2. **半径按底盘尺寸改**：`radius.init / min / max` 与 `Target.radius_*` 都依赖实际车体
   （车心到装甲板中心的水平距离，约等于半车宽）；改底盘/大装甲布局时同步修改，
   并检查钳位区间 `[min, max]` 覆盖前后两组真实半径。
3. **目标选择策略可扩展**：当前初始目标 = 离图像中心最近的装甲（`distance_to_image_center` 最小），
   且为**单目标**跟踪。需要多目标/按敌方编号/按颜色选择时，改 `Tracker::process` 里的初始选择分支
   与 `associate()` 的关联逻辑即可（观测里已带 `number / type / color` 所需字段）。
4. **板面法线符号**：观测 yaw 由装甲物体系 z 轴（板面法线）解算为 `atan2(−n_y, −n_x)`
   （对应 `xa = xc − r·cos(yaw)`）。若实车检测器模型点绕序使 z 轴朝车体内侧，yaw 会恒差 π ——
   在 `tracker_node.cpp` 的 `convertArmor()` 中对法线取反（或 atan2 反号）即可。
5. **`armors_num` 推断规则**（大装甲+number∈{3,4,5}→2、number==7→3、否则 4）
   若与本队车型不符，改 `Tracker::inferArmorsNum()`。
