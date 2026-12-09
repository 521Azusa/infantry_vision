# serial_driver — 串口驱动节点（协议 v1.0 视觉端）

将电控（STM32）云台状态接入 ROS2，并把视觉瞄准指令发回电控。**纯 POSIX termios 实现，不依赖 libserial**。协议的唯一依据是仓库根目录 [`docs/serial_protocol.md`](../../docs/serial_protocol.md)，本包按其逐字节实现。

## 1. 功能

- **接收线程**（独立 `std::thread`，每 10ms `poll` 一次串口）：逐字节状态机解析 —— 搜帧头 `0xA5` → 读 `data_len`（≤64）→ 收满 payload → CRC16-CCITT 校验；任一步失败回退、从已收缓冲区逐字节重新搜帧头。校验通过 → 填 `GimbalState`（`header.stamp = now() - timestamp_offset`）→ 发布 `/gimbal_state`。按 `seq` 统计丢帧，**每 100 帧**打印一次丢帧/CRC 错误统计。
- **发送**：订阅 `/aim_command`，回调只保存最新一条；100Hz 定时器组 `0x5A` 帧（`AimCommandPacket`，packed 结构体逐字段赋值，小端），CRC16 覆盖 header 到 payload，`write` **全量写出并处理 partial write**，发送限频 100Hz。
- **TF 广播**：每收到一帧有效 `GimbalState` → `tf2_ros::TransformBroadcaster` 广播 `odom → gimbal_link`（平移 0，四元数由 RPY(roll, pitch, yaw) 得到）。
- **重连**：打开失败/掉线后每 `reconnect_interval`（默认 2s）重试并打 WARN。
- **失联检测**：>100ms（`link_timeout`）没有有效帧 → **停止广播 TF 并打 WARN**（见下方“失联约定”）。

## 2. 数据流

```
电控 ──0xA5 帧──> serial_driver ──/gimbal_state (GimbalState)──> armor_tracker / fire_control / ...
                        │
                        └── TF: odom → gimbal_link (动态)
fire_control ──/aim_command (AimCommand)──> serial_driver ──0x5A 帧──> 电控
```

## 3. 协议摘要（详见 `docs/serial_protocol.md`）

波特率 **115200-8N1**，无流控，小端字节序。

| 方向 | 帧头 | cmd | payload | 含义 |
|---|---|---|---|---|
| 电控 → 视觉 | `0xA5` | `0x01` | 20 B：`yaw, pitch, roll, bullet_speed` (float×4) + `detect_color, control_mode, shoot_ready` (u8×3) + `reserved[1]` | 云台状态 |
| 视觉 → 电控 | `0x5A` | `0x01` | 20 B：`yaw, pitch, yaw_speed, pitch_speed` (float×4) + `shoot, strategy` (u8×2) + `reserved[2]` | 瞄准指令 |

通用帧格式（两方向一致）：

```
偏移  字段      类型    说明
0     header    uint8   0x5A 视觉→电控, 0xA5 电控→视觉
1     data_len  uint8   payload 字节数 (≤64)
2     seq       uint8   帧序号, 每发一帧 +1 (mod 256)
3     cmd       uint8   命令字
4     payload   uint8[] data_len 字节
4+N   crc16     uint16  CRC16-CCITT (0x1021, 初值 0xFFFF), 小端, 覆盖前 4+N 字节
```

## 4. 参数表（`src/infantry_bringup/config/serial.yaml`，节点 `/serial_driver`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | `/dev/ttyACM0` | 串口设备路径（STM32 CDC；CH340/CP2102 用 `/dev/ttyUSB0`） |
| `baud` | `115200` | 波特率，8N1 无流控 |
| `timestamp_offset` | `0.004` | 传输延迟补偿（s）：`header.stamp = 收帧时刻 - 该值` |
| `publish_rate_limit` | `100.0` | 瞄准指令发送上限（Hz） |
| `flip_yaw` | `false` | yaw 取反（实车方向反了才置 true） |
| `flip_pitch` | `false` | pitch 取反（实车方向反了才置 true） |
| `frame_id` | `odom` | TF 父坐标系 |
| `child_frame_id` | `gimbal_link` | TF 子坐标系 |
| `reconnect_interval` | `2.0` | 打开失败/掉线重连间隔（s），失败打 WARN |
| `link_timeout` | `0.1` | 失联判定时间（s），协议约定 100ms |

## 5. 失联约定（重要）

协议 `GimbalState.msg` **没有 `valid` 字段**，因此本包的失联行为约定为：

- 串口超过 `link_timeout`（默认 100ms）没有收到有效帧 → **停止广播 `odom → gimbal_link` TF** 并打 WARN；不再伪造一帧状态。
- **`fire_control` 侧必须自己做超时**：若超过约 100ms 没收到 `/gimbal_state`，强制 `shoot=0`（失联停火）。这也与协议第 4 节“电控 50ms 未收到视觉帧自行停火”互为冗余保护。

## 6. 给电控同学的对接说明

### 6.1 帧格式速查

```
[0]=header  [1]=data_len  [2]=seq  [3]=cmd  [4..4+N-1]=payload  [4+N..5+N]=CRC16(小端, 低字节在前)
```

- 视觉发给你：`header=0x5A`，`cmd=0x01`，`data_len=20`（瞄准指令）
- 你发给视觉：`header=0xA5`，`cmd=0x01`，`data_len=20`（云台状态），建议 100~200Hz 周期发
- CRC 覆盖 `[0]` 到 payload 最后一个字节（共 `4+N` 字节），**不含 CRC 自身**
- 全部小端（STM32 与 x86 天然一致）

### 6.2 CRC16-CCITT-FALSE 算法（可直接复制）

```c
uint16_t crc16(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)buf[i] << 8;
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}
```

### 6.3 C 语言结构体（可直接复制）

```c
#include <stdint.h>

/* 电控 -> 视觉: 云台状态, header=0xA5, cmd=0x01, data_len=20 */
struct __attribute__((packed)) GimbalStatePacket {
  float    yaw;            /* 云台绝对 yaw, rad, odom 系, 向左为正 */
  float    pitch;          /* 云台绝对 pitch, rad, 向下为正 */
  float    roll;           /* IMU roll, rad */
  float    bullet_speed;   /* 实测弹速 m/s; 无效置 0 */
  uint8_t  detect_color;   /* 敌方颜色: 0=红 1=蓝 */
  uint8_t  control_mode;   /* 0=自瞄 1=能量机关 2=手动 */
  uint8_t  shoot_ready;    /* 摩擦轮就绪: 0/1 */
  uint8_t  reserved[1];    /* 保留, 置 0 */
}; /* 20 字节 */

/* 注意: 协议文档此处写 reserved[5], 但文档同时两处明确 data_len=20 且结构体注释
 * "4*4 + 4 = 20 字节" —— u8 区只能是 4 字节, 故 reserved 必须为 [1]。
 * 联调时请与电控确认按 data_len=20 实现 (见第 7 节)。 */

/* 视觉 -> 电控: 瞄准指令, header=0x5A, cmd=0x01, data_len=20 */
struct __attribute__((packed)) AimCommandPacket {
  float    yaw;            /* 瞄准绝对 yaw, rad, odom 系 */
  float    pitch;          /* 瞄准绝对 pitch, rad */
  float    yaw_speed;      /* yaw 前馈角速度 rad/s */
  float    pitch_speed;    /* pitch 前馈角速度 rad/s */
  uint8_t  shoot;          /* 1=开火 0=停火 */
  uint8_t  strategy;       /* 0=无 1=平动 2=跟随 3=反陀螺 4=能量机关 */
  uint8_t  reserved[2];    /* 置 0 */
}; /* 20 字节 */

/* 组帧示例: 发送云台状态 */
uint8_t frame[26]; /* 4 + 20 + 2 */
frame[0] = 0xA5;            /* header */
frame[1] = 20;              /* data_len */
frame[2] = seq++;           /* 帧序号 */
frame[3] = 0x01;            /* cmd */
memcpy(&frame[4], &state, 20);
uint16_t crc = crc16(frame, 24);   /* 覆盖 header..payload */
frame[24] = (uint8_t)(crc & 0xFF); /* 小端: 低字节在前 */
frame[25] = (uint8_t)(crc >> 8);
/* 一次性 write(frame, 26) */
```

**联调时请逐项核对**：帧头/命令字、`data_len`、字段顺序与浮点字节序、CRC 结果（可用上面函数对同一段数据对拍）、`seq` 递增。

## 7. 【你需要做的改动】

1. **端口号/波特率按实车**：改 `serial.yaml` 的 `port`（`/dev/ttyACM0` 或 `/dev/ttyUSB0`）与 `baud`；注意给串口设备加 udev 规则或用户组权限（`dialout`）。
2. **`timestamp_offset` 实测**：默认 0.004s 是经验值。实测方法：对比电控端发帧时刻与视觉端 `header.stamp`，或观察目标在快速运动时的跟踪滞后，调整到补偿后延迟最小。
3. **与电控联调核对字节序与字段尺寸**：双方必须同为小端；确认 CRC 覆盖范围、CRC 小端存放顺序、`data_len=20`、cmd=0x01，**特别核对 `GimbalStatePacket` 末尾 `reserved` 的字节数**（协议文档写 `[5]` 与 `data_len=20` 矛盾，本实现按 `data_len=20` 取 `reserved[1]`，见 6.3）。建议先用 `hexdump`/串口助手抓一帧对拍。
4. **flip 参数核对安装方向**：若 TF 中云台转向与实车相反（例如实车向右转但 odom 中 yaw 增大），把 `flip_yaw`/`flip_pitch` 置 `true`。协议约定 **yaw 向左为正、pitch 向下为正**，默认两者均为 `false`（直接作 fixed RPY）。
5. **失联行为**：确认 `fire_control` 已实现“>100ms 无 `/gimbal_state` 强制停火”（见第 5 节）。

## 8. 结构

```
serial_driver/
├── package.xml                 # 依赖 rclcpp, tf2, tf2_ros, geometry_msgs, infantry_interfaces
├── CMakeLists.txt              # ament_cmake_auto
├── README.md
├── include/serial_driver/
│   ├── crc16.hpp               # CRC16-CCITT-FALSE, 头文件 inline
│   ├── serial_port.hpp         # POSIX termios 串口封装
│   └── protocol.hpp            # 帧格式 / packed 结构体 / 逐字节状态机解析器
└── src/
    ├── serial_port.cpp
    └── serial_driver_node.cpp   # 节点本体 (接收线程 + 发送定时器 + TF)
```
