# 串口协议 v1.0（视觉 ↔ 电控）

波特率 **115200-8N1**，无流控。小端字节序（x86/STM32 均为小端）。
物理口：`/dev/ttyACM0`（STM32 CDC 虚拟串口）或 `/dev/ttyUSB0`（CH340/CP2102）。

## 1. 帧格式

两方向帧格式统一：

```
偏移  字段        类型     说明
0     header      uint8    帧头: 视觉->电控 0x5A, 电控->视觉 0xA5
1     data_len    uint8    payload 字节数 (不含 header/len/cmd/crc)
2     seq         uint8    帧序号, 每发送一帧 +1 (mod 256), 接收端用于丢帧统计
3     cmd         uint8    命令字
4     payload     uint8[]  data_len 字节
4+N   crc16       uint16   CRC16-CCITT (0x1021, 初值 0xFFFF),
                           覆盖范围: header 起始到 payload 结束 (即前 4+N 字节)
```

CRC16-CCITT-FALSE 校验，伪代码：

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

接收端状态机：逐字节解析，帧头校验 → 长度合法性 (data_len ≤ 64) → CRC 校验，任一失败丢弃并回到搜帧头状态。

## 2. 电控 → 视觉（cmd = 0x01，云台状态）

header = 0xA5，payload data_len = 20 字节：

```c
struct __attribute__((packed)) GimbalStatePacket {
  float    yaw;            // 云台绝对 yaw, rad, odom 系, 向左为正
  float    pitch;          // 云台绝对 pitch, rad, 向下为正
  float    roll;           // IMU roll, rad
  float    bullet_speed;   // 实测弹速 m/s; 无效置 0
  uint8_t  detect_color;   // 敌方颜色: 0=红 1=蓝
  uint8_t  control_mode;   // 0=自瞄 1=能量机关 2=手动
  uint8_t  shoot_ready;    // 摩擦轮就绪: 0/1
  uint8_t  reserved[1];    // 保留, 置 0
}; // 4*4 + 4*1 = 20 字节
```

> timestamp 由视觉端收到时打主机时钟，并用 `timestamp_offset` 参数补偿传输延迟。

## 3. 视觉 → 电控（cmd = 0x01，瞄准指令）

header = 0x5A，payload data_len = 20 字节：

```c
struct __attribute__((packed)) AimCommandPacket {
  float    yaw;            // 瞄准绝对 yaw, rad, odom 系
  float    pitch;          // 瞄准绝对 pitch, rad
  float    yaw_speed;      // yaw 前馈角速度 rad/s
  float    pitch_speed;    // pitch 前馈角速度 rad/s
  uint8_t  shoot;          // 1=开火 0=停火
  uint8_t  strategy;       // 0=无 1=平动 2=跟随 3=反陀螺 4=能量机关
  uint8_t  reserved[2];    // 置 0
}; // 4*4 + 4 = 20 字节
```

> payload data_len = 20。

## 4. 心跳与故障

- 视觉端 **100 ms** 未收到电控帧 → `GimbalState.valid=false`，火控强制 `shoot=0`（失联停火）。
- 视觉端瞄准指令以 **100 Hz** 上限发送；电控 **50 ms** 未收到视觉帧 → 电控自行停火（由电控实现，协议约定）。
- 电控收到的 `shoot` 只在 `shoot_ready=1` 且模式为自瞄/能量机关时生效。

## 5. 电控端参考实现说明

本仓库只含视觉端 `serial_driver`。电控（STM32）按本文件实现即可：
收 `0x5A` 帧解出 AimCommand 写入云台控制；按 100~200 Hz 周期发 `0xA5` 帧。
