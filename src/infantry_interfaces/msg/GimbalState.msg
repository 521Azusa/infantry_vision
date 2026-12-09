# 串口上行: 电控 -> 视觉 (云台/弹道状态)
std_msgs/Header header
float32 yaw            # 云台绝对 yaw (odom 系, rad)
float32 pitch          # 云台绝对 pitch (odom 系, rad)
float32 roll           # IMU roll (rad)
float32 bullet_speed   # 实测弹速 (m/s, 0 表示无效, 用配置默认值)
uint8 detect_color     # 当前敌方颜色: 0=红 1=蓝 (裁判系统/操作手切换)
uint8 control_mode     # 0=自瞄 1=能量机关 2=手动
bool shoot_ready       # 摩擦轮就绪/允许开火
