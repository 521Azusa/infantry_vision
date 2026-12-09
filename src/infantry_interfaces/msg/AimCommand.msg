# 串口下行: 视觉 -> 电控 (瞄准指令)
std_msgs/Header header
float32 yaw            # 瞄准绝对 yaw (odom 系, rad)
float32 pitch          # 瞄准绝对 pitch (odom 系, rad)
float32 yaw_speed      # yaw 前馈角速度 (rad/s)
float32 pitch_speed    # pitch 前馈角速度 (rad/s)
bool shoot             # true=允许开火
uint8 strategy         # 火控策略 (调试/日志用): 0=无目标 1=平动 2=跟随 3=反陀螺 4=能量机关
