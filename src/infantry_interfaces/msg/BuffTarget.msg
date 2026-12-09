# 能量机关检测结果 (相机光学系, 简化版接口)
std_msgs/Header header
bool valid
uint8 buff_type        # 0=小符 1=大符
float32 hit_point_x    # 打击点像素坐标 u
float32 hit_point_y    # 打击点像素坐标 v
float32 confidence     # 0~1
