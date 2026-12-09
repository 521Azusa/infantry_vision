# 跟踪器输出的整车目标状态 (odom 惯性系)
std_msgs/Header header
bool tracking          # 是否处于稳定跟踪状态
uint8 id               # 当前锁定装甲板编号 (Armor.number)
uint8 armors_num       # 装甲板数量: 2=平衡步兵 3=前哨 4=常规
geometry_msgs/Point position    # 车体中心位置 (odom, m)
geometry_msgs/Vector3 velocity  # 车体中心速度 (odom, m/s)
float32 yaw            # 车体朝向角 (odom, rad)
float32 v_yaw          # 车体角速度 (rad/s, 用于反陀螺判断)
float32 radius_1       # 装甲板回转半径 1 (m)
float32 radius_2       # 装甲板回转半径 2 (m)
float32 dz             # 两组装甲板高度差 (m)
