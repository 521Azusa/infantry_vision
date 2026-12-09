# 单块装甲板检测结果（相机光学坐标系）
uint8 number        # 编号: 0=未知 1=英雄 2=工程 3/4/5=步兵 6=哨兵 7=前哨 8=基地
uint8 type          # 0=小装甲板 1=大装甲板
uint8 color         # 0=蓝方 1=红方 2=未知(灯条过曝白核, 无法判色)
geometry_msgs/Pose pose          # PnP 解算位姿, 相机光学系 (position 单位 m)
float32 distance_to_image_center # 到图像中心的像素距离 (目标选择用)
bool light_loss     # 灯条精修失败(true 时 pose 由 YOLO 角点直接得到, 精度较低)
