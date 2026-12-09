cmake_minimum_required(VERSION 3.8)
project(armor_detector)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)

# 自动查找 package.xml 中声明的依赖 (rclcpp/sensor_msgs/cv_bridge/image_transport/
# infantry_interfaces/geometry_msgs)
ament_auto_find_build_dependencies()

# 检测算法库 (与 ROS 解耦, 便于单测/替换):
#   detector        主流程 (融合/传统两条路径 + 目标过滤 + PnP)
#   yolo_detector   YOLO ONNX 粗定位 (cv::dnn::readNetFromONNX)
#   light_refiner   灯条几何筛选 + 融合路径灯条 ROI 精修
#   pnp_solver      装甲板 3D 模型点 + solvePnP(IPPE)
#   number_classifier 传统路径可选数字分类器 (MLP ONNX)
ament_auto_add_library(armor_detector_lib
  src/detector.cpp
  src/yolo_detector.cpp
  src/light_refiner.cpp
  src/pnp_solver.cpp
  src/number_classifier.cpp
)
target_include_directories(armor_detector_lib PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_detector_lib ${OpenCV_LIBS})

# 节点可执行文件: 订阅图像/内参/云台状态, 发布 Armors 与调试图
ament_auto_add_executable(armor_detector src/detector_node.cpp)
target_include_directories(armor_detector PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_detector armor_detector_lib ${OpenCV_LIBS})

ament_auto_package(INSTALL_TO_SHARE config)
