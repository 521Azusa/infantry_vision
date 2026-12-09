cmake_minimum_required(VERSION 3.8)
project(energy_buff)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)

# 自动查找 package.xml 中声明的依赖 (rclcpp/sensor_msgs/cv_bridge/infantry_interfaces)
ament_auto_find_build_dependencies()

# 检测算法库 (与 ROS 解耦, 便于单测/替换)
ament_auto_add_library(buff_detector src/buff_detector.cpp)
target_include_directories(buff_detector PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(buff_detector ${OpenCV_LIBS})

# 节点可执行文件: 订阅图像/内参/云台状态, 发布 BuffTarget 与调试图
ament_auto_add_executable(energy_buff src/buff_node.cpp)
target_include_directories(energy_buff PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(energy_buff buff_detector ${OpenCV_LIBS})

ament_auto_package()
