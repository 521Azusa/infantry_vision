cmake_minimum_required(VERSION 3.8)
project(fire_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
# 自动 find_package package.xml 中声明的构建依赖 (rclcpp/tf2/tf2_ros/infantry_interfaces/...)
ament_auto_find_build_dependencies()
# Eigen3 单独查找 (系统 Eigen3Config.cmake 或 eigen3_cmake_module 提供的 Find 模块)
find_package(Eigen3 REQUIRED)

ament_auto_add_executable(fire_control
  src/fire_control_node.cpp
  src/fire_control.cpp
  src/predictor.cpp
  src/ballistic.cpp
  src/strategy.cpp
)
# 头文件目录 (ament_auto 默认也会加, 这里显式声明避免依赖宏的隐式行为)
target_include_directories(fire_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fire_control Eigen3::Eigen)

ament_auto_package()
