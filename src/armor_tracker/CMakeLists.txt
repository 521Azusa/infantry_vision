cmake_minimum_required(VERSION 3.8)
project(armor_tracker)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Eigen3 REQUIRED)

ament_auto_add_library(${PROJECT_NAME}_lib
  src/extended_kalman_filter.cpp
  src/tracker.cpp
)
target_link_libraries(${PROJECT_NAME}_lib Eigen3::Eigen)

ament_auto_add_executable(${PROJECT_NAME}
  src/tracker_node.cpp
)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_lib)

ament_auto_package(INSTALL_TO_SHARE)
