cmake_minimum_required(VERSION 3.8)
project(mv_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------
# 海康 MVS SDK（64 位，安装于 /opt/MVS）
# ---------------------------------------------------------------------------
find_library(MVS_CAMERA_CONTROL_LIBRARY
  NAMES MvCameraControl
  PATHS /opt/MVS/lib/64
  NO_DEFAULT_PATH
)
if(NOT MVS_CAMERA_CONTROL_LIBRARY)
  # 兜底：直接使用绝对路径，保证一定可链接
  set(MVS_CAMERA_CONTROL_LIBRARY "/opt/MVS/lib/64/libMvCameraControl.so")
  message(STATUS "mv_camera: 未通过 find_library 找到 MVS SDK，改用 ${MVS_CAMERA_CONTROL_LIBRARY}")
endif()
message(STATUS "mv_camera: 链接 MVS SDK -> ${MVS_CAMERA_CONTROL_LIBRARY}")

include_directories(/opt/MVS/include)

# ---------------------------------------------------------------------------
# camera_node 可执行文件
# ---------------------------------------------------------------------------
add_executable(camera_node
  src/hik_camera.cpp
  src/hik_camera_node.cpp
)

target_include_directories(camera_node PRIVATE ${OpenCV_INCLUDE_DIRS})

ament_target_dependencies(camera_node
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  camera_info_manager
)

target_link_libraries(camera_node
  ${MVS_CAMERA_CONTROL_LIBRARY}
  ${OpenCV_LIBS}
  Threads::Threads
)

# 运行期也能找到 /opt/MVS/lib/64 下的 SDK 依赖库
set_target_properties(camera_node PROPERTIES
  BUILD_RPATH "/opt/MVS/lib/64"
  INSTALL_RPATH "/opt/MVS/lib/64"
)

# ---------------------------------------------------------------------------
# 安装
# ---------------------------------------------------------------------------
install(TARGETS camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
