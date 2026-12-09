cmake_minimum_required(VERSION 3.8)
project(infantry_bringup)

find_package(ament_cmake REQUIRED)

# 安装 launch / config / urdf / rviz 到包的 share 目录
# (config/*.yaml 由各功能包的 agent 并行写入, 此处只整体安装, 不生成任何 yaml)
install(DIRECTORY launch config urdf rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
