"""启动海康工业相机驱动节点 camera_node。

用法:
    ros2 launch mv_camera camera.launch.py
    ros2 launch mv_camera camera.launch.py params_file:=/path/to/my_camera.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mv_camera')
    default_params = os.path.join(pkg_share, 'config', 'camera.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='相机参数 yaml 路径（config/camera.yaml）',
    )

    camera_node = Node(
        package='mv_camera',
        executable='camera_node',
        name='camera_node',          # 与 camera.yaml 中的节点名一致
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
    )

    return LaunchDescription([
        params_file_arg,
        camera_node,
    ])
