"""无硬件调试启动 —— 只起检测/跟踪/瞄准三节点, 配合 rosbag 回放图像。

用法 (详见 README.md):
    # 终端1: 启动处理链 (透传 use_sim_time)
    ros2 launch infantry_bringup no_hardware.launch.py use_sim_time:=true

    # 终端2: 回放带 /clock 的录包 (含 /image_raw, 建议同时录 /gimbal_state 与 TF)
    ros2 bag play <bag_dir> --clock

说明:
    - 不启动相机/串口/能量机关 (无硬件);
    - 若 bag 中不含 TF, tracker 无法把目标转到 odom 系, 可参考 README
      手动发布两个 static TF (gimbal_link->camera_link->camera_optical_frame)
      或在录包时一并录下 /tf /tf_static。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('infantry_bringup')
    config_dir = os.path.join(bringup_share, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='是否使用 /clock 仿真时间 (rosbag play --clock 时置 true)',
    )

    # use_sim_time 以 bool 形式透传给每个节点 (ParameterValue 强制类型)
    sim_time_param = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}

    # 装甲板检测: /image_raw -> /detector/armors (+ 调试图)
    armor_detector = Node(
        package='armor_detector',
        executable='armor_detector',
        name='armor_detector',
        output='screen',
        parameters=[
            os.path.join(config_dir, 'detector.yaml'),
            sim_time_param,
        ],
    )

    # 跟踪滤波: /detector/armors + /gimbal_state + TF -> /tracker/target
    armor_tracker = Node(
        package='armor_tracker',
        executable='armor_tracker',
        name='armor_tracker',
        output='screen',
        parameters=[
            os.path.join(config_dir, 'tracker.yaml'),
            sim_time_param,
        ],
    )

    # 瞄准解算: /tracker/target (+ /buff_target) -> /aim_command (无串口时仅内部调试)
    fire_control = Node(
        package='fire_control',
        executable='fire_control',
        name='fire_control',
        output='screen',
        parameters=[
            os.path.join(config_dir, 'fire_control.yaml'),
            sim_time_param,
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        armor_detector,
        armor_tracker,
        fire_control,
    ])
