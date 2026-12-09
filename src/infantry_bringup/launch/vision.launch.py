"""infantry_vision 主启动文件 —— 拉起全系统节点、TF 外参与可选 RViz。

用法:
    ros2 launch infantry_bringup vision.launch.py
    ros2 launch infantry_bringup vision.launch.py use_rviz:=true
    ros2 launch infantry_bringup vision.launch.py use_buff:=false use_serial:=false
    ros2 launch infantry_bringup vision.launch.py camera_offset_x:=0.065   # 按机械图改外参

节点/TF 说明:
    - serial_driver / camera_node / armor_detector / armor_tracker /
      fire_control / energy_buff 按 launch 参数条件启动
    - TF: odom -> gimbal_link 由 serial_driver 动态广播 (本文件不发布);
      gimbal_link -> camera_link、camera_link -> camera_optical_frame
      由本文件的两个 static_transform_publisher 发布
    - 不使用 robot_state_publisher (无完整 URDF), 详见 README.md
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # bringup 包 share 路径, 用于定位 config/ 与 rviz/ 下的文件
    bringup_share = get_package_share_directory('infantry_bringup')
    config_dir = os.path.join(bringup_share, 'config')
    rviz_config = os.path.join(bringup_share, 'rviz', 'vision.rviz')

    # ---- launch 参数 (LaunchConfiguration 供条件启动与外参覆盖使用) ----
    use_camera = LaunchConfiguration('use_camera')
    use_serial = LaunchConfiguration('use_serial')
    use_rviz = LaunchConfiguration('use_rviz')
    use_buff = LaunchConfiguration('use_buff')

    # 相机相对云台的安装外参 (m / rad), 实车按机械图修改
    camera_offset_x = LaunchConfiguration('camera_offset_x')
    camera_offset_y = LaunchConfiguration('camera_offset_y')
    camera_offset_z = LaunchConfiguration('camera_offset_z')
    camera_offset_roll = LaunchConfiguration('camera_offset_roll')
    camera_offset_pitch = LaunchConfiguration('camera_offset_pitch')
    camera_offset_yaw = LaunchConfiguration('camera_offset_yaw')

    declare_args = [
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='是否启动海康相机节点 mv_camera/camera_node'),
        DeclareLaunchArgument(
            'use_serial', default_value='true',
            description='是否启动串口节点 serial_driver (无电控时置 false)'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='是否启动 rviz2 (加载 rviz/vision.rviz)'),
        DeclareLaunchArgument(
            'use_buff', default_value='true',
            description='是否启动能量机关节点 energy_buff'),
        # gimbal_link -> camera_link 外参, 默认值需按实车机械安装改
        DeclareLaunchArgument(
            'camera_offset_x', default_value='0.06',
            description='相机相对 gimbal_link 的 x 平移 (m), 前方为正'),
        DeclareLaunchArgument(
            'camera_offset_y', default_value='0.0',
            description='相机相对 gimbal_link 的 y 平移 (m), 左方为正'),
        DeclareLaunchArgument(
            'camera_offset_z', default_value='0.05',
            description='相机相对 gimbal_link 的 z 平移 (m), 上方为正'),
        DeclareLaunchArgument(
            'camera_offset_roll', default_value='0.0',
            description='相机安装 roll (rad)'),
        DeclareLaunchArgument(
            'camera_offset_pitch', default_value='0.0',
            description='相机安装 pitch (rad)'),
        DeclareLaunchArgument(
            'camera_offset_yaw', default_value='0.0',
            description='相机安装 yaw (rad)'),
    ]

    # ---- 各功能节点 (参数文件统一放 bringup/config/) ----

    # 串口: 发布 /gimbal_state 与 TF odom->gimbal_link, 订阅 /aim_command
    serial_driver = Node(
        package='serial_driver',
        executable='serial_driver',
        name='serial_driver',
        output='screen',
        parameters=[os.path.join(config_dir, 'serial.yaml')],
        condition=IfCondition(use_serial),
    )

    # 相机: 发布 /image_raw + /camera_info
    camera = Node(
        package='mv_camera',
        executable='camera_node',
        name='camera_node',          # 与 camera.yaml 中节点名一致
        output='screen',
        parameters=[os.path.join(config_dir, 'camera.yaml')],
        condition=IfCondition(use_camera),
    )

    # 装甲板检测: /image_raw -> /detector/armors (+ 调试图)
    armor_detector = Node(
        package='armor_detector',
        executable='armor_detector',
        name='armor_detector',
        output='screen',
        parameters=[os.path.join(config_dir, 'detector.yaml')],
    )

    # 跟踪滤波: /detector/armors + /gimbal_state + TF -> /tracker/target
    armor_tracker = Node(
        package='armor_tracker',
        executable='armor_tracker',
        name='armor_tracker',
        output='screen',
        parameters=[os.path.join(config_dir, 'tracker.yaml')],
    )

    # 瞄准解算: /tracker/target (+ /buff_target) -> /aim_command
    fire_control = Node(
        package='fire_control',
        executable='fire_control',
        name='fire_control',
        output='screen',
        parameters=[os.path.join(config_dir, 'fire_control.yaml')],
    )

    # 能量机关检测: /image_raw -> /buff_target, 按需开关
    energy_buff = Node(
        package='energy_buff',
        executable='energy_buff',
        name='energy_buff',
        output='screen',
        parameters=[os.path.join(config_dir, 'buff.yaml')],
        condition=IfCondition(use_buff),
    )

    # ---- TF 外参 (两个 static_transform_publisher, 无需 robot_state_publisher) ----

    # gimbal_link -> camera_link: 实车安装外参, 用 launch 参数覆盖
    gimbal_to_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gimbal_link_to_camera_link',
        output='log',
        arguments=[
            '--x', camera_offset_x,
            '--y', camera_offset_y,
            '--z', camera_offset_z,
            '--roll', camera_offset_roll,
            '--pitch', camera_offset_pitch,
            '--yaw', camera_offset_yaw,
            '--frame-id', 'gimbal_link',
            '--child-frame-id', 'camera_link',
        ],
    )

    # camera_link -> camera_optical_frame: 固定 REP-103 变换, 平移 0,
    # RPY(-pi/2, 0, -pi/2) (x 右 y 下 z 前)
    camera_to_optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_link_to_camera_optical_frame',
        output='log',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--roll', str(-math.pi / 2.0),
            '--pitch', '0',
            '--yaw', str(-math.pi / 2.0),
            '--frame-id', 'camera_link',
            '--child-frame-id', 'camera_optical_frame',
        ],
    )

    # ---- 可选 RViz ----
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(declare_args + [
        serial_driver,
        camera,
        armor_detector,
        armor_tracker,
        fire_control,
        energy_buff,
        gimbal_to_camera_tf,
        camera_to_optical_tf,
        rviz,
    ])
