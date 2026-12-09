# 仿真模式启动: sim_bridge 顶替相机(mv_camera)与串口(serial_driver),
# 其余算法节点与实车相同。配合 rm_aim_sim:
#   终端 A: cd "open source/rm_aim_sim" && ./run.sh -- --remote   (图形模式, 需出图)
#   终端 B: ros2 launch infantry_bringup sim.launch.py
# 无图像调试(理想角点模式, 可 headless 仿真):
#   终端 A: ./run.sh --headless -- --remote
#   终端 B: ros2 launch infantry_bringup sim.launch.py ideal_armors:=true use_detector:=false
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('infantry_bringup')
    config_dir = os.path.join(bringup_dir, 'config')

    channel = LaunchConfiguration('channel')
    ideal_armors = LaunchConfiguration('ideal_armors')
    ideal_from_truth = LaunchConfiguration('ideal_from_truth')
    use_detector = LaunchConfiguration('use_detector')
    use_rviz = LaunchConfiguration('use_rviz')
    use_buff = LaunchConfiguration('use_buff')

    return LaunchDescription([
        DeclareLaunchArgument('channel', default_value='default',
                              description='rm_aim_sim IPC 通道, 与仿真 [ipc].channel 一致'),
        DeclareLaunchArgument('ideal_armors', default_value='false',
                              description='true=用 sim 理想角点绕过检测(需 use_detector:=false)'),
        DeclareLaunchArgument('ideal_from_truth', default_value='false',
                              description='true=由 truth 生成观测(不受命中灭灯影响, 验证跟踪/火控; 需 ideal_armors:=true)'),
        DeclareLaunchArgument('use_detector', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_buff', default_value='false',
                              description='仿真暂无能量机关场景, 默认关'),

        # ---- 桥接: 共享内存 <-> 话题/TF ----
        Node(
            package='sim_bridge',
            executable='sim_bridge_node',
            name='sim_bridge',
            output='screen',
            parameters=[{
                'channel': channel,
                'ideal_armors': ideal_armors,
                'ideal_from_truth': ideal_from_truth,
                'detect_color': -1,   # 按仿真靶车 appearance.team 自动
                'control_mode': 0,
            }],
        ),

        # ---- 算法链: 与实车完全相同 ----
        Node(
            package='armor_detector',
            executable='armor_detector',
            name='armor_detector',
            output='screen',
            condition=IfCondition(use_detector),
            parameters=[os.path.join(config_dir, 'detector.yaml')],
        ),
        Node(
            package='armor_tracker',
            executable='armor_tracker',
            name='armor_tracker',
            output='screen',
            parameters=[os.path.join(config_dir, 'tracker.yaml')],
        ),
        Node(
            package='fire_control',
            executable='fire_control',
            name='fire_control',
            output='screen',
            parameters=[os.path.join(config_dir, 'fire_control.yaml')],
        ),
        Node(
            package='energy_buff',
            executable='energy_buff',
            name='energy_buff',
            output='screen',
            condition=IfCondition(use_buff),
            parameters=[os.path.join(config_dir, 'buff.yaml')],
        ),

        # ---- 静态 TF: 相机外参必须与仿真 [camera].offset 一致 ----
        # sim 默认 offset=(0.08, 0, 0.04) (云台系 x前 y左 z上), 无安装角
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gimbal_link_to_camera_link',
            arguments=['--x', '0.08', '--y', '0', '--z', '0.04',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'gimbal_link', '--child-frame-id', 'camera_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_to_camera_optical_frame',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', str(-math.pi / 2), '--pitch', '0', '--yaw', str(-math.pi / 2),
                       '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(bringup_dir, 'rviz', 'vision.rviz')],
            condition=IfCondition(use_rviz),
        ),
    ])
