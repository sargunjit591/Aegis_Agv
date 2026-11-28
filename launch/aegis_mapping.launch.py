"""
Project Aegis — room mapping stack (everything except the motor bridge).

  ros2 launch ~/aegis_agv/launch/aegis_mapping.launch.py                  # build a new map
  ros2 launch ~/aegis_agv/launch/aegis_mapping.launch.py localize:=true   # track on the saved map

Starts:
  TF        base_link -> laser_front   (0, 0, 0.075), yaw 180°
            base_link -> laser_rear    (-0.767, 0, 0.075), yaw -1.0° (ICP-calibrated)
  lidars    sllidar_front  /dev/lidar_front -> /scan_front
            sllidar_rear   /dev/lidar_rear  -> /scan_rear
  merger    agv_scan_merger.py  -> /scan (base_link, 360°, body removed)
  odometry  rf2o on /scan -> /odom + TF odom -> base_link
            (replaces the static identity odom -> base_link — do NOT also run that)
  SLAM      slam_toolbox online_async, config/aegis_room_slam_params.yaml -> map -> odom
            localize:=true -> slam_toolbox localization on maps/room_20261017_1742,
            config/aegis_room_localization_params.yaml (start pose set there)

The bridge runs separately (its own terminal). Rear lidar z is assumed equal
to the front's; it does not matter for 2D SLAM.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROOT = os.path.expanduser('~/aegis_agv')


def lidar(name, dev):
    return Node(
        package='sllidar_ros2', executable='sllidar_node', name=f'sllidar_{name}',
        output='screen',
        parameters=[{'serial_port': dev, 'serial_baudrate': 460800,
                     'frame_id': f'laser_{name}', 'angle_compensate': True,
                     'scan_mode': 'Standard'}],
        remappings=[('scan', f'/scan_{name}')])


def static_tf(name, x, yaw):
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=f'tf_{name}',
        arguments=['--x', str(x), '--y', '0', '--z', '0.075', '--roll', '0', '--pitch', '0',
                   '--yaw', str(yaw), '--frame-id', 'base_link',
                   '--child-frame-id', f'laser_{name}'])


def generate_launch_description():
    share = get_package_share_directory('slam_toolbox')
    localize = LaunchConfiguration('localize')
    return LaunchDescription([
        DeclareLaunchArgument('localize', default_value='false',
                              description='true = track on the saved map '
                                          '(config/aegis_room_localization_params.yaml)'),
        static_tf('front', 0.0, 3.14159),
        static_tf('rear', -0.767, -0.01745),
        lidar('front', '/dev/lidar_front'),
        lidar('rear', '/dev/lidar_rear'),
        ExecuteProcess(cmd=['python3', os.path.join(ROOT, 'ubuntu_ros2', 'agv_scan_merger.py')],
                       name='agv_scan_merger', output='log'),
        Node(
            package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry', output='log',
            parameters=[{'laser_scan_topic': '/scan', 'odom_topic': '/odom',
                         'publish_tf': True, 'base_frame_id': 'base_link',
                         'odom_frame_id': 'odom', 'init_pose_from_topic': '',
                         'freq': 10.0}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file':
                              os.path.join(ROOT, 'config', 'aegis_room_slam_params.yaml')
                              }.items(),
            condition=UnlessCondition(localize)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization_launch.py')),
            launch_arguments={'slam_params_file':
                              os.path.join(ROOT, 'config', 'aegis_room_localization_params.yaml')
                              }.items(),
            condition=IfCondition(localize)),
    ])
