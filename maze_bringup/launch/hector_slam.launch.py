"""Map with Hector SLAM from the RPLIDAR C1 and watch it build in RViz.

Starts:
  1. sllidar_node                -> /scan (frame laser_frame)
  2. static TF base_link -> laser_frame (lidar mounting pose)
  3. hector_mapping              -> /map, /slam_out_pose, TF map -> base_link
  4. (optional) rviz2            -> map, live scan, pose and TF

Hector needs no wheel odometry: it tracks the lidar by scan matching alone, so you can carry
the lidar around by hand. Move and turn slowly (it loses track on fast spins).

Examples:
  ros2 launch maze_bringup hector_slam.launch.py
  ros2 launch maze_bringup hector_slam.launch.py serial_port:=/dev/rplidar
  ros2 launch maze_bringup hector_slam.launch.py use_rviz:=false        # on the Pi
  ros2 launch maze_bringup hector_slam.launch.py lidar_yaw:=3.14159     # lidar mounted backwards

On WSL, attach the lidar first from Windows PowerShell (again after every replug or WSL restart):
  usbipd list
  usbipd attach --wsl --busid <BUSID of "Silicon Labs CP210x">

Save the map while it runs:
  ros2 run nav2_map_server map_saver_cli -f ~/maze_map
"""
import glob
import os

import launch.logging
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _lidar_driver(context):
    """Check the serial port up front: sllidar_node's own error for a missing port is cryptic."""
    log = launch.logging.get_logger('maze_bringup')
    port = LaunchConfiguration('serial_port').perform(context)
    if not os.path.exists(port) or not os.access(port, os.R_OK | os.W_OK):
        found = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        log.error(
            f"Lidar serial port '{port}' is missing or not readable. "
            f"USB serial devices present: {', '.join(found) or 'none'}. "
            'On WSL run in Windows PowerShell: usbipd attach --wsl --busid <BUSID>. '
            'Otherwise add yourself to dialout: sudo usermod -aG dialout $USER')
        return [Shutdown(reason='lidar serial port not usable')]

    return [Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': port,
            'serial_baudrate': 460800,   # RPLIDAR C1
            'frame_id': LaunchConfiguration('frame_id'),
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': LaunchConfiguration('scan_mode'),
        }],
        respawn=True,
        respawn_delay=2.0,
    )]


def generate_launch_description():
    share = get_package_share_directory('maze_bringup')

    args = [
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('scan_mode', default_value='Standard',
                              description='C1 scan mode; "" lets the driver choose'),
        DeclareLaunchArgument('frame_id', default_value='laser_frame'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'hector_mapping.yaml')),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'rviz', 'hector_slam.rviz')),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        # Lidar mounting pose relative to base_link (metres / radians).
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.10'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
    ]

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=[
            '--x', LaunchConfiguration('lidar_x'),
            '--y', LaunchConfiguration('lidar_y'),
            '--z', LaunchConfiguration('lidar_z'),
            '--yaw', LaunchConfiguration('lidar_yaw'),
            '--pitch', '0', '--roll', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', LaunchConfiguration('frame_id'),
        ],
    )

    hector = Node(
        package='hector_mapping',
        executable='hector_mapping_node',
        name='hector_mapping',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription(args + [OpaqueFunction(function=_lidar_driver), static_tf, hector, rviz])
