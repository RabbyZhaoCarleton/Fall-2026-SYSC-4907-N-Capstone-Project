"""The robot's base: ESP32 bridge, robot model and odometry filter.

    ros2 launch esp32_bridge bridge.launch.py
    ros2 launch esp32_bridge bridge.launch.py port:=/tmp/esp32        # simulated ESP32

With ekf:=true, maze_navigation's EKF joins the wheel speeds with the IMU's turn rate and
publishes odom -> base_footprint. It needs /imu for the heading. Until the IMU is there,
use ekf:=false: the bridge then publishes that transform from the wheels alone.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    ekf = arg('ekf').lower() == 'true'
    overrides = {'publish_tf': not ekf}
    if arg('port'):
        overrides['port'] = arg('port')
    out = [Node(package='esp32_bridge', executable='bridge', name='esp32_bridge',
                output='screen', parameters=[arg('params'), overrides])]
    if arg('model').lower() == 'true':
        urdf = os.path.join(get_package_share_directory('maze_description'),
                            'urdf', 'mecanum_robot.urdf.xacro')
        description = Command([FindExecutable(name='xacro'), ' ', urdf, ' sim:=false'])
        out.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                        output='screen',
                        parameters=[{'robot_description':
                                     ParameterValue(description, value_type=str)}]))
    if ekf:
        out.append(Node(package='robot_localization', executable='ekf_node',
                        name='ekf_filter_node', output='screen',
                        parameters=[os.path.join(get_package_share_directory('maze_navigation'),
                                                 'config', 'ekf_maze.yaml')]))
    return out


def generate_launch_description():
    config = os.path.join(get_package_share_directory('esp32_bridge'), 'config',
                          'esp32_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=config, description='Bridge parameters'),
        DeclareLaunchArgument('port', default_value='', description='Overrides the port in params'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='Wheels + IMU filter; false: wheels only'),
        DeclareLaunchArgument('model', default_value='true',
                              description='Publish the robot model (sensor positions)'),
        OpaqueFunction(function=nodes),
    ])
