"""Start the ground control station GUI.

    ros2 launch maze_gcs gcs.launch.py                       # GUI + rosbridge
    ros2 launch maze_gcs gcs.launch.py test_publisher:=true  # + fake wheels/battery
    ros2 launch maze_gcs gcs.launch.py test_publisher:=true fake_base:=true camera:=true
    ros2 launch maze_gcs gcs.launch.py safety_mux:=true      # + twist_mux (e-stop, override, link loss)

Then open http://localhost:8080 (or http://<GCS laptop IP>:8080 from another
device on the same network).

Nodes started
-------------
rosbridge_websocket   (rosbridge_server) WebSocket on port 9090: the page's link to ROS 2
rosapi                (rosapi)  topic list, node list, ROS time for latency measurement
gcs_web_server        (maze_gcs) serves the page and config/gcs.yaml as /config.json
gcs_test_publisher    (maze_gcs, optional) fake /joint_states, /battery_state, ...
twist_mux             (twist_mux, optional, see safety_mux.launch.py)

Where to run it: on the GCS laptop, with the same ROS_DOMAIN_ID as the robot.
rosbridge only needs to run once on the network; running it on the laptop
keeps the browser's WebSocket traffic off the robot's Wi-Fi.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (AnyLaunchDescriptionSource,
                                               PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('maze_gcs')
    rosbridge_share = get_package_share_directory('rosbridge_server')

    port = LaunchConfiguration('port')
    rosbridge_port = LaunchConfiguration('rosbridge_port')
    config = LaunchConfiguration('config')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8080', description='HTTP port of the GUI'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'gcs.yaml'),
                              description='GUI settings (topic names, robot geometry, limits)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rosbridge', default_value='true',
                              description='false if rosbridge already runs elsewhere'),
        DeclareLaunchArgument('test_publisher', default_value='false',
                              description='publish fake wheel speeds, battery, ...'),
        DeclareLaunchArgument('fake_base', default_value='false',
                              description='test_publisher also fakes /odom + TF from /cmd_vel'),
        DeclareLaunchArgument('fake_imu', default_value='false'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='test_publisher also fakes the camera + classifier'),
        DeclareLaunchArgument('safety_mux', default_value='false',
                              description='start twist_mux (e-stop, hold, override, link loss)'),

        # rosbridge_websocket + rosapi, from rosbridge_server's own launch file.
        # Scoped group: the included file's own "port" argument must not
        # overwrite this file's "port" (the GUI's HTTP port).
        GroupAction(scoped=True, condition=IfCondition(LaunchConfiguration('rosbridge')), actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    os.path.join(rosbridge_share, 'launch', 'rosbridge_websocket_launch.xml')),
                launch_arguments={'port': rosbridge_port}.items(),
            ),
        ]),

        Node(
            package='maze_gcs', executable='gcs_web_server', name='gcs_web_server',
            output='screen',
            parameters=[{'port': port, 'config_file': config,
                         'rosbridge_port': rosbridge_port, 'use_sim_time': use_sim_time}],
        ),

        Node(
            package='maze_gcs', executable='gcs_test_publisher', name='gcs_test_publisher',
            output='screen',
            parameters=[{'publish_odom': LaunchConfiguration('fake_base'),
                         'publish_imu': LaunchConfiguration('fake_imu'),
                         'publish_camera': LaunchConfiguration('camera'),
                         'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('test_publisher')),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'safety_mux.launch.py')),
            condition=IfCondition(LaunchConfiguration('safety_mux')),
        ),
    ])
