"""Object classifier on the GCS laptop.

    ros2 launch maze_vision classifier.launch.py                 with the robot's camera
    ros2 launch maze_vision classifier.launch.py fake:=true      with drawn pictures
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('maze_vision'), 'config', 'classifier.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=config),
        DeclareLaunchArgument('fake', default_value='false',
                              description='Also publish drawn camera pictures'),
        Node(package='maze_vision', executable='object_classifier', name='object_classifier',
             output='screen', parameters=[LaunchConfiguration('params')]),
        Node(package='maze_vision', executable='fake_camera', name='fake_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('fake'))),
    ])
