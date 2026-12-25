"""The mission on the real robot: global planner + task manager.

    ros2 launch maze_task_manager task_manager.launch.py exits_file:=~/my_exits.yaml

Nav2, SLAM and explore_lite must be running, and object_classifier on the ground station.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    exits = os.path.expanduser(LaunchConfiguration('exits_file').perform(context))
    overrides = [{'exits_file': exits}] if exits else []
    planner = os.path.join(get_package_share_directory('maze_planning'), 'config',
                           'global_planner.yaml')
    return [
        Node(package='maze_planning', executable='global_planner', name='global_planner',
             output='screen', parameters=[planner]),
        Node(package='maze_task_manager', executable='task_manager', name='task_manager',
             output='screen', parameters=[LaunchConfiguration('params').perform(context),
                                          *overrides]),
    ]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('maze_task_manager'), 'config',
                          'task_manager.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=config),
        DeclareLaunchArgument('exits_file', default_value='',
                              description='Names and rough positions of the exits'),
        OpaqueFunction(function=nodes),
    ])
