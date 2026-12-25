"""The whole mission in the lightweight simulation: no Gazebo, starts in seconds.

    ros2 launch maze_task_manager sim_mission.launch.py
    ros2 launch maze_task_manager sim_mission.launch.py manipulator:=operator autostart:=false

The real task_manager and global_planner run; fake_world (maze_planning) stands in for SLAM,
explore_lite and Nav2, and fake_classifier for the camera.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    planning = get_package_share_directory('maze_planning')
    share = get_package_share_directory('maze_task_manager')
    scenario = os.path.join(planning, 'config', 'scenarios', arg('maze') + '.yaml')
    with open(scenario) as f:
        start = yaml.safe_load(f)['start']
    pose = [float(start['x']), float(start['y']), float(start.get('yaw', 0.0))]
    return [
        Node(package='maze_planning', executable='fake_world', name='fake_world',
             output='screen',
             parameters=[{'layout_file': os.path.join(planning, 'layouts', arg('maze') + '.txt'),
                          'start_x': pose[0], 'start_y': pose[1], 'start_yaw': pose[2],
                          'speed_scale': float(arg('speed_scale'))}]),
        Node(package='maze_planning', executable='global_planner', name='global_planner',
             output='screen',
             parameters=[os.path.join(planning, 'config', 'global_planner.yaml')]),
        Node(package='maze_task_manager', executable='fake_classifier', name='fake_classifier',
             output='screen', parameters=[{'scenario_file': scenario}]),
        Node(package='maze_task_manager', executable='task_manager', name='task_manager',
             output='screen',
             parameters=[os.path.join(share, 'config', 'task_manager.yaml'),
                         # fake_world's map is the maze itself, and its robot is base_link
                         {'exits_file': scenario, 'scan_pose': pose, 'base_frame': 'base_link',
                          'manipulator': arg('manipulator'),
                          'autostart': arg('autostart').lower() == 'true'}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(planning, 'rviz', 'delivery.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maze', default_value='three_exits_3m',
                              description='Layout and scenario of maze_planning'),
        DeclareLaunchArgument('speed_scale', default_value='1.0'),
        DeclareLaunchArgument('manipulator', default_value='simulated',
                              description='simulated or operator'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
