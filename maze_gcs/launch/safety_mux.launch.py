"""twist_mux between Nav2, the GUI's manual drive and the motors (FR-11, FR-12, NFR-8).

    Nav2 ----------- /cmd_vel_nav ---------\
                                            twist_mux ---> /cmd_vel ---> ESP32 bridge
    GUI joystick --- /gcs/cmd_vel_teleop --/    ^  ^  ^
                                                |  |  |
    GUI E-STOP ------ /gcs/estop (Bool) --------+  |  |   blocks everything
    GUI link -------- /gcs/heartbeat (Bool) -------+  |   blocks everything if it stops for 10 s
    GUI Stop/Hold --- /gcs/hold (Bool) ---------------+   blocks Nav2 only (you can still drive)

IMPORTANT: twist_mux only works if Nav2 does not publish /cmd_vel itself.
Remap Nav2's output to /cmd_vel_nav, e.g. in the launch file that starts Nav2:

    remappings=[('cmd_vel', 'cmd_vel_nav')]     # on the velocity_smoother /
                                                # controller_server output

Without that remap Nav2 and twist_mux would both drive /cmd_vel and the
e-stop would not hold. See docs/gcs-gui-guide.md section 5.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('maze_gcs')
    return LaunchDescription([
        DeclareLaunchArgument('mux_config',
                              default_value=os.path.join(share, 'config', 'twist_mux.yaml')),
        DeclareLaunchArgument('cmd_vel_out', default_value='/cmd_vel'),
        Node(
            package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
            parameters=[LaunchConfiguration('mux_config')],
            remappings=[('cmd_vel_out', LaunchConfiguration('cmd_vel_out'))],
        ),
    ])
