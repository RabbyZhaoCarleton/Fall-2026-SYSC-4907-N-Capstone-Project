import json
import math
import os
import re
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, SetEnvironmentVariable,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
import xacro
import yaml


def start_gazebo_server(context):
    """Resolve the world path (expands ~ and relative paths) and start Gazebo."""
    # Refuse to start if an old Gazebo server is still running. A leftover server
    # publishes its own /clock, /odom and /scan, and the new robot may even be
    # spawned into it, which makes the robot stutter or ignore commands.
    leftover = subprocess.run(['pgrep', '-af', 'gz sim .*-s'],
                              capture_output=True, text=True).stdout.strip()
    if leftover:
        raise RuntimeError(
            'A Gazebo server is already running:\n' + leftover +
            '\nStop it first with:  pkill -f "gz sim"')

    world_arg = LaunchConfiguration('world').perform(context)
    world_path = os.path.abspath(os.path.expanduser(world_arg))

    if not os.path.isfile(world_path):
        raise RuntimeError(f'World file not found: {world_path}')

    rtf = real_time_factor(context)
    sim_world = world_with_real_time_factor(world_path, rtf)

    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    return [
        LogInfo(msg=f'Loading world: {world_path} (real_time_factor {rtf:g})'),
        ground_truth_bridge(world_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={
                'gz_args': f'-r -s -v2 {sim_world}',
                'on_exit_shutdown': 'true',
            }.items(),
        ),
    ]


MIN_RTF, MAX_RTF = 0.1, 10.0   # outside this, refuse to start


def real_time_factor(context):
    """The real_time_factor launch argument, checked."""
    text = LaunchConfiguration('real_time_factor').perform(context)
    try:
        rtf = float(text)
    except ValueError:
        raise RuntimeError(f'real_time_factor must be a number, not {text!r}')
    if not MIN_RTF <= rtf <= MAX_RTF:
        raise RuntimeError(f'real_time_factor must be between {MIN_RTF:g} and {MAX_RTF:g}, '
                           f'not {rtf:g}')
    return rtf


def world_with_real_time_factor(world_path, rtf):
    """The world to load: world_path, or a copy of it set to run at rtf x real time.

    Gazebo runs a world no faster than its <physics> real_time_factor (1 when
    the world has no <physics>, as make_maze.py's don't). It is only a ceiling:
    a machine that can't keep up runs slower, so check the speed actually
    reached (the Gazebo window shows it; maze_monitor runs record /clock).
    The copy goes to a temporary directory; the world file is not changed.
    """
    if rtf == 1.0:
        return world_path
    with open(world_path) as f:
        sdf = f.read()
    tag = f'<real_time_factor>{rtf:g}</real_time_factor>'
    physics = re.search(r'<physics\b[^>]*?(/>|>.*?</physics>)', sdf, re.S)
    if physics and physics.group(1) != '/>':
        block = physics.group(0)
        if '<real_time_factor>' in block:
            new = re.sub(r'<real_time_factor>.*?</real_time_factor>', tag, block, flags=re.S)
        else:
            new = block.replace('</physics>', f'  {tag}\n    </physics>')
        sdf = sdf[:physics.start()] + new + sdf[physics.end():]
    else:
        if physics:  # an empty <physics/>
            sdf = sdf[:physics.start()] + sdf[physics.end():]
        world = re.search(r'<world\b[^>]*>', sdf)
        if not world:
            raise RuntimeError(f'No <world> element in {world_path}')
        sdf = (sdf[:world.end()] +
               f'\n    <physics name="maze_physics" type="ignored">\n      {tag}\n    </physics>' +
               sdf[world.end():])
    out_dir = tempfile.mkdtemp(prefix='maze_world_')
    out = os.path.join(out_dir, os.path.basename(world_path))
    with open(out, 'w') as f:
        f.write(sdf)
    return out


def ground_truth_bridge(world_path):
    """Bridge the simulator's true poses to /ground_truth/poses (geometry_msgs/PoseArray).

    Gazebo publishes the pose of every moving entity on
    /world/<world>/dynamic_pose/info, ordered by entity: the robot model first
    (its base_footprint in world coordinates), then its links relative to the
    model. PoseArray keeps the sim-time stamp; the entity names are lost in any
    ROS message type, so readers take poses[0] as the robot (one robot only).
    Odometry, the EKF and SLAM never see this topic. It is recorded so drift can
    be measured against the truth (tools/drift_report.py).
    """
    with open(world_path) as f:
        match = re.search(r'<world\s+name\s*=\s*"([^"]+)"', f.read())
    if not match:
        raise RuntimeError(f'No <world name="..."> in {world_path}')
    gz_topic = f'/world/{match.group(1)}/dynamic_pose/info'
    return Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        arguments=[f'{gz_topic}@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'],
        remappings=[(gz_topic, '/ground_truth/poses')],
        output='screen',
    )


def is_true(value):
    return value.strip().lower() in ('true', '1', 'yes')


# Grid cell size (map_resolution): set on every grid from one launch argument.
# Hector's map keeps the area its params file gives it (map_size x
# map_resolution there), so its cell count changes with the cell size.
MIN_RESOLUTION, MAX_RESOLUTION = 0.01, 0.1   # m; outside this, refuse to start


def map_resolution(context):
    """The map_resolution launch argument, in metres, checked."""
    text = LaunchConfiguration('map_resolution').perform(context)
    try:
        res = float(text)
    except ValueError:
        raise RuntimeError(f'map_resolution must be a number of metres, not {text!r}')
    if not MIN_RESOLUTION <= res <= MAX_RESOLUTION:
        raise RuntimeError(f'map_resolution must be between {MIN_RESOLUTION} and '
                           f'{MAX_RESOLUTION} m, not {res}')
    return res


def hector_grid(params_file, res):
    """Hector's map_resolution and map_size for cells of `res` metres.

    The map covers the same area as in params_file. Each multi-resolution level
    halves the cell count, so map_size is rounded up to a multiple of
    2 ** (levels - 1).
    """
    with open(params_file) as f:
        p = yaml.safe_load(f)['hector_mapping']['ros__parameters']
    extent = p['map_size'] * p['map_resolution']
    step = 2 ** (int(p.get('map_multi_res_levels', 3)) - 1)
    size = int(math.ceil(extent / res / step - 1e-9)) * step
    return {'map_resolution': res, 'map_size': size}, size * res


# Seconds after launch. Nav2 takes about 7 s to activate, so explore_lite starts
# well after it is ready.
NAV2_START_DELAY = 5.0
EXPLORE_START_DELAY = 20.0


def start_nav_and_explore(context):
    """Start Nav2 if nav or explore is true; start explore_lite if explore is true."""
    nav = is_true(LaunchConfiguration('nav').perform(context))
    explore = is_true(LaunchConfiguration('explore').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    nav_params = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('nav_params').perform(context)))
    explore_params = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('explore_params').perform(context)))

    actions = []
    if nav or explore:
        if not os.path.isfile(nav_params):
            raise RuntimeError(f'Nav2 params file not found: {nav_params}')
        res = map_resolution(context)
        rewrites = {f'{costmap}.{costmap}.ros__parameters.resolution': str(res)
                    for costmap in ('global_costmap', 'local_costmap')}
        if is_true(LaunchConfiguration('recovery').perform(context)):
            actions += start_recovery(context, explore, use_sim_time)
            # collision_recovery sits between Nav2 and the motors: Nav2's last
            # stage (collision_monitor) publishes to cmd_vel_monitored and
            # collision_recovery passes it on to cmd_vel, or blocks it.
            rewrites['cmd_vel_out_topic'] = RECOVERY_CMD_IN
        if not explore:
            # Nothing marks the maze exits without explore_lite (its exit
            # keepout mask), so don't plan through unknown space, where paths
            # would leave the maze, and switch the filters off, as they would
            # only warn that no mask came.
            rewrites['planner_server.ros__parameters.GridBased.allow_unknown'] = 'false'
            for costmap in ('global_costmap', 'local_costmap'):
                rewrites[f'{costmap}.{costmap}.ros__parameters.exit_keepout.enabled'] = 'false'
        if rewrites:  # always: the costmaps' resolution
            nav_params = RewrittenYaml(
                source_file=nav_params,
                param_rewrites=rewrites,
                convert_types=True).perform(context)
        actions.append(LogInfo(
            msg=f'Starting Nav2 ({", ".join(NAV2_SERVERS)}) in {NAV2_START_DELAY:g} s '
                f'with: {nav_params}'))
        # Start Nav2 after Gazebo and SLAM instead of all at once. When ~20 processes
        # start together, a lifecycle reply from a Nav2 server can be lost while the
        # nodes are still discovering each other; the lifecycle manager then waits
        # forever and Nav2 never activates ("Waiting to connect to move_base nav2 server").
        actions.append(TimerAction(period=NAV2_START_DELAY,
                                   actions=[nav2_servers(nav_params, use_sim_time)]))

    if explore:
        # explore_lite exits once the robot is back at its start (or could not get
        # there). With shutdown_when_done, everything else stops then too, which
        # also closes the run's recording.
        on_exit = None
        if is_true(LaunchConfiguration('shutdown_when_done').perform(context)):
            on_exit = [Shutdown(reason='explore_lite has ended navigation')]
        if not os.path.isfile(explore_params):
            raise RuntimeError(f'Explore params file not found: {explore_params}')
        actions.append(LogInfo(
            msg=f'Starting explore_lite in {EXPLORE_START_DELAY:g} s with: {explore_params}'))
        # Give Gazebo, SLAM and Nav2 time to come up before exploring.
        actions.append(TimerAction(period=EXPLORE_START_DELAY, actions=[Node(
            package='explore_lite',
            executable='explore',
            name='explore_node',
            output='screen',
            parameters=[explore_params, {'use_sim_time': is_true(use_sim_time)}],
            on_exit=on_exit,
        )]))
    return actions


# The Nav2 servers the maze uses, each (package, executable, remappings).
# nav2_bringup's navigation_launch.py also starts smoother_server, route_server,
# behavior_server, waypoint_follower and docking_server. Nothing here uses them:
# the behavior trees (maze_navigation/config/behavior_trees) only plan and
# follow paths, and collision_recovery backs up on its own. Idle, each still
# used 19-31% of a CPU core (2026-12-11, twins maze), so they are not started.
# Add one back here if a behavior tree starts to use it.
NAV2_NODES = {
    'controller_server': ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    'planner_server': ('nav2_planner', 'planner_server', []),
    'bt_navigator': ('nav2_bt_navigator', 'bt_navigator', []),
    'velocity_smoother': ('nav2_velocity_smoother', 'velocity_smoother',
                          [('cmd_vel', 'cmd_vel_nav')]),
    'collision_monitor': ('nav2_collision_monitor', 'collision_monitor', []),
}
NAV2_SERVERS = list(NAV2_NODES)


def nav2_servers(nav_params, use_sim_time):
    """Nav2's servers and lifecycle manager, as nav2_bringup's navigation_launch.py
    starts them (no namespace, composition or respawn), but only NAV2_NODES."""
    params = ParameterFile(
        RewrittenYaml(source_file=nav_params, root_key='',
                      param_rewrites={'autostart': 'true'}, convert_types=True),
        allow_substs=True)  # nav2_maze.yaml uses $(find-pkg-share ...)
    nodes = [
        Node(package=package, executable=executable, name=name, output='screen',
             parameters=[params], arguments=['--ros-args', '--log-level', 'info'],
             remappings=remappings)
        for name, (package, executable, remappings) in NAV2_NODES.items()
    ]
    return GroupAction([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        SetParameter('use_sim_time', is_true(use_sim_time)),
        *nodes,
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', 'info'],
            parameters=[{'autostart': True}, {'node_names': NAV2_SERVERS}],
        ),
    ])


RECOVERY_CMD_IN = 'cmd_vel_monitored'


def start_recovery(context, explore, use_sim_time):
    """Start maze_recovery's collision_recovery (see its config/recovery.yaml).

    The map frame starts at the robot's spawn pose, so the maze's cell corners
    (multiples of the cell size in world coordinates) sit at -spawn in the map.
    """
    params = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('recovery_params').perform(context)))
    if not os.path.isfile(params):
        raise RuntimeError(f'Recovery params file not found: {params}')
    x_pose = float(LaunchConfiguration('x_pose').perform(context))
    y_pose = float(LaunchConfiguration('y_pose').perform(context))
    return [
        LogInfo(msg=f'Starting collision recovery with: {params}'),
        Node(
            package='maze_recovery',
            executable='collision_recovery',
            name='collision_recovery',
            output='screen',
            parameters=[params, {
                'use_sim_time': is_true(use_sim_time),
                'cmd_in_topic': RECOVERY_CMD_IN,
                'resume_exploration': explore,
                'grid_origin_x': -x_pose,
                'grid_origin_y': -y_pose,
            }],
        ),
    ]


ROBOT_NAME = 'mecanum_bot'

# Gazebo publishes its clock on every physics step: 1000 times per simulated
# second. Every node on simulation time (about 20 here, several in Python)
# handles each one, and at real_time_factor 2 that is 2000 a second each.
# Nothing needs it that fine: the fastest timers on simulation time run at 50 Hz
# (slam_toolbox's transform), and sensor messages carry their own stamps.
CLOCK_FULL_RATE = '/clock_gz'
MAX_CLOCK_RATE = 1000.0   # Hz; the physics step rate (1 ms steps)


def sim_clock_rate(context):
    """The clock_rate launch argument (Hz of simulated time; 0 = every step), checked."""
    text = LaunchConfiguration('clock_rate').perform(context)
    try:
        rate = float(text)
    except ValueError:
        raise RuntimeError(f'clock_rate must be a number of Hz, not {text!r}')
    if rate != 0 and not 100.0 <= rate <= MAX_CLOCK_RATE:
        raise RuntimeError(f'clock_rate must be 0 (every step) or 100-{MAX_CLOCK_RATE:g} Hz, '
                           f'not {rate:g}')
    return 0.0 if rate >= MAX_CLOCK_RATE else rate


def clock_throttle(rate, rtf):
    """Republish the simulator's clock on /clock at most `rate` times per simulated second.

    topic_tools throttle counts wall time, so it is given rate x real_time_factor
    per wall second. When the machine can't reach real_time_factor, the clock
    simply ticks more finely in simulated time.
    """
    return Node(
        package='topic_tools',
        executable='throttle',
        name='clock_throttle',
        arguments=['messages', CLOCK_FULL_RATE, f'{rate * rtf:g}', '/clock'],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )


def robot_description_cmd(context):
    """Start robot_state_publisher with the mecanum robot (maze_description xacro)."""
    xacro_file = os.path.join(get_package_share_directory('maze_description'),
                              'urdf', 'mecanum_robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file, mappings={'sim': 'true'}).toxml()
    use_sim_time = is_true(LaunchConfiguration('use_sim_time').perform(context))
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_description}],
    )]


def spawn_robot(context):
    """Spawn the mecanum robot and bridge its topics; with ekf:=true, also start the EKF.

    Gazebo loads the robot from /robot_description (robot_state_publisher). Its
    MecanumDrive plugin publishes wheel odometry and odom -> base_footprint.
    Without the EKF that transform is bridged to /tf. With the EKF it is left
    out and robot_localization publishes it instead.
    """
    x_pose = LaunchConfiguration('x_pose').perform(context)
    y_pose = LaunchConfiguration('y_pose').perform(context)
    use_sim_time = is_true(LaunchConfiguration('use_sim_time').perform(context))
    maze_sim = get_package_share_directory('maze_sim')

    clock_rate = sim_clock_rate(context)
    actions = [
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-name', ROBOT_NAME, '-topic', 'robot_description',
                       '-x', x_pose, '-y', y_pose, '-z', '0.005'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', 'config_file:=' + os.path.join(
                maze_sim, 'config', 'mecanum_bridge.yaml')],
            # With a clock rate, the simulator's clock goes to clock_throttle first
            remappings=[('/clock', CLOCK_FULL_RATE)] if clock_rate else [],
            output='screen',
        ),
    ]
    if clock_rate:
        actions.append(clock_throttle(clock_rate, real_time_factor(context)))

    if not is_true(LaunchConfiguration('ekf').perform(context)):
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='odom_tf_bridge',
            arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            output='screen',
        ))
        return actions

    ekf_params = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('ekf_params').perform(context)))
    if not os.path.isfile(ekf_params):
        raise RuntimeError(f'EKF params file not found: {ekf_params}')
    actions.append(Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}],
        output='screen',
    ))
    return actions


MONITORED_ARGS = ('world', 'real_time_factor', 'clock_rate', 'x_pose', 'y_pose', 'use_sim_time', 'slam',
                  'slam_backend',
                  'map_resolution', 'rviz',
                  'gui', 'nav', 'explore', 'shutdown_when_done', 'ekf', 'slam_params',
                  'hector_params', 'nav_params', 'explore_params', 'ekf_params',
                  'recovery', 'recovery_params')


def start_monitor(context):
    """Start the maze_monitor GUI, labelled with the launch mode, if monitor is true."""
    if not is_true(LaunchConfiguration('monitor').perform(context)):
        return []
    values = {name: LaunchConfiguration(name).perform(context) for name in MONITORED_ARGS}
    if is_true(values['explore']):
        label = 'explore'
    elif is_true(values['nav']):
        label = 'nav'
    else:
        label = 'manual'
    arguments = ['--label', label, '--launch-args', json.dumps(values)]
    if not is_true(LaunchConfiguration('monitor_record').perform(context)):
        arguments.append('--no-record')
    return [Node(
        package='maze_monitor',
        executable='maze_monitor',
        name='maze_monitor',
        output='screen',
        arguments=arguments,
    )]


def generate_launch_description():
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    slam_toolbox = get_package_share_directory('slam_toolbox')
    maze_sim = get_package_share_directory('maze_sim')
    maze_navigation = get_package_share_directory('maze_navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    declare_args = [
        DeclareLaunchArgument(
            'world', default_value=os.path.join(maze_sim, 'worlds', 'maze.sdf'),
            description='Path to the SDF world file to load'),
        DeclareLaunchArgument(
            'real_time_factor', default_value='1.0',
            description='Run the simulation up to this many times faster than real time '
                        f'({MIN_RTF:g}-{MAX_RTF:g}). A ceiling only: a busy machine runs '
                        'slower. Everything else runs on the simulation clock and keeps up '
                        'only if the CPU has room (gui:=false and rviz:=false help)'),
        DeclareLaunchArgument(
            'clock_rate', default_value='250',
            description='Publish the simulation clock (/clock) at most this many times '
                        'per simulated second (100-1000; 0 or 1000: every 1 ms physics '
                        'step, as Gazebo does). Every node on simulation time handles '
                        'each tick, so fewer ticks leave more CPU for the simulation'),
        DeclareLaunchArgument(
            'x_pose', default_value='0.25',
            description='Robot spawn x position (m)'),
        DeclareLaunchArgument(
            'y_pose', default_value='-0.25',
            description='Robot spawn y position (m)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start SLAM (the backend chosen by slam_backend)'),
        DeclareLaunchArgument(
            'map_resolution', default_value='0.03',
            description='Grid cell size (m) for SLAM\'s map (Hector or slam_toolbox) '
                        'and both Nav2 costmaps; overrides their params files. '
                        f'{MIN_RESOLUTION}-{MAX_RESOLUTION} m. explore_lite and '
                        'collision_recovery follow the map.'),
        DeclareLaunchArgument(
            'slam_backend', default_value='slam_toolbox',
            choices=['slam_toolbox', 'hector'],
            description='SLAM to run: slam_toolbox (odometry-aided scan matching, '
                        'loop closure) or hector (scan-to-map matching only, '
                        'no odometry, no loop closure)'),
        DeclareLaunchArgument(
            'slam_params',
            default_value=os.path.join(maze_navigation, 'config', 'slam_maze.yaml'),
            description='slam_toolbox parameters file (slam_backend:=slam_toolbox)'),
        DeclareLaunchArgument(
            'hector_params',
            default_value=os.path.join(maze_navigation, 'config', 'hector_maze.yaml'),
            description='hector_mapping parameters file (slam_backend:=hector)'),
        DeclareLaunchArgument(
            'ekf', default_value='true',
            description='Get odom -> base_footprint from an EKF that combines wheel '
                        'odometry with the IMU gyro, instead of wheel odometry alone'),
        DeclareLaunchArgument(
            'ekf_params',
            default_value=os.path.join(maze_navigation, 'config', 'ekf_maze.yaml'),
            description='robot_localization EKF parameters file'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz 2'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(maze_sim, 'config', 'slam.rviz'),
            description='RViz config file (empty for the RViz default layout)'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Open the Gazebo window (the simulation runs either way)'),
        DeclareLaunchArgument(
            'nav', default_value='false',
            description='Start Nav2 (needed to send goals in RViz)'),
        DeclareLaunchArgument(
            'explore', default_value='false',
            description='Start Nav2 and explore_lite for autonomous mapping'),
        DeclareLaunchArgument(
            'shutdown_when_done', default_value='false',
            description='Stop everything (Gazebo, SLAM, Nav2, the recording) once '
                        'explore_lite ends navigation, or if it exits for any '
                        'other reason. Off: the rest keeps running to look at the map'),
        DeclareLaunchArgument(
            'nav_params',
            default_value=os.path.join(maze_navigation, 'config', 'nav2_maze.yaml'),
            description='Nav2 parameters file'),
        DeclareLaunchArgument(
            'explore_params',
            default_value=os.path.join(maze_navigation, 'config', 'explore_maze.yaml'),
            description='explore_lite parameters file'),
        DeclareLaunchArgument(
            'recovery', default_value='true',
            description='With Nav2 (nav or explore): run collision recovery. It detects a '
                        'collision from the IMU, stops, backs up along the path history '
                        'and adds a virtual wall so Nav2 plans around the spot'),
        DeclareLaunchArgument(
            'recovery_params',
            default_value=os.path.join(get_package_share_directory('maze_recovery'),
                                       'config', 'recovery.yaml'),
            description='collision_recovery parameters file'),
        DeclareLaunchArgument(
            'monitor', default_value='true',
            description='Open the maze monitor (live view, run recording, and replay)'),
        DeclareLaunchArgument(
            'monitor_record', default_value='true',
            description='Save the run to ~/maze_runs (only with monitor:=true)'),
    ]

    # The Gazebo window is optional. If it crashes or is closed, the simulation,
    # SLAM and Nav2 keep running (on_exit_shutdown is false), and RViz shows everything.
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    def start_slam(context):
        """Start the SLAM backend chosen by slam_backend, if slam is true.

        Both publish /map and map -> odom, so Nav2 and explore_lite work the same
        with either. slam_toolbox matches scans with odometry as a prior and closes
        loops; Hector matches every scan against its map without odometry and
        never closes loops.
        """
        if not is_true(slam.perform(context)):
            return []
        backend = LaunchConfiguration('slam_backend').perform(context)
        res = map_resolution(context)
        if backend == 'slam_toolbox':
            slam_params = RewrittenYaml(
                source_file=os.path.abspath(os.path.expanduser(
                    LaunchConfiguration('slam_params').perform(context))),
                param_rewrites={'slam_toolbox.ros__parameters.resolution': str(res)},
                convert_types=True).perform(context)
            return [
                LogInfo(msg=f'SLAM: slam_toolbox, {res:g} m cells, with '
                            + LaunchConfiguration('slam_params').perform(context)),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(slam_toolbox, 'launch', 'online_async_launch.py')
                    ),
                    launch_arguments={
                        'use_sim_time': use_sim_time,
                        'slam_params_file': slam_params,
                    }.items(),
                ),
            ]
        if backend == 'hector':
            hector_params = os.path.abspath(os.path.expanduser(
                LaunchConfiguration('hector_params').perform(context)))
            grid, extent = hector_grid(hector_params, res)
            return [
                LogInfo(msg=f'SLAM: Hector (hector_mapping), {res:g} m cells '
                            f'({grid["map_size"]} x {grid["map_size"]}, {extent:.1f} m), '
                            f'with {hector_params}'),
                Node(
                    package='hector_mapping',
                    executable='hector_mapping_node',
                    name='hector_mapping',
                    output='screen',
                    parameters=[hector_params, {'use_sim_time': use_sim_time, **grid}],
                ),
            ]
        raise RuntimeError(
            f"slam_backend must be 'slam_toolbox' or 'hector', not '{backend}'")

    slam_cmd = OpaqueFunction(function=start_slam)

    def start_rviz(context):
        cfg = rviz_config.perform(context)
        args = ['-d', os.path.abspath(os.path.expanduser(cfg))] if cfg else []
        return [Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=args,
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        )]

    rviz_cmd = OpaqueFunction(function=start_rviz)

    ld = LaunchDescription()
    for arg in declare_args:
        ld.add_action(arg)
    ld.add_action(OpaqueFunction(function=start_gazebo_server))
    ld.add_action(gzclient_cmd)
    ld.add_action(OpaqueFunction(function=robot_description_cmd))
    ld.add_action(OpaqueFunction(function=spawn_robot))
    ld.add_action(slam_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(OpaqueFunction(function=start_nav_and_explore))
    ld.add_action(OpaqueFunction(function=start_monitor))
    return ld
