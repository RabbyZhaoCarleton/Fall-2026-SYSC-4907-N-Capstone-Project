"""Collision recovery for the maze robot.

The lidar can miss an obstacle (a wall lower than its scan plane), so the robot
can drive into it. This node:

1. Gates the velocity commands. Nav2's last stage (collision_monitor) publishes
   to cmd_in; this node passes them on to cmd_out (the motors) while all is
   well and blocks them during a recovery.
2. Detects a collision: deceleration along the direction of travel, measured
   by the IMU, that the movement command does not explain (detection.py), and,
   for slow bumps, a command that keeps asking for motion while the lidar
   ranges ahead and behind do not change.
3. On a collision: stops the motors, cancels every other movement command
   (blocks Nav2's output, pauses explore_lite, cancels Nav2's navigation
   goals), and logs the collision.
4. Drives back along the robot's own path history until it is equally far from
   two opposite maze walls, then moves to the centre of the cell it is in, where
   it is clear of every wall's inflated zone and Nav2 can plan again.
5. Adds a virtual wall where it hit (published as a point cloud that a costmap
   obstacle layer marks), so Nav2 plans around that cell edge, clears Nav2's
   costmaps of stale marks, and resumes exploring.

It does the same, without the virtual wall, when the robot is stuck: Nav2 has
failed stuck_failures goals in a row for reasons on the robot's side. If the
last failure was START_OCCUPIED (205) beside a wall end, it pads that wall end
with one obstacle cell instead (corner_pad.py), so the next plan rounds it
wider rather than repeating the plan that led there.

And when the robot has left the maze: once explore_lite has found a maze exit
(probable or confirmed; its exit keepout mask marks one), being on unmapped
ground for unknown_confirm_time means it crossed one. It then drives back along
its path history until it is on mapped ground again, the nearest mapped ground
on the way it came, moves to the centre of that cell and resumes exploring.

State: MONITORING -> STOPPING -> BACKING_UP -> CENTRING -> RESUMING -> MONITORING.
"""

import csv
from datetime import datetime
import math
import os

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TwistStamped, Vector3Stamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, ColorRGBA, Header, String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from maze_recovery.backtrack import (FollowerParams, PathFollower, PathHistory,
                                     cell_centre, distance_along, is_centred,
                                     near_cell_centre, obstacle_ahead, wall_distances)
from maze_recovery.corner_pad import PadParams, corner_pad, pad_centre
from maze_recovery.detection import (CollisionDetector, DetectorParams, StallDetector,
                                     StallParams)
from maze_recovery.goals import ABORTED, GoalFailureCounter
from maze_recovery.known_space import Grid, mask_has_exits, on_known_ground, UnknownWatch
from maze_recovery.virtual_walls import (GridParams, contact_point, segment_points,
                                         wall_segment)

MONITORING, STOPPING, BACKING_UP, CENTRING, RESUMING = (
    'MONITORING', 'STOPPING', 'BACKING_UP', 'CENTRING', 'RESUMING')
# NavigateToPose error code: the planner found the robot's own cell blocked
START_OCCUPIED = 205


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _rotate(q, v):
    """Rotate vector v by quaternion q."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def _same_segment(a, b, tolerance=0.05):
    def close(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1]) <= tolerance
    return ((close(a[0], b[0]) and close(a[1], b[1]))
            or (close(a[0], b[1]) and close(a[1], b[0])))


class CollisionRecovery(Node):

    def __init__(self):
        super().__init__('collision_recovery')
        d = self.declare_parameter
        # topics and frames
        self.map_frame = d('map_frame', 'map').value
        self.base_frame = d('base_frame', 'base_footprint').value
        cmd_in = d('cmd_in_topic', 'cmd_vel_monitored').value
        cmd_out = d('cmd_out_topic', 'cmd_vel').value
        imu_topic = d('imu_topic', 'imu').value
        scan_topic = d('scan_topic', 'scan').value
        self.cancel_actions = list(d('cancel_actions',
                                     ['navigate_to_pose', 'navigate_through_poses']).value)
        self.resume_exploration = d('resume_exploration', True).value
        self.explore_topic = d('explore_resume_topic', 'explore/resume').value
        # robot outline (base frame, centred on base_footprint)
        self.half_length = d('half_length', 0.10).value
        self.half_width = d('half_width', 0.115).value
        # detection
        dp = DetectorParams(
            drive_max_accel=d('drive_max_accel', 1.0).value,
            min_speed=d('min_speed', 0.03).value,
            window=d('imu_window', 0.03).value,
            decel_threshold=d('decel_threshold', 1.5).value,
            decel_threshold_per_speed=d('decel_threshold_per_speed', 4.0).value,
            decel_threshold_per_turn_rate=d('decel_threshold_per_turn_rate', 1.0).value,
        )
        self.stall_enabled = d('stall_detection', True).value
        sp = StallParams(
            travel=d('stall_travel', 0.08).value,
            beam_change=d('stall_beam_change', 0.04).value,
            min_changed_beams=d('stall_min_changed_beams', 5).value,
            min_speed=dp.min_speed,
        )
        self.cooldown = d('cooldown', 1.5).value
        # stuck: Nav2 failed this many goals in a row (0: off)
        self.stuck_limit = d('stuck_failures', 2).value
        stuck_action = d('stuck_goal_action', 'navigate_to_pose').value
        stuck_ignored = list(d('stuck_ignored_error_codes', [204, 206, 208]).value)
        self.stuck_max_repeats = d('stuck_max_repeats', 3).value
        self.stuck_repeat_radius = d('stuck_repeat_radius', 0.15).value
        # pad the wall end after a stuck recovery on START_OCCUPIED (205)
        self.pad_enabled = d('corner_pad', True).value
        self.pad_params = PadParams(
            search=d('corner_pad_search', 0.25).value,
            offset=d('corner_pad_offset', 0.05).value,
            inflation=d('corner_pad_inflation', 0.18).value,
            window=d('corner_pad_window', 0.6).value,
        )
        # stopping and backing up
        self.stop_time = d('stop_time', 0.5).value
        self.min_backup = d('min_backup_distance', 0.15).value
        self.max_backup = d('max_backup_distance', 0.75).value
        self.backup_timeout = d('backup_timeout', 20.0).value
        self.wall_range = d('centre_wall_range', 0.40).value
        self.centre_tolerance = d('centre_tolerance', 0.03).value
        self.cell_centre_tolerance = d('cell_centre_tolerance', 0.05).value
        # Nav2 can't plan from within robot_radius (global costmap, 0.18 m) of a
        # wall (START_OCCUPIED), so never move the robot's centre nearer than this
        # to a wall in the direction it is moving.
        self.min_wall_distance = d('min_wall_distance', 0.20).value
        # then move to the centre of the cell (needs snap_to_grid's grid)
        self.centre_after = d('centre_after_backup', True).value
        self.holonomic = d('holonomic', True).value
        self.centring_speed = d('centring_speed', 0.06).value
        self.centring_tolerance = d('centring_tolerance', 0.03).value
        self.centring_timeout = d('centring_timeout', 10.0).value
        fp = FollowerParams(speed=d('backup_speed', 0.08).value,
                            lookahead=d('backup_lookahead', 0.10).value)
        self.resume_delay = d('resume_delay', 0.5).value
        self.clear_costmaps = d('clear_costmaps_on_resume', True).value
        clear_services = list(d('clear_costmap_services', [
            'global_costmap/clear_entirely_global_costmap',
            'local_costmap/clear_entirely_local_costmap']).value)
        # virtual walls
        self.wall_length = d('virtual_wall_length', 0.5).value
        self.wall_spacing = d('virtual_wall_spacing', 0.025).value
        self.wall_height = d('virtual_wall_height', 0.05).value
        self.skip_visible = d('skip_wall_if_lidar_sees_obstacle', True).value
        self.grid = GridParams(
            snap=d('snap_to_grid', True).value,
            cell_size=d('grid_cell_size', 0.5).value,
            origin_x=d('grid_origin_x', 0.25).value,
            origin_y=d('grid_origin_y', 0.25).value,
        )
        self.history_spacing = d('history_spacing', 0.02).value
        # back to mapped ground after crossing a maze exit
        self.return_enabled = d('return_from_unknown', True).value
        map_topic = d('map_topic', 'map').value
        exit_mask_topic = d('exit_mask_topic', 'explore/exit_mask').value
        self.unknown_confirm = d('unknown_confirm_time', 1.5).value
        self.known_margin = d('known_margin', 0.10).value
        self.return_max = d('return_max_distance', 3.0).value
        self.return_timeout = d('return_timeout', 60.0).value
        self.return_max_attempts = d('return_max_attempts', 3).value
        log_file = d('collision_log', '~/maze_runs/collisions.csv').value
        self.log_file = os.path.expanduser(log_file) if log_file else ''

        self.detector = CollisionDetector(dp)
        self.stall = StallDetector(sp)
        self.follower_params = fp
        self.history = PathHistory(self.history_spacing)
        self.state = MONITORING
        self.state_since = self.now_s()
        self.cooldown_until = 0.0
        self.pose = None               # (x, y, yaw) in the map frame
        self.scan = None               # latest LaserScan
        self.scan_points = []          # its points in the base frame
        self.lidar_tf = None           # (tx, ty, yaw) of the scan frame in the base frame
        self.imu_rot = {}              # frame -> quaternion into the base frame
        self.walls = []                # [((x1, y1), (x2, y2))]
        self.pads = []                 # [(x, y)] corner pads, map frame
        self.pad_cells = set()         # their cells in the map grid
        self.last_failure_code = None  # error code of the goal that made it stuck
        self.collisions = []           # [(x, y)]
        self.follower = None
        self.backup_travel = 0.0
        self.last_backup_pose = None
        self.collision_count = 0
        self.goal_failures = GoalFailureCounter(self.stuck_limit, stuck_ignored)
        self.stuck_spot = None         # where the last stuck recovery started
        self.stuck_repeats = 0
        self.stuck_suppressed = False
        self.centre_target = None
        self.clear_futures = []
        self.cancelled_goals = set()   # goal ids cancelled because they started mid-recovery
        self.cause = None              # what started the current recovery
        self.map = None                # latest SLAM map (Grid)
        self.exits_known = False       # explore_lite's exit mask marks an exit
        self.unknown_watch = UnknownWatch(self.unknown_confirm)
        self.return_failures = 0       # returns in a row that ended still off the map
        self.return_suppressed = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_out, 10)
        self.explore_pub = self.create_publisher(Bool, self.explore_topic, 10)
        self.state_pub = self.create_publisher(String, '~/state', latched)
        self.collision_pub = self.create_publisher(PointStamped, '~/collision', 10)
        self.walls_pub = self.create_publisher(PointCloud2, '~/virtual_walls', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '~/markers', latched)
        self.path_pub = self.create_publisher(Path, '~/path_history', 10)
        self.debug_pub = self.create_publisher(Vector3Stamped, '~/imu_check', 10)
        self.cancel_clients = [self.create_client(CancelGoal, f'{a}/_action/cancel_goal')
                               for a in self.cancel_actions]
        # Every goal's status, to count failures in a row, and to cancel any goal
        # that starts during a recovery (explore_lite's retry timer can fire then).
        self.result_client = self.create_client(NavigateToPose.Impl.GetResultService,
                                                f'{stuck_action}/_action/get_result')
        status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for a in self.cancel_actions:
            self.create_subscription(GoalStatusArray, f'{a}/_action/status',
                                     lambda m, a=a: self.on_goal_status(a, m), status_qos)
        self.stuck_action = stuck_action
        self.clear_clients = [self.create_client(ClearEntireCostmap, srv) for srv in clear_services]

        self.create_subscription(TwistStamped, cmd_in, self.on_cmd, 10)
        if self.return_enabled or self.pad_enabled:
            # volatile: matches the map publisher whatever its durability
            self.create_subscription(OccupancyGrid, map_topic, self.on_map, 1)
        if self.return_enabled:
            mask_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, exit_mask_topic, self.on_exit_mask,
                                     mask_qos)
        self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.control_step)
        self.create_timer(1.0, self.publish_slow)
        self.publish_state()
        stuck = (f'after {self.stuck_limit} failed goals in a row' if self.stuck_limit > 0
                 else 'off')
        self.get_logger().info(
            f'Collision recovery ready: {cmd_in} -> {cmd_out}, IMU {imu_topic}, '
            f'stall detection {"on" if self.stall_enabled else "off"}, '
            f'stuck recovery {stuck}, '
            f'return from unmapped ground {"on" if self.return_enabled else "off"}, '
            f'resume exploration {"on" if self.resume_exploration else "off"}')

    # ------------------------------------------------------------------ helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.state = state
        self.state_since = self.now_s()
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(String(data=self.state))

    def send_cmd(self, vx, wz, vy=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self.detector.set_command(vx, vy, wz)

    def lookup_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, _yaw(tr.rotation)

    # ---------------------------------------------------------------- callbacks
    def on_cmd(self, msg):
        if self.state != MONITORING:
            return  # blocked during a recovery
        self.cmd_pub.publish(msg)
        self.detector.set_command(msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)

    def on_imu(self, msg):
        frame = msg.header.frame_id or self.base_frame
        q = self.imu_rot.get(frame)
        if q is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except tf2_ros.TransformException:
                return
            q = self.imu_rot[frame] = t.transform.rotation
        a = msg.linear_acceleration
        g = msg.angular_velocity
        ax, ay, _ = _rotate(q, (a.x, a.y, a.z))
        _, _, wz = _rotate(q, (g.x, g.y, g.z))
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        reading = self.detector.update(t, ax, ay, wz)

        dbg = Vector3Stamped()
        dbg.header = msg.header
        dbg.vector.x, dbg.vector.y, dbg.vector.z = reading.excess_decel, reading.threshold, reading.speed
        self.debug_pub.publish(dbg)

        if not reading.collided:
            return
        if self.state == MONITORING and self.now_s() >= self.cooldown_until:
            self.trigger('imu', f'{reading.excess_decel:.2f} m/s^2 unexplained deceleration '
                                f'(threshold {reading.threshold:.2f}) at {reading.speed:.2f} m/s')
        elif self.state == BACKING_UP:
            self.finish_backup('hit something while backing up', centre=False)
        elif self.state == CENTRING:
            self.start_resume('hit something while moving to the cell centre')

    def on_scan(self, msg):
        if self.lidar_tf is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
            except tf2_ros.TransformException:
                return
            tr = t.transform
            self.lidar_tf = (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
        tx, ty, lyaw = self.lidar_tf
        pts = []
        for i, r in enumerate(msg.ranges):
            if msg.range_min <= r <= msg.range_max and math.isfinite(r):
                a = msg.angle_min + i * msg.angle_increment + lyaw
                pts.append((tx + r * math.cos(a), ty + r * math.sin(a)))
        self.scan, self.scan_points = msg, pts

        if not self.stall_enabled or self.state != MONITORING:
            self.stall.reset()
            return
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        data = (msg.angle_min, msg.angle_increment, list(msg.ranges), msg.range_min, msg.range_max)
        if self.stall.update(t, data, self.detector.v_ref) and self.now_s() >= self.cooldown_until:
            self.trigger('stall', 'commanded to move but the lidar ranges stayed the same '
                                  f'over {self.stall.p.travel:.2f} m of commanded travel')

    # ------------------------------------------------------- off the map
    def on_map(self, msg):
        i = msg.info
        self.map = Grid(i.origin.position.x, i.origin.position.y, i.resolution,
                        i.width, i.height, msg.data)

    def on_exit_mask(self, msg):
        known = mask_has_exits(msg.data)
        if known and not self.exits_known:
            self.get_logger().info('A maze exit was found: from now on, leaving the mapped '
                                   'ground means the robot crossed it, and it is brought back.')
        self.exits_known = known

    def check_off_map(self, pose, now):
        """While monitoring: start a return if the robot has crossed a maze exit."""
        if not (self.return_enabled and self.exits_known and self.map is not None
                and pose is not None):
            self.unknown_watch.reset()
            return
        known = self.map.value(pose[0], pose[1]) >= 0
        if known and (self.return_failures or self.return_suppressed):
            self.return_failures, self.return_suppressed = 0, False
        if (self.unknown_watch.update(now, not known) and now >= self.cooldown_until
                and not self.return_suppressed):
            seconds = self.unknown_watch.duration(now)
            self.trigger('off_map', f'on unmapped ground for {seconds:.1f} s after a maze '
                                    'exit was found: it crossed an exit',
                         collision=False)

    # ------------------------------------------------------------- stuck goals
    def on_goal_status(self, action, msg):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid)
            if (self.state != MONITORING and gid not in self.cancelled_goals
                    and st.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)):
                # a goal started during a recovery (explore_lite's retry timer)
                self.cancelled_goals.add(gid)
                self.get_logger().info(f'Cancelling a {action} goal sent during the recovery.')
                client = self.cancel_clients[self.cancel_actions.index(action)]
                if client.service_is_ready():
                    req = CancelGoal.Request()
                    req.goal_info.goal_id = st.goal_info.goal_id
                    client.call_async(req)
            if action != self.stuck_action or self.stuck_limit <= 0:
                continue
            if not self.goal_failures.is_new_end(gid, st.status):
                continue
            if self.state != MONITORING:
                continue  # our own cancels, or the end of a goal we interrupted
            if st.status != ABORTED:
                self.goal_failures.record(st.status)
            elif self.result_client.service_is_ready():
                # error code 0 means another goal replaced it: not a failure
                req = NavigateToPose.Impl.GetResultService.Request()
                req.goal_id = st.goal_info.goal_id
                self.result_client.call_async(req).add_done_callback(self.on_goal_result)
            else:
                self.on_goal_failed(None, '')

    def on_goal_result(self, future):
        try:
            result = future.result().result
            code, text = result.error_code, result.error_msg
        except Exception:  # noqa: BLE001 - result no longer available
            code, text = None, ''
        if code == 0:
            return
        self.on_goal_failed(code, text)

    def on_goal_failed(self, code, text):
        if self.state != MONITORING:
            return
        if self.goal_failures.record(ABORTED, code):
            why = f'error {code}' if code is not None else 'error unknown'
            if text:
                why += f': {text}'
            # Don't loop: if recoveries keep starting at the same spot, they
            # aren't freeing the robot; stop trying there until it moves away.
            pose = self.lookup_pose() or self.pose
            if pose is not None:
                if (self.stuck_spot is not None and math.hypot(
                        pose[0] - self.stuck_spot[0], pose[1] - self.stuck_spot[1])
                        <= self.stuck_repeat_radius):
                    self.stuck_repeats += 1
                else:
                    self.stuck_spot, self.stuck_repeats = (pose[0], pose[1]), 1
                    self.stuck_suppressed = False
                if self.stuck_repeats > self.stuck_max_repeats:
                    if not self.stuck_suppressed:
                        self.stuck_suppressed = True
                        self.get_logger().error(
                            f'Stuck {self.stuck_repeats - 1} times at ({pose[0]:.2f}, '
                            f'{pose[1]:.2f}) and recovering did not help (last {why}). Not '
                            'trying again until the robot has moved away from there.')
                    return
            self.last_failure_code = code
            self.trigger('stuck', f'Nav2 failed {self.stuck_limit} goals in a row (last {why})',
                         collision=False)

    # ----------------------------------------------------------------- recovery
    def cancel_all_goals(self):
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())  # empty goal id + time 0 = all goals

    def trigger(self, cause, detail, collision=True):
        """Stop, cancel all other movement, log, and start backing up.

        collision=False (stuck): no contact point or virtual wall, and the way
        back is driven in whichever direction it leads (the robot wasn't moving).
        """
        self.cause = cause
        self.unknown_watch.reset()
        direction = self.detector.direction() if collision else None
        if collision and direction is None:
            direction = (1.0, 0.0)
        speed = math.hypot(*self.detector.v_ref)
        # 1. stop the motors and cancel every other movement command
        self.set_state(STOPPING)
        self.send_cmd(0.0, 0.0)
        self.detector.reset()
        if self.resume_exploration:
            self.explore_pub.publish(Bool(data=False))
        self.cancel_all_goals()
        self.goal_failures.reset()
        pose = self.lookup_pose() or self.pose
        wall = None
        cx = cy = None
        if collision:
            # 2. where it hit
            self.collision_count += 1
            if pose is not None:
                cx, cy, heading = contact_point(pose[0], pose[1], pose[2], direction,
                                                self.half_length, self.half_width)
                self.collisions.append((cx, cy))
                seen = obstacle_ahead(self.scan_points, direction, self.half_length,
                                      self.half_width)
                if seen and self.skip_visible:
                    note = 'the lidar sees the obstacle, so Nav2 already knows it: no virtual wall'
                else:
                    wall = wall_segment(cx, cy, heading, self.wall_length, self.grid)
                    note = ('virtual wall from ({:.2f}, {:.2f}) to ({:.2f}, {:.2f})'
                            .format(wall[0][0], wall[0][1], wall[1][0], wall[1][1]))
                    if any(_same_segment(wall, w) for w in self.walls):
                        note += ' (already there)'
                    else:
                        self.walls.append(wall)
                pt = PointStamped()
                pt.header.frame_id = self.map_frame
                pt.header.stamp = self.get_clock().now().to_msg()
                pt.point.x, pt.point.y = cx, cy
                self.collision_pub.publish(pt)
            else:
                note = 'robot pose unknown (no map -> base transform): no virtual wall'
            # 3. log
            where = f'at ({cx:.2f}, {cy:.2f}) ' if cx is not None else ''
            self.get_logger().warn(f'Collision #{self.collision_count} {where}detected by '
                                   f'{cause}: {detail}. Stopping and backing up; {note}.')
        elif cause == 'off_map':
            where = f' at ({pose[0]:.2f}, {pose[1]:.2f})' if pose is not None else ''
            self.get_logger().warn(f'Left the maze{where}: {detail}. Stopping and driving back '
                                   'along the path history to the nearest mapped ground.')
        else:
            where = f' at ({pose[0]:.2f}, {pose[1]:.2f})' if pose is not None else ''
            note = self.pad_corner(pose)
            self.get_logger().warn(f'Stuck{where}: {detail}. Stopping and backing up along '
                                   f'the path history{note}.')
        self.write_log(cause, detail, pose, cx, cy, speed, wall)
        self.publish_walls()
        self.publish_markers()
        # 4. the way back: the path history. After a collision, drive opposite to
        # how it was moving, and if the history is shorter than min_backup (right
        # after the start), carry on straight back from its end; the wall check
        # stops it short of a wall. When stuck, only the history is followed:
        # straight back from a standstill could be straight into a wall.
        limit = self.return_max if cause == 'off_map' else self.max_backup
        path = self.history.backtrack(limit + 0.2)
        if pose is not None and not path:
            path = [(pose[0], pose[1])]
        if pose is not None and direction is not None:
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
            back = pose[2] + math.atan2(direction[1], direction[0]) + math.pi
            x, y = path[-1]
            while length < self.min_backup + 0.05:
                x, y = x + 0.02 * math.cos(back), y + 0.02 * math.sin(back)
                path.append((x, y))
                length += 0.02
        reverse = (direction[0] >= 0.0) if direction else None
        self.follower = PathFollower(path, reverse=reverse, params=self.follower_params)
        self.backup_travel = 0.0
        self.last_backup_pose = pose

    def pad_corner(self, pose):
        """After START_OCCUPIED (205) beside a wall end, pad it; returns a log note."""
        code, self.last_failure_code = self.last_failure_code, None
        if not self.pad_enabled or code != START_OCCUPIED or pose is None:
            return ''
        if self.map is None:
            return '; no map yet, so the wall end is not padded'
        cell, why = corner_pad(self.map, pose[0], pose[1], self.pad_params, self.pad_cells)
        if cell is None:
            return f'; wall end not padded: {why}'
        x, y = pad_centre(self.map, cell)
        self.pad_cells.add(cell)
        self.pads.append((x, y))
        return f'; padding the wall end at ({x:.2f}, {y:.2f}) so the next plan rounds it wider'

    def control_step(self):
        pose = self.lookup_pose()
        if pose is not None:
            self.pose = pose
            # the backing-up leg is recorded but isn't part of the way back
            self.history.add(pose[0], pose[1], to_trail=self.state == MONITORING)
        now = self.now_s()
        elapsed = now - self.state_since

        if (self.state == MONITORING and self.stuck_suppressed and pose is not None
                and math.hypot(pose[0] - self.stuck_spot[0], pose[1] - self.stuck_spot[1])
                > 2 * self.stuck_repeat_radius):
            self.stuck_suppressed = False
            self.stuck_spot, self.stuck_repeats = None, 0
        if self.state == MONITORING:
            self.check_off_map(pose, now)
        elif self.state == STOPPING:
            self.send_cmd(0.0, 0.0)
            if elapsed >= self.stop_time:
                self.set_state(BACKING_UP)
        elif self.state == BACKING_UP:
            self.backup_step(pose, elapsed)
        elif self.state == CENTRING:
            self.centring_step(pose, elapsed)
        elif self.state == RESUMING:
            self.send_cmd(0.0, 0.0)
            cleared = all(f.done() for f in self.clear_futures)
            if elapsed >= self.resume_delay and (cleared or elapsed >= self.resume_delay + 2.0):
                if not cleared:
                    self.get_logger().warn('Nav2 did not answer the costmap clear in time.')
                self.clear_futures = []
                self.publish_walls()  # re-marks the virtual walls in the cleared costmaps
                self.detector.reset()
                self.stall.reset()
                self.cooldown_until = now + self.cooldown
                self.set_state(MONITORING)
                if self.resume_exploration:
                    self.explore_pub.publish(Bool(data=True))
                    self.get_logger().info('Recovery done; exploration resumed.')
                else:
                    self.get_logger().info('Recovery done; send a new goal to continue.')

    def backup_step(self, pose, elapsed):
        if pose is None:
            self.send_cmd(0.0, 0.0)
            if elapsed > self.backup_timeout:
                self.finish_backup('no robot pose')
            return
        if self.last_backup_pose is not None:
            self.backup_travel += math.hypot(pose[0] - self.last_backup_pose[0],
                                             pose[1] - self.last_backup_pose[1])
        self.last_backup_pose = pose
        d = wall_distances(self.scan_points, self.half_length, self.half_width)
        off_map = self.cause == 'off_map'
        if off_map:
            # Only mapped ground ends it: the robot is back inside the maze.
            if self.map is not None and on_known_ground(self.map, pose[0], pose[1],
                                                        self.known_margin):
                self.finish_backup('back on mapped ground')
                return
        elif self.backup_travel >= self.min_backup:
            if is_centred(d, self.wall_range, self.centre_tolerance):
                self.finish_backup('equally far from two opposite walls')
                return
            g = self.grid
            if g.snap and near_cell_centre(pose[0], pose[1], g.cell_size, g.origin_x,
                                           g.origin_y, self.cell_centre_tolerance):
                self.finish_backup('at the centre of a maze cell')
                return
        limit = self.return_max if off_map else self.max_backup
        if self.backup_travel >= limit:
            self.finish_backup(f'backed up the maximum {limit:.2f} m')
            return
        if elapsed > (self.return_timeout if off_map else self.backup_timeout):
            self.finish_backup('timed out')
            return
        v, w, done = self.follower.step(*pose)  # also settles the direction if open
        if done:
            self.finish_backup('reached the end of the path history')
            return
        rear = d.back if self.follower.reverse else d.front
        if v != 0.0 and rear is not None and rear < self.min_wall_distance:
            self.finish_backup(f'wall {rear:.2f} m from the centre of the robot, behind it')
            return
        self.send_cmd(v, w)

    def finish_backup(self, reason, centre=True):
        self.send_cmd(0.0, 0.0)
        self.get_logger().info(f'Stopped backing up after {self.backup_travel:.2f} m: {reason}.')
        pose = self.lookup_pose() or self.pose
        if self.cause == 'off_map':
            back = (pose is not None and self.map is not None
                    and self.map.value(pose[0], pose[1]) >= 0)
            if back:
                self.return_failures = 0
            else:
                self.return_failures += 1
                if self.return_failures >= self.return_max_attempts:
                    self.return_suppressed = True
                    self.get_logger().error(
                        f'Could not get back onto mapped ground in {self.return_failures} '
                        'tries. Not trying again until the robot is back on it.')
                else:
                    self.get_logger().warn('Still on unmapped ground after driving back; '
                                           'trying again after resuming.')
        g = self.grid
        if (centre and self.centre_after and g.snap and pose is not None
                and not near_cell_centre(pose[0], pose[1], g.cell_size, g.origin_x, g.origin_y,
                                         self.centring_tolerance)):
            self.centre_target = cell_centre(pose[0], pose[1], g.cell_size, g.origin_x,
                                             g.origin_y)
            self.follower = PathFollower([self.centre_target], reverse=None,
                                         params=self.follower_params)
            self.get_logger().info('Moving to the cell centre ({:.2f}, {:.2f}).'
                                   .format(*self.centre_target))
            self.set_state(CENTRING)
            return
        self.start_resume()

    def centring_step(self, pose, elapsed):
        """Move straight to the cell centre: sideways too on a mecanum robot, so it
        needn't turn next to a wall; otherwise turn towards it and drive."""
        if pose is None:
            self.send_cmd(0.0, 0.0)
            if elapsed > self.centring_timeout:
                self.start_resume('no robot pose')
            return
        dx, dy = self.centre_target[0] - pose[0], self.centre_target[1] - pose[1]
        dist = math.hypot(dx, dy)
        if dist <= self.centring_tolerance:
            self.start_resume('at the cell centre')
            return
        if elapsed > self.centring_timeout:
            self.start_resume(f'timed out {dist:.2f} m from the cell centre')
            return
        c, s = math.cos(pose[2]), math.sin(pose[2])
        bx, by = (c * dx + s * dy) / dist, (-s * dx + c * dy) / dist  # unit, base frame
        if self.holonomic:
            ahead = distance_along(self.scan_points, (bx, by), self.half_length, self.half_width)
            if ahead is not None and ahead < self.min_wall_distance:
                self.start_resume(f'wall {ahead:.2f} m away on the way to the cell centre')
                return
            speed = min(self.centring_speed, 1.5 * dist)
            self.send_cmd(speed * bx, 0.0, speed * by)
            return
        v, w, done = self.follower.step(*pose)
        if done:
            self.start_resume('at the cell centre')
            return
        direction = (1.0, 0.0) if v > 0 else (-1.0, 0.0)
        ahead = distance_along(self.scan_points, direction, self.half_length, self.half_width)
        if v != 0.0 and ahead is not None and ahead < self.min_wall_distance:
            self.start_resume(f'wall {ahead:.2f} m away on the way to the cell centre')
            return
        self.send_cmd(v, w)

    def start_resume(self, reason=None):
        """Stop, clear Nav2's costmaps, and wait in RESUMING before resuming."""
        self.send_cmd(0.0, 0.0)
        if reason:
            self.get_logger().info(f'Stopped centring: {reason}.')
        pose = self.lookup_pose() or self.pose
        if pose is not None:
            self.history.rewind(pose[0], pose[1])
        self.goal_failures.reset()
        self.clear_futures = []
        if self.clear_costmaps:
            for client in self.clear_clients:
                if client.service_is_ready():
                    self.clear_futures.append(client.call_async(ClearEntireCostmap.Request()))
                else:
                    self.get_logger().warn(f'{client.srv_name} is not available: not cleared.')
        self.set_state(RESUMING)

    # ------------------------------------------------------------------ outputs
    def write_log(self, cause, detail, pose, cx, cy, speed, wall):
        if not self.log_file:
            return
        try:
            os.makedirs(os.path.dirname(self.log_file) or '.', exist_ok=True)
            new = not os.path.exists(self.log_file)
            with open(self.log_file, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['wall_time', 'ros_time', 'cause', 'detail', 'robot_x', 'robot_y',
                                'robot_yaw', 'contact_x', 'contact_y', 'speed',
                                'wall_x1', 'wall_y1', 'wall_x2', 'wall_y2'])
                r = ['', '', ''] if pose is None else [f'{v:.3f}' for v in pose]
                c = ['', ''] if cx is None else [f'{cx:.3f}', f'{cy:.3f}']
                ws = ['', '', '', ''] if wall is None else [f'{v:.3f}' for p in wall for v in p]
                w.writerow([datetime.now().isoformat(timespec='seconds'), f'{self.now_s():.3f}',
                            cause, detail, *r, *c, f'{speed:.3f}', *ws])
        except OSError as e:
            self.get_logger().error(f'Could not write {self.log_file}: {e}')

    def publish_walls(self):
        header = Header(frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())
        pts = [(x, y, self.wall_height) for seg in self.walls
               for x, y in segment_points(seg, self.wall_spacing)]
        pts += [(x, y, self.wall_height) for x, y in self.pads]
        self.walls_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        walls = Marker(type=Marker.LINE_LIST, action=Marker.ADD, ns='virtual_walls', id=0)
        walls.header.frame_id, walls.header.stamp = self.map_frame, stamp
        walls.scale.x = 0.03
        walls.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.9)
        walls.pose.orientation.w = 1.0
        for (x1, y1), (x2, y2) in self.walls:
            walls.points += [Point(x=x1, y=y1, z=self.wall_height),
                             Point(x=x2, y=y2, z=self.wall_height)]
        hits = Marker(type=Marker.SPHERE_LIST, action=Marker.ADD, ns='collisions', id=1)
        hits.header.frame_id, hits.header.stamp = self.map_frame, stamp
        hits.scale.x = hits.scale.y = hits.scale.z = 0.06
        hits.color = ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.9)
        hits.pose.orientation.w = 1.0
        hits.points = [Point(x=x, y=y, z=0.05) for x, y in self.collisions]
        pads = Marker(type=Marker.CUBE_LIST, action=Marker.ADD, ns='corner_pads', id=2)
        pads.header.frame_id, pads.header.stamp = self.map_frame, stamp
        pads.scale.x = pads.scale.y = self.map.resolution if self.map else 0.05
        pads.scale.z = 0.02
        pads.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.9)
        pads.pose.orientation.w = 1.0
        pads.points = [Point(x=x, y=y, z=self.wall_height) for x, y in self.pads]
        self.markers_pub.publish(MarkerArray(markers=[walls, hits, pads]))

    def publish_slow(self):
        self.publish_walls()
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.history.points:
            p = PoseStamped()
            p.header.frame_id = self.map_frame
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.w = 1.0
            path.poses.append(p)
        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = CollisionRecovery()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.send_cmd(0.0, 0.0)
        except Exception:  # noqa: BLE001 - shutting down
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
