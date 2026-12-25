"""task_manager: runs the sorting mission (proposal 2.2). Runs on the Raspberry Pi.

This node connects the mission logic (core/mission.py) to ROS.

Subscribes
    /gcs/classification             std_msgs/String (JSON)            object classifier
    /explore/status                 explore_lite_msgs/ExploreStatus   exploring finished?
    /explore/exits                  explore_lite_msgs/FrontierArray   where the exits are
    /delivery/exit_labels           std_msgs/String (JSON)            which exit is which
    /gcs/hold, /gcs/estop           std_msgs/Bool                     GUI buttons
    /gcs/heartbeat                  std_msgs/Bool                     GUI alive (NFR-8)
    /estop                          std_msgs/Bool                     switch on the robot
    /collision_recovery/state       std_msgs/String                   collision being handled
    /collision_recovery/collision   geometry_msgs/PointStamped        one per collision
Publishes (latched)
    /delivery/objects               maze_interfaces/DeliveryObjectArray
    /delivery/exits                 maze_interfaces/ExitBinArray
    /delivery/mission_status        std_msgs/String                   for people
    ~/state                         std_msgs/String                   for programs
Uses
    /global_planner/get_plan        maze_interfaces/GetDeliveryPlan
    navigate_to_pose                nav2_msgs/NavigateToPose
Offers (std_srvs/Trigger)
    ~/start      start the mission, or continue after a stop or a call for help
    ~/stop       stop where the robot is
    ~/confirm    "done" when the robot asks a person to load or unload
    ~/reject     "can't"; that object is skipped
"""

import csv
import json
import math
import os
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from explore_lite_msgs.msg import ExploreStatus, Frontier, FrontierArray
from geometry_msgs.msg import Point, PointStamped, Pose, Quaternion
from maze_interfaces.msg import (DeliveryObject, DeliveryObjectArray, DeliveryPlan, ExitBin,
                                 ExitBinArray)
from maze_interfaces.srv import GetDeliveryPlan
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import tf2_ros

from ..core import mission as m
from ..core.exits import ExitRegistry
from ..core.gate import Gate
from ..core.scan import ObjectScan
from .manipulation import MANIPULATORS, OperatorManipulator

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RECOVERY_IDLE = 'MONITORING'        # collision_recovery's state while nothing is wrong


def pose_2d(x, y, yaw=0.0):
    return Pose(position=Point(x=float(x), y=float(y)),
                orientation=Quaternion(z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)))


def wait_for(future, timeout):
    """Block the mission thread until a ROS future is done. True if it finished."""
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return done.wait(timeout)


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        autostart = p('autostart', False).value
        self.scan_pose = list(p('scan_pose', [0.0, 0.0, 0.0]).value)
        self.go_to_scan_pose = p('drive_to_scan_pose', True).value
        self.expected = p('expected_objects', 0).value
        self.scan_quiet = p('scan_quiet_time', 3.0).value
        self.scan_timeout = p('scan_timeout', 30.0).value
        self.merge_radius = p('merge_radius', 0.05).value
        self.nav_timeout = p('nav_timeout', 180.0).value
        self.link_timeout = p('link_timeout', 10.0).value
        self.max_collisions = p('max_collisions', 1).value
        self.log_folder = os.path.expanduser(p('log_folder', '~/maze_runs').value)
        self.rules = m.Rules(
            nav_attempts=p('nav_attempts', 4).value, pick_attempts=p('pick_attempts', 5).value,
            exit_wait=p('exit_wait', 30.0).value, time_limit=p('time_limit', 1800.0).value,
            wait_for_exploration=p('wait_for_exploration', True).value)

        path = p('exits_file', '').value or os.path.join(
            get_package_share_directory('maze_task_manager'), 'config', 'exits.yaml')
        with open(path) as f:
            known = (yaml.safe_load(f) or {}).get('exits') or {}
        self.exits = ExitRegistry({k: (v['x'], v['y']) for k, v in known.items()},
                                  p('exit_match_radius', 0.6).value)

        self.gate = Gate()
        self.start_event = threading.Event()
        self.stop_program = threading.Event()
        self.running = False
        self.explored = False
        self.scan = None                    # an ObjectScan while scanning
        self.scan_since = 0.0
        self.last_heartbeat = None
        self.estops = {'gui': False, 'switch': False}
        self.collisions = 0

        name = p('manipulator', 'operator').value
        if name not in MANIPULATORS:
            raise RuntimeError(f'manipulator must be one of {sorted(MANIPULATORS)}, not {name!r}')
        self.manipulator = MANIPULATORS[name](self)

        self.objects_pub = self.create_publisher(DeliveryObjectArray, '/delivery/objects', LATCHED)
        self.exits_pub = self.create_publisher(ExitBinArray, '/delivery/exits', LATCHED)
        self.status_pub = self.create_publisher(String, '/delivery/mission_status', LATCHED)
        self.state_pub = self.create_publisher(String, '~/state', LATCHED)
        self.plan_client = self.create_client(GetDeliveryPlan, '/global_planner/get_plan')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        sub = self.create_subscription
        sub(String, '/gcs/classification', self.on_classification, 10)
        sub(ExploreStatus, '/explore/status', self.on_explore_status, LATCHED)
        sub(FrontierArray, '/explore/exits', self.on_explore_exits, LATCHED)
        sub(String, '/delivery/exit_labels', self.on_exit_label, 10)
        sub(Bool, '/gcs/hold', self.on_hold, 10)
        sub(Bool, '/gcs/estop', lambda msg: self.on_estop('gui', msg.data), 10)
        sub(Bool, '/estop', lambda msg: self.on_estop('switch', msg.data), LATCHED)
        sub(Bool, '/gcs/heartbeat', self.on_heartbeat, 10)
        sub(String, '/collision_recovery/state', self.on_recovery, LATCHED)
        sub(PointStamped, '/collision_recovery/collision', self.on_collision, 10)
        self.create_service(Trigger, '~/start', self.on_start)
        self.create_service(Trigger, '~/stop', self.on_stop)
        self.create_service(Trigger, '~/confirm', lambda q, r: self.on_answer(True, r))
        self.create_service(Trigger, '~/reject', lambda q, r: self.on_answer(False, r))
        self.create_timer(0.5, self.check_link)

        self.show_state('WAITING')
        self.say('Ready. Press Start.' if not autostart else 'Starting by itself.')
        if autostart:
            self.start_event.set()
        self.thread = threading.Thread(target=self.mission_loop, daemon=True)
        self.thread.start()

    # ============================================================ buttons
    def on_start(self, request, response):
        response.success = True
        if self.running:
            continued = self.resume()
            reasons = self.gate.reasons()
            if reasons:
                response.success = False
                response.message = 'Still waiting: ' + ', '.join(reasons)
            else:
                response.message = 'Continuing.' if continued else 'Already running.'
        elif any(self.estops.values()):
            response.success, response.message = False, 'Release the emergency stop first.'
        else:
            self.resume()
            self.start_event.set()
            response.message = 'Mission started.'
        return response

    def on_stop(self, request, response):
        self.gate.block('stopped', 'Stop was pressed')
        self.say('Stopped. Press Start to continue.')
        response.success, response.message = True, 'Stopped.'
        return response

    def on_answer(self, yes, response):
        arm = self.manipulator
        response.success = isinstance(arm, OperatorManipulator) and arm.answer(yes)
        response.message = 'Thanks.' if response.success else 'Nothing is being asked right now.'
        return response

    def resume(self):
        return self.gate.clear('stopped', 'needs help')

    def on_hold(self, msg):
        """The GUI's Stop sends true; its Resume and Start send false."""
        if msg.data:
            self.gate.block('hold', 'held by the GUI')
        else:
            self.gate.clear('hold')
            if self.running:
                self.resume()       # the GUI's Resume button calls no service

    def on_estop(self, source, pressed):
        if pressed == self.estops[source]:
            return                  # the GUI repeats it every second
        self.estops[source] = pressed
        if pressed:
            self.gate.block('emergency stop', source)
            self.say('EMERGENCY STOP.')
        elif not any(self.estops.values()):
            # Letting go of the button must not make the robot drive off.
            if self.running:
                self.gate.block('stopped', 'after an emergency stop')
                self.say('Emergency stop released. Press Start to continue.')
            self.gate.clear('emergency stop')

    # ============================================================ safety
    def on_heartbeat(self, msg):
        self.last_heartbeat = time.monotonic()
        if self.gate.clear('connection lost'):
            self.say('The ground station is back. Continuing.')

    def check_link(self):
        """NFR-8: stop when the ground station disappears, continue when it returns.
        Without a GUI (no heartbeat ever) this stays out of the way."""
        if self.last_heartbeat is None or self.link_timeout <= 0:
            return
        silent = time.monotonic() - self.last_heartbeat
        if silent > self.link_timeout and self.gate.block('connection lost'):
            self.say(f'No contact with the ground station for {silent:.0f} s. Waiting.')

    def on_recovery(self, msg):
        """collision_recovery backs the robot up by itself; keep out of its way."""
        if msg.data == RECOVERY_IDLE:
            self.gate.clear('collision recovery')
        else:
            self.gate.block('collision recovery', msg.data)

    def on_collision(self, msg):
        if not self.running:
            return
        self.collisions += 1
        self.say(f'Collision {self.collisions} at ({msg.point.x:.2f}, {msg.point.y:.2f}).')
        if self.max_collisions >= 0 and self.collisions > self.max_collisions:
            # Proposal 2.3.1: at most one collision before asking for help.
            self.gate.block('needs help', 'too many collisions')
            self.say(f'Help needed: {self.collisions} collisions. Check the robot, then press '
                     'Start to continue.')

    # ============================================================ exploration and exits
    def on_explore_status(self, msg):
        if msg.status in (ExploreStatus.RETURNED_TO_ORIGIN, ExploreStatus.RETURN_FAILED):
            if not self.explored:
                self.get_logger().info(f'Exploring has ended ({msg.status}).')
            self.explored = True
        elif msg.status == ExploreStatus.EXPLORATION_STARTED:
            self.explored = False

    def on_explore_exits(self, msg):
        self.exits.set_found([(f.centroid.x, f.centroid.y) for f in msg.frontiers
                              if f.state == Frontier.EXIT])
        self.publish_exits()

    def on_exit_label(self, msg):
        try:
            d = json.loads(msg.data)
            self.exits.add_label(str(d['exit_id']), d['x'], d['y'])
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f'Cannot use exit label {msg.data!r}: {e!r}')
            return
        self.publish_exits()

    def publish_exits(self):
        msg = ExitBinArray()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.exits = [ExitBin(id=k, pose=pose_2d(x, y))
                     for k, (x, y) in sorted(self.exits.named().items())]
        self.exits_pub.publish(msg)

    # ============================================================ scanning
    def on_classification(self, msg):
        scan = self.scan
        if scan is None:
            return
        try:
            data = json.loads(msg.data)
            # Only pictures taken since the scan began: before, the robot was still moving,
            # and x, y are relative to where it was at that moment.
            if data['stamp'] < self.scan_since:
                return
            seen = [(o['object_class'], o['exit_id'], float(o['x']), float(o['y']))
                    for o in data['objects'] if o['confirmed'] and o['exit_id'] and 'x' in o]
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f'Cannot use a classification: {e!r}',
                                   throttle_duration_sec=5.0)
            return
        robot = self.robot_pose()
        if robot is None:
            return
        rx, ry, yaw = robot
        c, s = math.cos(yaw), math.sin(yaw)
        for name, exit_id, x, y in seen:
            scan.add(name, exit_id, rx + c * x - s * y, ry + s * x + c * y, time.monotonic())

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time()).transform
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'The robot\'s position is unknown: {e}',
                                   throttle_duration_sec=5.0)
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    # ============================================================ what core/mission.py uses
    # Called from the mission thread.
    def shutting_down(self):
        return self.stop_program.is_set() or not rclpy.ok()

    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def show_state(self, state):
        self.state_pub.publish(String(data=state))

    def show_objects(self, items):
        msg = DeliveryObjectArray()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.objects = [DeliveryObject(id=i.id, object_class=i.object_class, exit_id=i.exit_id,
                                      pose=pose_2d(i.x, i.y), state=i.state) for i in items]
        self.objects_pub.publish(msg)

    def exploration_finished(self):
        return self.explored

    def scan_place(self):
        return pose_2d(*self.scan_pose) if self.go_to_scan_pose else None

    def scan_objects(self):
        """Look until nothing new turns up. Returns (items, all expected ones found)."""
        time.sleep(0.5)                     # let the robot come to rest
        scan = ObjectScan(self.merge_radius)
        self.scan_since = self.get_clock().now().nanoseconds * 1e-9
        self.scan = scan
        end = time.monotonic() + self.scan_timeout
        while time.monotonic() < end and not self.shutting_down() \
                and not scan.finished(time.monotonic(), self.scan_quiet, self.expected):
            time.sleep(0.1)
        self.scan = None
        items = [m.Item(f'obj_{k}', s.object_class, s.exit_id, s.x, s.y)
                 for k, s in enumerate(scan.objects(), 1)]
        return items, len(items) >= max(1, self.expected)

    def exit_names(self):
        return list(self.exits.named())

    def describe_exits(self):
        spots = ', '.join(f'({x:.2f}, {y:.2f})' for x, y in self.exits.unnamed())
        return f'found without a name: {spots}' if spots else 'no unnamed exits were found'

    def plan(self):
        if not self.plan_client.wait_for_service(timeout_sec=10.0):
            return None
        future = self.plan_client.call_async(GetDeliveryPlan.Request(replan=True))
        if not wait_for(future, 30.0):
            return None
        p = future.result().plan
        status = {DeliveryPlan.NOTHING_TO_DO: m.NOTHING_TO_DO,
                  DeliveryPlan.NO_PLAN: m.NO_PLAN}.get(p.status, m.PLAN_OK)
        left_out = dict(zip(p.unplanned_object_ids, p.unplanned_reasons))
        if status == m.NO_PLAN and left_out:
            # The planner works, but none of the objects can be delivered.
            status = m.NOTHING_TO_DO
        return m.Plan(status, [m.Step(s.action, s.trip, s.object_id, s.exit_id, s.target,
                                      s.duration) for s in p.steps], p.message, left_out)

    def drive(self, target):
        """Nav2 to target. Cancels the goal as soon as the gate closes."""
        if not self.nav_client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('Nav2 (navigate_to_pose) is not running.')
            return m.FAIL
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame      # stamp 0: use the newest transform
        goal.pose.pose = target
        send = self.nav_client.send_goal_async(goal)
        if not wait_for(send, 10.0) or not send.result().accepted:
            return m.FAIL
        handle = send.result()
        result = handle.get_result_async()
        finished = threading.Event()
        result.add_done_callback(lambda _: finished.set())
        end = time.monotonic() + self.nav_timeout
        while not finished.wait(0.05):
            late = time.monotonic() > end
            if self.gate.blocked or late or self.shutting_down():
                handle.cancel_goal_async()
                finished.wait(5.0)
                return m.FAIL if late else m.INTERRUPTED
        status = result.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            return m.OK
        if status == GoalStatus.STATUS_CANCELED:
            # Not by us: collision_recovery cancels all goals before it backs up. Its state
            # message may arrive a moment later than the cancellation.
            time.sleep(0.5)
            return m.INTERRUPTED
        return m.FAIL

    # ============================================================ mission thread
    def mission_loop(self):
        while not self.shutting_down():
            if not self.start_event.wait(0.2):
                continue
            self.start_event.clear()
            self.collisions = 0
            mission = m.Mission(self, self.gate, self.rules)
            self.running = True
            try:
                mission.run()
            except m.Stopped:
                return
            except Exception as e:  # noqa: BLE001 - a bug must not leave a silent node behind
                self.get_logger().error(f'The mission crashed: {e!r}')
                self.say('The mission stopped because of a program error. See the log.')
                self.show_state('ERROR')
            finally:
                self.running = False
                self.write_log(mission)

    def write_log(self, mission):
        """One line per step in ~/maze_runs/mission_<time>.csv, for the report."""
        if not mission.records:
            return
        try:
            os.makedirs(self.log_folder, exist_ok=True)
            path = os.path.join(self.log_folder, time.strftime('mission_%Y-%m-%d_%H-%M-%S.csv'))
            with open(path, 'w', newline='') as f:
                w = csv.DictWriter(f, mission.records[0].keys())
                w.writeheader()
                w.writerows(mission.records)
            self.get_logger().info(f'Step times saved to {path}')
        except OSError as e:
            self.get_logger().warn(f'Could not save the step times: {e}')

    def destroy_node(self):
        self.stop_program.set()
        self.thread.join(timeout=3.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    # One thread for ROS is enough: the mission has its own and only waits for results.
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
