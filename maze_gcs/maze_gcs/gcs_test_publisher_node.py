"""gcs_test_publisher: fakes the robot data the GUI needs but nothing publishes yet.

Why it exists
-------------
Some of what the GUI shows has no publisher yet:

* per-wheel speeds: the ESP32 bridge (motor_comms/PiLogic.py) publishes
  /odom only, not /joint_states;
* the battery: nothing reads the LiPo voltage yet;
* the camera and the GCS classifier: not written yet.

This node publishes stand-ins for those, in the exact message types the real
nodes should use, so every tab of the GUI can be tested against real ROS 2
topics (through rosbridge) today. Turn each part off once the real node exists.

It can also stand in for the whole robot base (publish_odom:=true): it then
integrates /cmd_vel into /odom and the odom -> base_link transform, so the
GUI's manual-drive joystick visibly moves the robot on the map with nothing
else running.

Topics
------
sub  /cmd_vel                          geometry_msgs/Twist     what the robot is told to do
pub  /joint_states                     sensor_msgs/JointState  4 wheel speeds (rad/s), from /cmd_vel
pub  /battery_state                    sensor_msgs/BatteryState  3S LiPo, slowly draining
pub  /imu                              sensor_msgs/Imu         (publish_imu) heading + accel from the motion
pub  /odom, TF odom->base_link         (publish_odom) the fake robot's pose
pub  /camera/image_raw/compressed      sensor_msgs/CompressedImage (publish_camera, needs OpenCV)
pub  /gcs/classification               std_msgs/String (JSON)  (publish_camera) fake classifier result

Wheel model
-----------
Commanded wheel speeds come from mecanum inverse kinematics (the same formula
the ESP32 uses, see maze_gcs/kinematics.py). Each wheel then follows its
command with a first-order lag (time constant `wheel_tau`) plus a little
noise, so the GUI's "commanded vs measured" plots look like a real PID loop.
"""

import json
import math
import random

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, CompressedImage, Imu, JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from maze_gcs.kinematics import MecanumGeometry, body_to_wheels, wheels_to_body

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class GcsTestPublisher(Node):
    def __init__(self):
        super().__init__('gcs_test_publisher')
        p = self.declare_parameter
        p('rate_hz', 20.0)
        p('publish_joint_states', True)
        p('publish_battery', True)
        p('publish_imu', False)        # the simulation and the real IMU publish /imu already
        p('publish_odom', False)       # true = pretend to be the robot base
        p('publish_camera', False)
        p('wheel_radius', 0.040)
        p('lx', 0.075)
        p('ly', 0.10)
        p('wheel_tau', 0.15)           # s, how quickly a wheel reaches its command
        p('wheel_noise', 0.05)         # rad/s, measurement noise
        p('battery_start_v', 12.5)
        p('battery_drain_v_per_min', 0.05)
        for w in WHEELS:
            p(f'joint_names.{w}', f'{w}_wheel_joint')

        g = self.get_parameter
        self.geom = MecanumGeometry(g('wheel_radius').value, g('lx').value, g('ly').value)
        self.joint_names = [g(f'joint_names.{w}').value for w in WHEELS]
        self.dt = 1.0 / g('rate_hz').value

        self.cmd = Twist()
        self.wheel_meas = [0.0] * 4       # rad/s
        self.wheel_angle = [0.0] * 4      # rad, joint positions
        self.x = self.y = self.th = 0.0   # fake base pose (publish_odom)
        self.prev_v = (0.0, 0.0)          # for the fake accelerometer
        self.battery_v = g('battery_start_v').value
        self.t = 0.0

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.cam_pub = self.create_publisher(CompressedImage, '/camera/image_raw/compressed', 2)
        self.cls_pub = self.create_publisher(String, '/gcs/classification', 2)
        self.tf_pub = TransformBroadcaster(self)

        self.create_timer(self.dt, self._tick)
        self.create_timer(1.0, self._tick_battery)
        self._cv2 = None
        if g('publish_camera').value:
            try:
                import cv2  # noqa: F401
                import numpy  # noqa: F401
                self._cv2 = cv2
                self.create_timer(0.2, self._tick_camera)
            except ImportError:
                self.get_logger().warn('publish_camera needs OpenCV (python3-opencv); camera off')
        self.get_logger().info('GCS test publisher running (fake wheels/battery/...)')

    # ------------------------------------------------------------------ inputs
    def _on_cmd(self, msg: Twist):
        self.cmd = msg

    # ------------------------------------------------------------------ wheels, IMU, odom
    def _tick(self):
        self.t += self.dt
        now = self.get_clock().now().to_msg()

        # 1. commanded wheel speeds from the body velocity (inverse kinematics)
        target = body_to_wheels(self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z, self.geom)
        # 2. each wheel lags behind its command like a PID-controlled motor would
        alpha = min(1.0, self.dt / max(1e-3, self.get_parameter('wheel_tau').value))
        noise = self.get_parameter('wheel_noise').value
        for i in range(4):
            self.wheel_meas[i] += alpha * (target[i] - self.wheel_meas[i])
            self.wheel_angle[i] += self.wheel_meas[i] * self.dt
        measured = [w + random.gauss(0.0, noise) if abs(w) > 1e-3 else 0.0
                    for w in self.wheel_meas]

        if self.get_parameter('publish_joint_states').value:
            js = JointState()
            js.header.stamp = now
            js.name = list(self.joint_names)
            js.position = list(self.wheel_angle)
            js.velocity = measured
            self.js_pub.publish(js)

        # 3. what the base actually does (forward kinematics of the measured wheels)
        vx, vy, wz = wheels_to_body(self.wheel_meas, self.geom)
        self.th += wz * self.dt
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (vx * c - vy * s) * self.dt
        self.y += (vx * s + vy * c) * self.dt
        q = (0.0, 0.0, math.sin(self.th / 2), math.cos(self.th / 2))

        if self.get_parameter('publish_odom').value:
            od = Odometry()
            od.header.stamp = now
            od.header.frame_id = 'odom'
            od.child_frame_id = 'base_link'
            od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
            (od.pose.pose.orientation.x, od.pose.pose.orientation.y,
             od.pose.pose.orientation.z, od.pose.pose.orientation.w) = q
            od.twist.twist.linear.x, od.twist.twist.linear.y = vx, vy
            od.twist.twist.angular.z = wz
            self.odom_pub.publish(od)
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = 'base_link'
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = q
            self.tf_pub.sendTransform(tf)

        if self.get_parameter('publish_imu').value:
            ax = (vx - self.prev_v[0]) / self.dt - vy * wz   # body-frame acceleration
            ay = (vy - self.prev_v[1]) / self.dt + vx * wz
            imu = Imu()
            imu.header.stamp = now
            imu.header.frame_id = 'imu_link'
            (imu.orientation.x, imu.orientation.y,
             imu.orientation.z, imu.orientation.w) = q
            imu.angular_velocity.z = wz + random.gauss(0, 0.01)
            imu.linear_acceleration.x = ax + random.gauss(0, 0.05)
            imu.linear_acceleration.y = ay + random.gauss(0, 0.05)
            imu.linear_acceleration.z = 9.81 + random.gauss(0, 0.05)
            self.imu_pub.publish(imu)
        self.prev_v = (vx, vy)

    # ------------------------------------------------------------------ battery
    def _tick_battery(self):
        if not self.get_parameter('publish_battery').value:
            return
        moving = any(abs(w) > 0.1 for w in self.wheel_meas)
        drain = self.get_parameter('battery_drain_v_per_min').value / 60.0
        self.battery_v -= drain * (2.0 if moving else 1.0)
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = self.battery_v + random.gauss(0, 0.01)
        b.current = -(1.2 + (2.5 if moving else 0.0))          # A, negative = discharging
        b.percentage = max(0.0, min(1.0, (self.battery_v - 9.9) / (12.6 - 9.9)))
        b.capacity = b.design_capacity = 5.2
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        b.present = True
        b.cell_voltage = [b.voltage / 3.0] * 3
        self.bat_pub.publish(b)

    # ------------------------------------------------------------------ camera + classifier
    def _tick_camera(self):
        import numpy as np
        cv2 = self._cv2
        h, w = 240, 320
        img = np.full((h, w, 3), (150, 160, 165), np.uint8)              # grey floor
        cv2.rectangle(img, (0, 0), (w, 60), (220, 225, 230), -1)          # wall
        cx = int(w / 2 + 40 * math.sin(self.t * 0.7))
        cy = int(h * 0.62)
        cv2.rectangle(img, (cx - 30, cy - 30), (cx + 30, cy + 30), (40, 40, 210), -1)  # red cube (BGR)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.format = 'jpeg'
        msg.data = jpg.tobytes()
        self.cam_pub.publish(msg)
        result = {
            'object_class': 'red_cube', 'exit_id': 'exit_A', 'confidence': 0.93,
            'consistent_frames': 5, 'image_width': w, 'image_height': h,
            'bbox': [cx - 30, cy - 30, 60, 60],
            'contour': [[cx - 30, cy - 30], [cx + 30, cy - 30], [cx + 30, cy + 30], [cx - 30, cy + 30]],
            'shape': 'square', 'color': 'red', 'size_cm': 5.0,
        }
        self.cls_pub.publish(String(data=json.dumps(result)))


def main(args=None):
    rclpy.init(args=args)
    node = GcsTestPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
