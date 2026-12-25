"""esp32_bridge: the ROS 2 side of the ESP32 firmware (arduino/robot_firmware).

Subscribes
    cmd_vel            geometry_msgs/TwistStamped   from Nav2 through collision_recovery
                                                    (cmd_vel_stamped:=false: plain Twist)
Publishes
    odom               nav_msgs/Odometry            wheel odometry, 50 Hz -> EKF (maze_navigation)
    joint_states       sensor_msgs/JointState       wheel angles and speeds -> robot model, GUI
    battery_state      sensor_msgs/BatteryState     only once the voltage divider is wired
    estop              std_msgs/Bool                emergency stop switch (latched)
    imu                sensor_msgs/Imu              BNO055, 100 Hz -> EKF, collision_recovery
    ~/imu_calibration  std_msgs/String              e.g. "gyro 3 accel 1", 3 = good (latched)
    ~/status           std_msgs/String              "OK" or the active faults (latched)
Offers
    ~/save_imu_calibration  std_srvs/Trigger        stores the IMU's calibration on the Pi
    ~/clear_faults     std_srvs/Trigger             after fixing a reversed encoder

The odom -> base_footprint transform comes from the EKF, which also uses the IMU. Set
publish_tf:=true only when no EKF runs: two sources for one transform make the robot
jump back and forth.

The bridge does not repeat commands. If whatever drives the robot goes silent, the
ESP32 stops the wheels by itself after 0.5 s.
"""

import math
import os
import re
import threading

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from . import protocol
from .link import BAUD, SerialLink
from .odometry import ClockSync, MecanumOdometry

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WHEEL_JOINTS = ['front_left_wheel_joint', 'front_right_wheel_joint',
                'rear_left_wheel_joint', 'rear_right_wheel_joint']   # as in the robot model


class Esp32Bridge(Node):

    def __init__(self):
        super().__init__('esp32_bridge')
        p = self.declare_parameter
        self.port = p('port', '/dev/esp32').value
        self.baud = p('baud', BAUD).value
        stamped = p('cmd_vel_stamped', True).value
        self.publish_tf = p('publish_tf', False).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        # chassis
        radius = p('wheel_radius', 0.040).value
        half_sum = (p('wheelbase', 0.110).value + p('track', 0.193).value) / 2.0
        cpr = p('counts_per_rev', 1100.0).value
        # settings only the firmware uses
        signs = list(p('encoder_signs', [1, 1, 1, 1]).value)
        self.settings = protocol.settings(
            radius, half_sum, cpr, p('full_speed', 15.0).value,
            p('kp', 0.03).value, p('ki', 0.15).value,
            p('max_linear_accel', 1.0).value, p('max_angular_accel', 6.0).value, signs)
        # How far to trust the wheel speeds (standard deviations), used by the EKF.
        # Sideways slips more on mecanum rollers, turning most of all.
        self.sd_vx = p('stddev_vx', 0.02).value
        self.sd_vy = p('stddev_vy', 0.04).value
        self.sd_wz = p('stddev_wz', 0.10).value
        self.cells = p('battery_cells', 3).value
        # IMU
        self.imu_frame = p('imu_frame', 'imu_link').value
        self.calibration_file = os.path.expanduser(
            p('imu_calibration_file', '~/.ros/imu_calibration.txt').value)
        sd = [p(f'stddev_imu_{k}', v).value ** 2 for k, v in
              (('orientation', 0.05), ('gyro', 0.005), ('accel', 0.05))]
        # 3x3 covariances with the same value on the diagonal
        self.imu_covariances = [[v if i % 4 == 0 else 0.0 for i in range(9)] for v in sd]
        self.imu_calib = None
        self.calibration_reply = None
        self.calibration_arrived = threading.Event()

        self.odometry = MecanumOdometry(radius, half_sum, cpr)
        self.clock_sync = ClockSync()
        self.link = None
        self.flags = None
        self.configured = False

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.battery_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.estop_pub = self.create_publisher(Bool, 'estop', LATCHED)
        self.status_pub = self.create_publisher(String, '~/status', LATCHED)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.imu_calib_pub = self.create_publisher(String, '~/imu_calibration', LATCHED)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        if stamped:
            self.create_subscription(TwistStamped, 'cmd_vel', lambda m: self.on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_service(Trigger, '~/clear_faults', self.on_clear_faults)
        self.create_service(Trigger, '~/save_imu_calibration', self.on_save_calibration)
        self.set_status('DISCONNECTED')

        # What to do with each message from the ESP32. A new sensor on the ESP32
        # only needs one more entry here.
        self.handlers = {'E': self.on_encoders, 'S': self.on_status, 'H': self.on_hello,
                         'A': self.on_ack, 'I': self.on_imu, 'K': self.on_calibration, 'T': lambda f, now: None}
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

    # -------------------------------------------------------------- connection
    def read_loop(self):
        """Own thread: connect, read, and connect again if the cable comes out."""
        warned = False
        while not self.stopping.is_set():
            try:
                self.link = SerialLink(self.port, self.baud)
            except (serial.SerialException, OSError) as e:
                if not warned:
                    self.get_logger().error(f'Cannot open {self.port}: {e}. Trying again '
                                            'every second (see the port section of the guide).')
                    warned = True
                self.stopping.wait(1.0)
                continue
            warned = False
            self.get_logger().info(f'Connected to {self.port}')
            self.send_settings()
            last_rx = self.now_s()
            try:
                while not self.stopping.is_set():
                    messages = self.link.receive()
                    now = self.now_s()
                    if messages:
                        last_rx = now
                    elif now - last_rx > 2.0:
                        self.get_logger().warn(
                            f'Connected to {self.port} but nothing arrives. Is this the ESP32, '
                            'and is robot_firmware on it?', throttle_duration_sec=10.0)
                        self.set_status('NO DATA')
                    for kind, fields in messages:
                        self.dispatch(kind, fields, now)
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Lost the connection to the ESP32: {e}')
            self.link.close()
            self.link, self.flags, self.configured = None, None, False
            if not self.stopping.is_set():
                self.set_status('DISCONNECTED')
                self.stopping.wait(1.0)

    def send_settings(self):
        self.send(self.settings)
        try:
            with open(self.calibration_file) as f:
                calibration = f.read().strip()
        except OSError:
            return                      # none saved yet
        if re.fullmatch('[0-9A-F]{44}', calibration):
            self.send(f'L,{calibration}')
        else:
            self.get_logger().error(f'{self.calibration_file} is damaged; not used.')

    def dispatch(self, kind, fields, now):
        handler = self.handlers.get(kind)
        if handler is None:
            return
        try:
            handler(fields, now)
        except (ValueError, IndexError) as e:
            self.get_logger().warn(f'Could not use the {kind} message {fields}: {e}',
                                   throttle_duration_sec=5.0)

    def send(self, body):
        link = self.link
        if link is None:
            return False
        try:
            link.send(body)
            return True
        except (serial.SerialException, OSError):
            return False        # read_loop notices too, and reconnects

    # -------------------------------------------------------------- from ROS
    def on_cmd(self, twist):
        v = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(x) for x in v):
            self.get_logger().error(f'Ignoring velocity command {v}', throttle_duration_sec=2.0)
            return
        self.send(protocol.velocity(*v))

    def on_clear_faults(self, request, response):
        response.success = self.send('C')
        response.message = 'Sent.' if response.success else 'The ESP32 is not connected.'
        return response

    # -------------------------------------------------------------- from the ESP32
    def on_hello(self, fields, now):
        """The ESP32 (re)started or never got its settings: send them."""
        self.send_settings()

    def on_ack(self, fields, now):
        if fields[0] == 'G' and not self.configured:
            self.configured = True
            self.get_logger().info('The ESP32 accepted the settings.')
        elif fields[0] == 'L':
            self.get_logger().info(f'IMU calibration loaded from {self.calibration_file}')

    def stamp(self, ms, now):
        return Time(nanoseconds=int(self.clock_sync.to_local(ms, now) * 1e9)).to_msg()

    def on_encoders(self, fields, now):
        ms, *counts = (int(f) for f in fields)
        if len(counts) != 4:
            raise ValueError
        stamp = self.stamp(ms, now)
        od = self.odometry
        if not od.update(ms, counts):
            return

        js = JointState()
        js.header.stamp = stamp
        js.name = WHEEL_JOINTS
        js.position = list(od.wheel_angle)
        js.velocity = list(od.wheel_speed)
        self.joint_pub.publish(js)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = od.x, od.y
        msg.pose.pose.orientation.z = math.sin(od.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(od.yaw / 2.0)
        msg.twist.twist.linear.x = od.vx
        msg.twist.twist.linear.y = od.vy
        msg.twist.twist.angular.z = od.wz
        # 6x6 covariances, diagonal: x, y, z, roll, pitch, yaw. The large values mark
        # what wheels cannot measure.
        for cov, d in ((msg.pose.covariance, (0.01, 0.01, 1e6, 1e6, 1e6, 0.05)),
                       (msg.twist.covariance, (self.sd_vx**2, self.sd_vy**2, 1e6, 1e6, 1e6,
                                               self.sd_wz**2))):
            for i, value in enumerate(d):
                cov[i * 7] = value
        self.odom_pub.publish(msg)

        if self.tf is not None:
            t = TransformStamped()
            t.header, t.child_frame_id = msg.header, self.base_frame
            t.transform.translation.x, t.transform.translation.y = od.x, od.y
            t.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(t)

    def on_imu(self, fields, now):
        ms, *v = (int(f) for f in fields)
        if len(v) != 11:
            raise ValueError
        msg = Imu()
        msg.header.stamp = self.stamp(ms, now)
        msg.header.frame_id = self.imu_frame
        w, r, o = msg.angular_velocity, msg.linear_acceleration, msg.orientation
        w.x, w.y, w.z = (c / 900.0 for c in v[0:3])         # rad/s
        r.x, r.y, r.z = (c / 100.0 for c in v[3:6])         # m/s^2, gravity included (REP 145)
        o.w, o.x, o.y, o.z = (c / 16384.0 for c in v[6:10])
        (msg.orientation_covariance, msg.angular_velocity_covariance,
         msg.linear_acceleration_covariance) = self.imu_covariances
        self.imu_pub.publish(msg)
        if v[10] != self.imu_calib:
            self.imu_calib = v[10]
            self.imu_calib_pub.publish(
                String(data=f'gyro {v[10] >> 4 & 3} accel {v[10] >> 2 & 3}'))

    def on_calibration(self, fields, now):
        self.calibration_reply = fields[0]
        self.calibration_arrived.set()

    def on_save_calibration(self, request, response):
        """Read the 22 calibration bytes from the IMU and store them on the Pi.

        The BNO055 forgets them when it loses power, so the bridge sends them back to
        it every time it connects.
        """
        response.success = False
        if self.imu_calib is None:
            response.message = 'No IMU data yet.'
            return response
        gyro, accel = self.imu_calib >> 4 & 3, self.imu_calib >> 2 & 3
        if gyro < 3 or accel < 3:
            response.message = f'Not calibrated yet: gyro {gyro}/3, accel {accel}/3.'
            return response
        self.calibration_arrived.clear()
        self.send('K')
        if not self.calibration_arrived.wait(2.0):      # set by the reader thread
            response.message = 'The IMU did not answer.'
            return response
        os.makedirs(os.path.dirname(self.calibration_file) or '.', exist_ok=True)
        with open(self.calibration_file, 'w') as f:
            f.write(self.calibration_reply + '\n')
        response.success = True
        response.message = f'Saved to {self.calibration_file}'
        return response

    def on_status(self, fields, now):
        ms, flags, battery_mv = (int(f) for f in fields)
        if flags != self.flags:
            previous, self.flags = self.flags, flags
            pressed = bool(flags & protocol.FLAG_ESTOP)
            if previous is None or pressed != bool(previous & protocol.FLAG_ESTOP):
                self.estop_pub.publish(Bool(data=pressed))
            names = protocol.flag_names(flags & ~protocol.FLAG_COMMAND_TIMEOUT)
            self.set_status(', '.join(names) or 'OK')
        if battery_mv > 0:
            b = BatteryState()
            b.header.stamp = self.stamp(ms, now)
            b.voltage = battery_mv / 1000.0
            b.current = b.charge = b.capacity = b.temperature = math.nan
            # Rough: a LiPo cell is empty at 3.3 V and full at 4.2 V, not linearly.
            per_cell = b.voltage / self.cells
            b.percentage = min(1.0, max(0.0, (per_cell - 3.3) / (4.2 - 3.3)))
            b.cell_voltage = [per_cell] * self.cells
            b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            b.present = True
            self.battery_pub.publish(b)

    # -------------------------------------------------------------- helpers
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_status(self, text):
        if text == getattr(self, 'status_text', None):
            return
        self.status_text = text
        # Two calls, not one: ROS refuses a log line whose severity changes.
        if text == 'OK':
            self.get_logger().info('ESP32: OK')
        else:
            self.get_logger().warn(f'ESP32: {text}')
        self.status_pub.publish(String(data=text))

    def destroy_node(self):
        self.send(protocol.velocity(0, 0, 0))
        self.stopping.set()
        self.thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
