"""imu_calibrate: walks you through calibrating the BNO055 and saves the result.

    ros2 launch esp32_bridge bridge.launch.py       # in another terminal
    ros2 run sensor_bringup imu_calibrate

The chip calibrates itself while you move it; this shows how far it is (0 to 3) and
then tells the bridge to store the values on the Pi. The bridge loads them again every
time it connects, so this is needed once, and again if the board is mounted differently.
"""

import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

STEPS = """
IMU calibration. The magnetometer is off, so only two things are needed:

  gyro    Put the robot (or the bare board) down and leave it completely still.
  accel   Then place it in 6 different positions, about 3 seconds each, without
          moving it during those 3 seconds: flat, upside down, on each of its 4 sides.
          In-between angles (45 degrees) help if it stays below 3.

Press Ctrl+C to stop without saving.
"""


def main():
    rclpy.init()
    node = rclpy.create_node('imu_calibrate')
    state = {'text': None}
    node.create_subscription(
        String, '/esp32_bridge/imu_calibration', lambda m: state.update(text=m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    save = node.create_client(Trigger, '/esp32_bridge/save_imu_calibration')
    print(STEPS)
    shown, started = None, time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if state['text'] is None:
                if time.monotonic() - started > 5.0:
                    print('No IMU data. Is the bridge running, and does /esp32_bridge/status '
                          'say OK?')
                    started = time.monotonic()
                continue
            if state['text'] != shown:
                shown = state['text']
                print(f'  {shown}   (3 = good)', flush=True)
            if shown == 'gyro 3 accel 3':
                if not save.wait_for_service(timeout_sec=5.0):
                    print('The bridge does not offer save_imu_calibration.')
                    return 1
                future = save.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
                result = future.result()
                print(result.message if result else 'The bridge did not answer.')
                return 0 if result and result.success else 1
    except KeyboardInterrupt:
        print('\nNothing saved.')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
