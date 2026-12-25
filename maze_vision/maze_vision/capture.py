"""capture: save labelled pictures from the camera, for color_range and evaluate.

    ros2 run maze_vision capture red_cube --count 50        -> ~/maze_images/red_cube/*.jpg
    ros2 run maze_vision capture none --count 50            no object in view

Move the object, the robot or the light between pictures (--every sets the pause).
"""

import argparse
import os
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('label', help='class name from objects.yaml, or none')
    ap.add_argument('--count', type=int, default=50)
    ap.add_argument('--every', type=float, default=1.0, help='seconds between pictures')
    ap.add_argument('--folder', default='~/maze_images')
    a = ap.parse_args()
    folder = os.path.join(os.path.expanduser(a.folder), a.label)
    os.makedirs(folder, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('capture')
    latest = []
    node.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                             lambda m: latest.__setitem__(slice(None), [m]),
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    saved, due = 0, time.monotonic()
    try:
        while saved < a.count:
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest and time.monotonic() >= due:
                with open(os.path.join(folder, f'{time.time():.2f}.jpg'), 'wb') as f:
                    f.write(bytes(latest.pop().data))
                saved, due = saved + 1, time.monotonic() + a.every
                print(f'\r{saved}/{a.count}', end='', flush=True)
    except KeyboardInterrupt:
        pass
    print(f'\n{saved} pictures in {folder}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
