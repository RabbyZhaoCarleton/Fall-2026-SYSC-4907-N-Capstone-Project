"""fake_camera: publishes drawn pictures of the objects, to try the classifier without a robot.

Same topics as camera_ros on the Pi. Parameters: scene_file (a YAML list of objects like
SCENE below, positions in the robot's base frame), background (cardboard, paper, lab),
brightness, warmth.
"""

import math

import cv2
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage

from .geometry import Camera
from .synthetic import render

SCENE = """
- {kind: cube, color: red, x: 0.42, y: 0.10, yaw: 0.4, size: 0.045}
- {kind: cylinder, color: blue, x: 0.40, y: 0.0, size: 0.045}
- {kind: prism, color: green, x: 0.42, y: -0.10, yaw: 0.3, size: 0.05}
"""


class FakeCamera(Node):
    def __init__(self):
        super().__init__('fake_camera')
        p = self.declare_parameter
        path = p('scene_file', '').value
        text = SCENE
        if path:
            with open(path) as f:
                text = f.read()
        self.scene = yaml.safe_load(text) or []
        self.look = {'background': p('background', 'cardboard').value,
                     'brightness': p('brightness', 1.0).value, 'warmth': p('warmth', 0.0).value}
        # the same defaults as object_classifier
        self.camera = Camera.from_fov(640, 480, p('horizontal_fov_deg', 66.0).value,
                                      x=p('camera_x', 0.10).value, z=p('camera_z', 0.15).value,
                                      pitch=math.radians(p('camera_pitch_deg', 25.0).value))
        self.image_pub = self.create_publisher(CompressedImage, '/camera/image_raw/compressed', 1)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 1)
        self.count = 0
        self.create_timer(1.0 / p('rate', 10.0).value, self.tick)

    def tick(self):
        c, self.count = self.camera, self.count + 1
        stamp = self.get_clock().now().to_msg()
        image = render(c, self.scene, seed=self.count, **self.look)     # new noise every frame
        msg = CompressedImage(format='jpeg')
        msg.header.stamp, msg.header.frame_id = stamp, 'camera_link'
        msg.data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        info = CameraInfo(width=c.width, height=c.height, distortion_model='plumb_bob')
        info.header = msg.header
        info.k = [c.fx, 0.0, c.cx, 0.0, c.fy, c.cy, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        self.image_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
