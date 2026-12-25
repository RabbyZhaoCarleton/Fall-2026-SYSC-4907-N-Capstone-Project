"""object_classifier: classifies the objects in the camera stream. Runs on the GCS laptop.

Subscribes
    /camera/image_raw/compressed   sensor_msgs/CompressedImage   from camera_ros on the Pi
    /camera/camera_info            sensor_msgs/CameraInfo        calibration, if published
Publishes
    /gcs/classification            std_msgs/String (JSON), one per frame that shows an object
                                   -> GUI camera tab, task_manager

The JSON describes the target (the nearest object) at the top level, in the format the GUI
expects, and every visible object in "objects". "confirmed" is true once the class was the
same in 5 consecutive frames; only then may anything act on it. x and y are where the object
stands on the floor, in metres in the robot's base frame, at the time in "stamp".
"""

import json
import math
import os

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import String

from .classifier import Classifier, Settings
from .geometry import Camera
from .tracker import Tracker


def default_objects_file():
    return os.path.join(get_package_share_directory('maze_vision'), 'config', 'objects.yaml')


class ObjectClassifier(Node):
    def __init__(self):
        super().__init__('object_classifier')
        p = self.declare_parameter
        path = p('objects_file', '').value or default_objects_file()
        with open(path) as f:
            settings = Settings.from_dict(yaml.safe_load(f))
        self.classifier = Classifier(settings)
        self.needed = p('consecutive_frames', 5).value
        self.tracker = Tracker(self.needed, p('timeout', 3.0).value)
        self.hfov = p('horizontal_fov_deg', 66.0).value     # Camera Module 3, standard lens
        self.mount = {'x': p('camera_x', 0.10).value, 'y': p('camera_y', 0.0).value,
                      'z': p('camera_z', 0.15).value,
                      'pitch': math.radians(p('camera_pitch_deg', 25.0).value)}
        self.base_frame = p('base_frame', 'base_footprint').value
        self.info = None

        self.pub = self.create_publisher(String, '/gcs/classification', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 1)
        # Best effort and only the newest frame: over Wi-Fi, an old picture is worthless.
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                 self.on_image, newest)
        self.get_logger().info(f'Classes from {path}: ' + ', '.join(
            f'{c.name} -> {c.exit_id}' for c in settings.classes))

    def on_info(self, msg):
        if msg.k[0] > 0:        # all zeros: camera not calibrated
            self.info = msg

    def camera(self, width, height):
        if self.info is not None:
            k = self.info.k
            return Camera(self.info.width, self.info.height, k[0], k[4], k[2], k[5],
                          **self.mount).scaled(width, height)
        return Camera.from_fov(width, height, self.hfov, **self.mount)

    def on_image(self, msg):
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warn('Received a damaged picture.', throttle_duration_sec=5.0)
            return
        h, w = image.shape[:2]
        self.classifier.camera = self.camera(w, h)
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        detections = self.classifier.detect(image)
        for d in detections:
            if d.reason:
                self.get_logger().info(f'Ignoring an object: {d.reason}',
                                       throttle_duration_sec=2.0)
        tracks = self.tracker.update(detections, w, now)
        target = self.tracker.target()
        if target is None:
            return
        out = self.describe(target)
        out.update(image_width=w, image_height=h, stamp=stamp, frame_id=self.base_frame,
                   needs_new_view=self.tracker.timed_out(now),
                   objects=[self.describe(t, outline=False) for t in tracks if t.missed == 0])
        self.pub.publish(String(data=json.dumps(out)))

    def describe(self, track, outline=True):
        d = track.detection
        out = {'object_class': d.object_class, 'exit_id': d.exit_id, 'color': d.color,
               'shape': d.shape, 'confirmed': track.confirmed,
               'consistent_frames': min(track.count, self.needed),
               'confidence': round(track.confidence(self.needed), 2), 'bbox': list(d.bbox)}
        for key, value, digits in (('size_cm', d.size_cm, 1), ('x', d.x, 3), ('y', d.y, 3)):
            if math.isfinite(value):        # JSON has no NaN
                out[key] = round(value, digits)
        if outline:
            out['contour'] = d.contour
        return out


def main(args=None):
    rclpy.init(args=args)
    node = ObjectClassifier()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
