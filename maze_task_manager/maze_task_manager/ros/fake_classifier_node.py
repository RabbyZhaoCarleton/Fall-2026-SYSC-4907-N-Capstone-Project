"""fake_classifier: stands in for maze_vision's object_classifier in simulation.

Publishes /gcs/classification in the same format, for the objects of a scenario file that
are within view of the simulated robot. The objects in the file are in map coordinates.
"""

import json
import math
import random

import rclpy
import tf2_ros
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String


class FakeClassifier(Node):
    def __init__(self):
        super().__init__('fake_classifier')
        p = self.declare_parameter
        with open(p('scenario_file', '').value) as f:
            self.scenario = yaml.safe_load(f)
        self.base_frame = p('base_frame', 'base_link').value
        self.view = p('view_distance', 0.6).value
        self.noise = p('noise', 0.005).value
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.pub = self.create_publisher(String, '/gcs/classification', 10)
        self.create_timer(0.1, self.tick)

    def tick(self):
        try:
            t = self.buffer.lookup_transform('map', self.base_frame, Time()).transform
        except tf2_ros.TransformException:
            return
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        objects = []
        for o in self.scenario['objects']:
            dx, dy = o['x'] - t.translation.x, o['y'] - t.translation.y
            if math.hypot(dx, dy) > self.view:
                continue
            x = math.cos(yaw) * dx + math.sin(yaw) * dy + random.gauss(0, self.noise)
            y = -math.sin(yaw) * dx + math.cos(yaw) * dy + random.gauss(0, self.noise)
            objects.append({'object_class': o['class'],
                            'exit_id': self.scenario['classes'][o['class']],
                            'confirmed': True, 'consistent_frames': 5, 'confidence': 0.95,
                            'x': round(x, 3), 'y': round(y, 3)})
        if objects:
            now = self.get_clock().now().nanoseconds * 1e-9
            self.pub.publish(String(data=json.dumps(
                {**objects[0], 'stamp': now, 'frame_id': self.base_frame, 'objects': objects})))


def main(args=None):
    rclpy.init(args=args)
    node = FakeClassifier()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
