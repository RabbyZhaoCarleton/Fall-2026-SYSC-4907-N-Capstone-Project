"""gcs_web_server: serves the ground control station web page.

What it does
------------
* Serves the files in maze_gcs/web (index.html, the JavaScript and CSS) over
  plain HTTP, by default on port 8080. Open http://<this computer>:8080 in a
  browser.
* Serves /config.json: the contents of config/gcs.yaml, converted to JSON. The
  page reads it at start-up to learn every topic name, the robot's geometry,
  the battery limits and so on. That way the team edits topic names in one
  YAML file and never in the JavaScript.

What it does NOT do
-------------------
It never touches ROS topics itself. The page talks to ROS 2 directly through
rosbridge_server (a WebSocket on port 9090), which gcs.launch.py starts next
to this node. This node is a ROS 2 node only so that it starts, stops and
takes parameters like every other part of the system.

Parameters
----------
port (int, 8080)           HTTP port.
config_file (str)          YAML file to serve as /config.json
                           (default: <share>/maze_gcs/config/gcs.yaml).
web_root (str)             Folder with the page (default: <share>/maze_gcs/web).
rosbridge_port (int, 9090) Copied into /config.json so the page knows where
                           rosbridge listens.
"""

import functools
import json
import os
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node


class _Handler(SimpleHTTPRequestHandler):
    """Static file handler plus one dynamic route, /config.json."""

    # Set per server instance through functools.partial in GcsWebServer.
    config_provider = None

    def do_GET(self):  # noqa: N802 (name required by http.server)
        if self.path.split('?')[0] == '/config.json':
            body = json.dumps(self.config_provider()).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        super().do_GET()

    def end_headers(self):
        # The page is small; always send the latest version (no stale JS after
        # a git pull).
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def guess_type(self, path):
        # Make sure ES modules load as JavaScript on every system.
        if str(path).endswith('.js'):
            return 'text/javascript'
        return super().guess_type(path)

    def log_message(self, fmt, *args):
        # Keep the terminal quiet: one line per request is noise here.
        pass


class GcsWebServer(Node):
    def __init__(self):
        super().__init__('gcs_web_server')
        share = get_package_share_directory('maze_gcs')
        self.declare_parameter('port', 8080)
        self.declare_parameter('config_file', os.path.join(share, 'config', 'gcs.yaml'))
        self.declare_parameter('web_root', os.path.join(share, 'web'))
        self.declare_parameter('rosbridge_port', 9090)

        self._port = self.get_parameter('port').value
        self._config_file = self.get_parameter('config_file').value
        web_root = self.get_parameter('web_root').value

        # The config is re-read on every request, so editing gcs.yaml and
        # reloading the page is enough (with colcon build --symlink-install).
        handler = functools.partial(_Handler, directory=web_root)
        _Handler.config_provider = self._load_config

        self._server = ThreadingHTTPServer(('0.0.0.0', self._port), handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f'GCS GUI at http://localhost:{self._port}  (web root {web_root}, '
            f'config {self._config_file})')

    def _load_config(self):
        """gcs.yaml as a dict, plus a few values the page needs from ROS."""
        try:
            with open(self._config_file, 'r', encoding='utf-8') as f:
                cfg = yaml.safe_load(f) or {}
        except (OSError, yaml.YAMLError) as e:
            self.get_logger().error(f'Cannot read {self._config_file}: {e}')
            cfg = {}
        cfg.setdefault('connection', {})
        cfg['connection'].setdefault(
            'rosbridge_port', self.get_parameter('rosbridge_port').value)
        cfg['served_by_ros'] = True
        return cfg

    def destroy_node(self):
        self._server.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GcsWebServer()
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
