import json
import math
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
import tf2_ros


class IndoorUINode(Node):
    """Offline Indoor Mower Web UI (no GPS) showing live coverage map, %, and controls."""

    def __init__(self):
        super().__init__('indoor_ui_node')
        self.declare_parameter('port', 8086)
        self.declare_parameter('base_frame', 'base_link')

        self._port = int(self.get_parameter('port').value)
        self._base_frame = str(self.get_parameter('base_frame').value)

        self._lock = threading.Lock()
        self._status: dict = {
            'state': 'WAIT_READY',
            'coverage_percent': 0.0,
            'mowed_cells': 0,
            'reachable_cells': 0,
            'mowed_area_m2': 0.0,
            'reachable_area_m2': 0.0,
            'total_distance_m': 0.0,
            'blade': False,
        }
        self._grid: dict | None = None
        self._plan: list[list[float]] = []

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, '/coverage_status', self._status_cb, 10)
        self.create_subscription(OccupancyGrid, '/coverage_grid', self._grid_cb, latched_qos)
        self.create_subscription(Path, '/coverage_plan', self._plan_cb, latched_qos)

        self._recover_pub = self.create_publisher(Empty, '/re_cover_unmowed', 10)
        self._stop_pub = self.create_publisher(Empty, '/stop_mowing', 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        web_dir = os.path.join(get_package_share_directory('mower_nav'), 'web')
        html_path = os.path.join(web_dir, 'indoor.html')
        with open(html_path, 'r', encoding='utf-8') as f:
            html_bytes = f.read().encode('utf-8')

        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def _send(self, code: int, body: bytes, ctype: str):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ('/', '/index.html', '/indoor.html'):
                    self._send(200, html_bytes, 'text/html; charset=utf-8')
                    return
                if self.path.startswith('/api/state'):
                    robot = node._get_robot_pose()
                    with node._lock:
                        payload = {
                            'status': node._status,
                            'robot': robot,
                            'grid': node._grid,
                            'plan': node._plan,
                        }
                    self._send(200, json.dumps(payload).encode('utf-8'), 'application/json')
                    return
                self._send(404, b'Not found', 'text/plain')

            def do_POST(self):
                if self.path == '/api/recover':
                    node._recover_pub.publish(Empty())
                    self._send(200, b'{"ok":true}', 'application/json')
                    return
                if self.path == '/api/stop':
                    node._stop_pub.publish(Empty())
                    self._send(200, b'{"ok":true}', 'application/json')
                    return
                self._send(404, b'Not found', 'text/plain')

        self._server = ThreadingHTTPServer(('0.0.0.0', self._port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Indoor Mower Web UI running at http://localhost:{self._port}')

    def _status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._status = data
        except json.JSONDecodeError:
            pass

    def _grid_cb(self, msg: OccupancyGrid):
        with self._lock:
            self._grid = {
                'res': round(msg.info.resolution, 4),
                'ox': round(msg.info.origin.position.x, 3),
                'oy': round(msg.info.origin.position.y, 3),
                'w': msg.info.width,
                'h': msg.info.height,
                'data': list(msg.data),
            }

    def _plan_cb(self, msg: Path):
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]
        with self._lock:
            self._plan = pts

    def _get_robot_pose(self):
        try:
            tf = self._tf_buffer.lookup_transform('map', self._base_frame, rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return [
                round(tf.transform.translation.x, 3),
                round(tf.transform.translation.y, 3),
                round(yaw, 3),
            ]
        except tf2_ros.TransformException:
            return None


def main(args=None):
    rclpy.init(args=args)
    node = IndoorUINode()
    try:
        rclpy.spin(node)
    finally:
        node._server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
