from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import threading
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker
import tf2_ros

from mower_nav.geo_utils import enu_to_latlon


class MapUiNode(Node):
    """Serves an interactive Google Maps polygon-marking Web UI on http://localhost:8085."""

    def __init__(self):
        super().__init__('map_ui_node')
        self.declare_parameter('port', 8085)
        self.declare_parameter('origin_lat', 10.0)
        self.declare_parameter('origin_lon', 76.0)
        self.declare_parameter('log_dir', os.path.expanduser('~/mower_ws/mowing_logs'))

        self._port = int(self.get_parameter('port').value)
        self._origin_lat = float(self.get_parameter('origin_lat').value)
        self._origin_lon = float(self.get_parameter('origin_lon').value)

        self._mission_pub = self.create_publisher(String, '/start_geojson_mission', 10)
        self._stop_pub = self.create_publisher(Empty, '/stop_mowing', 10)

        self._status = {'state': 'WAIT_MISSION', 'coverage_percent': 0.0, 'total_distance_m': 0.0}
        self._trail_xy: list[tuple[float, float]] = []
        self._lock = threading.Lock()

        self.create_subscription(String, '/coverage_status', self._status_cb, 10)
        self.create_subscription(Marker, '/mowing_trail', self._trail_cb, 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        pkg_share = get_package_share_directory('mower_nav')
        self._html_path = os.path.join(pkg_share, 'web', 'index.html')

        self._server = self._start_http_server()
        self.get_logger().info(f'Google Maps Mower UI running at http://localhost:{self._port}')

    def _status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._status = data
        except ValueError:
            pass

    def _trail_cb(self, msg: Marker):
        pts = [(p.x, p.y) for p in msg.points[::2]]  # Downsample slightly for fast browser rendering
        with self._lock:
            self._trail_xy = pts

    def _get_robot_latlon(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self._lock:
                olat, olon = self._origin_lat, self._origin_lon
            lat, lon = enu_to_latlon(tf.transform.translation.x, tf.transform.translation.y, olat, olon)
            return (lat, lon, yaw)
        except tf2_ros.TransformException:
            return None

    def get_ui_status_json(self) -> dict:
        with self._lock:
            status = dict(self._status)
            olat, olon = self._origin_lat, self._origin_lon
            trail_ll = [enu_to_latlon(x, y, olat, olon) for x, y in self._trail_xy]
        robot_ll = self._get_robot_latlon()
        return {
            'status': status,
            'origin': [olat, olon],
            'robot': list(robot_ll) if robot_ll else None,
            'trail': trail_ll,
        }

    def start_mission(self, payload: dict):
        olat = float(payload.get('origin_lat', self._origin_lat))
        olon = float(payload.get('origin_lon', self._origin_lon))
        geojson = payload['geojson']

        with self._lock:
            self._origin_lat = olat
            self._origin_lon = olon
            self._trail_xy = []

        log_dir = str(self.get_parameter('log_dir').value)
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, 'active_yard.geojson'), 'w', encoding='utf-8') as f:
            json.dump(geojson, f, indent=2)

        msg = String()
        msg.data = json.dumps({
            'geojson': geojson,
            'origin_lat': olat,
            'origin_lon': olon,
        })
        self._mission_pub.publish(msg)
        self.get_logger().info(f'Dispatched Google Maps mission centered at ({olat:.6f}, {olon:.6f}).')

    def stop_mission(self):
        self._stop_pub.publish(Empty())
        self.get_logger().info('Dispatched stop mowing command from Web UI.')

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def _send_json(self, code: int, obj: dict):
                body = json.dumps(obj).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == '/' or self.path.startswith('/index.html'):
                    with open(node._html_path, 'rb') as f:
                        content = f.read()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(content)))
                    self.end_headers()
                    self.wfile.write(content)
                elif self.path == '/api/status':
                    self._send_json(200, node.get_ui_status_json())
                else:
                    self._send_json(404, {'error': 'Not found'})

            def do_POST(self):
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length).decode('utf-8') if length > 0 else '{}'
                if self.path == '/api/start_mowing':
                    try:
                        payload = json.loads(raw)
                        node.start_mission(payload)
                        self._send_json(200, {'ok': True})
                    except Exception as exc:
                        self._send_json(400, {'error': str(exc)})
                elif self.path == '/api/stop_mowing':
                    node.stop_mission()
                    self._send_json(200, {'ok': True})
                else:
                    self._send_json(404, {'error': 'Not found'})

        server = ThreadingHTTPServer(('0.0.0.0', self._port), Handler)
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()
        return server


def main(args=None):
    rclpy.init(args=args)
    node = MapUiNode()
    rclpy.spin(node)
    node._server.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
