import json
import math
import os
import time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String
import tf2_ros

from mower_nav.geo_utils import (
    inset_polygon,
    load_geojson_polygons,
    parse_geojson_dict,
    point_in_polygon,
    scanline_polygon_intervals,
)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class CoveragePlannerNode(Node):
    """Collision-free, recorded full-coverage planner supporting:

    - Fenced yards ('wall_follow' mode): SLAM /map + perimeter wall-following + BCD sweeps.
    - Open outdoor yards ('polygon' mode): Google Maps GeoJSON (lat, lon) polygon boundary +
      keep-out zones + GPS/EKF + polygon-clipped BCD sweeps.
    """

    def __init__(self):
        super().__init__('coverage_planner_node')
        self.declare_parameter('min_x', -4.55)
        self.declare_parameter('max_x', 4.55)
        self.declare_parameter('min_y', -4.55)
        self.declare_parameter('max_y', 4.55)
        self.declare_parameter('blade_width', 0.40)
        self.declare_parameter('lane_step', 0.36)
        self.declare_parameter('safety_radius', 0.40)
        self.declare_parameter('min_stripe_length', 0.40)
        self.declare_parameter('grid_res', 0.10)
        self.declare_parameter('log_dir', os.path.expanduser('~/mower_ws/mowing_logs'))
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('linear_vel', 0.45)
        self.declare_parameter('angular_vel', 1.50)
        self.declare_parameter('wall_target_dist', 0.44)
        self.declare_parameter('front_stop_dist', 0.56)
        self.declare_parameter('obstacle_stop_dist', 0.34)
        self.declare_parameter('wall_min_loop_dist', 28.0)
        self.declare_parameter('wall_max_dist', 40.0)
        self.declare_parameter('auto_bounds_from_map', False)
        self.declare_parameter('require_known_free', False)

        # Outdoor / Google Maps GeoJSON polygon parameters
        self.declare_parameter('boundary_mode', 'wall_follow')  # 'wall_follow' or 'polygon'
        self.declare_parameter('geojson_file', '')
        self.declare_parameter('origin_lat', 10.0)
        self.declare_parameter('origin_lon', 76.0)
        self.declare_parameter('wait_for_mission', False)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_sub = self.create_subscription(OccupancyGrid, '/map', self._slam_map_cb, map_qos)
        self._costmap_sub = self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap', self._costmap_cb, map_qos
        )
        self._scan_sub = self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self._mission_sub = self.create_subscription(
            String, '/start_geojson_mission', self._mission_cb, 10
        )
        self._stop_sub = self.create_subscription(Empty, '/stop_mowing', self._stop_cb, 10)
        self._recover_sub = self.create_subscription(Empty, '/re_cover_unmowed', self._recover_cb, 10)
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self._blade_enable_pub = self.create_publisher(Bool, '/mowing_blade_enable', 10)
        self._status_pub = self.create_publisher(String, '/coverage_status', 10)
        self._plan_pub = self.create_publisher(Path, '/coverage_plan', map_qos)
        self._boundary_pub = self.create_publisher(Path, '/yard_boundary', map_qos)
        self._cov_grid_pub = self.create_publisher(OccupancyGrid, '/coverage_grid', map_qos)

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._wait_for_mission = bool(self.get_parameter('wait_for_mission').value)
        self._boundary_mode = str(self.get_parameter('boundary_mode').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._linear_vel = float(self.get_parameter('linear_vel').value)
        self._angular_vel = float(self.get_parameter('angular_vel').value)
        self._wall_target_dist = float(self.get_parameter('wall_target_dist').value)
        self._front_stop_dist = float(self.get_parameter('front_stop_dist').value)
        self._obstacle_stop_dist = float(self.get_parameter('obstacle_stop_dist').value)
        self._wall_min_loop_dist = float(self.get_parameter('wall_min_loop_dist').value)
        self._wall_max_dist = float(self.get_parameter('wall_max_dist').value)
        self._auto_bounds_from_map = bool(self.get_parameter('auto_bounds_from_map').value)
        self._require_known_free = bool(self.get_parameter('require_known_free').value)
        geojson_path = str(self.get_parameter('geojson_file').value)
        self._outer_poly: list[tuple[float, float]] = []
        self._inset_poly: list[tuple[float, float]] = []
        self._keepout_polys: list[list[tuple[float, float]]] = []
        self._grid_res = float(self.get_parameter('grid_res').value)

        self._latest_map: OccupancyGrid | None = None
        self._has_slam_map = False
        self._inflated_grid: np.ndarray | None = None
        self._latest_scan: LaserScan | None = None

        self._state = 'WAIT_MISSION' if self._wait_for_mission else 'WAIT_READY'
        self._wall_entry_xy: tuple[float, float] | None = None
        self._wall_dist_traveled = 0.0
        self._prev_xy: tuple[float, float] | None = None

        self._poly_edge_idx = 0
        self._poly_verts: list[tuple[float, float]] = []

        self._cells: list[list[tuple[float, float, float, bool]]] = []
        self._cell_idx = 0
        self._stripe_idx = 0
        self._cleanup_round = 0
        self._failed_stripes: list[tuple[float, float]] = []

        self._uturn_target_yaw = math.pi
        self._uturn_turn_sign = 1.0
        self._uturn_start_time = 0.0

        self._transit_active = False
        self._transit_goal_handle = None
        self._transit_start_time = 0.0
        self._transit_target_xy: tuple[float, float] | None = None

        self._mission_start_wall = time.time()
        self._total_distance_m = 0.0
        self._mowed_distance_m = 0.0
        self._trajectory_log: list[dict] = []
        self._last_log_xy: tuple[float, float] | None = None
        self._last_wall_wz = 0.0

        if (not self._wait_for_mission) and geojson_path and os.path.isfile(geojson_path):
            olat = float(self.get_parameter('origin_lat').value)
            olon = float(self.get_parameter('origin_lon').value)
            outer, ko = load_geojson_polygons(geojson_path, olat, olon)
            self._configure_polygon_mission(outer, ko)
        else:
            self._init_rect_grid()

        self.create_timer(0.05, self._control_loop)  # 20 Hz
        self.create_timer(1.0, self._publish_status)

    def _init_rect_grid(self):
        self._boundary_mode = 'wall_follow' if not self._outer_poly else 'polygon'
        self._min_x = float(self.get_parameter('min_x').value)
        self._max_x = float(self.get_parameter('max_x').value)
        self._min_y = float(self.get_parameter('min_y').value)
        self._max_y = float(self.get_parameter('max_y').value)
        self._gw = int(math.ceil((self._max_x - self._min_x) / self._grid_res))
        self._gh = int(math.ceil((self._max_y - self._min_y) / self._grid_res))
        self._cov_grid = np.zeros((self._gh, self._gw), dtype=np.uint8)

    def _configure_polygon_mission(
        self, outer: list[tuple[float, float]], keepouts: list[list[tuple[float, float]]]
    ):
        if len(outer) < 3:
            self._init_rect_grid()
            return
        self._boundary_mode = 'polygon'
        self._outer_poly = outer
        self._keepout_polys = keepouts
        self._inset_poly = inset_polygon(self._outer_poly, 0.25)
        xs = [p[0] for p in self._outer_poly]
        ys = [p[1] for p in self._outer_poly]
        self._min_x = min(xs)
        self._max_x = max(xs)
        self._min_y = min(ys)
        self._max_y = max(ys)
        self._gw = max(1, int(math.ceil((self._max_x - self._min_x) / self._grid_res)))
        self._gh = max(1, int(math.ceil((self._max_y - self._min_y) / self._grid_res)))
        self._cov_grid = np.zeros((self._gh, self._gw), dtype=np.uint8)
        self._mask_outside_polygon()
        if self._latest_map is not None and self._inflated_grid is not None:
            self._sync_obstacles_to_cov_grid(self._latest_map, self._inflated_grid)
        self._publish_boundary_path()
        self.get_logger().info(
            f'Configured polygon mission ({len(self._outer_poly)} vertices, '
            f'{len(self._keepout_polys)} keep-out zones) -> '
            f'X:[{self._min_x:.2f}, {self._max_x:.2f}], Y:[{self._min_y:.2f}, {self._max_y:.2f}]'
        )

    def _mission_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
            geojson_data = payload['geojson']
            olat = float(payload['origin_lat'])
            olon = float(payload['origin_lon'])
        except (KeyError, ValueError, TypeError) as exc:
            self.get_logger().error(f'Invalid GeoJSON mission payload: {exc}')
            return

        if self._transit_goal_handle is not None:
            self._transit_goal_handle.cancel_goal_async()
            self._transit_goal_handle = None
        self._transit_active = False
        self._publish_cmd(0.0, 0.0)
        self._set_blade_enable(False)

        self._cells = []
        self._cell_idx = 0
        self._stripe_idx = 0
        self._cleanup_round = 0
        self._failed_stripes = []
        self._mission_start_wall = time.time()
        self._total_distance_m = 0.0
        self._mowed_distance_m = 0.0
        self._trajectory_log = []
        self._last_log_xy = None

        outer, ko = parse_geojson_dict(geojson_data, olat, olon)
        self._configure_polygon_mission(outer, ko)
        self._state = 'WAIT_READY'
        self.get_logger().info('Received new Google Maps polygon mission from Web UI! Starting mowing.')

    def _stop_cb(self, _msg: Empty):
        if self._transit_goal_handle is not None:
            self._transit_goal_handle.cancel_goal_async()
            self._transit_goal_handle = None
        self._transit_active = False
        self._publish_cmd(0.0, 0.0)
        self._set_blade_enable(False)
        self._state = 'DONE'
        self._save_mission_record()
        self.get_logger().info('Mowing stopped via /stop_mowing.')

    def _recover_cb(self, _msg: Empty):
        """Re-audit the coverage grid and mow any remaining uncovered reachable areas."""
        if self._latest_map is None:
            return
        self._failed_stripes.clear()
        self._cleanup_round = 0
        self._build_side_to_side_area_plan(only_unmowed=True)
        if self._cells:
            self.get_logger().info(f'[RE-AUDIT] Found {len(self._cells)} uncovered areas; covering now.')
            self._start_transit_to_current_stripe()
        else:
            self.get_logger().info('[RE-AUDIT] All reachable areas are already covered!')
        self._transit_active = False
        self._set_blade_enable(False)
        self._publish_cmd(0.0, 0.0)
        self._state = 'WAIT_MISSION'
        self.get_logger().info('Mowing stopped by user; waiting for next mission.')

    def _mask_outside_polygon(self):
        if not self._outer_poly:
            return
        for gy in range(self._gh):
            wy = self._min_y + (gy + 0.5) * self._grid_res
            for gx in range(self._gw):
                wx = self._min_x + (gx + 0.5) * self._grid_res
                inside = point_in_polygon(wx, wy, self._outer_poly)
                if inside:
                    for ko in self._keepout_polys:
                        if point_in_polygon(wx, wy, ko):
                            inside = False
                            break
                if not inside:
                    self._cov_grid[gy, gx] = 2

    def _publish_boundary_path(self):
        if not self._outer_poly:
            return
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in self._outer_poly + [self._outer_poly[0]]:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.orientation.w = 1.0
            path.poses.append(p)
        self._boundary_pub.publish(path)

    def _slam_map_cb(self, msg: OccupancyGrid):
        self._has_slam_map = True
        self._latest_map = msg
        self._inflated_grid = self._build_inflated_grid(msg, obs_thresh=50)
        self._sync_obstacles_to_cov_grid(msg, self._inflated_grid)

    def _costmap_cb(self, msg: OccupancyGrid):
        if self._has_slam_map:
            return  # Prefer SLAM /map when running in fenced mode
        self._latest_map = msg
        self._inflated_grid = self._build_inflated_grid(msg, obs_thresh=90)
        self._sync_obstacles_to_cov_grid(msg, self._inflated_grid)

    def _scan_cb(self, msg: LaserScan):
        self._latest_scan = msg

    def _build_inflated_grid(self, grid_msg: OccupancyGrid, obs_thresh: int = 50) -> np.ndarray:
        h = grid_msg.info.height
        w = grid_msg.info.width
        res = grid_msg.info.resolution
        data = np.array(grid_msg.data, dtype=np.int16).reshape((h, w))
        obs = data > obs_thresh

        safety = float(self.get_parameter('safety_radius').value)
        r_cells = max(1, int(math.ceil(safety / res)))
        inflated = obs.copy()
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                if dx * dx + dy * dy > r_cells * r_cells:
                    continue
                sy0, sy1 = max(0, -dy), min(h, h - dy)
                dy0, dy1 = max(0, dy), min(h, h + dy)
                sx0, sx1 = max(0, -dx), min(w, w - dx)
                dx0, dx1 = max(0, dx), min(w, w + dx)
                inflated[dy0:dy1, dx0:dx1] |= obs[sy0:sy1, sx0:sx1]
        return inflated

    def _sync_obstacles_to_cov_grid(self, grid_msg: OccupancyGrid, inflated: np.ndarray):
        h, w = inflated.shape
        res = grid_msg.info.resolution
        ox = grid_msg.info.origin.position.x
        oy = grid_msg.info.origin.position.y
        for gy in range(self._gh):
            wy = self._min_y + (gy + 0.5) * self._grid_res
            mr = int(math.floor((wy - oy) / res))
            if mr < 0 or mr >= h:
                continue
            for gx in range(self._gw):
                wx = self._min_x + (gx + 0.5) * self._grid_res
                mc = int(math.floor((wx - ox) / res))
                if 0 <= mc < w and inflated[mr, mc]:
                    self._cov_grid[gy, gx] = 2

    def _is_free_world(self, x: float, y: float) -> bool:
        if self._outer_poly:
            if not point_in_polygon(x, y, self._outer_poly):
                return False
            for ko in self._keepout_polys:
                if point_in_polygon(x, y, ko):
                    return False
        if self._latest_map is None or self._inflated_grid is None:
            return not self._require_known_free
        info = self._latest_map.info
        col = int(math.floor((x - info.origin.position.x) / info.resolution))
        row = int(math.floor((y - info.origin.position.y) / info.resolution))
        if row < 0 or row >= info.height or col < 0 or col >= info.width:
            return not self._require_known_free
        if self._require_known_free and self._latest_map.data[row * info.width + col] < 0:
            return False
        return not bool(self._inflated_grid[row, col])

    def _update_bounds_from_map(self):
        """Fit the coverage grid to the mapped indoor free space from /map."""
        if self._latest_map is None:
            return
        info = self._latest_map.info
        data = np.array(self._latest_map.data, dtype=np.int16).reshape((info.height, info.width))
        free_rows, free_cols = np.where((data >= 0) & (data <= 25))
        if len(free_rows) == 0:
            return
        self._min_x = info.origin.position.x + float(free_cols.min()) * info.resolution
        self._max_x = info.origin.position.x + float(free_cols.max() + 1) * info.resolution
        self._min_y = info.origin.position.y + float(free_rows.min()) * info.resolution
        self._max_y = info.origin.position.y + float(free_rows.max() + 1) * info.resolution
        self._gw = max(1, int(math.ceil((self._max_x - self._min_x) / self._grid_res)))
        self._gh = max(1, int(math.ceil((self._max_y - self._min_y) / self._grid_res)))
        self._cov_grid = np.zeros((self._gh, self._gw), dtype=np.uint8)
        if self._inflated_grid is not None:
            self._sync_obstacles_to_cov_grid(self._latest_map, self._inflated_grid)
        for sample in self._trajectory_log:
            if sample.get('blade'):
                self._mark_mowed(sample['x'], sample['y'])
        self.get_logger().info(
            f'[INDOOR BOUNDS] Fitted from SLAM /map: '
            f'x=[{self._min_x:.2f}, {self._max_x:.2f}], y=[{self._min_y:.2f}, {self._max_y:.2f}]'
        )

    def _mark_mowed(self, x: float, y: float):
        blade_r = float(self.get_parameter('blade_width').value) * 0.5
        r_cells = int(math.ceil(blade_r / self._grid_res))
        cx = int(math.floor((x - self._min_x) / self._grid_res))
        cy = int(math.floor((y - self._min_y) / self._grid_res))
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                if dx * dx + dy * dy > r_cells * r_cells:
                    continue
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < self._gh and 0 <= nx < self._gw:
                    if self._cov_grid[ny, nx] == 0:
                        self._cov_grid[ny, nx] = 1

    def _record_sample(self, rx: float, ry: float, yaw: float, blade_on: bool):
        if self._last_log_xy is None or math.hypot(rx - self._last_log_xy[0], ry - self._last_log_xy[1]) >= 0.20:
            self._last_log_xy = (rx, ry)
            self._trajectory_log.append({
                't': round(time.time() - self._mission_start_wall, 2),
                'x': round(rx, 3),
                'y': round(ry, 3),
                'yaw': round(yaw, 3),
                'state': self._state,
                'blade': blade_on,
            })

    def _save_mission_record(self):
        log_dir = str(self.get_parameter('log_dir').value)
        os.makedirs(log_dir, exist_ok=True)
        reachable = int(np.sum(self._cov_grid != 2))
        mowed = int(np.sum(self._cov_grid == 1))
        unmowed = int(np.sum(self._cov_grid == 0))
        cell_area = self._grid_res * self._grid_res
        record = {
            'boundary_mode': self._boundary_mode,
            'duration_sec': round(time.time() - self._mission_start_wall, 2),
            'total_distance_m': round(self._total_distance_m, 2),
            'mowed_distance_m': round(self._mowed_distance_m, 2),
            'coverage_percent': round(100.0 * mowed / max(1, reachable), 2),
            'mowed_area_m2': round(mowed * cell_area, 2),
            'reachable_area_m2': round(reachable * cell_area, 2),
            'unmowed_cells': unmowed,
            'cleanup_rounds': self._cleanup_round,
            'trajectory': self._trajectory_log,
        }
        out_path = os.path.join(log_dir, 'coverage_record.json')
        with open(out_path, 'w', encoding='utf-8') as f:
            json.dump(record, f, indent=2)
        self.get_logger().info(
            f'[RECORDED] Saved mission log to {out_path} '
            f'({record["coverage_percent"]}% covered, {record["mowed_area_m2"]} m^2 mowed).'
        )

    def _build_coverage_occupancy(self) -> np.ndarray:
        """Return 2D grid: -1=unknown, 0=uncovered free, 50=mowed, 100=obstacle."""
        out = np.zeros((self._gh, self._gw), dtype=np.int8)
        out[self._cov_grid == 1] = 50
        out[self._cov_grid == 2] = 100
        if self._require_known_free and self._latest_map is not None:
            info = self._latest_map.info
            ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
            ys = self._min_y + (np.arange(self._gh) + 0.5) * self._grid_res
            xs = self._min_x + (np.arange(self._gw) + 0.5) * self._grid_res
            rows = np.floor((ys - oy) / res).astype(int)
            cols = np.floor((xs - ox) / res).astype(int)
            valid_r = (rows >= 0) & (rows < info.height)
            valid_c = (cols >= 0) & (cols < info.width)
            map_arr = np.array(self._latest_map.data, dtype=np.int16).reshape((info.height, info.width))
            for gy in range(self._gh):
                if not valid_r[gy]:
                    out[gy, :] = -1
                    continue
                mr = rows[gy]
                for gx in range(self._gw):
                    if (not valid_c[gx] or map_arr[mr, cols[gx]] < 0) and self._cov_grid[gy, gx] == 0:
                        out[gy, gx] = -1
        return out

    def _publish_status(self):
        out = self._build_coverage_occupancy()
        mowed = int(np.sum(out == 50))
        uncovered = int(np.sum(out == 0))
        reachable = mowed + uncovered
        pct = 100.0 * mowed / max(1, reachable)
        cell_area = self._grid_res * self._grid_res
        msg = String()
        msg.data = json.dumps({
            'state': self._state,
            'mode': self._boundary_mode,
            'coverage_percent': round(pct, 1),
            'mowed_cells': mowed,
            'reachable_cells': reachable,
            'mowed_area_m2': round(mowed * cell_area, 2),
            'reachable_area_m2': round(reachable * cell_area, 2),
            'total_distance_m': round(self._total_distance_m, 2),
            'blade': self._state in ('WALL_FOLLOW', 'POLYGON_PERIMETER', 'SWEEP_STRIPE'),
        })
        self._status_pub.publish(msg)

        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = float(self._grid_res)
        grid.info.width = int(self._gw)
        grid.info.height = int(self._gh)
        grid.info.origin.position.x = float(self._min_x)
        grid.info.origin.position.y = float(self._min_y)
        grid.info.origin.orientation.w = 1.0
        grid.data = out.flatten().tolist()
        self._cov_grid_pub.publish(grid)

        if self._state not in ('WAIT_READY', 'WAIT_MISSION', 'DONE'):
            self.get_logger().info(f'[{self._state}] Recorded coverage: {pct:.1f}% ({mowed}/{reachable} cells)')

    def _get_robot_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform('map', self._base_frame, rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (tf.transform.translation.x, tf.transform.translation.y, yaw)
        except tf2_ros.TransformException:
            return None

    def _sector_min(self, min_ang: float, max_ang: float) -> float:
        if self._latest_scan is None:
            return 10.0
        scan = self._latest_scan
        best = scan.range_max
        ang = scan.angle_min
        for r in scan.ranges:
            a = normalize_angle(ang)
            if min_ang <= a <= max_ang:
                if scan.range_min <= r <= scan.range_max and math.isfinite(r):
                    if r < best:
                        best = r
            ang += scan.angle_increment
        return best

    def _estimate_right_wall(self) -> tuple[float, float] | None:
        """Fit perpendicular distance and heading angle to the right wall using laser points."""
        if self._latest_scan is None:
            return None
        scan = self._latest_scan
        pts_x = []
        pts_y = []
        ang = scan.angle_min
        for r in scan.ranges:
            a = normalize_angle(ang)
            if -2.05 <= a <= -1.05:
                if scan.range_min <= r <= min(scan.range_max, 1.8) and math.isfinite(r):
                    pts_x.append(r * math.cos(a))
                    pts_y.append(r * math.sin(a))
            ang += scan.angle_increment
        if len(pts_x) < 4:
            return None
        x_arr = np.array(pts_x)
        y_arr = np.array(pts_y)
        xm, ym = float(x_arr.mean()), float(y_arr.mean())
        dx = x_arr - xm
        dy = y_arr - ym
        denom = float(np.dot(dx, dx))
        if denom < 1e-6:
            return None
        slope = float(np.dot(dx, dy)) / denom
        wall_angle = math.atan(slope)
        perp_dist = abs(ym - slope * xm) / math.hypot(1.0, slope)
        return (perp_dist, wall_angle)

    def _set_blade_enable(self, enabled: bool):
        msg = Bool()
        msg.data = enabled
        self._blade_enable_pub.publish(msg)

    def _publish_cmd(self, vx: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _extract_free_intervals(
        self, y: float, min_x: float, max_x: float, only_unmowed: bool = False
    ) -> list[tuple[float, float]]:
        step = self._grid_res if only_unmowed else (self._latest_map.info.resolution if self._latest_map else 0.05)
        min_len = 0.12 if only_unmowed else float(self.get_parameter('min_stripe_length').value)

        # In polygon mode, pre-clip sweep line y against GeoJSON polygon first
        if self._inset_poly:
            poly_spans = scanline_polygon_intervals(y, self._inset_poly, self._keepout_polys, min_len=min_len)
        else:
            poly_spans = [(min_x, max_x)]

        intervals: list[tuple[float, float]] = []
        for span_x0, span_x1 in poly_spans:
            x = max(min_x, span_x0)
            end_x = min(max_x, span_x1)
            in_free = False
            start_x = x
            while x <= end_x + 1e-6:
                free = self._is_free_world(x, y)
                if free and only_unmowed:
                    cx = int(math.floor((x - self._min_x) / self._grid_res))
                    cy = int(math.floor((y - self._min_y) / self._grid_res))
                    if 0 <= cy < self._gh and 0 <= cx < self._gw:
                        free = (self._cov_grid[cy, cx] == 0)
                if free and not in_free:
                    start_x = x
                    in_free = True
                elif not free and in_free:
                    if (x - step) - start_x >= min_len:
                        intervals.append((start_x, x - step))
                    in_free = False
                x += step

            if in_free and (end_x - start_x) >= min_len:
                intervals.append((start_x, end_x))
        return intervals

    def _build_side_to_side_area_plan(self, only_unmowed: bool = False):
        step_y = float(self.get_parameter('lane_step').value)
        if self._inset_poly:
            margin = 0.25
        elif self._auto_bounds_from_map:
            margin = 0.05
        else:
            margin = 0.34
        in_min_x = self._min_x + margin
        in_max_x = self._max_x - margin
        in_min_y = self._min_y + margin
        in_max_y = self._max_y - margin

        completed: list[list[tuple[float, float, float]]] = []
        active: list[list[tuple[float, float, float]]] = []

        y = in_min_y
        while y <= in_max_y + 1e-6:
            intervals = self._extract_free_intervals(y, in_min_x, in_max_x, only_unmowed=only_unmowed)
            if not active:
                active = [[(y, x0, x1)] for (x0, x1) in intervals]
                y += step_y
                continue

            prev_matches: dict[int, list[int]] = {i: [] for i in range(len(active))}
            curr_matches: dict[int, list[int]] = {j: [] for j in range(len(intervals))}
            for i, cell in enumerate(active):
                _, px0, px1 = cell[-1]
                for j, (cx0, cx1) in enumerate(intervals):
                    if min(px1, cx1) - max(px0, cx0) > 0.15:
                        prev_matches[i].append(j)
                        curr_matches[j].append(i)

            next_active: list[list[tuple[float, float, float]]] = []
            used_curr = set()
            for i, cell in enumerate(active):
                mj = prev_matches[i]
                if len(mj) == 1 and len(curr_matches[mj[0]]) == 1:
                    j = mj[0]
                    cell.append((y, intervals[j][0], intervals[j][1]))
                    next_active.append(cell)
                    used_curr.add(j)
                else:
                    completed.append(cell)

            for j, (cx0, cx1) in enumerate(intervals):
                if j not in used_curr:
                    next_active.append([(y, cx0, cx1)])

            active = next_active
            y += step_y

        completed.extend(active)
        raw_cells = [c for c in completed if len(c) > 0]
        raw_cells.sort(key=lambda c: (c[0][0], c[0][1]))

        self._cells = []
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for cell in raw_cells:
            oriented: list[tuple[float, float, float, bool]] = []
            go_right = True
            for sy, sx0, sx1 in cell:
                if any(math.hypot(sx0 - fx, sy - fy) < 0.35 for fx, fy in self._failed_stripes):
                    continue
                oriented.append((sy, sx0, sx1, go_right))
                yaw = 0.0 if go_right else math.pi
                for px in ((sx0, sx1) if go_right else (sx1, sx0)):
                    p = PoseStamped()
                    p.header = path_msg.header
                    p.pose.position.x = float(px)
                    p.pose.position.y = float(sy)
                    p.pose.orientation.z = math.sin(yaw / 2.0)
                    p.pose.orientation.w = math.cos(yaw / 2.0)
                    path_msg.poses.append(p)
                go_right = not go_right
            if oriented:
                self._cells.append(oriented)

        self._plan_pub.publish(path_msg)
        self._cell_idx = 0
        self._stripe_idx = 0
        total_stripes = sum(len(c) for c in self._cells)
        label = f'CLEANUP ROUND {self._cleanup_round}' if only_unmowed else 'MAIN PLAN'
        self.get_logger().info(f'[{label}] {len(self._cells)} areas, {total_stripes} stripes.')

    def _finish_or_cleanup(self):
        if self._cleanup_round < 5:
            self._cleanup_round += 1
            self._failed_stripes.clear()
            self._build_side_to_side_area_plan(only_unmowed=True)
            if self._cells:
                self.get_logger().info(
                    f'[CLEANUP {self._cleanup_round}] Found {len(self._cells)} missed pockets; mowing them now.'
                )
                self._start_transit_to_current_stripe()
                return

        self._state = 'DONE'
        self._set_blade_enable(False)
        self._publish_cmd(0.0, 0.0)
        self._save_mission_record()
        self.get_logger().info('Mowing complete! All reachable areas covered and recorded.')

    def _start_transit_to_current_stripe(self):
        if self._cell_idx >= len(self._cells):
            self._finish_or_cleanup()
            return

        sy, sx0, sx1, go_right = self._cells[self._cell_idx][self._stripe_idx]
        tx = sx0 if go_right else sx1
        ty = sy
        tyaw = 0.0 if go_right else math.pi

        pose = self._get_robot_pose()
        if pose is not None and math.hypot(pose[0] - tx, pose[1] - ty) < 0.45:
            self._state = 'SWEEP_STRIPE'
            return

        self._send_nav2_transit(tx, ty, tyaw, f'[AREA {self._cell_idx + 1}/{len(self._cells)}]')

    def _send_nav2_transit(self, tx: float, ty: float, tyaw: float, label: str):
        self._state = 'TRANSIT'
        self._set_blade_enable(False)
        self._transit_active = True
        self._transit_target_xy = (tx, ty)
        self._transit_start_time = self.get_clock().now().nanoseconds * 1e-9

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(tx)
        goal.pose.pose.position.y = float(ty)
        goal.pose.pose.orientation.z = math.sin(tyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(tyaw / 2.0)

        self.get_logger().info(f'{label} Transiting (blade OFF) to ({tx:.2f}, {ty:.2f}).')
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._transit_goal_cb)

    def _transit_goal_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self._transit_active = False
            self._handle_transit_done(False)
            return
        self._transit_goal_handle = handle
        handle.get_result_async().add_done_callback(self._transit_result_cb)

    def _transit_result_cb(self, future):
        self._transit_active = False
        self._transit_goal_handle = None
        status = future.result().status
        pose = self._get_robot_pose()
        ok = False
        if status == 4 and pose is not None and self._transit_target_xy is not None:
            ok = math.hypot(pose[0] - self._transit_target_xy[0], pose[1] - self._transit_target_xy[1]) < 0.65
        self._handle_transit_done(ok)

    def _handle_transit_done(self, ok: bool):
        if self._poly_edge_idx < len(self._poly_verts):
            if ok:
                self._state = 'POLYGON_PERIMETER'
            else:
                self._poly_edge_idx += 1
                self._advance_polygon_perimeter()
            return

        if ok:
            self._state = 'SWEEP_STRIPE'
        else:
            self.get_logger().warn('Transit did not reach stripe start; advancing to next reachable stripe.')
            self._skip_failed_stripe()

    def _skip_failed_stripe(self):
        if self._transit_target_xy:
            self._failed_stripes.append(self._transit_target_xy)
        cell = self._cells[self._cell_idx]
        if self._stripe_idx + 1 < len(cell):
            self._stripe_idx += 1
        else:
            self._cell_idx += 1
            self._stripe_idx = 0
        self._start_transit_to_current_stripe()

    def _advance_polygon_perimeter(self):
        if self._poly_edge_idx + 1 >= len(self._poly_verts):
            self._poly_edge_idx = len(self._poly_verts)  # Mark perimeter done
            self._publish_cmd(0.0, 0.0)
            self._set_blade_enable(False)
            self.get_logger().info('[STAGE 2] Polygon perimeter complete! Planning interior sweeps.')
            self._build_side_to_side_area_plan(only_unmowed=False)
            self._start_transit_to_current_stripe()
            return

        vx, vy = self._poly_verts[self._poly_edge_idx]
        nx, ny = self._poly_verts[self._poly_edge_idx + 1]
        yaw = math.atan2(ny - vy, nx - vx)
        pose = self._get_robot_pose()
        if self._poly_edge_idx == 0 and pose is not None and math.hypot(pose[0] - vx, pose[1] - vy) > 0.55:
            self._send_nav2_transit(vx, vy, yaw, '[STAGE 1 POLYGON]')
        else:
            self._state = 'POLYGON_PERIMETER'

    def _advance_stripe_or_cell(self):
        if self._cell_idx >= len(self._cells):
            self._finish_or_cleanup()
            return

        cell = self._cells[self._cell_idx]
        if self._stripe_idx + 1 < len(cell):
            _, _, _, prev_right = cell[self._stripe_idx]
            self._stripe_idx += 1
            next_y, next_x0, next_x1, next_right = cell[self._stripe_idx]
            next_entry_x = next_x0 if next_right else next_x1
            pose = self._get_robot_pose()
            if pose is not None and math.hypot(pose[0] - next_entry_x, pose[1] - next_y) > 0.65:
                self._publish_cmd(0.0, 0.0)
                self._start_transit_to_current_stripe()
                return

            self._uturn_target_yaw = 0.0 if next_right else math.pi
            self._uturn_turn_sign = 1.0 if prev_right else -1.0
            self._uturn_start_time = self.get_clock().now().nanoseconds * 1e-9
            self._state = 'U_TURN'
        else:
            self.get_logger().info(f'[AREA {self._cell_idx + 1}/{len(self._cells)}] Finished cleanly!')
            self._cell_idx += 1
            self._stripe_idx = 0
            self._publish_cmd(0.0, 0.0)
            self._start_transit_to_current_stripe()

    def _control_loop(self):
        if self._state in ('DONE', 'WAIT_MISSION'):
            self._set_blade_enable(False)
            return

        pose = self._get_robot_pose()
        if pose is None or self._latest_map is None or self._latest_scan is None:
            return

        rx, ry, yaw = pose
        step_dist = 0.0
        if self._prev_xy is not None:
            step_dist = math.hypot(rx - self._prev_xy[0], ry - self._prev_xy[1])
            self._total_distance_m += step_dist
        self._prev_xy = (rx, ry)

        if self._state == 'WAIT_READY':
            if self._nav_client.wait_for_server(timeout_sec=0.0):
                self._publish_boundary_path()
                if self._boundary_mode == 'polygon' and len(self._inset_poly) >= 3:
                    self._poly_verts = self._inset_poly + [self._inset_poly[0]]
                    self._poly_edge_idx = 0
                    self.get_logger().info('[STAGE 1] Starting Google Maps GeoJSON polygon perimeter pass.')
                    self._advance_polygon_perimeter()
                else:
                    self._state = 'APPROACH_WALL'
                    self._set_blade_enable(False)
                    self.get_logger().info('[STAGE 1] Moving to perimeter fence (blade OFF).')
            return

        front = self._sector_min(-0.42, 0.42)
        front_wide = self._sector_min(-0.95, 0.95)
        front_right = self._sector_min(-1.05, -0.35)
        right = self._sector_min(-1.85, -1.25)

        if self._state == 'APPROACH_WALL':
            self._set_blade_enable(False)
            self._record_sample(rx, ry, yaw, False)
            if front < self._front_stop_dist or ((not self._auto_bounds_from_map) and rx >= self._max_x):
                self._wall_entry_xy = (rx, ry)
                self._wall_dist_traveled = 0.0
                self._state = 'WALL_FOLLOW'
                self._set_blade_enable(True)
                self.get_logger().info('[STAGE 1] Perimeter edge pass started (blade ON).')
                self._publish_cmd(min(0.08, self._linear_vel * 0.3), self._angular_vel)
            else:
                self._publish_cmd(self._linear_vel, 0.0)
            return

        if self._state == 'WALL_FOLLOW':
            self._set_blade_enable(True)
            self._mark_mowed(rx, ry)
            self._mowed_distance_m += step_dist
            self._record_sample(rx, ry, yaw, True)
            self._wall_dist_traveled += step_dist

            if (
                self._wall_entry_xy is not None
                and self._wall_dist_traveled > self._wall_min_loop_dist
                and math.hypot(rx - self._wall_entry_xy[0], ry - self._wall_entry_xy[1]) < 0.85
            ) or self._wall_dist_traveled > self._wall_max_dist:
                self._publish_cmd(0.0, 0.0)
                self._set_blade_enable(False)
                if self._auto_bounds_from_map:
                    self._update_bounds_from_map()
                self.get_logger().info('[STAGE 2] Perimeter complete! Planning collision-free areas.')
                self._build_side_to_side_area_plan(only_unmowed=False)
                self._start_transit_to_current_stripe()
                return

            target_wall = self._wall_target_dist
            if front < self._front_stop_dist:
                self._last_wall_wz = self._angular_vel
                self._publish_cmd(min(0.08, self._linear_vel * 0.3), self._angular_vel)
            elif front_right < self._wall_target_dist + 0.04:
                self._last_wall_wz = self._angular_vel * 0.67
                self._publish_cmd(self._linear_vel * 0.6, self._last_wall_wz)
            else:
                wall_fit = self._estimate_right_wall()
                if wall_fit is not None and wall_fit[0] < target_wall + 0.45:
                    perp_dist, wall_angle = wall_fit
                    dist_err = target_wall - perp_dist
                    # PD / wall-aligned steering: align parallel to wall + maintain target distance
                    raw_wz = 1.4 * dist_err + 1.6 * wall_angle
                else:
                    eff_right = min(right, target_wall + 0.35)
                    raw_wz = 1.2 * (target_wall - eff_right)
                raw_wz = max(-self._angular_vel * 0.75, min(self._angular_vel * 0.75, raw_wz))
                wz = 0.55 * raw_wz + 0.45 * self._last_wall_wz
                self._last_wall_wz = wz
                vx = self._linear_vel if abs(wz) < 0.35 else self._linear_vel * 0.70
                self._publish_cmd(vx, wz)
            return

        if self._state == 'POLYGON_PERIMETER':
            tx, ty = self._poly_verts[self._poly_edge_idx + 1]
            dx, dy = tx - rx, ty - ry
            dist = math.hypot(dx, dy)
            if dist < 0.35:
                self._poly_edge_idx += 1
                self._advance_polygon_perimeter()
                return

            target_yaw = math.atan2(dy, dx)
            yaw_err = normalize_angle(target_yaw - yaw)
            aligned = abs(yaw_err) < 0.65
            self._set_blade_enable(aligned)
            if aligned:
                self._mark_mowed(rx, ry)
                self._mowed_distance_m += step_dist
            self._record_sample(rx, ry, yaw, aligned)

            if aligned and (front < 0.45 or front_wide < 0.35):
                # Obstacle on perimeter edge: route around via Nav2 to next vertex
                self._poly_edge_idx += 1
                if self._poly_edge_idx + 1 < len(self._poly_verts):
                    nx, ny = self._poly_verts[self._poly_edge_idx + 1]
                    self._send_nav2_transit(nx, ny, math.atan2(ny - ry, nx - rx), '[PERIMETER AVOID]')
                else:
                    self._advance_polygon_perimeter()
                return

            if abs(yaw_err) > 0.75:
                self._publish_cmd(0.0, math.copysign(1.9, yaw_err))
            else:
                wz = max(-1.3, min(1.3, 2.2 * yaw_err))
                vx = 0.45 * max(0.35, 1.0 - 0.5 * abs(yaw_err))
                self._publish_cmd(vx, wz)
            return

        if self._state == 'SWEEP_STRIPE':
            sy, sx0, sx1, go_right = self._cells[self._cell_idx][self._stripe_idx]
            target_yaw = 0.0 if go_right else math.pi
            yaw_err = normalize_angle(target_yaw - yaw)
            y_err = sy - ry
            sweep_dir = 1.0 if go_right else -1.0

            aligned = abs(yaw_err) < 0.65
            self._set_blade_enable(aligned)
            if aligned:
                self._mark_mowed(rx, ry)
                self._mowed_distance_m += step_dist
            self._record_sample(rx, ry, yaw, aligned)

            reached_end = (go_right and rx >= sx1 - 0.12) or ((not go_right) and rx <= sx0 + 0.12)
            hit_obstacle = aligned and (front < self._obstacle_stop_dist or front_wide < (self._obstacle_stop_dist - 0.06))

            if reached_end or hit_obstacle:
                self._advance_stripe_or_cell()
                return

            if abs(yaw_err) > 0.75:
                self._publish_cmd(0.0, math.copysign(self._angular_vel, yaw_err))
            else:
                desired_heading = target_yaw + max(-0.42, min(0.42, 1.3 * y_err * sweep_dir))
                h_err = normalize_angle(desired_heading - yaw)
                wz = max(-self._angular_vel * 0.85, min(self._angular_vel * 0.85, 2.2 * h_err))
                vx = self._linear_vel * max(0.35, 1.0 - 0.5 * abs(h_err))
                self._publish_cmd(vx, wz)
            return

        if self._state == 'U_TURN':
            self._set_blade_enable(False)
            self._record_sample(rx, ry, yaw, False)
            elapsed = (self.get_clock().now().nanoseconds * 1e-9) - self._uturn_start_time
            yaw_err = normalize_angle(self._uturn_target_yaw - yaw)
            if abs(yaw_err) < 0.22 or elapsed > 6.0:
                self._state = 'SWEEP_STRIPE'
                return

            if front_wide < self._obstacle_stop_dist:
                self._publish_cmd(0.0, self._uturn_turn_sign * self._angular_vel)
            else:
                self._publish_cmd(self._linear_vel * 0.5, self._uturn_turn_sign * min(1.22, self._angular_vel * 0.85))
            return

        if self._state == 'TRANSIT':
            self._set_blade_enable(False)
            self._record_sample(rx, ry, yaw, False)
            elapsed = (self.get_clock().now().nanoseconds * 1e-9) - self._transit_start_time
            if elapsed > 30.0 and self._transit_active:
                if self._transit_goal_handle is not None:
                    self._transit_goal_handle.cancel_goal_async()
                self._transit_active = False
                self._handle_transit_done(False)


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
