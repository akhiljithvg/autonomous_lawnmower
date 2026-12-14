import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker
import tf2_ros


class MowingVisualizerNode(Node):
    """Publishes /blade_active and paints the mowed grass trail in RViz2."""

    def __init__(self):
        super().__init__('mowing_visualizer_node')
        self.declare_parameter('blade_width', 0.4)
        self.declare_parameter('base_frame', 'base_footprint')
        self._base_frame = str(self.get_parameter('base_frame').value)

        self._blade_active = False
        self._blade_enabled = True
        self._trail_points: list[Point] = []

        self._blade_pub = self.create_publisher(Bool, '/blade_active', 10)
        self._marker_pub = self.create_publisher(Marker, '/mowing_trail', 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(Bool, '/mowing_blade_enable', self._blade_enable_cb, 10)
        self.create_subscription(String, '/start_geojson_mission', self._reset_trail_cb, 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.create_timer(0.1, self._update_trail)

    def _reset_trail_cb(self, _msg: String):
        self._trail_points = []
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'mowing_trail'
        marker.id = 0
        marker.action = Marker.DELETEALL
        self._marker_pub.publish(marker)

    def _blade_enable_cb(self, msg: Bool):
        self._blade_enabled = msg.data

    def _cmd_vel_cb(self, msg: Twist):
        # Blade stays active only during mowing passes while moving forward without sharp turns
        self._blade_active = self._blade_enabled and (msg.linear.x > 0.05) and (abs(msg.angular.z) < 0.90)
        bool_msg = Bool()
        bool_msg.data = self._blade_active
        self._blade_pub.publish(bool_msg)

    def _update_trail(self):
        if not self._blade_active:
            return

        try:
            tf = self._tf_buffer.lookup_transform('map', self._base_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return

        pt = Point()
        pt.x = tf.transform.translation.x
        pt.y = tf.transform.translation.y
        pt.z = 0.01

        if self._trail_points:
            last = self._trail_points[-1]
            if (pt.x - last.x) ** 2 + (pt.y - last.y) ** 2 < 0.02:
                return

        self._trail_points.append(pt)
        blade_width = self.get_parameter('blade_width').value

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'mowing_trail'
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.scale.x = blade_width
        marker.scale.y = blade_width
        marker.scale.z = 0.02
        marker.color.r = 0.1
        marker.color.g = 0.85
        marker.color.b = 0.2
        marker.color.a = 0.65
        marker.points = self._trail_points

        self._marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = MowingVisualizerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
