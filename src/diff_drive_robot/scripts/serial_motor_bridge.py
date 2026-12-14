#!/usr/bin/env python3
"""Serial bridge for ros_arduino_bridge (/cmd_vel, /odom, /joint_states)."""

import math
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


def yaw_to_quaternion(yaw: float):
    """Convert planar yaw (rad) to (x, y, z, w) quaternion."""
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class SerialMotorBridge(Node):
    """Differential-drive serial bridge using ros_arduino_bridge protocol."""

    def __init__(self):
        super().__init__('serial_motor_bridge')

        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        self.declare_parameter('baud_rate', 57600)
        self.declare_parameter('wheel_separation', 0.18)
        self.declare_parameter('wheel_radius', 0.0335)
        self.declare_parameter('ticks_per_rev', 1577.0)
        self.declare_parameter('pid_rate', 30.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        port = self.get_parameter('serial_port').value
        baud = int(self.get_parameter('baud_rate').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.pid_rate = float(self.get_parameter('pid_rate').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        self.ser = None
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            time.sleep(2.0)  # Wait for Arduino reset on serial open
            self.ser.reset_input_buffer()
            self.ser.write(b'r\r')
            self.ser.readline()
            self.get_logger().info(
                f'Connected to ros_arduino_bridge on {port} @ {baud}'
            )
        except serial.SerialException as exc:
            self.get_logger().error(f'Failed to open {port}: {exc}')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_left_ticks = None
        self.last_right_ticks = None
        self.last_time = self.get_clock().now()

        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 20)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)
        self.timer = self.create_timer(1.0 / self.pid_rate, self.poll_encoders)

    def cmd_vel_cb(self, msg: Twist):
        """Convert Twist (v, w) to ticks/frame and send `m <l> <r>\\r`."""
        if self.ser is None or not self.ser.is_open:
            return
        v = msg.linear.x
        w = msg.angular.z
        v_left = v - (w * self.wheel_sep * 0.5)
        v_right = v + (w * self.wheel_sep * 0.5)

        left_tpf = int(round((v_left / self.meters_per_tick) / self.pid_rate))
        right_tpf = int(round((v_right / self.meters_per_tick) / self.pid_rate))
        cmd = f'm {left_tpf} {right_tpf}\r'
        try:
            self.ser.write(cmd.encode('ascii'))
            self.ser.readline()  # Consume 'OK'
        except serial.SerialException as exc:
            self.get_logger().warn(f'Serial write error: {exc}')

    def poll_encoders(self):
        """Query encoders with `e\\r` and publish /odom and /joint_states."""
        got_encoder = False
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(b'e\r')
                line = self.ser.readline().decode('ascii', errors='ignore').strip()
                parts = line.split()
                if len(parts) == 2:
                    left_ticks = int(parts[0])
                    right_ticks = int(parts[1])
                    self._update_odometry(left_ticks, right_ticks)
                    got_encoder = True
            except (serial.SerialException, ValueError):
                pass

        if not got_encoder:
            self._publish_odom_and_joints(0.0, 0.0)

    def _update_odometry(self, left_ticks: int, right_ticks: int):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if self.last_left_ticks is None or dt <= 0.0:
            self.last_left_ticks = left_ticks
            self.last_right_ticks = right_ticks
            self._publish_odom_and_joints(0.0, 0.0, left_ticks, right_ticks)
            return

        d_left = (left_ticks - self.last_left_ticks) * self.meters_per_tick
        d_right = (right_ticks - self.last_right_ticks) * self.meters_per_tick
        self.last_left_ticks = left_ticks
        self.last_right_ticks = right_ticks

        d_center = 0.5 * (d_left + d_right)
        d_yaw = (d_right - d_left) / self.wheel_sep

        self.yaw += d_yaw
        self.x += d_center * math.cos(self.yaw)
        self.y += d_center * math.sin(self.yaw)

        vx = d_center / dt
        vyaw = d_yaw / dt
        self._publish_odom_and_joints(vx, vyaw, left_ticks, right_ticks)

    def _publish_odom_and_joints(
        self, vx: float, vyaw: float, left_ticks: int = 0, right_ticks: int = 0
    ):
        now = self.get_clock().now()
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vyaw
        self.odom_pub.publish(odom)

        js = JointState()
        js.header.stamp = odom.header.stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [
            (left_ticks / self.ticks_per_rev) * 2.0 * math.pi,
            (right_ticks / self.ticks_per_rev) * 2.0 * math.pi,
        ]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = SerialMotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None and node.ser.is_open:
            node.ser.write(b'm 0 0\r')
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
