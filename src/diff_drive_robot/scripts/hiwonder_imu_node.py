#!/usr/bin/env python3
"""ROS 2 driver for HiWonder / WitMotion 10-axis IMU (0x55 binary protocol)."""

import math
import struct
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    """Convert Euler angles (rad) to (x, y, z, w) quaternion."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class HiWonderImuNode(Node):
    """Reads 11-byte 0x55 packets from HiWonder IMU and publishes sensor_msgs/Imu."""

    def __init__(self):
        super().__init__('hiwonder_imu_node')

        self.declare_parameter(
            'serial_port',
            '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
        )
        self.declare_parameter('baud_rate', 9600)
        self.declare_parameter('frame_id', 'imu_link')

        port = self.get_parameter('serial_port').value
        baud = int(self.get_parameter('baud_rate').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.ser = None
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
            self.get_logger().info(f'Connected to HiWonder IMU on {port} @ {baud}')
        except serial.SerialException as exc:
            self.get_logger().error(f'Failed to open IMU {port}: {exc}')

        self.buf = bytearray()
        self.accel = (0.0, 0.0, 9.80665)
        self.gyro = (0.0, 0.0, 0.0)
        self.euler = (0.0, 0.0, 0.0)

        self.imu_pub = self.create_publisher(Imu, 'imu', 20)
        self.last_pub_time = self.get_clock().now()
        self.timer = self.create_timer(0.04, self.read_serial)

    def read_serial(self):
        """Read available bytes and parse 11-byte 0x55 packets."""
        if self.ser is None or not self.ser.is_open:
            return
        try:
            n = self.ser.in_waiting
            if n > 0:
                self.buf.extend(self.ser.read(n))
        except serial.SerialException as exc:
            self.get_logger().warn(f'IMU serial read error: {exc}')
            return

        while len(self.buf) >= 11:
            if self.buf[0] != 0x55:
                del self.buf[0]
                continue
            pkt = bytes(self.buf[:11])
            if (sum(pkt[:10]) & 0xFF) != pkt[10]:
                del self.buf[0]
                continue
            del self.buf[:11]

            pkt_type = pkt[1]
            v0, v1, v2, _ = struct.unpack('<hhhh', pkt[2:10])
            if pkt_type == 0x51:  # Acceleration (g -> m/s^2)
                scale = (16.0 * 9.80665) / 32768.0
                self.accel = (v0 * scale, v1 * scale, v2 * scale)
            elif pkt_type == 0x52:  # Angular velocity (deg/s -> rad/s)
                scale = (2000.0 * math.pi / 180.0) / 32768.0
                self.gyro = (v0 * scale, v1 * scale, v2 * scale)
            elif pkt_type == 0x53:  # Euler angles (deg -> rad)
                scale = math.pi / 32768.0
                self.euler = (v0 * scale, v1 * scale, v2 * scale)
                self._publish_imu()

    def _publish_imu(self):
        now = self.get_clock().now()
        if (now - self.last_pub_time).nanoseconds < 40_000_000:  # 25 Hz cap
            return
        self.last_pub_time = now
        qx, qy, qz, qw = euler_to_quaternion(*self.euler)
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01,
        ]
        msg.angular_velocity.x = self.gyro[0]
        msg.angular_velocity.y = self.gyro[1]
        msg.angular_velocity.z = self.gyro[2]
        msg.angular_velocity_covariance = [
            0.005, 0.0, 0.0,
            0.0, 0.005, 0.0,
            0.0, 0.0, 0.005,
        ]
        msg.linear_acceleration.x = self.accel[0]
        msg.linear_acceleration.y = self.accel[1]
        msg.linear_acceleration.z = self.accel[2]
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.04,
        ]
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HiWonderImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
