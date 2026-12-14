from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = 'diff_drive_robot'

    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baudrate = LaunchConfiguration('lidar_baudrate')
    motor_port = LaunchConfiguration('motor_port')
    motor_baudrate = LaunchConfiguration('motor_baudrate')
    imu_port = LaunchConfiguration('imu_port')
    imu_baudrate = LaunchConfiguration('imu_baudrate')

    declare_lidar_port = DeclareLaunchArgument(
        'lidar_port',
        default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
        description='Serial port for RPLidar'
    )
    declare_lidar_baud = DeclareLaunchArgument(
        'lidar_baudrate', default_value='115200',
        description='Baudrate for RPLidar (115200 for A1/A2, 256000 for A2M12/A3/S1)'
    )
    declare_motor_port = DeclareLaunchArgument(
        'motor_port',
        default_value='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0',
        description='Serial port for Arduino/ESP32 motor controller'
    )
    declare_motor_baud = DeclareLaunchArgument(
        'motor_baudrate', default_value='57600',
        description='Baudrate for Arduino/ESP32 motor controller'
    )
    declare_imu_port = DeclareLaunchArgument(
        'imu_port',
        default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
        description='Serial port for HiWonder 10-axis IMU'
    )
    declare_imu_baud = DeclareLaunchArgument(
        'imu_baudrate', default_value='9600',
        description='Baudrate for HiWonder 10-axis IMU'
    )

    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_node',
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'serial_port': lidar_port,
            'serial_baudrate': ParameterValue(lidar_baudrate, value_type=int),
            'frame_id': 'laser_frame',
            'angle_compensate': True,
        }],
        output='screen',
    )

    motor_bridge_node = Node(
        package=package_name,
        executable='serial_motor_bridge.py',
        name='serial_motor_bridge',
        parameters=[{
            'serial_port': motor_port,
            'baud_rate': ParameterValue(motor_baudrate, value_type=int),
        }],
        output='screen',
    )

    imu_node = Node(
        package=package_name,
        executable='hiwonder_imu_node.py',
        name='hiwonder_imu_node',
        parameters=[{
            'serial_port': imu_port,
            'baud_rate': ParameterValue(imu_baudrate, value_type=int),
            'frame_id': 'imu_link',
        }],
        output='screen',
    )

    return LaunchDescription([
        declare_lidar_port,
        declare_lidar_baud,
        declare_motor_port,
        declare_motor_baud,
        declare_imu_port,
        declare_imu_baud,
        rplidar_node,
        motor_bridge_node,
        imu_node,
    ])
