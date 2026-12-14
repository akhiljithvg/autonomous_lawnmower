import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_diff_drive = get_package_share_directory('diff_drive_robot')
    pkg_mower_nav = get_package_share_directory('mower_nav')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true (false for physical robot)',
    )
    declare_slam = DeclareLaunchArgument(
        'slam',
        default_value='True',
        description='Run live indoor SLAM (slam_toolbox) while mowing',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_diff_drive, 'maps', 'office_map.yaml'),
        description='Static map yaml when slam:=False',
    )

    # Physical/indoor navigation stack from autonav-physicalbot (EKF odom+IMU, SLAM, Nav2, RViz2 — no GPS)
    rviz_config = os.path.join(pkg_mower_nav, 'rviz', 'indoor_mower.rviz')
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_diff_drive, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam': slam,
            'map': map_yaml,
            'rviz_config': rviz_config,
        }.items(),
    )

    indoor_params = os.path.join(pkg_mower_nav, 'config', 'indoor_mower_params.yaml')

    visualizer_node = Node(
        package='mower_nav',
        executable='mowing_visualizer_node',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'blade_width': 0.24,
            'base_frame': 'base_link',
        }],
        output='screen',
    )

    indoor_ui_node = Node(
        package='mower_nav',
        executable='indoor_ui_node',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'port': 8086,
            'base_frame': 'base_link',
        }],
        output='screen',
    )

    coverage_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='mower_nav',
                executable='coverage_planner_node',
                parameters=[
                    indoor_params,
                    {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
                ],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_slam,
        declare_map,
        nav_launch,
        visualizer_node,
        indoor_ui_node,
        coverage_node,
    ])
