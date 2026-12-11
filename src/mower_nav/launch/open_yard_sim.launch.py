import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('mower_sim')
    pkg_nav = get_package_share_directory('mower_nav')
    pkg_desc = get_package_share_directory('mower_description')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    ekf_gps_params = os.path.join(pkg_nav, 'config', 'ekf_gps.yaml')
    nav2_gps_params = os.path.join(pkg_nav, 'config', 'nav2_gps_params.yaml')
    default_geojson = os.path.join(pkg_nav, 'config', 'yard_polygon.geojson')
    rviz_config = os.path.join(pkg_desc, 'rviz', 'mower.rviz')

    geojson_arg = DeclareLaunchArgument(
        'geojson_file',
        default_value=default_geojson,
        description='Path to Google Maps / geojson.io polygon GeoJSON file',
    )
    origin_lat_arg = DeclareLaunchArgument('origin_lat', default_value='10.0')
    origin_lon_arg = DeclareLaunchArgument('origin_lon', default_value='76.0')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'sim.launch.py')),
        launch_arguments={'world': 'open_yard.sdf'}.items(),
    )

    ekf_odom_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_odom_node',
        output='screen',
        parameters=[ekf_gps_params, {'use_sim_time': True}],
    )

    ekf_map_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_map_node',
        output='screen',
        parameters=[ekf_gps_params, {'use_sim_time': True}],
        remappings=[('odometry/filtered', '/odometry/global')],
    )

    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[ekf_gps_params, {'use_sim_time': True}],
        remappings=[
            ('gps/fix', '/gps/fix'),
            ('imu', '/imu'),
            ('odometry/filtered', '/odometry/global'),
            ('odometry/gps', '/odometry/gps'),
        ],
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': nav2_gps_params,
            'use_sim_time': 'True',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    visualizer_node = Node(
        package='mower_nav',
        executable='mowing_visualizer_node',
        parameters=[{'use_sim_time': True, 'blade_width': 0.4}],
        output='screen',
    )

    map_ui_node = Node(
        package='mower_nav',
        executable='map_ui_node',
        parameters=[{
            'use_sim_time': True,
            'port': 8085,
            'origin_lat': LaunchConfiguration('origin_lat'),
            'origin_lon': LaunchConfiguration('origin_lon'),
        }],
        output='screen',
    )

    coverage_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='mower_nav',
                executable='coverage_planner_node',
                parameters=[{
                    'use_sim_time': True,
                    'blade_width': 0.4,
                    'boundary_mode': 'polygon',
                    'wait_for_mission': True,
                    'geojson_file': LaunchConfiguration('geojson_file'),
                    'origin_lat': LaunchConfiguration('origin_lat'),
                    'origin_lon': LaunchConfiguration('origin_lon'),
                }],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        geojson_arg,
        origin_lat_arg,
        origin_lon_arg,
        sim_launch,
        ekf_odom_node,
        ekf_map_node,
        navsat_node,
        nav2_launch,
        rviz_node,
        visualizer_node,
        map_ui_node,
        coverage_node,
    ])
