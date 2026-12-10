import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('mower_sim')
    pkg_nav = get_package_share_directory('mower_nav')
    pkg_desc = get_package_share_directory('mower_description')
    pkg_slam = get_package_share_directory('slam_toolbox')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    ekf_params = os.path.join(pkg_nav, 'config', 'ekf.yaml')
    slam_params = os.path.join(pkg_nav, 'config', 'slam_toolbox_params.yaml')
    nav2_params = os.path.join(pkg_nav, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(pkg_desc, 'rviz', 'mower.rviz')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'sim.launch.py'))
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': True}],
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_slam, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': 'True',
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': nav2_params,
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

    coverage_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='mower_nav',
                executable='coverage_planner_node',
                parameters=[{'use_sim_time': True, 'blade_width': 0.4}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        sim_launch,
        ekf_node,
        slam_launch,
        nav2_launch,
        rviz_node,
        visualizer_node,
        coverage_node,
    ])
