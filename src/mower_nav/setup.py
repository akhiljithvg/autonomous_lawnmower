import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mower_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.geojson')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'web'), glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='akki',
    maintainer_email='dev@example.com',
    description='Nav2, SLAM Toolbox, coverage planner, and mowing trail visualizer',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'coverage_planner_node = mower_nav.coverage_planner_node:main',
            'mowing_visualizer_node = mower_nav.mowing_visualizer_node:main',
            'map_ui_node = mower_nav.map_ui_node:main',
            'indoor_ui_node = mower_nav.indoor_ui_node:main',
        ],
    },
)
