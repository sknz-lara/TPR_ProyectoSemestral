"""Paquete Python instalable con colcon (ROS 2 Humble)."""
from glob import glob
from os.path import join
from setuptools import find_packages, setup

NAME = 'maze_explorer'
setup(
    name=NAME,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']),
        (join('share', NAME, 'launch'), glob('launch/*.launch.py')),
        (join('share', NAME, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
        (join('share', NAME, 'levels'), glob('levels/*.txt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Equipo TPR',
    maintainer_email='equipo@example.invalid',
    description='Exploracion incremental de laberintos con Turtlesim, Gazebo y SLAM Toolbox',
    license='MIT',
    entry_points={'console_scripts': [
        'maze_to_sdf = maze_explorer.gazebo_cli:main',
        'maze_slam_check = maze_explorer.ros.slam_check_node:main',
        'maze_cli = maze_explorer.cli:main',
        'maze_maze_sim = maze_explorer.ros.maze_sim_node:main',
        'maze_turtlesim = maze_explorer.ros.turtlesim_maze_node:main',
        'maze_mission = maze_explorer.ros.mission_node:main',
        'maze_metrics = maze_explorer.ros.metrics_node:main',
    ]},
)

