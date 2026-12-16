"""Paquete Python instalable con colcon (ROS 2 Humble)."""
from glob import glob
from os.path import join
from setuptools import find_packages, setup

NAME = 'maze_explorer'
setup(
    name=NAME,
    version='0.3.0',
    packages=find_packages(),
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
    description='Copia legada de exploracion en Turtlesim',
    license='MIT',
    entry_points={'console_scripts': [
        'maze_turtlesim = maze_explorer.ros.turtlesim_maze_node:main',
        'maze_mission = maze_explorer.ros.mission_node:main',
        'maze_metrics = maze_explorer.ros.metrics_node:main',
    ]},
)

