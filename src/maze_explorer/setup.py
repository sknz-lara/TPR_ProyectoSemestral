from glob import glob
from setuptools import find_packages, setup

NAME = 'maze_explorer'

setup(
    name=NAME,
    version='0.5.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']),
        ('share/' + NAME + '/launch', glob('launch/*.launch.py')),
        ('share/' + NAME + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + NAME + '/levels', glob('levels/*.json')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'scikit-image'],
    zip_safe=True,
    maintainer='Equipo TPR',
    maintainer_email='equipo@example.invalid',
    description='Exploración de laberintos con TurtleBot3, Gazebo y SLAM Toolbox',
    license='MIT',
    entry_points={'console_scripts': [
        'maze_offline_trial = maze_explorer.simulation.offline_trial:main',
        'maze_to_sdf = maze_explorer.simulation.gazebo_cli:main',
        'maze_slam_check = maze_explorer.nodes.slam_check_node:main',
        'maze_velocity_guard = maze_explorer.nodes.velocity_guard_node:main',
        'maze_mission = maze_explorer.nodes.mission_node:main',
        'maze_evaluator = maze_explorer.nodes.evaluator_node:main',
        'maze_metrics = maze_explorer.nodes.metrics_node:main',
    ]},
)
