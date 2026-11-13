"""Visualización v0.2.0: dibuja muros y mueve tortuga con /robot/cmd_vel.

Invocar desde la raíz del workspace para dejar results/ ahí mismo.
"""
from pathlib import Path
from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('maze_explorer')
    yaml = join(share, 'config', 'turtlesim.yaml')
    maze = join(share, 'levels', 'maze_easy.txt')
    results = str(Path.cwd() / 'results' / 'turtlesim.csv')
    return LaunchDescription([
        DeclareLaunchArgument('maze_file', default_value=maze),
        DeclareLaunchArgument('window_scale', default_value='1.25'),
        DeclareLaunchArgument('mode', default_value='informed'),
        DeclareLaunchArgument('strategy', default_value='astar'),
        DeclareLaunchArgument('goal_cell_x', default_value='10'),
        DeclareLaunchArgument('goal_cell_y', default_value='7'),
        DeclareLaunchArgument('results_file', default_value=results),
        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim',
             output='screen',
             additional_env={'QT_SCALE_FACTOR': LaunchConfiguration('window_scale')},
             parameters=[{
                 'background_r': 249, 'background_g': 250, 'background_b': 253,
             }]),
        Node(package='maze_explorer', executable='maze_turtlesim', output='screen',
             parameters=[yaml, {'maze_file': LaunchConfiguration('maze_file')}]),
        Node(package='maze_explorer', executable='maze_mission', output='screen',
             parameters=[yaml, {
                 'mode': LaunchConfiguration('mode'),
                 'strategy': LaunchConfiguration('strategy'),
                 'goal_cell_x': ParameterValue(LaunchConfiguration('goal_cell_x'), value_type=int),
                 'goal_cell_y': ParameterValue(LaunchConfiguration('goal_cell_y'), value_type=int),
             }]),
        Node(package='maze_explorer', executable='maze_metrics', output='screen',
             parameters=[yaml, {'csv_file': LaunchConfiguration('results_file')}]),
    ])
