from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('maze_explorer')
    yaml = join(share, 'config', 'demo.yaml')
    maze = join(share, 'levels', 'maze_easy.txt')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='informed'),
        DeclareLaunchArgument('strategy', default_value='astar'),
        DeclareLaunchArgument('goal_cell_x', default_value='15'),
        DeclareLaunchArgument('goal_cell_y', default_value='9'),
        DeclareLaunchArgument('maze_file', default_value=maze),
        Node(package='maze_explorer', executable='maze_maze_sim', output='screen',
             parameters=[yaml, {'maze_file': LaunchConfiguration('maze_file')}]),
        Node(package='maze_explorer', executable='maze_mission', output='screen',
             parameters=[yaml, {
                 'mode': LaunchConfiguration('mode'),
                 'strategy': LaunchConfiguration('strategy'),
                 'goal_cell_x': ParameterValue(LaunchConfiguration('goal_cell_x'), value_type=int),
                 'goal_cell_y': ParameterValue(LaunchConfiguration('goal_cell_y'), value_type=int),
             }]),
        Node(package='maze_explorer', executable='maze_metrics', output='screen',
             parameters=[yaml]),
    ])
