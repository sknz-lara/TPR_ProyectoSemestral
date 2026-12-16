"""SLAM, RViz, metrics and autonomous missions shared by simulation and real robot."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from maze_explorer.mission_goal import MissionGoal, STRATEGIES


def mapping_arguments():
    share=Path(get_package_share_directory('maze_explorer'))
    return [DeclareLaunchArgument('rviz',default_value='true'),
            DeclareLaunchArgument('slam_params_file',default_value=str(share/'config'/'slam_params.yaml')),
            DeclareLaunchArgument('metrics_file',default_value='results/mapping_v050.csv'),
            DeclareLaunchArgument('autostart',default_value='false'),
            DeclareLaunchArgument('strategy', choices=[s for group in STRATEGIES.values() for s in group]),
            DeclareLaunchArgument('goal_x', description='Meta X en metros, frame map'),
            DeclareLaunchArgument('goal_y', description='Meta Y en metros, frame map'),
            DeclareLaunchArgument('goal_tolerance',default_value='0.15',description='Radio de llegada en metros'),
            DeclareLaunchArgument('mission_file',default_value='results/mission_v050.csv'),
            DeclareLaunchArgument('seed',default_value='42')]


def mapping_nodes(use_sim_time):
    share=Path(get_package_share_directory('maze_explorer')); slam=Path(get_package_share_directory('slam_toolbox'))
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam/'launch'/'online_async_launch.py')),
                launch_arguments={'use_sim_time':'true' if use_sim_time else 'false','slam_params_file':LaunchConfiguration('slam_params_file')}.items()),
            Node(package='rviz2',executable='rviz2',output='screen',arguments=['-d',str(share/'config'/'mapping.rviz')],parameters=[{'use_sim_time':use_sim_time}],condition=IfCondition(LaunchConfiguration('rviz'))),
            Node(package='maze_explorer',executable='maze_metrics',output='screen',parameters=[{'use_sim_time':use_sim_time,'csv_file':ParameterValue(LaunchConfiguration('metrics_file'),value_type=str)}])]


def mission_spec(context):
    def arg(name): return LaunchConfiguration(name).perform(context)
    return MissionGoal(arg('strategy'), (float(arg('goal_x')), float(arg('goal_y'))),
                       float(arg('goal_tolerance')))


def autonomy_node(context,use_sim_time,spec=None):
    def arg(name): return LaunchConfiguration(name).perform(context)
    spec=spec if spec is not None else mission_spec(context)
    share=Path(get_package_share_directory('maze_explorer'))
    params={'use_sim_time':use_sim_time,'strategy':spec.strategy,'goal_x':spec.xy[0],'goal_y':spec.xy[1],
            'goal_tolerance':spec.tolerance,'seed':int(arg('seed')),
            'autostart':arg('autostart').lower()=='true','mission_file':arg('mission_file')}
    return [Node(package='maze_explorer',executable='maze_velocity_guard',output='screen'),
            Node(package='maze_explorer',executable='maze_mission',output='screen',parameters=[str(share/'config'/'navigation.yaml'),params])]
