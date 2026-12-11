from pathlib import Path
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maze_explorer.core.gazebo_world import MazeWorld


def _setup(context):
    share=Path(get_package_share_directory('maze_explorer'))
    tb=Path(get_package_share_directory('turtlebot3_gazebo'))
    gazebo=Path(get_package_share_directory('gazebo_ros'))
    arg=lambda name: LaunchConfiguration(name).perform(context)
    maze_file=arg('maze_file') or str(share/'levels'/f'maze_{arg("maze")}.txt')
    maze=MazeWorld.load(maze_file,float(arg('cell_size')),float(arg('wall_height')))
    model=tb/'models'/'turtlebot3_burger'/'model.sdf'
    urdf=(tb/'urdf'/'turtlebot3_burger.urdf').read_text(encoding='utf-8')
    # Temporary files stay alive until launch shutdown, never modify installed assets.
    temp=tempfile.TemporaryDirectory(prefix='maze_gazebo_')
    world=maze.write(Path(temp.name)/'maze.world')
    # Explicitly select encoder odometry instead of the plugin default WORLD.
    import xml.etree.ElementTree as ET
    tree=ET.parse(model)
    plugin=tree.find(".//plugin[@filename='libgazebo_ros_diff_drive.so']")
    if plugin is None:
        raise RuntimeError('Modelo Burger incompatible: falta gazebo_ros_diff_drive')
    source=plugin.find('odometry_source')
    if source is None:
        source=ET.SubElement(plugin,'odometry_source')
    source.text='0'
    robot=Path(temp.name)/'burger.sdf'
    tree.write(robot, encoding='utf-8', xml_declaration=False)
    def cleanup(_context):
        temp.cleanup()
        return []
    model_path=os.pathsep.join(filter(None,[str(tb/'models'),context.environment.get('GAZEBO_MODEL_PATH','')]))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH',model_path),
        LogInfo(msg=f'Mundo: {maze_file}; S=(0,0); yaw={maze.start_yaw:.3f} rad'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/'launch'/'gazebo.launch.py')),
                                 launch_arguments={'world':str(world),'gui':arg('gui')}.items()),
        Node(package='robot_state_publisher',executable='robot_state_publisher',output='screen',
             parameters=[{'robot_description':urdf,'use_sim_time':True}]),
        Node(package='gazebo_ros',executable='spawn_entity.py',output='screen',
             arguments=['-entity','burger','-file',str(robot),'-x','0','-y','0','-z','0.01',
                        '-Y',str(maze.start_yaw),'-timeout','120']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch'/'slam_mapping.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('slam')),
                                 launch_arguments={'use_sim_time':'true','slam_params_file':arg('slam_params_file')}.items()),
        Node(package='rviz2',executable='rviz2',output='screen',
             arguments=['-d',str(share/'config'/'gazebo.rviz')],
             parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share=Path(get_package_share_directory('maze_explorer'))
    return LaunchDescription([
        DeclareLaunchArgument('maze',default_value='easy',choices=['basic','easy','hard']),
        DeclareLaunchArgument('maze_file',default_value='',description='TXT personalizado; tiene prioridad sobre maze'),
        DeclareLaunchArgument('cell_size',default_value='0.50'),
        DeclareLaunchArgument('wall_height',default_value='0.50'),
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('slam',default_value='true'),
        DeclareLaunchArgument('slam_params_file',default_value=str(share/'config'/'slam_params.yaml')),
        OpaqueFunction(function=_setup),
    ])
