"""TurtleBot3 Burger en Gazebo Classic, con odometría de encoders y SLAM."""
from pathlib import Path
import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, ExecuteProcess)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maze_explorer.bringup import mapping_arguments, mapping_nodes, autonomy_node, mission_spec
from maze_explorer.simulation.gazebo_world import MazeWorld
from maze_explorer.simulation.evaluation import initial_to_world


def setup_gazebo(context):
    share = Path(get_package_share_directory('maze_explorer'))
    tb = Path(get_package_share_directory('turtlebot3_gazebo'))
    gazebo = Path(get_package_share_directory('gazebo_ros'))

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    spec = mission_spec(context)
    maze_file = arg('maze_file') or str(share / 'levels' / f'maze_{arg("maze")}.json')
    maze = MazeWorld.load(maze_file)
    goal_world = initial_to_world(maze, *spec.xy)
    model = ET.parse(tb / 'models' / 'turtlebot3_burger' / 'model.sdf')
    urdf = (tb / 'urdf' / 'turtlebot3_burger.urdf').read_text(encoding='utf-8')
    plugin = model.find(".//plugin[@filename='libgazebo_ros_diff_drive.so']")
    if plugin is None:
        raise RuntimeError('Se necesita el modelo Burger de Gazebo Classic (ROS 2 Humble)')
    source = plugin.find('odometry_source')
    if source is None:
        source = ET.SubElement(plugin, 'odometry_source')
    source.text = '0'  # ENCODER; no usar la posición real de Gazebo como odometría.

    # Add contact sensors to each link collision; filter wall contacts in evaluator.
    contact_sensors = False
    for link in (model.findall('.//model/link') if arg('contacts').lower()=='true' else []):
        for index, collision in enumerate(link.findall('collision')):
            sensor = ET.SubElement(link, 'sensor', name=f'maze_contact_{index}', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '20'
            ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = collision.attrib['name']
            bumper = ET.SubElement(sensor, 'plugin', name=f'maze_bumper_{link.attrib["name"]}_{index}', filename='libgazebo_ros_bumper.so')
            ros = ET.SubElement(bumper, 'ros')
            ET.SubElement(ros, 'namespace').text = '/maze_sim'
            ET.SubElement(ros, 'remapping').text = 'bumper_states:=contacts'
            ET.SubElement(bumper, 'frame_name').text = link.attrib['name']
            contact_sensors = True
    temporary = tempfile.TemporaryDirectory(prefix='maze_gazebo_')
    try:
        world = maze.write(Path(temporary.name) / 'maze.world')
        robot = Path(temporary.name) / 'burger.sdf'
        model.write(robot, encoding='utf-8', xml_declaration=False)
    except Exception:
        temporary.cleanup()
        raise

    def cleanup(_context):
        temporary.cleanup()
        return []

    model_path = os.pathsep.join(filter(None, [str(tb / 'models'),
                                             context.environment.get('GAZEBO_MODEL_PATH', '')]))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        LogInfo(msg=f'Mundo: {maze_file}; inicio={maze.start}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch' / 'gazebo.launch.py')),
            launch_arguments={'world': str(world), 'gui': 'false'}.items(),
        ),
        *([ExecuteProcess(cmd=['gzclient'], output='screen')] if arg('gui').lower()=='true' else []),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'burger', '-file', str(robot), '-x', str(maze.start[0]), '-y', str(maze.start[1]),
                        '-z', '0.01', '-Y', str(maze.start[2]), '-timeout', '120']),
        Node(package='maze_explorer', executable='maze_evaluator', output='screen',
             parameters=[{'use_sim_time': True, 'goal_world_x': goal_world[0], 'goal_world_y': goal_world[1],
                          'goal_tolerance': spec.tolerance, 'evaluation_file': arg('evaluation_file'),
                          'contact_sensors': contact_sensors, 'scenario_file': str(Path(maze_file).resolve())}]),
        *autonomy_node(context, True, spec),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maze', default_value='easy', choices=['basic', 'easy', 'hard', 'irregular']),
        DeclareLaunchArgument('maze_file', default_value='', description='Escenario JSON personalizado'),
        DeclareLaunchArgument('evaluation_file', default_value='results/evaluation_v050.csv'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('contacts', default_value='true'),
        *mapping_arguments(),
        OpaqueFunction(function=setup_gazebo),
        *mapping_nodes(use_sim_time=True),
    ])
