"""Gazebo Classic: custom world, official Burger model, encoder odometry."""
import os
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, RegisterEventHandler, ExecuteProcess, LogInfo
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from maze_explorer.bringup import share,arguments,stack
from maze_explorer.world import MazeWorld
from maze_explorer.evaluation import initial_to_world


def setup(context):
    a=lambda k:LaunchConfiguration(k).perform(context)
    tb=share('turtlebot3_gazebo'); pkg=share('maze_explorer')
    maze=MazeWorld.load(a('maze_file') or pkg/'levels'/f'maze_{a("maze")}.json')
    tmp=tempfile.TemporaryDirectory(prefix='maze060_'); path=Path(tmp.name)
    world=maze.write(path/'maze.world'); robot=path/'burger.sdf'
    model=ET.parse(tb/'models'/'turtlebot3_burger'/'model.sdf')
    plugin=model.find(".//plugin[@filename='libgazebo_ros_diff_drive.so']")
    if plugin is None: raise RuntimeError('Modelo Burger de Gazebo Classic requerido')
    source=plugin.find('odometry_source')
    if source is None: source=ET.SubElement(plugin,'odometry_source')
    source.text='0'
    evaluate=a('evaluate').lower()=='true'
    if evaluate:
        for link in model.findall('.//model/link'):
            for i,collision in enumerate(link.findall('collision')):
                sensor=ET.SubElement(link,'sensor',name=f'maze_contact_{i}',type='contact')
                ET.SubElement(sensor,'always_on').text='true'
                ET.SubElement(sensor,'update_rate').text='20'
                ET.SubElement(ET.SubElement(sensor,'contact'),'collision').text=collision.attrib['name']
                bumper=ET.SubElement(sensor,'plugin',name=f'maze_bumper_{link.attrib["name"]}_{i}',filename='libgazebo_ros_bumper.so')
                ros=ET.SubElement(bumper,'ros'); ET.SubElement(ros,'namespace').text='/maze_sim'
                ET.SubElement(ros,'remapping').text='bumper_states:=contacts'
                ET.SubElement(bumper,'frame_name').text=link.attrib['name']
    model.write(robot,encoding='utf-8',xml_declaration=False)
    goal=initial_to_world(maze,float(a('goal_x')),float(a('goal_y'))) if a('goal_x') and a('goal_y') else maze.exit
    observer=[Node(package='maze_explorer',executable='maze_evaluator',output='screen',parameters=[{'use_sim_time':True,'goal_world_x':goal[0],'goal_world_y':goal[1],'goal_tolerance':float(a('goal_tolerance')),'evaluation_file':a('evaluation_file'),'contact_sensors':True,'scenario_file':str(Path(a('maze_file') or pkg/'levels'/f'maze_{a("maze")}.json').resolve())}])] if evaluate else []
    urdf=(tb/'urdf'/'turtlebot3_burger.urdf').read_text()
    def cleanup(_): tmp.cleanup(); return []
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            SetEnvironmentVariable('GAZEBO_MODEL_PATH',os.pathsep.join(filter(None,[str(tb/'models'),context.environment.get('GAZEBO_MODEL_PATH','')]))),
            SetEnvironmentVariable('TURTLEBOT3_MODEL','burger'),LogInfo(msg=f'Meta predeterminada map={maze.goal_in_initial_frame()}'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('gazebo_ros')/'launch'/'gazebo.launch.py')),launch_arguments={'world':str(world),'gui':'false'}.items()),
            *([ExecuteProcess(cmd=['gzclient'],output='screen')] if a('gui').lower()=='true' else []),
            Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':urdf,'use_sim_time':True}],output='screen'),
            Node(package='gazebo_ros',executable='spawn_entity.py',arguments=['-entity','burger','-file',str(robot),'-x',str(maze.start[0]),'-y',str(maze.start[1]),'-z','0.01','-Y',str(maze.start[2]),'-timeout','120'],output='screen'),
            *observer,*stack(context,True,maze.goal_in_initial_frame())]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('maze',default_value='basic',choices=['basic','easy','hard','irregular']),DeclareLaunchArgument('maze_file',default_value=''),DeclareLaunchArgument('gui',default_value='true'),DeclareLaunchArgument('evaluate',default_value='false'),DeclareLaunchArgument('evaluation_file',default_value='results/evaluation_v060.csv'),*arguments(),OpaqueFunction(function=setup)])
