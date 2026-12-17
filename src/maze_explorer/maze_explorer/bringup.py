"""Official Cartographer launch and Nav2 lifecycle nodes; only Burger overrides."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from .goal import STRATEGIES, MissionGoal


def share(name): return Path(get_package_share_directory(name))


def arguments():
    return [DeclareLaunchArgument('strategy',default_value='astar',choices=[s for group in STRATEGIES.values() for s in group]),
            DeclareLaunchArgument('goal_x',default_value=''),DeclareLaunchArgument('goal_y',default_value=''),
            DeclareLaunchArgument('goal_tolerance',default_value='.15'),DeclareLaunchArgument('rviz',default_value='false'),
            DeclareLaunchArgument('autostart',default_value='false'),DeclareLaunchArgument('seed',default_value='42'),
            DeclareLaunchArgument('mission_timeout',default_value='900.'),DeclareLaunchArgument('action_timeout',default_value='90.'),
            DeclareLaunchArgument('mission_file',default_value='results/mission_v060.csv'),
            DeclareLaunchArgument('trace_dir',default_value='results'),DeclareLaunchArgument('trace_grids',default_value='true'),
            DeclareLaunchArgument('nav2_params',default_value=str(share('maze_explorer')/'config'/'nav2.yaml'))]


def stack(context,sim,default_goal=None):
    a=lambda k:LaunchConfiguration(k).perform(context)
    if bool(a('goal_x'))!=bool(a('goal_y')): raise ValueError('Indica ambas coordenadas')
    xy=(float(a('goal_x')),float(a('goal_y'))) if a('goal_x') else default_goal
    if xy is None: raise ValueError('Indica goal_x y goal_y')
    spec=MissionGoal(a('strategy'),xy,float(a('goal_tolerance')))
    pkg=share('maze_explorer'); clock={'use_sim_time':sim}; files=[ParameterFile(RewrittenYaml(source_file=a('nav2_params'),root_key='',param_rewrites={'use_sim_time':str(sim).lower()},convert_types=True),allow_substs=True)]
    def nav(package,executable,name=None,remap=()):
        return Node(package=package,executable=executable,output='screen',parameters=files,remappings=list(remap),**({'name':name} if name else {}))
    names=['collision_monitor','velocity_smoother','controller_server','planner_server','behavior_server','bt_navigator']
    mission=Node(package='maze_explorer',executable='maze_mission',output='screen',parameters=[clock,{'strategy':spec.strategy,'goal_x':xy[0],'goal_y':xy[1],'goal_tolerance':spec.tolerance,'seed':int(a('seed')),'autostart':a('autostart').lower()=='true','mission_timeout':float(a('mission_timeout')),'action_timeout':float(a('action_timeout')),'mission_file':a('mission_file'),'trace_dir':a('trace_dir'),'trace_grids':a('trace_grids').lower()=='true'}])
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('turtlebot3_cartographer')/'launch'/'cartographer.launch.py')),
                        launch_arguments={'use_sim_time':str(sim).lower(),'use_rviz':'false','resolution':'0.025'}.items()),
            nav('nav2_collision_monitor','collision_monitor'),
            nav('nav2_velocity_smoother','velocity_smoother',remap=[('cmd_vel','cmd_vel_nav')]),
            nav('nav2_controller','controller_server',remap=[('cmd_vel','cmd_vel_nav')]),
            nav('nav2_planner','planner_server'),nav('nav2_behaviors','behavior_server',remap=[('cmd_vel','cmd_vel_nav')]),
            nav('nav2_bt_navigator','bt_navigator'),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_navigation',output='screen',parameters=[clock,{'autostart':True,'node_names':names}]),
            RegisterEventHandler(OnProcessExit(target_action=mission,on_exit=[EmitEvent(event=Shutdown(reason="El coordinador terminó"))])), mission,
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(pkg/'config'/'mapping.rviz')],parameters=[clock],condition=IfCondition(LaunchConfiguration('rviz')))]
