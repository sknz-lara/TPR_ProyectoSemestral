"""Experimental hardware launch, deliberately opt-in until validated."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from maze_explorer.bringup import arguments,stack

def setup(context):
    if LaunchConfiguration('allow_real').perform(context).lower()!='true':
        raise RuntimeError('Robot real no validado; primero verifica sensores y seguridad en simulación.')
    return stack(context,False)

def generate_launch_description():
    return LaunchDescription([*arguments(),DeclareLaunchArgument('allow_real',default_value='false'),OpaqueFunction(function=setup)])
