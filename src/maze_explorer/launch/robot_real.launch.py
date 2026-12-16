"""TurtleBot3 real: bringup embarcado previamente activo. Misión autónoma con estrategia y meta explícitas."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from maze_explorer.bringup import mapping_arguments,mapping_nodes,autonomy_node


def setup(context): return autonomy_node(context,False)


def generate_launch_description():
    return LaunchDescription([*mapping_arguments(),OpaqueFunction(function=setup),*mapping_nodes(False)])
