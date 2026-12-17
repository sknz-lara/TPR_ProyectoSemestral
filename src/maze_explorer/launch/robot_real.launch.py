"""Hardware only. Requires independently running official TurtleBot3 bringup."""
import time
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from maze_explorer.bringup import arguments, stack
from maze_explorer.hardware import preflight


def setup(context):
    a = lambda k: LaunchConfiguration(k).perform(context)
    diagnostic = a('preflight_only').lower() == 'true'
    dry = a('dry_run').lower() == 'true'
    checks = a('hardware_checks').lower() == 'true'
    if not diagnostic and not dry and a('allow_real').lower() != 'true':
        raise RuntimeError('Hardware experimental: exige allow_real:=true tras comprobar LiDAR, parada y watchdog de la base.')
    if not diagnostic and not dry and a('base_watchdog_verified').lower() != 'true':
        raise RuntimeError('Falta verificar físicamente la parada de la base por pérdida de cmd_vel; no habilites esta opción sin comprobarlo.')
    if not diagnostic and a('autostart').lower() == 'true':
        raise RuntimeError('Robot real: autostart prohibido; usa /maze/start después de verificar el entorno.')
    # Build/validate arguments before inspecting the ROS graph. No child is started yet.
    actions = [] if diagnostic else stack(context, False)
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    ctx = Context(); node = None
    try:
        rclpy.init(args=[], context=ctx, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('maze_preflight', context=ctx, enable_rosout=False,
                                 start_parameter_services=False)
        # DDS discovery is asynchronous. This is an inspection, not a distributed lock.
        time.sleep(3.)
        problems = preflight(node)
        if problems: raise RuntimeError('Preflight rechazado:\n  - '+'\n  - '.join(problems))
    finally:
        if node is not None: node.destroy_node()
        if ctx.ok(): ctx.shutdown()
    if diagnostic: return [LogInfo(msg='Preflight ROS correcto (solo grafo DDS; no verifica calidad LiDAR ni watchdog). No se inició navegación.')]
    if not dry and not checks: actions.insert(0,LogInfo(msg='PRUEBA FÍSICA SUPERVISADA: 0.05 m/s, 0.35 rad/s, 8 m de odometría o 600 s mantén parada disponible.'))
    return [LogInfo(msg='Preflight ROS correcto. Bringup externo intacto; movimiento solo tras /maze/start.' if not dry else 'DIAGNÓSTICO SIN MOVIMIENTO: verificaciones propias desactivadas; salida aislada /maze/diagnostic_cmd_vel, sin publicador /cmd_vel.'), *actions]


def generate_launch_description():
    return LaunchDescription([*arguments(real=True), DeclareLaunchArgument('allow_real',default_value='false'), DeclareLaunchArgument('base_watchdog_verified',default_value='false'), DeclareLaunchArgument('preflight_only',default_value='false'), DeclareLaunchArgument('hardware_checks',default_value='true',choices=['true','false'],description='false: prueba física supervisada con límites adicionales; no elimina seguridad esencial'), DeclareLaunchArgument('dry_run',default_value='false',choices=['true','false'],description='true: diagnóstico de una trayectoria sin movimiento'), OpaqueFunction(function=setup)])
