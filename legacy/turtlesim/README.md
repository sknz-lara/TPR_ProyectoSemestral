# Copia independiente de Turtlesim (0.3.0)

Para ejecutarla, copia **este directorio completo** fuera del workspace
principal a un workspace nuevo (por ejemplo, `~/tpr_turtlesim_legacy`). No quites
el `COLCON_IGNORE` de `legacy/` ni cargues el overlay del paquete activo. Ambos
paquetes comparten el nombre ROS `maze_explorer` por compatibilidad histórica.

En un shell nuevo, desde la copia independiente:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
ros2 launch maze_explorer turtlesim_demo.launch.py \
  mode:=informed strategy:=astar goal_cell_x:=10 goal_cell_y:=7
```

En otra terminal con el mismo overlay y después de terminar de dibujar el nivel:

```bash
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
ros2 topic echo /maze/mission_status
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

El CSV se escribe en `results/turtlesim.csv`. La copia mantiene el protocolo
original de mapa parcial, celdas discretas y detección de salida simulada. No
usa SLAM Toolbox ni representa colisiones físicas reales. Su código no debe
usarse para conducir el TurtleBot3.
