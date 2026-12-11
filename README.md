# TPR — Maze Explorer v0.3.0

Exploración de laberintos con **ROS 2 Humble, Python, Turtlesim, Gazebo y SLAM Toolbox**. Los laberintos se definen mediante archivos `.txt` y pueden ejecutarse en dos entornos de simulación:

- **Turtlesim:** exploración autónoma mediante un mapa parcialmente observado y desplazamientos discretos.
- **Gazebo:** simulación física con TurtleBot3 Burger, colisiones, odometría y LiDAR simulado para la construcción de mapas mediante SLAM.

## Estrategias

- **Informada:** conoce la celda de salida, pero no el mapa. `astar` o `greedy`.
- **No informada:** desconoce salida y mapa. `random`, `wall_left`, `wall_right`, `lrta` o `bfs_frontier`.

## Ejemplo de ejecución

Desde la raíz del workspace (`~/tpr_proyecto`):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
```

### Turtlesim

```bash
ros2 launch maze_explorer turtlesim_demo.launch.py \
  maze_file:=$PWD/src/maze_explorer/levels/maze_easy.txt \
  mode:=informed strategy:=astar goal_cell_x:=10 goal_cell_y:=7
```

En **otra terminal**, cuando termine de dibujarse el laberinto:

```bash
source /opt/ros/humble/setup.bash
source ~/tpr_proyecto/install/setup.bash

# Iniciar:
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
# Estado de la misión:
ros2 topic echo /maze/mission_status
# Detener:
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

### Gazebo y SLAM

```bash
ros2 launch maze_explorer gazebo_demo.launch.py maze:=basic
```

Los niveles disponibles son `basic`, `easy` y `hard`.

En **otra terminal**, para controlar el robot:

```bash
source /opt/ros/humble/setup.bash
source ~/tpr_proyecto/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard
```

SLAM Toolbox construye el mapa a partir de las mediciones del LiDAR y la odometría del robot. El mapa se visualiza mediante RViz2.

Para comprobar la recepción de sensores, mapa y transformaciones:

```bash
ros2 run maze_explorer maze_slam_check --timeout 60
```

## Arquitectura

- **`maze_mission`:** elige la próxima celda y administra `/maze/start` y `/maze/stop`.
- **`maze_turtlesim`:** dibuja el nivel, controla el desplazamiento y publica el mapa observado y la posición.
- **`maze_metrics`:** registra tiempo, distancia, cobertura, bloqueos y resultado de la misión en CSV.
- **`gazebo_world`:** convierte los niveles `.txt` en mundos SDF con geometría física y colisiones.
- **`slam_toolbox`:** construye el mapa de ocupación y estima la localización del robot.
- **`maze_slam_check`:** verifica la disponibilidad de sensores, mapa y transformaciones TF.

Los algoritmos están en `core/`, los nodos ROS 2 en `ros/`, los parámetros en `config/` y los laberintos en `levels/`.

## Resultados y pruebas

Los CSV de las misiones en Turtlesim se guardan en `results/`. Puedes elegir otra ruta mediante `results_file:=...`. La carpeta `results/` está ignorada por Git.

```bash
PYTHONPATH=src/maze_explorer python3 -m pytest -q src/maze_explorer/test
```

**Limitaciones:** los muros de Turtlesim son dibujos y no representan colisiones físicas. Gazebo incorpora simulación física y SLAM, pero actualmente utiliza control manual; la integración de los algoritmos de exploración autónoma permanece pendiente. La visualización mediante RViz2 puede presentar problemas gráficos en entornos virtualizados.