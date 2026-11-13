# TPR — Maze Explorer v0.2.0

Exploración de laberintos con **ROS 2 Humble, Python y turtlesim**. La simulación dibuja los muros de un nivel `.txt`; el robot virtual gira, avanza una celda y vuelve a decidir según el mapa parcialmente observado.

## Estrategias

- **Informada:** conoce la celda de salida, pero no el mapa. `astar` o `greedy`.
- **No informada:** desconoce salida y mapa. `random`, `wall_left`, `wall_right`, `lrta` o `bfs_frontier`.

## Ejemplo de Ejecución

Desde la raíz del workspace (`~/tpr_proyecto`):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
ros2 launch maze_explorer turtlesim_demo.launch.py \
  maze_file:=$PWD/src/maze_explorer/levels/maze_easy.txt \
  mode:=informed strategy:=astar goal_cell_x:=10 goal_cell_y:=7
```

En **otra terminal**, cuando termine de dibujarse el laberinto:

```bash
source /opt/ros/humble/setup.bash
source ~/tpr_proyecto/install/setup.bash
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
# Estado de la misión:
ros2 topic echo /maze/mission_status
# Detener:
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

## Arquitectura

- **`maze_mission`:** elige la próxima celda y administra `/maze/start` y `/maze/stop`.
- **`maze_turtlesim`:** dibuja el nivel, controla el giro y el avance mediante turtlesim, y publica el mapa observado y la posición.
- **`maze_metrics`:** registra tiempo, distancia, cobertura, bloqueos y resultado de la misión en CSV.

El ciclo es **observar → planificar → mover → confirmar → observar**. Los algoritmos están en `core/`, los nodos ROS 2 en `ros/` y los parámetros en `config/`.

## Resultados y pruebas

Los CSV se guardan en `results/` si inicias el `launch` desde la raíz del workspace; puedes elegir otra ruta mediante `results_file:=...`. La carpeta `results/` está ignorada por Git.

```bash
PYTHONPATH=src/maze_explorer python3 -m pytest -q src/maze_explorer/test
```

**Limitación:** los muros de turtlesim son dibujos; no representan colisiones físicas ni existe odometria con SLAM.
