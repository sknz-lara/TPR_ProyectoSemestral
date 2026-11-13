# TPR — Base ROS 2 para exploración de laberintos (sin SLAM)

## Descripcion del Proyecto

- **Informada:** conoce la celda de salida, no conoce el mapa; `astar` o `greedy` eligen rutas dentro de lo observado y exploran fronteras.
- **No informada:** no conoce salida ni mapa; `random`, `wall_right`, `wall_left`, `lrta` o `bfs_frontier` exploran hasta detectar la salida.
- Un mundo ficticio muestra sólo las celdas visibles y mueve el robot **una celda por turno**.
- Registra tiempo, distancia ficticia, cobertura, nodos expandidos, bloqueos y estado en CSV.

## Instrucciones de Uso

En un equipo con ROS 2 Humble instalado:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
ros2 launch maze_explorer demo.launch.py mode:=informed strategy:=astar
```

En otra terminal con ROS 2 y el workspace cargados:

```bash
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
ros2 topic echo /maze/mission_status
# Para detener:
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

Para modo no informado: `ros2 launch maze_explorer demo.launch.py mode:=uninformed strategy:=random`.

## Nodos

| Nodo | Recibe | Publica |
|---|---|---|
| `maze_maze_sim` | `/maze/move_request` | `/maze/observed_map`, `/maze/robot_cell`, `/maze/exit_detected`, `/maze/move_result` |
| `maze_mission` | Mapa observado, celda y resultado | Próxima celda, ruta, estado |
| `maze_metrics` | Celda y estado | CSV en `~/maze_results/demo.csv` |
