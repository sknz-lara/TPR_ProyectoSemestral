# TPR — Maze Explorer 0.4.0

Proyecto académico de exploración de laberintos en Python, ROS 2 Humble,
Gazebo Classic, TurtleBot3 Burger y SLAM Toolbox. El workspace contiene un
único paquete activo: `maze_explorer`.

## Alcance actual

Hay dos entornos de ejecución: **Gazebo** y **robot real**. Ambos utilizan las
mismas interfaces ROS, SLAM Toolbox, RViz y registro de métricas. El movimiento
se realiza por teleoperación estándar de TurtleBot3. Los algoritmos de búsqueda,
exploración y el prototipo de controlador están disponibles como módulos Python
comunes, pero **no están conectados a los motores ni al mapa de SLAM todavía**.
No existe una misión autónoma funcional en los dos entornos físicos.

El entorno discreto y Turtlesim ya no forman parte de la ejecución principal.
Se mantiene una copia de Turtlesim y el paquete `slam` original en `legacy/`,
excluido por `COLCON_IGNORE`.

## Requisitos y compilación

Ubuntu 22.04, Python 3.10, ROS 2 Humble y Gazebo Classic (no Gazebo Sim / Harmonic).
En el computador de trabajo, desde la raíz de este repositorio:

```bash
source /opt/ros/humble/setup.bash
# Si rosdep aún no está inicializado: sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon list
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

`colcon list` debería mostrar únicamente `maze_explorer`. Si vienes de una
versión anterior, elimina sus directorios generados `build/`, `install/` y `log/`
antes de recompilar; los ejecutables antiguos no deben quedar instalados.

En cada terminal nueva, vuelve a cargar `/opt/ros/humble/setup.bash` y
`install/setup.bash` desde la raíz del workspace. No uses overlays de otra
versión del paquete ni de la copia de Turtlesim.

## 1. Simulación en Gazebo

```bash
ros2 launch maze_explorer gazebo.launch.py maze:=easy
```

Niveles: `basic`, `easy`, `hard`. Se puede sustituir por un archivo propio:

```bash
ros2 launch maze_explorer gazebo.launch.py \
  maze_file:="$PWD/src/maze_explorer/levels/maze_basic.txt" gui:=true rviz:=true
```

El generador SDF crea paredes con colisiones, suelo y marcadores visuales de
inicio y salida. `S` está en (0, 0) del mundo, el eje Y de Gazebo apunta hacia
arriba respecto al texto y `E` no se publica como detección de salida. El modelo
Burger se copia a un directorio temporal y se configura `odometry_source=0`
(encoders); los archivos instalados no se modifican. SLAM usa `/clock`, no la
posición de verdad del simulador. Los parámetros `cell_size` y `wall_height`
se expresan en metros (0.50 por defecto).

Comprobación de las interfaces, en otra terminal:

```bash
ros2 run maze_explorer maze_slam_check --timeout 60 --ros-args -p use_sim_time:=true
```

## 2. Robot real

En el computador embarcado del TurtleBot3, con ROS 2 Humble, OpenCR y el LiDAR
configurados según el modelo Burger (no ejecutar Gazebo):

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

En el computador de trabajo (workspace compilado y entorno cargado):

```bash
ros2 launch maze_explorer robot_real.launch.py
```

Este launch supone que el robot ya publica `/scan`, `/odom` y las TF de su
bringup. No arranca un segundo driver ni publica transformaciones de odometría.
Ambos equipos deben compartir `ROS_DOMAIN_ID`, tener comunicación DDS y relojes
sincronizados; `use_sim_time` es `false`. Si se usa un overlay en el robot,
cárgalo antes de ejecutar su bringup. Comprueba las interfaces:

```bash
ros2 run maze_explorer maze_slam_check --timeout 60
```

El comprobador es diagnóstico puntual de datos y TF, no un monitor de seguridad
ni una autorización de movimiento. No exige `/clock` en el robot real.

## Control manual (común)

En otra terminal del computador de trabajo:

```bash
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard
```

La teleoperación publica `geometry_msgs/msg/Twist` en `/cmd_vel`. No hay un
publicador de velocidad autónoma en `maze_explorer`. Usa una sola fuente de
velocidad, comprueba la parada y el espacio libre antes de conducir el robot
real; la teleoperación no evita obstáculos. Para terminar, detén primero el
robot con el comando de parada del teleop y verifica que esté inmóvil. No se
ha validado el comportamiento de parada ante pérdida de conexión.

## SLAM y métricas (común)

Los dos launches usan `config/slam_params.yaml` y `config/mapping.rviz`.
Argumentos comunes: `rviz:=false`, `slam_params_file:=/ruta/params.yaml` y
`metrics_file:=/ruta/registro.csv`. Los valores SLAM se conservan de la versión
original; se deberán calibrar con el LiDAR real. Guarda un mapa con:

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/mapa"
```

El nodo `maze_metrics` no inicia movimientos. Registra sesiones manuales por
petición y guarda una fila CSV al detener el registro (por defecto,
`results/mapping.csv`, relativo al directorio desde el que se lanza ROS):

```bash
ros2 service call /maze/metrics/start std_srvs/srv/Trigger '{}'
# Conducir el robot manualmente.
# Detener el robot desde teleop antes de detener el registro.
ros2 service call /maze/metrics/stop std_srvs/srv/Trigger '{}'
```

Los servicios requieren un mapa y odometría válidos recibidos previamente. Se
pueden repetir sesiones sin reiniciar el nodo. Termina el registro antes de
cerrar el launch; no se guarda una sesión activa automáticamente al salir.

| Métrica | Fuente / significado |
| --- | --- |
| `elapsed_s` | Reloj ROS: tiempo de simulación o del robot real |
| `distance_m` | Suma de desplazamientos XY de `/odom` durante la sesión (m) |
| `known_cells`, `map_cells`, `resolution_m` | Último `OccupancyGrid` válido recibido |
| `known_area_m2` | Celdas conocidas (libres u ocupadas) × resolución² |
| `coverage_pct` | Celdas conocidas / celdas del mapa actual × 100 |
| `expanded_nodes`, `replans`, `blocked_goals`, `visited_cells` | Reservadas para una misión autónoma real |
| `collision_events`, `strategy` | No medidos en teleoperación; quedan vacíos |
| `environment`, `mode`, `status`, `timestamp_utc` | Contexto de la sesión; `mode=manual`, `status=stopped` salvo anomalías |

La cobertura **no** es el porcentaje del laberinto verdadero explorado. SLAM
puede ampliar o desplazar el mapa; para comparar estrategias deberá fijarse una
región de evaluación común. La distancia es una estimación odométrica, no una
medida de verdad; no reinicies la odometría ni el mundo durante el registro. Se
señalan reinicios temporales observados e insuficiencia de muestras; no hay
validación de frescura continua ni corrección de saltos espaciales. Los campos
no medidos quedan vacíos, no se inventan ceros ni resultados de éxito. El nuevo
CSV tiene una cabecera distinta de la antigua: usa un archivo nuevo.

## Algoritmos conservados

`planning/` no importa ROS ni conoce el laberinto verdadero. `Grid` trabaja con
valores de ocupación de 0 a 100 y -1 (desconocido), resolución, origen, yaw e
inflación opcional. Los caminos usan vecinos cardinales y celdas libres
conocidas. `search.py` conserva A*, greedy, BFS, DFS y LRTA*. El planificador
conserva los modos **informado** y **no informado**, que son modalidades
algorítmicas, no entornos de ejecución:

| Modalidad | Estrategias | Comportamiento |
| --- | --- | --- |
| Informada | `astar`, `greedy` | Meta conocida; si no es alcanzable, selecciona una frontera |
| No informada | `random` | Frontera aleatoria reproducible por semilla |
| No informada | `wall_left`, `wall_right` | Preferencia de giro y alternativas de frontera |
| No informada | `lrta` | Heurística aprendida y BFS si no llega al objetivo |
| No informada | `bfs_frontier` | Frontera alcanzable cercana mediante BFS |

Ejemplo de uso de la biblioteca, **no es un launch ni mueve un robot**:

```python
from maze_explorer.planning.grid import Grid
from maze_explorer.planning.explorer import ExplorationPlanner

observed = Grid(5, 1, [0, 0, 0, -1, -1])
planner = ExplorationPlanner('informed', 'astar')
planner.observe_position((0, 0))
decision = planner.plan(observed, (0, 0), goal=(4, 0))
print(decision.path, decision.expanded, decision.reason)
```

`Decision.expanded` incluye las expansiones de las búsquedas internas
(incluido BFS de alcanzabilidad y búsquedas fallidas); en seguimiento local de
pared se cuenta una decisión. No equivale exactamente al contador antiguo.
La memoria de visitas, destinos y LRTA debe reiniciarse o reproyectarse cuando
cambie la geometría de un mapa SLAM. No se ofrece ese adaptador todavía.

`control/motion.py` conserva el prototipo de giro, avance y frenado progresivo.
Exige límites explícitos de velocidad y aceleración en unidades SI. No está
conectado a `/cmd_vel`, no incluye prevención de colisiones ni ha sido calibrado
para TurtleBot3; no debe activarse directamente sobre el robot.

## Estructura

```text
src/maze_explorer/
  maze_explorer/
    planning/      # grid, search, explorer
    control/       # prototipo de controlador local
    simulation/    # generador SDF y herramienta de conversión
    nodes/         # diagnóstico SLAM y registro de métricas
    bringup.py     # acciones de launch comunes
    metrics.py     # modelo de datos y CSV
  launch/
    gazebo.launch.py
    robot_real.launch.py
  config/
  levels/
  setup.py, setup.cfg, package.xml, resource/
legacy/
  COLCON_IGNORE
  slam/            # paquete legado original, sin modificaciones
  turtlesim/       # copia independiente con sus propias dependencias
```

`maze_to_sdf` permite exportar el mundo físico sin iniciar otro simulador:

```bash
ros2 run maze_explorer maze_to_sdf src/maze_explorer/levels/maze_easy.txt /tmp/maze.world
```

## Integración autónoma pendiente

1. Consumir `/map` y TF `map -> base_footprint` con tiempos coherentes; convertir
   a `Grid` y representar objetivos en metros, no en índices de un mapa mutable.
2. Integrar el planificador con el controlador o una acción de navegación real;
   ajustar resolución, inflación/huella, tolerancias, velocidades y aceleración.
3. Comprobar datos obsoletos, obstáculos reales (LiDAR), pérdida de TF, límites
   de movimiento, cancelación, timeout y parada segura. Resolver la exclusión
   entre teleoperación y navegación autónoma.
4. Definir la detección de salida sin leer `E` del mapa verdadero, así como
   criterios verificables de éxito, fallo y finalización de exploración.
5. Conectar los contadores de estrategia, bloqueo y eventos de contacto reales
   al CSV y realizar experimentos equivalentes en ambos entornos.

Estos puntos no están implementados y no se simulan mediante tópicos ficticios.
El detalle de cambios y las comprobaciones efectuadas está en `REFACTORIZACION.md`.
