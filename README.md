# TPR — Maze Explorer v0.6.0

Exploración autónoma de laberintos desconocidos con TurtleBot3 Burger, ROS 2 Humble, Gazebo Classic, Cartographer y Nav2. Esta versión sustituye la navegación manual de v0.5.x: el código propio selecciona **qué explorar** y Nav2 decide **cómo desplazarse**.

## Instalación (Ubuntu 22.04, ROS 2 Humble)

Conservar la v0.5.3 como respaldo. Descomprimir el ZIP en un workspace nuevo (no superponer `src` sobre una versión anterior). El paquete sigue llamándose `maze_explorer`.

```bash
sudo apt update
sudo apt install ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-cartographer ros-humble-turtlebot3-bringup \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-collision-monitor ros-humble-gazebo-plugins \
  ros-humble-rviz2 python3-numpy python3-scipy python3-skimage python3-networkx
```

Desde el directorio descomprimido (que contiene `src/`):

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --packages-select maze_explorer
source install/setup.bash
```

Si `rosdep` no está inicializado: `sudo rosdep init` (solo una vez) y `rosdep update`. En todas las nuevas terminales cargar Humble y el `install/setup.bash` de **este** workspace. No ejecutar simultáneamente la versión anterior, un segundo SLAM o Nav2.

## Primera prueba en Gazebo

```bash
ros2 launch maze_explorer gazebo.launch.py maze:=basic strategy:=astar rviz:=false autostart:=false
```

El launch inicia Gazebo Classic, el Burger con odometría de encoders, Cartographer, Nav2 y el coordinador. No es necesario lanzar por separado SLAM ni Nav2. `rviz:=true` permite ver mapa, LiDAR, grafo y plan; `gui:=false` desactiva la ventana de Gazebo. En VirtualBox, si RViz presenta errores gráficos, iniciar aparte con `LIBGL_ALWAYS_SOFTWARE=1 rviz2 --ros-args -p use_sim_time:=true` y abrir `src/maze_explorer/config/mapping.rviz`.

En otra terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /collision_monitor
ros2 topic echo /map --once --field info
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
ros2 topic echo /maze/mission_status
```

Nav2 debe estar `active`. Si se necesita comprobar Nav2 aislado antes de iniciar la misión, usar un objetivo de RViz (2D Goal Pose, en espacio libre conocido) o `ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose` con una pose válida en `map`. No enviar objetivos manuales mientras la misión está activa. Detener con:

```bash
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

La detención cancela el objetivo de Nav2. El estado `canceling` indica cancelación pendiente; esperar un estado final antes de iniciar otra misión. Reiniciar todo el lanzamiento entre ensayos para reiniciar el mapa. Ctrl+C en el launch apaga los componentes del experimento.

### Argumentos

| Argumento | Predeterminado / opciones |
|---|---|
| `maze` | `basic`, `easy`, `hard`, `irregular` |
| `maze_file` | JSON personalizado; sustituye `maze` |
| `strategy` | `astar`, `greedy`, `random`, `wall_left`, `wall_right`, `lrta`, `bfs_frontier` |
| `goal_x`, `goal_y` | Ambos omitidos: salida del JSON transformada al marco inicial; ambos explícitos: meta en metros en `map` |
| `goal_tolerance` | `0.15` m |
| `autostart` | `false`; `true` solicita la misión al iniciar |
| `rviz`, `gui` | `false`, `true` respectivamente |
| `mission_timeout`, `action_timeout` | `600.0`, `90.0` segundos de reloj ROS |
| `seed` | `42` |
| `mission_file` | `results/mission_v060.csv` |
| `trace_dir`, `trace_grids` | `results`, `true`; usar `trace_grids:=false` para reducir escritura de cuadrículas |
| `evaluate` | `false`; `true` habilita evaluador de verdad física y contactos |
| `evaluation_file` | `results/evaluation_v060.csv` |
| `nav2_params` | YAML incluido, modificable |

Ejemplo de evaluación:

```bash
ros2 launch maze_explorer gazebo.launch.py maze:=easy strategy:=bfs_frontier \
  autostart:=true evaluate:=true gui:=false rviz:=false
```

La meta predeterminada del escenario `basic` es `(3.85, -1.0)` respecto al inicio. Se presupone que Cartographer inicia el marco `map` cerca del marco inicial del robot; el evaluador independiente mide la diferencia. Si se cambia el marco, ajustar las coordenadas de la meta. No usar la pose verdadera de Gazebo en el coordinador.

## Arquitectura

```
Gazebo / TurtleBot3 -> /scan + /odom + TF -> Cartographer -> /map
                                        -> Nav2 costmaps
/map + /global_costmap/costmap + TF -> maze_mission -> /navigate_to_pose (acción Nav2)
Nav2 controller / behaviors -> /cmd_vel_nav -> velocity_smoother
    -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel -> Burger
```

Un único nodo propio por defecto. El evaluador es opcional. Nav2 inicia sus propios nodos de ciclo de vida; el número total de nodos ROS no necesariamente disminuye. No se inicia AMCL ni map_server y no se ejecuta SLAM Toolbox simultáneamente con Cartographer.

- `environment.py`: alineación de mapas, fronteras libre/desconocido y grafo de decisiones. NetworkX, SciPy y skeletonize de scikit-image. Usa exclusivamente mapa observado y costmap global; no utiliza la geometría del escenario. Los corredores se contraen a aristas y se conservan puntos de decisión y observación. El grafo de navegación se recalcula sobre información actual, sin subdivisión fija cada 35 cm. Se fusionan bifurcaciones cercanas conectadas y se ignoran pequeñas islas desconocidas para la topología, nunca para autorizar movimiento. Los destinos intermedios necesitan holgura estimada mínima de 0,19 m y coste de Nav2 ≤ 78/100. La clasificación de ocupación de Cartographer y la capa estática de Nav2 usan el umbral 65.
- `strategies.py`: políticas intercambiables. A* minimiza g+h al elegir una frontera y usa A* de NetworkX para la ruta abstracta; Greedy minimiza h; Random elige con semilla; BFS prioriza saltos topológicos; Wall Left/Right priorizan ramas según ángulo (no son seguimiento continuo de pared); LRTA* actualiza una heurística local hacia una frontera intermedia. La memoria conserva identificadores métricos aproximados, conexiones históricas y observaciones pendientes o aplazadas. Se evalúan alternativas de todo el componente alcanzable, no solo las locales. Las conexiones antiguas no autorizan movimiento: deben validarse sobre el grafo actual. Alcanzar una frontera no la agota automáticamente; se comprueba su evidencia desconocida en actualizaciones posteriores. Solo A* y Greedy reciben la meta final; las demás políticas no reciben sus coordenadas.
- `mission.py`: máquina de estados pequeña, cancelación asíncrona, TF, métricas CSV, marcadores RViz. Utiliza directamente la acción oficial `NavigateToPose` de Nav2 en lugar de envolverla con Simple Commander; así evita un segundo nodo y llamadas bloqueantes. No publica velocidades.
- `goal.py`: contrato de misión y verificación independiente de llegada. La llegada por SLAM no demuestra por sí sola la llegada física.
- `world.py` y `world_cli.py`: generador SDF de los cuatro JSON conservados. `ros2 run maze_explorer maze_to_sdf escenario.json salida.world`.
- `evaluator.py` / `evaluation.py`: observador opcional de posición física, contactos con paredes, cobertura y error de localización. No alimenta la misión.
- `bringup.py` y `config/nav2.yaml`: configuración Humble de los componentes oficiales. NavFn (Dijkstra) común a todas las estrategias, DWB, comportamientos de recuperación, suavizador y Collision Monitor.

La comparación es de **decisiones de exploración**, no de trayectorias clásicas exactas: Nav2 puede escoger otro camino viable hacia el destino seleccionado. Cuando A* y Greedy ya ven la meta, ambas pueden enviarla directamente. A* en mapa parcial no garantiza óptimo global. No se implementa un seguidor de pared de bajo nivel ni una exploración m-explore independiente. Estas distinciones deben mantenerse en el informe académico.

## Diagnóstico

```bash
ros2 node list
ros2 action info /navigate_to_pose
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /collision_monitor
ros2 topic info /cmd_vel -v
ros2 topic echo /maze/mission_status
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo map base_footprint
```

`/cmd_vel` debe tener como publicador de navegación a `collision_monitor` y al controlador simulado como suscriptor. No publicar comandos manuales de velocidad mientras Nav2 está activo. Los tópicos propios habituales son `/maze/mission_status` y `/maze/decision_graph`; se mantienen `/maze/start` y `/maze/stop` (Trigger). La ruta real de Nav2 se publica normalmente en `/plan`. Se retiraron `/maze/cmd_vel_raw`, `/maze/guard_status`, y los antiguos nodos de control, percepción y métricas.

Estados principales: `idle`, `waiting_nav2`, `waiting_tf`, `waiting_snapshot`, `explore`, `lrta_step`, `goal_known`, `backtrack`, `retreat`, `observing`, `navigation_failed`, `canceling_retry`, `waiting_pending_alternatives`, `waiting_alternatives`, `canceling`, `cancel_unconfirmed`, `goal_reached_estimated`, `blocked_pending_alternatives`, `no_reachable_alternatives`, `timeout`, `localization_lost`, `costmap_lost`, `navigation_error`, `stopped`.

- Un objetivo sin desplazamiento odométrico de 0,08 m en 18 s, o que excede `action_timeout`, se cancela. Se espera su resultado antes de enviar otro objetivo. El fallo aplaza el destino entre 12 y 45 s, no lo descarta para siempre.
- Se puede regresar a una intersección previa, conservando el destino elegido, o intentar hasta dos retiradas hacia puntos visitados y actualmente transitables. Nav2 ejecuta todos los movimientos. Si Collision Monitor no permite salir, el proyecto no lo desactiva.
- Tras cada acción se requiere una nueva publicación de mapa y costmap; se comprueba también su antigüedad y proximidad temporal de recepción. No se exige igualdad de las marcas de submapas de Cartographer.
- `blocked_pending_alternatives` distingue el bloqueo de alternativas aún pendientes del agotamiento de las alternativas representadas. `cancel_unconfirmed` exige intervención (detener el lanzamiento); no se envían nuevas metas si no se confirma el fin de la acción anterior.
- El grafo persistente es una aproximación métrica en RAM, no un SLAM topológico con compensación exacta de grandes cierres de bucle. Los corredores estrechos pueden quedar sin un destino que cumpla 0,19 m de holgura; no se reduce automáticamente este umbral.

## Robot real: pendiente de validación

Esta versión prioriza la simulación. El launch físico se conserva como integración experimental y requiere una confirmación explícita `allow_real:=true` y ambas coordenadas de meta, además del bringup oficial activo. **No se recomienda usarlo todavía:** los escaneos LDS-01 observados anteriormente tenían numerosos ceros y mediciones fuera de rango, y eso no queda resuelto por cambiar de SLAM o utilizar Nav2. Verificar primero los motores, las lecturas LiDAR, la cadena de comandos y la detención. Collision Monitor es una protección adicional, no un sistema certificado ni una garantía de detención ante datos inválidos o ausencia de escaneo en todas las revisiones de Humble. Las configuraciones de velocidades/huella son valores iniciales que deben comprobarse en simulación y en pruebas supervisadas.

## Validación de esta entrega

En esta revisión se ejecutaron pruebas offline sobre grafos sintéticos, memoria, siete estrategias, seguridad de destinos y las dos instantáneas de mapa/costmap aportadas por el usuario. No se incluyen archivos de pruebas. No se dispone de ROS 2, colcon ni Gazebo en el entorno de creación: no se afirma que el stack haya sido compilado o probado en ejecución. Los parámetros toman como referencia Nav2 Humble y el Cartographer oficial de TurtleBot3.

Referencias: [Nav2 Humble](https://api.nav2.org/nav2-humble/), [configuración Nav2 Humble](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml), [TurtleBot3 Cartographer](https://github.com/ROBOTIS-GIT/turtlebot3/tree/humble/turtlebot3_cartographer), [NetworkX](https://networkx.org/documentation/stable/).


## Diagnóstico de ejecución (v0.6.0)

Esta distribución mantiene la corrección `goal_handle` y el registro JSONL. Añade IDs persistentes, estado de memoria, holgura, alternativas pendientes, cancelaciones por falta de progreso y resultados de recuperación.

Desde la raíz del workspace, después de compilar y cargar `install/setup.bash`:

```bash
mkdir -p results
ros2 launch maze_explorer gazebo.launch.py maze:=basic strategy:=astar rviz:=false gui:=true autostart:=false 2>&1 | tee results/ejecucion_basic_memoria.log
```

En otra terminal con el workspace cargado:

```bash
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
```

Cuando se observe el bloqueo, detener con `/maze/stop` (Trigger) y cerrar el lanzamiento. Enviar `results/trace_v060_*.jsonl` y `results/ejecucion_basic_memoria.log`. La traza incluye estados, decisiones, resultados y feedback de Nav2, posiciones e instantáneas de las cuadrículas. Puede añadir carga de procesamiento y escritura. No se ha validado en ejecución ROS 2 en este entorno.
