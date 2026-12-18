# Maze Explorer — TPR

Proyecto de exploración autónoma de laberintos con TurtleBot3, ROS 2 Humble, Cartographer y Nav2. Permite comparar ocho estrategias de exploración tanto en Gazebo como en el robot físico.

## Uso

Se presupone que el proyecto ya está compilado y que las dependencias están disponibles. Desde la raíz del proyecto, en cada terminal del PC:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### Simulación

```bash
ros2 launch maze_explorer gazebo.launch.py maze:=basic strategy:=astar rviz:=true
```

El lanzamiento inicia Gazebo, Cartographer, Nav2 y el explorador.

### Robot físico

En el robot, iniciar el bringup oficial de TurtleBot3 desde su entorno ROS ya configurado:

```bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=100
ros2 launch turtlebot3_bringup robot.launch.py use_sim_time:=false
```

En el PC, utilizar el mismo dominio ROS que el robot (100 en este ejemplo). No ejecutar Gazebo ni otra instancia de SLAM o Nav2 en ese dominio.

```bash
export ROS_DOMAIN_ID=100
ros2 launch maze_explorer robot_real.launch.py preflight_only:=true
```

Para comprobar la planificación sin activar los motores:

```bash
ros2 launch maze_explorer robot_real.launch.py \
  strategy:=astar goal_x:=1.0 goal_y:=0.0 dry_run:=true
```

Para navegar físicamente, únicamente después de verificar los sensores, la parada independiente y el watchdog de la base:

```bash
ros2 launch maze_explorer robot_real.launch.py \
  strategy:=astar goal_x:=1.0 goal_y:=0.0 \
  allow_real:=true base_watchdog_verified:=true
```

Las coordenadas son ejemplos en metros respecto al marco `map`; deben adaptarse al laberinto. Las autorizaciones son confirmaciones manuales, no verificaciones automáticas. Las pruebas físicas deben ser supervisadas, con una parada física disponible.

## Control de la misión

Con el entorno ROS cargado y el mismo dominio del lanzamiento, abrir otra terminal. Una vez que Nav2 esté activo y los datos estén disponibles, iniciar:

```bash
ros2 service call /maze/start std_srvs/srv/Trigger '{}'
```

Consultar el estado:

```bash
ros2 topic echo /maze/mission_status
```

Detener la misión:

```bash
ros2 service call /maze/stop std_srvs/srv/Trigger '{}'
```

Esperar la cancelación antes de iniciar otra misión. En el robot real, confirmar también la detención física: el servicio no sustituye una parada independiente. Usar Ctrl+C en la terminal del lanzamiento para cerrar el entorno. Reiniciar el lanzamiento entre ensayos para comenzar con un mapa nuevo.

## Opciones principales

| Argumento | Descripción |
| --- | --- |
| `maze` | Escenario simulado: `basic`, `easy`, `hard`, `irregular`. |
| `strategy` | Algoritmo de exploración (ver lista inferior). |
| `goal_x`, `goal_y` | Coordenadas de la meta en metros; opcionales en simulación, obligatorias en el robot real. |
| `goal_tolerance` | Radio de llegada en metros. |
| `rviz:=true` | Visualizar mapa, grafo y navegación. |
| `gui:=false` | Ejecutar Gazebo sin interfaz gráfica. |
| `autostart:=true` | Iniciar automáticamente la misión en simulación. |
| `evaluate:=true` | Registrar métricas adicionales de simulación. |
| `seed` | Semilla para reproducir decisiones aleatorias. |
| `hardware_checks:=false` | Perfil experimental flexible para pruebas físicas supervisadas; conserva protecciones y límites. |
| `dry_run:=true` | Diagnóstico real sin movimiento. |

### Estrategias disponibles

- `astar` — A*
- `greedy` — búsqueda voraz
- `random` — selección aleatoria
- `bfs_frontier` — búsqueda en anchura por fronteras
- `wall_left` — prioridad de ramas a la izquierda
- `wall_right` — prioridad de ramas a la derecha
- `lrta` — LRTA*
- `tremaux` — Trémaux

A* y Greedy utilizan las coordenadas de la meta para orientar la exploración; las demás estrategias exploran sin recibirlas. En todos los casos, Nav2 se encarga de la navegación.

## Resultados

Los resultados CSV se guardan por defecto en `results/`. Las trazas JSONL se guardan en `results/` (simulación) o `results/real/` (robot físico) y permiten revisar decisiones, rutas, estados y errores. Los CSV contienen las métricas de misión y, cuando corresponde, de evaluación en Gazebo.

La integración física es experimental y requiere validación adicional.
