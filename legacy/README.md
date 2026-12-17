# Implementaciones legadas

`COLCON_IGNORE` excluye este árbol completo del workspace principal. No lo
elimines para compilar el paquete principal.

- `slam/`: copia exacta del paquete original, incluido su propio `COLCON_IGNORE`.
  Es material histórico incompleto: `setup.py` contiene marcadores `...` y su
  `package.xml` es un fragmento sin elemento raíz. No está listo para compilar.
- `turtlesim/`: workspace independiente de la antigua implementación con
  Turtlesim. Conserva sus nodos, modelos discretos, controlador, métricas y
  estrategias. Se retiraron los componentes de Gazebo, el CLI offline, el
  simulador ROS instantáneo, los tests y las dependencias que no necesita.

Consulta `turtlesim/README.md` para usar exclusivamente esa copia. No hay
imports desde el paquete activo al legado ni en sentido contrario.
