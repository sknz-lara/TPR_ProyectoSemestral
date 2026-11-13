"""Entorno ficticio. Sustituye temporalmente la percepción y el movimiento físico.

El estado real (`truth` y `exit_cell`) queda dentro de este componente;
los planificadores sólo reciben `observed` y la celda del robot.

TODO: reemplazar este módulo por adaptadores de sensores,
posicionamiento y navegación. No usar estas reglas para un robot real.
"""
from __future__ import annotations

from pathlib import Path

from .grid import Cell, Grid
from .simulator import reveal


class MazeSim:
    def __init__(self, maze_file: str | Path, sensor_range_cells: int = 4,
                 resolution: float = 0.20) -> None:
        lines = Path(maze_file).read_text(encoding='utf-8').splitlines()
        self.truth, self.start, self.exit_cell = Grid.from_ascii(lines, resolution=resolution)
        if self.exit_cell is None:
            raise ValueError('El laberinto necesita E para la salida de prueba')
        self.robot_cell: Cell = self.start
        self.observed = Grid(self.truth.width, self.truth.height,
                             [-1] * len(self.truth.cells), resolution=resolution)
        self.sensor_range_cells = sensor_range_cells
        self.steps = 0
        self.blocked = 0
        self._observe()

    def _observe(self) -> None:
        # TODO: reemplazar la percepción temporal con datos de sensores reales.
        self.observed = reveal(self.truth, self.observed, self.robot_cell,
                               radius=self.sensor_range_cells)

    def move_one_cell(self, next_cell: Cell) -> bool:
        """Movimiento instantáneo ficticio (sólo una celda adyacente)."""
        x, y = self.robot_cell
        is_neighbor = abs(next_cell[0] - x) + abs(next_cell[1] - y) == 1
        if not is_neighbor or not self.truth.free(next_cell):
            self.blocked += 1
            return False
        self.robot_cell = next_cell
        self.steps += 1
        self._observe()
        return True

    @property
    def exit_detected(self) -> bool:
        # TODO: detector de salida real o criterio geométrico validado.
        return self.robot_cell == self.exit_cell

    @property
    def coverage_pct(self) -> float:
        return 100.0 * self.observed.known_cells() / len(self.truth.cells)
