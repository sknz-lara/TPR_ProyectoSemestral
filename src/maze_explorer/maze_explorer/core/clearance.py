"""Holguras en la cuadrícula observada.
TODO: sustituir por sensores/OccupancyGrid real al incorporar SLAM.
"""
from __future__ import annotations

from dataclasses import dataclass
from .grid import Grid, Cell, NEIGHBORS


@dataclass(frozen=True)
class Clearance:
    forward_m: float
    left_m: float
    right_m: float

    @property
    def corridor_width_m(self) -> float:
        return self.left_m + self.right_m


def _ray_known_free(grid: Grid, start: Cell, direction: Cell) -> float:
    count = 0
    current = start
    while True:
        nxt = (current[0] + direction[0], current[1] + direction[1])
        if not grid.free(nxt):
            return (count + 0.5) * grid.resolution
        current = nxt
        count += 1


def estimate_clearance(grid: Grid, cell: Cell, heading: Cell) -> Clearance:
    if heading not in NEIGHBORS:
        raise ValueError('La dirección debe ser cardinal')
    if not grid.free(cell):
        raise ValueError('La celda de observación debe ser libre')
    dx, dy = heading
    left = (dy, -dx)
    right = (-dy, dx)
    return Clearance(_ray_known_free(grid, cell, heading),
                     _ray_known_free(grid, cell, left),
                     _ray_known_free(grid, cell, right))
