"""Geometría de un laberinto ASCII sobre la ventana fija de turtlesim.
"""
from __future__ import annotations

from dataclasses import dataclass

from .grid import Cell, Grid

CANVAS_SIZE = 11.08


@dataclass(frozen=True)
class ColoredLine:
    start: tuple[float, float]
    end: tuple[float, float]
    color: tuple[int, int, int]
    width: int = 3


class TurtleBoard:
    def __init__(self, grid: Grid, margin: float = 1.35,
                 canvas_size: float = CANVAS_SIZE) -> None:
        if margin <= 0 or canvas_size <= 2 * margin:
            raise ValueError('Margen o canvas inválido')
        self.grid = grid
        self.cell_units = (canvas_size - 2 * margin) / max(grid.width, grid.height)
        self.left = (canvas_size - self.cell_units * grid.width) / 2
        self.top = (canvas_size + self.cell_units * grid.height) / 2
        self.bottom = self.top - self.cell_units * grid.height

    def corner(self, x: int, y: int) -> tuple[float, float]:
        return (self.left + x * self.cell_units,
                self.top - y * self.cell_units)

    def center(self, cell: Cell) -> tuple[float, float]:
        x, y = cell
        return (self.left + (x + 0.5) * self.cell_units,
                self.top - (y + 0.5) * self.cell_units)

    def meters_from_turtle(self, x: float, y: float) -> tuple[float, float]:
        #TODO: reemplazar por TF/odom y mapa real en una versión posterior.
        return ((x - self.left) / self.cell_units * self.grid.resolution,
                (y - self.bottom) / self.cell_units * self.grid.resolution)

    def _wall(self, x: int, y: int) -> bool:
        return self.grid.inside((x, y)) and not self.grid.free((x, y))

    def walls(self) -> list[ColoredLine]:
        lines: list[ColoredLine] = []
        horizontal = (0, 0, 0)
        vertical = (0, 0, 0)
        for y in range(self.grid.height + 1):
            x = 0
            while x < self.grid.width:
                difference = self._wall(x, y - 1) != self._wall(x, y)
                if not difference:
                    x += 1
                    continue
                begin = x
                while x < self.grid.width and self._wall(x, y - 1) != self._wall(x, y):
                    x += 1
                lines.append(ColoredLine(self.corner(begin, y), self.corner(x, y), horizontal))
        for x in range(self.grid.width + 1):
            y = 0
            while y < self.grid.height:
                difference = self._wall(x - 1, y) != self._wall(x, y)
                if not difference:
                    y += 1
                    continue
                begin = y
                while y < self.grid.height and self._wall(x - 1, y) != self._wall(x, y):
                    y += 1
                lines.append(ColoredLine(self.corner(x, begin), self.corner(x, y), vertical))
        return lines

    def markers(self, start: Cell, exit_cell: Cell) -> list[ColoredLine]:
        lines = []
        for cell, color in ((start, (25, 150, 80)), (exit_cell, (180, 45, 180))):
            cx, cy = self.center(cell)
            d = self.cell_units * 0.22
            lines.extend([
                ColoredLine((cx - d, cy - d), (cx + d, cy + d), color, 3),
                ColoredLine((cx - d, cy + d), (cx + d, cy - d), color, 3),
            ])
        return lines
