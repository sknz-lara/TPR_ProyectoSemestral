"""Percepción discreta usada exclusivamente por Turtlesim."""
from math import hypot
from .grid import Cell, Grid


def bresenham(a: Cell, b: Cell) -> list[Cell]:
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1-x0), abs(y1-y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx - dy
    result = []
    while True:
        result.append((x0, y0))
        if (x0, y0) == (x1, y1):
            return result
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def reveal(truth: Grid, observed: Grid, position: Cell, radius: int = 5) -> Grid:
    data = observed.cells.copy()
    for y in range(max(0, position[1]-radius), min(truth.height, position[1]+radius+1)):
        for x in range(max(0, position[0]-radius), min(truth.width, position[0]+radius+1)):
            if hypot(x-position[0], y-position[1]) > radius:
                continue
            for cell in bresenham(position, (x, y)):
                data[cell[1]*truth.width+cell[0]] = truth.value(cell)
                if truth.value(cell) >= truth.occupied_threshold:
                    break
    return Grid(truth.width, truth.height, data, resolution=truth.resolution,
                free_threshold=truth.free_threshold, occupied_threshold=truth.occupied_threshold)
