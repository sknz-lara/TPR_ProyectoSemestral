from __future__ import annotations

from dataclasses import dataclass, field
from math import ceil, cos, floor, hypot, isfinite, sin

Cell = tuple[int, int]
NEIGHBORS: tuple[Cell, ...] = ((1, 0), (0, 1), (-1, 0), (0, -1))


@dataclass
class Grid:
    width: int
    height: int
    cells: list[int]
    resolution: float = 0.05
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_yaw: float = 0.0
    free_threshold: int = 25
    occupied_threshold: int = 65
    inflation_radius: float = 0.0
    _blocked: set[Cell] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or not isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("Invalid grid dimensions / resolution")
        if len(self.cells) != self.width * self.height:
            raise ValueError("Grid cells must match width * height")
        if not (0 <= self.free_threshold < self.occupied_threshold <= 100):
            raise ValueError("Invalid occupancy thresholds")
        if not isfinite(self.inflation_radius) or self.inflation_radius < 0:
            raise ValueError("Invalid inflation radius")
        self._blocked = set()
        radius = ceil(self.inflation_radius / self.resolution)
        offsets = [(dx, dy) for dy in range(-radius, radius + 1)
                   for dx in range(-radius, radius + 1)
                   if hypot(dx, dy) * self.resolution <= self.inflation_radius + 1e-9]
        for i, value in enumerate(self.cells):
            if value >= self.occupied_threshold:
                ox, oy = i % self.width, i // self.width
                for dx, dy in offsets:
                    cell = (ox + dx, oy + dy)
                    if self.inside(cell):
                        self._blocked.add(cell)

    def inside(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def value(self, cell: Cell) -> int:
        if not self.inside(cell):
            return 100
        return self.cells[cell[1] * self.width + cell[0]]

    def free(self, cell: Cell) -> bool:
        return (self.inside(cell) and 0 <= self.value(cell) <= self.free_threshold
                and cell not in self._blocked)

    def unknown(self, cell: Cell) -> bool:
        return self.inside(cell) and self.value(cell) == -1

    def neighbors(self, cell: Cell, walkable: bool = True) -> list[Cell]:
        options = [(cell[0] + dx, cell[1] + dy) for dx, dy in NEIGHBORS]
        return [p for p in options if self.free(p)] if walkable else [p for p in options if self.inside(p)]

    def frontiers(self) -> list[Cell]:
        """Reachable candidates are filtered later by search, not here."""
        return [(x, y) for y in range(self.height) for x in range(self.width)
                if self.free((x, y)) and any(self.unknown(p) for p in self.neighbors((x, y), False))]

    def cell_from_world(self, x: float, y: float) -> Cell:
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = cos(self.origin_yaw), sin(self.origin_yaw)
        return (floor((c * dx + s * dy) / self.resolution),
                floor((-s * dx + c * dy) / self.resolution))

    def world_from_cell(self, cell: Cell) -> tuple[float, float]:
        cx = (cell[0] + 0.5) * self.resolution
        cy = (cell[1] + 0.5) * self.resolution
        c, s = cos(self.origin_yaw), sin(self.origin_yaw)
        return (self.origin_x + c * cx - s * cy,
                self.origin_y + s * cx + c * cy)
