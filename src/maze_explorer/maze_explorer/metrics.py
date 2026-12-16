"""Formato CSV común; los datos no medidos se guardan como campos vacíos."""
import csv
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path


@dataclass
class Metrics:
    environment: str
    mode: str = 'manual'
    strategy: str | None = None
    status: str = 'stopped'
    elapsed_s: float = 0.0
    distance_m: float | None = None
    known_cells: int | None = None
    map_cells: int | None = None
    resolution_m: float | None = None
    known_area_m2: float | None = None
    coverage_pct: float | None = None
    expanded_nodes: int | None = None
    replans: int | None = None
    blocked_goals: int | None = None
    visited_cells: int | None = None
    collision_events: int | None = None
    graph_nodes: int | None = None
    graph_edges: int | None = None
    visited_nodes: int | None = None
    safety_stops: int | None = None
    timestamp_utc: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())

    def update_map(self, data, resolution: float) -> None:
        self.known_cells = sum(value != -1 for value in data)
        self.map_cells = len(data)
        self.resolution_m = resolution
        self.known_area_m2 = self.known_cells * resolution ** 2
        self.coverage_pct = 100.0 * self.known_cells / self.map_cells if self.map_cells else None


@dataclass
class MissionMetrics(Metrics):
    goal_x: float | None = None
    goal_y: float | None = None
    goal_tolerance_m: float | None = None


def save_csv(metrics: Metrics, filename: str | Path) -> None:
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    row = asdict(metrics)
    # Avoid silently appending a new schema to an old Turtlesim CSV.
    if path.exists() and path.stat().st_size:
        with path.open(newline='', encoding='utf-8') as source:
            if next(csv.reader(source), []) != list(row):
                raise ValueError(f'Cabecera CSV incompatible: {path}. Elige otro archivo.')
        new_file = False
    else:
        new_file = True
    with path.open('a', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=list(row))
        if new_file:
            writer.writeheader()
        writer.writerow(row)
