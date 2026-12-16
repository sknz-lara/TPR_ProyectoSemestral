"""Unit-testable counters. Real collision events require an external detector."""
from __future__ import annotations

import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from math import hypot
from pathlib import Path


@dataclass
class Metrics:
    mode: str
    strategy: str
    status: str = 'running'
    elapsed_s: float = 0.0
    distance_m: float = 0.0
    known_cells: int = 0
    coverage_pct: float | None = None
    expanded_nodes: int = 0
    replans: int = 0
    blocked_goals: int = 0
    proximity_events: int = 0
    collision_events: int = 0
    visited_cells: int = 0
    timestamp_utc: str = ''

    def as_row(self) -> dict:
        if not self.timestamp_utc:
            self.timestamp_utc = datetime.now(timezone.utc).isoformat(timespec='seconds')
        return asdict(self)


def save_csv(metric: Metrics, filename: str | Path) -> None:
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    row = metric.as_row()
    exists = path.exists() and path.stat().st_size > 0
    with path.open('a', newline='', encoding='utf-8') as out:
        writer = csv.DictWriter(out, fieldnames=list(row))
        if not exists:
            writer.writeheader()
        writer.writerow(row)


class DistanceTracker:
    def __init__(self, max_step_m: float = 0.5) -> None:
        self.last: tuple[float, float] | None = None
        self.total = 0.0
        self.max_step_m = max_step_m

    def update(self, x: float, y: float) -> float:
        if self.last is not None:
            step = hypot(x - self.last[0], y - self.last[1])
            if step <= self.max_step_m:
                self.total += step
        self.last = (x, y)
        return self.total
