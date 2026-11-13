"""
Algoritmo de prueba, no hace nada con ROS solo resuelve laberinto en codigo.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import hypot
from pathlib import Path

from .explorer import ExplorationPlanner
from .grid import Cell, Grid
from .metrics import Metrics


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


@dataclass
class SimulationResult:
    metrics: Metrics
    trace: list[Cell]
    observed: Grid
    secret_exit: Cell


def run_maze(filename: str | Path, mode: str, strategy: str, *, seed: int = 42,
             max_steps: int = 2500, sensor_range_cells: int = 5,
             show_steps: bool = False, interactive: bool = False) -> SimulationResult:
    import time
    lines = Path(filename).read_text(encoding='utf-8').splitlines()
    truth, start, secret_exit = Grid.from_ascii(lines, resolution=0.1)
    if secret_exit is None:
        raise ValueError('Offline map needs one hidden exit E')
    view = Grid(truth.width, truth.height, [-1] * len(truth.cells), resolution=truth.resolution)
    agent = ExplorationPlanner(mode, strategy, seed=seed)
    metrics = Metrics(mode=mode, strategy=strategy)
    pose = start
    heading: Cell = (1, 0)
    trace = [start]
    agent.observe_position(start)
    started = time.monotonic()
    status = 'step_limit'
    view = reveal(truth, view, pose, sensor_range_cells)

    for _ in range(max_steps):
        if pose == secret_exit:
            status = 'success'
            break
        decision = agent.plan(view, pose, secret_exit if mode == 'informed' else None, heading)
        metrics.expanded_nodes += decision.expanded
        metrics.replans += 1
        if len(decision.path) <= 1:
            status = decision.reason if not decision.path else 'stalled'
            break
        if show_steps:
            print(f'\nposition={pose} target={decision.target} reason={decision.reason}')
            print(view.ascii(position=pose))
            if interactive:
                input('ENTER para avanzar una celda...')
        next_pos = decision.path[1]
        if not view.free(next_pos) or not truth.free(next_pos):
            metrics.collision_events += 1
            status = 'collision'
            break
        heading = (next_pos[0] - pose[0], next_pos[1] - pose[1])
        pose = next_pos
        trace.append(pose)
        agent.observe_position(pose)
        view = reveal(truth, view, pose, sensor_range_cells)
        metrics.distance_m += truth.resolution
    else:
        status = 'step_limit'

    metrics.status = status
    metrics.elapsed_s = time.monotonic() - started
    metrics.known_cells = view.known_cells()
    metrics.visited_cells = len(agent.visits)
    metrics.coverage_pct = round(100 * sum(a != -1 for a in view.cells) / len(truth.cells), 2)
    return SimulationResult(metrics, trace, view, secret_exit)
