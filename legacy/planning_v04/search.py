from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import inf

from .grid import Cell, Grid


@dataclass
class SearchResult:
    path: list[Cell]
    expanded: int

    @property
    def found(self) -> bool:
        return bool(self.path)


def distance(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def reconstruct(came_from: dict[Cell, Cell | None], target: Cell) -> list[Cell]:
    if target not in came_from:
        return []
    path = []
    cursor: Cell | None = target
    while cursor is not None:
        path.append(cursor)
        cursor = came_from[cursor]
    path.reverse()
    return path


def search(grid: Grid, start: Cell, goal: Cell, algorithm: str = 'astar') -> SearchResult:
    if algorithm not in ('astar', 'greedy', 'bfs', 'dfs'):
        raise ValueError(f'Unknown search algorithm: {algorithm}')
    if not grid.free(start) or not grid.free(goal):
        return SearchResult([], 0)
    if start == goal:
        return SearchResult([start], 1)
    if algorithm in ('astar', 'greedy'):
        queue: list[tuple[float, int, Cell]] = []
        serial = count()
        heappush(queue, (distance(start, goal), next(serial), start))
        parents: dict[Cell, Cell | None] = {start: None}
        costs = {start: 0}
        closed: set[Cell] = set()
        while queue:
            _, _, current = heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                return SearchResult(reconstruct(parents, goal), len(closed))
            for nxt in grid.neighbors(current):
                tentative = costs[current] + 1
                if algorithm == 'greedy':
                    if nxt in parents:
                        continue
                    priority = distance(nxt, goal)
                else:
                    if tentative >= costs.get(nxt, inf):
                        continue
                    priority = tentative + distance(nxt, goal)
                parents[nxt] = current
                costs[nxt] = tentative
                if algorithm == 'astar' and nxt in closed:
                    closed.remove(nxt)
                heappush(queue, (priority, next(serial), nxt))
        return SearchResult([], len(closed))
    if algorithm in ('bfs', 'dfs'):
        queue = deque([start])
        parents = {start: None}
        expanded = 0
        while queue:
            current = queue.popleft() if algorithm == 'bfs' else queue.pop()
            expanded += 1
            if current == goal:
                return SearchResult(reconstruct(parents, goal), expanded)
            for nxt in grid.neighbors(current):
                if nxt not in parents:
                    parents[nxt] = current
                    queue.append(nxt)
        return SearchResult([], expanded)


def reachable_cells(grid: Grid, start: Cell) -> tuple[dict[Cell, Cell | None], dict[Cell, int]]:
    """BFS tree and distances, without storing a full path for every cell."""
    if not grid.free(start):
        return {}, {}
    parents: dict[Cell, Cell | None] = {start: None}
    depths = {start: 0}
    queue = deque([start])
    while queue:
        current = queue.popleft()
        for nxt in grid.neighbors(current):
            if nxt not in parents:
                parents[nxt] = current
                depths[nxt] = depths[current] + 1
                queue.append(nxt)
    return parents, depths


class LRTAStar:
    def __init__(self) -> None:
        self.learned: dict[tuple[Cell, Cell], float] = {}

    def plan(self, grid: Grid, start: Cell, target: Cell, max_steps: int | None = None) -> SearchResult:
        if not grid.free(start) or not grid.free(target):
            return SearchResult([], 0)
        if start == target:
            return SearchResult([start], 1)
        limit = max_steps or max(20, 8 * grid.width * grid.height)
        path = [start]
        current = start
        for step in range(limit):
            neighbors = grid.neighbors(current)
            if not neighbors:
                return SearchResult([], step + 1)

            def h(p: Cell) -> float:
                return self.learned.get((target, p), float(distance(p, target)))

            best = min(1.0 + h(n) for n in neighbors)
            self.learned[(target, current)] = max(h(current), best)
            next_cell = min(neighbors, key=lambda n: (1.0 + h(n), distance(n, target), n))
            current = next_cell
            path.append(current)
            if current == target:
                return SearchResult(path, step + 2)
        return SearchResult([], limit)
