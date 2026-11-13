from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from math import inf
from random import Random

from .grid import Cell, Grid, NEIGHBORS
from .search import LRTAStar, SearchResult, distance, reachable_paths, search

STRATEGIES = {
    'informed': ('astar', 'greedy'),
    'uninformed': ('random', 'wall_right', 'wall_left', 'lrta', 'bfs_frontier'),
}


@dataclass
class Decision:
    target: Cell | None
    path: list[Cell]
    expanded: int
    reason: str


class ExplorationPlanner:
    def __init__(self, mode: str, strategy: str, seed: int = 42) -> None:
        if strategy not in STRATEGIES.get(mode, ()):
            raise ValueError(f'Invalid mode/strategy: {mode}/{strategy}')
        self.mode = mode
        self.strategy = strategy
        self.random = Random(seed)
        self.visits: Counter[Cell] = Counter()
        self.failed_targets: Counter[Cell] = Counter()
        self.lrta = LRTAStar()
        self.active_target: Cell | None = None
        self.selected_targets: set[Cell] = set()

    def observe_position(self, cell: Cell) -> None:
        self.visits[cell] += 1

    def target_failed(self, cell: Cell) -> None:
        self.failed_targets[cell] += 1

    def plan(self, grid: Grid, position: Cell, goal: Cell | None = None,
             heading: Cell = (1, 0)) -> Decision:
        if self.mode == 'informed' and goal is None:
            return Decision(None, [], 0, 'missing_goal')
        if not grid.free(position):
            return Decision(None, [], 0, 'robot_pose_not_free')
        if self.mode == 'informed' and goal is not None and grid.free(goal):
            direct = search(grid, position, goal, self.strategy)
            if direct.found:
                return Decision(goal, direct.path, direct.expanded, 'goal_visible_and_reachable')

        if self.mode == 'uninformed' and self.strategy in ('wall_right', 'wall_left'):
            dx, dy = heading if heading in NEIGHBORS else (1, 0)
            right, left = (dy, -dx), (-dy, dx)  # map y axis points up
            preference = ((right, (dx, dy), left, (-dx, -dy))
                          if self.strategy == 'wall_right'
                          else (left, (dx, dy), right, (-dx, -dy)))
            options = [(position[0] + ox, position[1] + oy) for ox, oy in preference]
            options = [c for c in options if grid.free(c)]
            if options and self.visits[position] <= 3 and self.visits[options[0]] <= 3:
                return Decision(options[0], [position, options[0]], 1, 'wall_follow_step')
        paths = reachable_paths(grid, position)
        if self.mode == 'uninformed' and self.strategy == 'random' and self.active_target is not None:
            if position != self.active_target and self.active_target in paths:
                return Decision(self.active_target, paths[self.active_target], len(paths), 'continue_random_target')
            self.active_target = None
        frontiers = [p for p in grid.frontiers() if p in paths and p != position
                     and self.failed_targets[p] < 2]
        if not frontiers:
            if self.mode == 'uninformed':
                unseen = [p for p in paths if p != position and self.visits[p] == 0]
                if unseen:
                    target = min(unseen, key=lambda p: (len(paths[p]), p))
                    route = paths[target]
                    return Decision(target, route, len(paths), 'inspect_unvisited_free_cell')
            return Decision(None, [], 0, 'no_reachable_frontiers')

        if self.mode == 'informed':
            assert goal is not None
            target = min(frontiers, key=lambda p: (distance(p, goal) + 0.25 * (len(paths[p]) - 1)
                                                   + 10 * self.failed_targets[p],
                                                   len(paths[p]), p))
            result = search(grid, position, target, self.strategy)
            return Decision(target, result.path, result.expanded, 'towards_known_goal')

        if self.strategy == 'random':
            fresh = [p for p in frontiers if p not in self.selected_targets]
            options = fresh if fresh else frontiers
            least = min(self.visits[p] + 3 * self.failed_targets[p] for p in options)
            candidates = [p for p in options if self.visits[p] + 3 * self.failed_targets[p] == least]
            target = self.random.choice(candidates)
            self.active_target = target
            self.selected_targets.add(target)
        elif self.strategy in ('wall_right', 'wall_left'):
            target = self._wall_target(grid, position, heading, frontiers, paths)
        elif self.strategy == 'lrta':
            target = min(frontiers, key=lambda p: (self.visits[p], len(paths[p]), p))
        else:
            target = min(frontiers, key=lambda p: (len(paths[p]), self.visits[p], p))

        if self.strategy == 'lrta':
            result = self.lrta.plan(grid, position, target)
            if not result.found:
                result = search(grid, position, target, 'bfs')
        else:
            result = SearchResult(paths[target], len(paths))
        return Decision(target, result.path, result.expanded, 'explore_frontier')

    def _wall_target(self, grid: Grid, position: Cell, heading: Cell,
                     frontiers: list[Cell], paths: dict[Cell, list[Cell]]) -> Cell:
        if heading not in NEIGHBORS:
            heading = (1, 0)
        dx, dy = heading
        right = (dy, -dx)
        left = (-dy, dx)
        preference = (right, heading, left, (-dx, -dy)) if self.strategy == 'wall_right' else (
            left, heading, right, (-dx, -dy))
        candidates = [(position[0] + x, position[1] + y) for x, y in preference]
        for p in candidates:
            if p in frontiers and self.visits[p] == 0:
                return p
        return min(frontiers, key=lambda p: (self.visits[p], len(paths[p]), p))
