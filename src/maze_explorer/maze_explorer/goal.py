"""Shared mission contract. Only the informed planner receives the goal position."""
from dataclasses import dataclass
from math import hypot, isfinite

STRATEGIES = {
    'informed': ('astar', 'greedy'),
    'uninformed': ('random', 'wall_left', 'wall_right', 'lrta', 'bfs_frontier', 'tremaux'),
}


def strategy_mode(strategy):
    for mode, strategies in STRATEGIES.items():
        if strategy in strategies:
            return mode
    raise ValueError(f'Estrategia inválida: {strategy!r}')


@dataclass(frozen=True)
class MissionGoal:
    strategy: str
    xy: tuple
    tolerance: float = 0.15

    def __post_init__(self):
        strategy_mode(self.strategy)
        if len(self.xy) != 2 or not all(isfinite(v) for v in self.xy):
            raise ValueError('Se requieren goal_x y goal_y finitos, en metros y frame map')
        if not isfinite(self.tolerance) or self.tolerance <= 0:
            raise ValueError('goal_tolerance debe ser positiva y finita')

    @property
    def mode(self):
        return strategy_mode(self.strategy)

    @property
    def planning_goal(self):
        return self.xy if self.mode == 'informed' else None

    def reached(self, position, previous=None):
        return goal_reached(self.xy, self.tolerance, position, previous)


def goal_reached(goal, tolerance, position, previous=None):
    """Point or swept segment intersects the target disk. Only pass continuous samples."""
    if not all(isfinite(v) for v in (*goal, tolerance, *position)) or tolerance <= 0:
        return False
    x, y = position
    gx, gy = goal
    if hypot(x-gx, y-gy) <= tolerance:
        return True
    if previous is None or not all(isfinite(v) for v in previous):
        return False
    ax, ay = previous
    dx, dy = x-ax, y-ay
    norm = dx*dx+dy*dy
    if norm == 0:
        return False
    t = max(0., min(1., ((gx-ax)*dx+(gy-ay)*dy)/norm))
    return hypot(ax+t*dx-gx, ay+t*dy-gy) <= tolerance
