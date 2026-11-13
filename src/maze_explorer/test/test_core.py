from math import pi

import pytest

from maze_explorer.core.explorer import ExplorationPlanner, STRATEGIES
from maze_explorer.core.grid import Grid
from maze_explorer.core.metrics import DistanceTracker, Metrics, save_csv
from maze_explorer.core.search import LRTAStar, search
from maze_explorer.core.simulator import reveal, run_maze


def grid():
    lines = [
        '#########',
        '#S.#...E#',
        '#..#.#..#',
        '#.......#',
        '#########',
    ]
    return Grid.from_ascii(lines)[0]


def test_grid_unknown_wall_threshold_and_boundaries():
    g = Grid(3, 2, [0, -1, 65, 25, 40, 100])
    assert g.free((0, 0)) and g.free((0, 1))
    assert g.unknown((1, 0))
    assert not g.free((1, 0)) and not g.free((1, 1))
    assert not g.free((2, 0)) and not g.free((-1, 0))


def test_inflation_blocks_robot_center_near_wall():
    g = Grid(5, 1, [0, 0, 100, 0, 0], resolution=0.1, inflation_radius=0.11)
    assert not g.free((1, 0)) and not g.free((3, 0))
    assert g.free((0, 0)) and g.free((4, 0))


def test_map_world_roundtrip_with_yaw():
    g = Grid(20, 20, [0] * 400, resolution=0.2, origin_x=1.0, origin_y=-2.0,
             origin_yaw=pi/2)
    for cell in [(0, 0), (2, 3), (19, 18)]:
        assert g.cell_from_world(*g.world_from_cell(cell)) == cell


def test_search_shortest_and_valid_paths():
    g = grid()
    start, goal = (1, 1), (7, 1)
    optimal = search(g, start, goal, 'astar')
    assert optimal.found and optimal.path[0] == start and optimal.path[-1] == goal
    assert optimal.cost == search(g, start, goal, 'bfs').cost
    for name in ('greedy', 'dfs'):
        r = search(g, start, goal, name)
        assert r.found
        assert all(g.free(p) for p in r.path)
        assert all(abs(a[0]-b[0])+abs(a[1]-b[1]) == 1 for a,b in zip(r.path, r.path[1:]))


def test_unknown_cells_not_used_for_planning():
    g = Grid(3, 1, [0, -1, 0])
    for name in ('astar', 'greedy', 'bfs', 'dfs'):
        assert not search(g, (0, 0), (2, 0), name).found


def test_learning_a_star_reaches_target():
    g = grid()
    result = LRTAStar().plan(g, (1, 1), (7, 1))
    assert result.found
    assert result.path[-1] == (7, 1)
    assert all(g.free(p) for p in result.path)


def test_informed_goes_to_reachable_frontier_not_hidden_goal():
    observed = Grid(5, 3, [-1, -1, -1, -1, -1,
                           100, 0, 0, -1, -1,
                           -1, -1, -1, -1, -1])
    planner = ExplorationPlanner('informed', 'astar')
    decision = planner.plan(observed, (1, 1), goal=(4, 1))
    assert decision.reason == 'towards_known_goal'
    assert decision.target == (2, 1)
    assert decision.path == [(1, 1), (2, 1)]


def test_unknown_goal_mode_rejects_informed_strategy():
    with pytest.raises(ValueError):
        ExplorationPlanner('uninformed', 'astar')


def test_random_selects_target_consistently_until_arrival():
    observed = Grid(5, 3, [-1, 0, -1, 0, -1,
                           -1, 0, 0, 0, -1,
                           -1, 0, -1, 0, -1])
    planner = ExplorationPlanner('uninformed', 'random', seed=42)
    first = planner.plan(observed, (2, 1))
    assert first.target is not None
    second = planner.plan(observed, (2, 1))
    assert first.target == second.target


def test_reveal_does_not_see_through_walls():
    true, start, _ = Grid.from_ascii(['#####', '#S#E#', '#####'])
    initial = Grid(true.width, true.height, [-1] * len(true.cells))
    seen = reveal(true, initial, start, 10)
    assert seen.value((2, 1)) == 100
    assert seen.unknown((3, 1))


@pytest.mark.parametrize('maze', ['examples/maze_easy.txt', 'examples/maze_medium.txt'])
@pytest.mark.parametrize('mode,algorithm', [
    ('informed', 'astar'), ('informed', 'greedy'),
    ('uninformed', 'random'), ('uninformed', 'wall_right'),
    ('uninformed', 'wall_left'), ('uninformed', 'lrta'),
    ('uninformed', 'bfs_frontier'),
])
def test_partial_visibility_simulations_reach_exit(maze, mode, algorithm):
    result = run_maze(maze, mode, algorithm, max_steps=2000)
    assert result.metrics.status == 'success'
    assert result.trace[-1] == result.secret_exit
    assert result.metrics.collision_events == 0
    assert result.metrics.distance_m > 0
    assert 0 < result.metrics.coverage_pct <= 100


def test_distance_and_metrics_csv(tmp_path):
    distance = DistanceTracker(max_step_m=1.0)
    distance.update(0.0, 0.0)
    assert distance.update(0.3, 0.4) == pytest.approx(0.5)
    assert distance.update(10.0, 0.0) == pytest.approx(0.5)
    file = tmp_path / 'metrics' / 'runs.csv'
    save_csv(Metrics('informed', 'astar', status='success'), file)
    save_csv(Metrics('uninformed', 'random', status='success'), file)
    assert len(file.read_text().strip().splitlines()) == 3
