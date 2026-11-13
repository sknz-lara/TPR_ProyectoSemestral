"""Pruebas del adaptador temporal SIN ROS instalado."""
from pathlib import Path

import pytest

from maze_explorer.core.explorer import ExplorationPlanner
from maze_explorer.core.maze_sim import MazeSim

ROOT = Path(__file__).resolve().parents[3]
EASY = ROOT / 'examples' / 'maze_easy.txt'


def test_world_inicializa_mapa_desconocido():
    world = MazeSim(EASY, sensor_range_cells=2)
    assert world.observed.known_cells() < len(world.truth.cells)
    assert not world.exit_detected
    assert world.robot_cell == world.start


def test_movimiento_no_teletransporta_y_rechaza_paredes():
    world = MazeSim(EASY)
    previous = world.robot_cell
    assert not world.move_one_cell((15, 9))
    assert not world.move_one_cell((0, 1))  # borde: pared
    assert world.robot_cell == previous
    assert world.blocked == 2
    assert world.move_one_cell((2, 1))
    assert world.robot_cell == (2, 1)


@pytest.mark.parametrize('mode,strategy', [
    ('informed', 'astar'), ('informed', 'greedy'),
    ('uninformed', 'random'), ('uninformed', 'wall_right'),
    ('uninformed', 'wall_left'), ('uninformed', 'lrta'),
    ('uninformed', 'bfs_frontier'),
])
def test_mision_temporal_recorre_laberinto(mode, strategy):
    world = MazeSim(EASY, sensor_range_cells=4)
    planner = ExplorationPlanner(mode, strategy, seed=42)
    heading = (1, 0)
    planner.observe_position(world.robot_cell)
    for _ in range(2200):
        if world.exit_detected:
            break
        # Importante: el explorador NO recibe 'truth' ni 'exit_cell' en uninformed.
        goal = world.exit_cell if mode == 'informed' else None
        decision = planner.plan(world.observed, world.robot_cell, goal, heading)
        assert len(decision.path) >= 2, (mode, strategy, decision.reason)
        step = decision.path[1]
        old = world.robot_cell
        assert world.move_one_cell(step), (mode, strategy, step)
        planner.observe_position(step)
        heading = (step[0] - old[0], step[1] - old[1])
    assert world.exit_detected, (mode, strategy)
    assert world.blocked == 0
