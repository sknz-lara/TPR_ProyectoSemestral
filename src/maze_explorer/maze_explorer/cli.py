"""Offline entry point, no ROS installation required."""
import argparse
import json
from pathlib import Path

from .core.metrics import save_csv
from .core.simulator import run_maze


def main() -> None:
    parser = argparse.ArgumentParser(description='Maze partial-observation simulator')
    parser.add_argument('--maze', default='examples/maze_easy.txt')
    parser.add_argument('--mode', choices=('informed', 'uninformed'), default='informed')
    parser.add_argument('--strategy', default='astar', choices=('astar', 'greedy', 'random',
                          'wall_right', 'wall_left', 'lrta', 'bfs_frontier'))
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--max-steps', type=int, default=2500)
    parser.add_argument('--range', dest='sensor_range', type=int, default=5)
    parser.add_argument('--show-steps', action='store_true', help='ASCII explored map as it grows')
    parser.add_argument('--interactive', action='store_true', help='Press ENTER for each motion')
    parser.add_argument('--csv', help='Append experiment metrics to this CSV')
    args = parser.parse_args()
    result = run_maze(args.maze, args.mode, args.strategy, seed=args.seed,
                      max_steps=args.max_steps, sensor_range_cells=args.sensor_range,
                      show_steps=args.show_steps or args.interactive, interactive=args.interactive)
    print('\nMAPA FINAL (sin revelar la salida oculta):')
    print(result.observed.ascii(position=result.trace[-1]))
    print('\nMETRICAS:')
    print(json.dumps(result.metrics.as_row(), indent=2))
    if args.csv:
        save_csv(result.metrics, Path(args.csv))


if __name__ == '__main__':
    main()