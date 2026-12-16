"""Exporta un escenario métrico JSON a SDF sin arrancar Gazebo."""
import argparse
from .gazebo_world import MazeWorld


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('maze_file'); parser.add_argument('output')
    args=parser.parse_args()
    try:
        maze=MazeWorld.load(args.maze_file)
        print(maze.write(args.output)); print('Spawn:',maze.start)
    except (OSError,ValueError,KeyError,TypeError) as exc:
        parser.error(str(exc))

if __name__=='__main__': main()
