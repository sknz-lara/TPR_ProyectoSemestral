import argparse
from .core.gazebo_world import MazeWorld


def main():
    parser=argparse.ArgumentParser(description='Convertir un laberinto TXT en mundo Gazebo')
    parser.add_argument('maze_file')
    parser.add_argument('output')
    parser.add_argument('--cell-size',type=float,default=0.5)
    parser.add_argument('--wall-height',type=float,default=0.5)
    args=parser.parse_args()
    try:
        maze=MazeWorld.load(args.maze_file,args.cell_size,args.wall_height)
        print(maze.write(args.output))
        print(f'Spawn: x=0 y=0 yaw={maze.start_yaw:.6f} rad')
    except (OSError,ValueError) as exc:
        parser.error(str(exc))


if __name__=='__main__':
    main()
