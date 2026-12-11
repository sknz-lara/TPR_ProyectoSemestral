from pathlib import Path
import math
import xml.etree.ElementTree as ET

import pytest
from maze_explorer.core.gazebo_world import MazeWorld

LEVELS = Path(__file__).resolve().parents[1] / 'levels'


@pytest.mark.parametrize('level', sorted(LEVELS.glob('maze_*.txt')))
def test_physical_world_matches_every_ascii_cell(level, tmp_path):
    maze = MazeWorld.load(level)
    root = ET.parse(maze.write(tmp_path / 'world.world')).getroot()
    assert root.tag == 'sdf'
    assert maze.xy(maze.start) == (0, 0)
    assert maze.xy((maze.start[0], maze.start[1]+1)) == (0, -0.5)
    assert math.isfinite(maze.start_yaw)
    walls = root.find("world/model[@name='maze_walls']")
    assert walls.findtext('static') == 'true'
    covered = set()
    for c in walls.findall('link/collision'):
        x,y,z,*_ = map(float, c.findtext('pose').split())
        dx,dy,dz = map(float, c.findtext('geometry/box/size').split())
        assert dy == dz == maze.cell_size == maze.wall_height
        assert z == dz/2
        assert walls.find(f"link/visual[@name='{c.attrib['name'].replace('_collision','_visual')}']") is not None
        for row,line in enumerate(maze.rows):
            for col,ch in enumerate(line):
                px,py = maze.xy((col,row))
                if abs(px-x)<dx/2 and abs(py-y)<dy/2:
                    assert (col,row) not in covered
                    covered.add((col,row))
    assert covered == {(x,y) for y,row in enumerate(maze.rows) for x,c in enumerate(row) if c=='#'}
    assert maze.start not in covered and maze.exit not in covered
    assert root.find("world/model[@name='ground']/link/collision") is not None
    assert root.find("world/model[@name='visual_markers']/link/collision") is None
    assert root.find('world/light') is not None
    assert not root.findall('.//include')  # no remote models required for the maze


@pytest.mark.parametrize('rows', ['S..\n.E\n', 'SS.E\n', 'S?E\n', 'S#E\n', 'S..\n', 'S.EE\n'])
def test_invalid_levels_are_rejected(rows, tmp_path):
    path=tmp_path/'invalid.txt'; path.write_text(rows)
    with pytest.raises(ValueError):
        MazeWorld.load(path)


@pytest.mark.parametrize('cell,height', [(0.2,0.5),(0.5,0.1),(float('nan'),0.5),(0.5,float('inf'))])
def test_invalid_dimensions(cell,height):
    with pytest.raises(ValueError):
        MazeWorld.load(LEVELS/'maze_easy.txt',cell,height)


def test_spawn_heading_points_towards_open_cell(tmp_path):
    p=tmp_path/'vertical.txt'; p.write_text('S#\n.#\nE#\n')
    m=MazeWorld.load(p,0.6,0.4)
    assert m.start_yaw == pytest.approx(-math.pi/2)
    assert m.xy(m.exit)==(0,-1.2)
