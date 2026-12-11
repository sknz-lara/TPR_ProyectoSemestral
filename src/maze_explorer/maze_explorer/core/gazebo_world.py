"""Convert an ASCII level to a physical SDF world. No ROS dependencies.

Only the simulator reads the ground truth. ASCII rows increase downwards;
Gazebo x increases rightwards and y upwards. S is at world (0, 0).
"""
from dataclasses import dataclass
from math import atan2, isfinite
from pathlib import Path
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class MazeWorld:
    rows: tuple[str, ...]
    start: tuple[int, int]
    exit: tuple[int, int]
    cell_size: float = 0.5
    wall_height: float = 0.5

    @classmethod
    def load(cls, path, cell_size=0.5, wall_height=0.5):
        rows = tuple(line.strip() for line in Path(path).read_text(encoding='utf-8').splitlines() if line.strip())
        if not rows or not rows[0] or any(len(row) != len(rows[0]) for row in rows):
            raise ValueError('El nivel debe ser rectangular y no vacío')
        if any(c not in '#.SE' for row in rows for c in row):
            raise ValueError('El mundo físico solo admite # . S E')
        if not isfinite(cell_size) or cell_size < 0.35:
            raise ValueError('cell_size debe ser >= 0.35 m para Burger')
        if not isfinite(wall_height) or wall_height < 0.25:
            raise ValueError('wall_height debe ser >= 0.25 m (altura del LiDAR)')
        positions = {c: [(x,y) for y,row in enumerate(rows) for x,ch in enumerate(row) if ch==c] for c in 'SE'}
        if any(len(p)!=1 for p in positions.values()):
            raise ValueError('El nivel necesita exactamente una S y una E')
        maze = cls(rows, positions['S'][0], positions['E'][0], cell_size, wall_height)
        reachable = {maze.start}
        pending = [maze.start]
        while pending:
            for neighbor in maze.neighbors(pending.pop()):
                if neighbor not in reachable:
                    reachable.add(neighbor)
                    pending.append(neighbor)
        if maze.exit not in reachable:
            raise ValueError('No existe un camino entre S y E')
        return maze

    def neighbors(self, cell):
        x,y = cell
        for dx,dy in ((1,0),(0,-1),(-1,0),(0,1)):
            a,b=x+dx,y+dy
            if 0<=b<len(self.rows) and 0<=a<len(self.rows[0]) and self.rows[b][a]!='#':
                yield a,b

    def xy(self, cell):
        return ((cell[0]-self.start[0])*self.cell_size,
                (self.start[1]-cell[1])*self.cell_size)

    @property
    def start_yaw(self):
        x,y = self.xy(next(self.neighbors(self.start)))
        return atan2(y,x)

    def wall_runs(self):
        """Merge contiguous horizontal wall cells, preserving exact footprints."""
        for y,row in enumerate(self.rows):
            x=0
            while x<len(row):
                if row[x]!='#':
                    x+=1
                    continue
                begin=x
                while x<len(row) and row[x]=='#':
                    x+=1
                yield begin,y,x-begin

    def write(self, output):
        output=Path(output)
        output.parent.mkdir(parents=True, exist_ok=True)
        root=ET.Element('sdf',version='1.6')
        world=ET.SubElement(root,'world',name='maze')
        _text(world,'gravity','0 0 -9.81')
        physics=ET.SubElement(world,'physics',name='ode',type='ode')
        _text(physics,'max_step_size','0.001')
        _text(physics,'real_time_update_rate','1000')
        light=ET.SubElement(world,'light',name='sun',type='directional')
        _text(light,'pose','0 0 10 0 0 0')
        _text(light,'diffuse','0.9 0.9 0.9 1')
        _text(light,'specular','0.2 0.2 0.2 1')
        _text(light,'direction','-0.5 0.2 -1')
        _text(light,'cast_shadows','true')
        ground=_static_link(world,'ground')
        width=len(self.rows[0])*self.cell_size
        height=len(self.rows)*self.cell_size
        cx,cy=self.xy(((len(self.rows[0])-1)/2,(len(self.rows)-1)/2))
        _box(ground,'floor',(cx,cy,-0.05),(width+8,height+8,0.1),'0.72 0.72 0.72 1')
        walls=_static_link(world,'maze_walls')
        for x,y,n in self.wall_runs():
            px,py=self.xy((x+(n-1)/2,y))
            _box(walls,f'wall_{x}_{y}',(px,py,self.wall_height/2),
                 (n*self.cell_size,self.cell_size,self.wall_height),'0.28 0.40 0.52 1')
        markers=_static_link(world,'visual_markers')
        for name,cell,color in [('start',self.start,'0.1 0.7 0.2 1'),('exit',self.exit,'0.8 0.2 0.6 1')]:
            x,y=self.xy(cell)
            _box(markers,name,(x,y,0.001),(self.cell_size*0.6,self.cell_size*0.6,0.002),color,collision=False)
        gui=ET.SubElement(world,'gui',fullscreen='0')
        camera=ET.SubElement(gui,'camera',name='overview')
        _text(camera,'pose',f'{cx:.6f} {cy:.6f} {max(width,height)*1.4+2:.6f} 0 1.570796 0')
        ET.indent(root)
        ET.ElementTree(root).write(output,encoding='utf-8',xml_declaration=True)
        return output


def _text(parent, name, value):
    child=ET.SubElement(parent,name)
    child.text=str(value)
    return child


def _static_link(world,name):
    model=ET.SubElement(world,'model',name=name)
    _text(model,'static','true')
    return ET.SubElement(model,'link',name='body')


def _box(link,name,xyz,size,color,collision=True):
    for kind in (('collision','visual') if collision else ('visual',)):
        element=ET.SubElement(link,kind,name=f'{name}_{kind}')
        _text(element,'pose',' '.join(f'{v:.8f}' for v in (*xyz,0,0,0)))
        box=ET.SubElement(ET.SubElement(element,'geometry'),'box')
        _text(box,'size',' '.join(f'{v:.8f}' for v in size))
        if kind=='visual':
            material=ET.SubElement(element,'material')
            _text(material,'ambient',color)
            _text(material,'diffuse',color)
