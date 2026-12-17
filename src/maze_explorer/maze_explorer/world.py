"""Continuous scenario geometry in metres. Never imported by the mission node."""
from dataclasses import dataclass
from math import atan2, cos, sin, hypot, isfinite
from pathlib import Path
import json
import xml.etree.ElementTree as ET


def point(value, n=2):
    if len(value) != n or not all(isfinite(float(v)) for v in value):
        raise ValueError('Coordenadas inválidas')
    return tuple(float(v) for v in value)


@dataclass(frozen=True)
class Wall:
    a: tuple
    b: tuple
    thickness: float
    height: float

    @property
    def length(self):
        return hypot(self.b[0]-self.a[0], self.b[1]-self.a[1])

    @property
    def yaw(self):
        return atan2(self.b[1]-self.a[1], self.b[0]-self.a[0])

    def clearance(self, p):
        # Distance to the actual rectangular wall footprint, not its centreline.
        dx, dy = p[0]-(self.a[0]+self.b[0])/2, p[1]-(self.a[1]+self.b[1])/2
        x = dx*cos(self.yaw)+dy*sin(self.yaw)
        y = -dx*sin(self.yaw)+dy*cos(self.yaw)
        return hypot(max(abs(x)-self.length/2, 0), max(abs(y)-self.thickness/2, 0))


@dataclass(frozen=True)
class MazeWorld:
    width: float
    height: float
    start: tuple
    exit: tuple
    exit_radius: float
    walls: tuple
    opening: tuple | None = None

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        if data.get('unit') != 'm':
            raise ValueError('unit debe ser m')
        width, height = point([data['width'], data['height']])
        start = point(data['start'], 3)
        exit_ = data['exit']
        if ('position' in exit_) == ('opening' in exit_):
            raise ValueError('La salida requiere position o opening, no ambos')
        opening = tuple(point(p) for p in exit_['opening']) if 'opening' in exit_ else None
        if opening is not None and (len(opening)!=2 or hypot(opening[0][0]-opening[1][0],opening[0][1]-opening[1][1])<.30):
            raise ValueError('Abertura demasiado estrecha para Burger')
        target = point(exit_['position']) if opening is None else tuple((a+b)/2 for a,b in zip(*opening))
        radius = float(exit_.get('radius', 0.18))
        walls = tuple(Wall(point(w['a']), point(w['b']), float(w['thickness']),
                           float(w.get('height', 0.5))) for w in data['walls'])
        if min(width,height) <= 0 or not isfinite(radius) or radius <= 0:
            raise ValueError('Dimensiones o radio inválidos')
        def inside(p): return 0 <= p[0] <= width and 0 <= p[1] <= height
        if not inside(start) or not inside(target) or (opening is not None and not all(inside(p) for p in opening)):
            raise ValueError('Inicio o salida fuera de dimensiones')
        if opening is not None and not any(all(abs(p[axis]-bound)<1e-8 for p in opening) for axis,bound in ((0,0),(0,width),(1,0),(1,height))):
            raise ValueError('opening debe estar en un lado del perímetro')
        for w in walls:
            if not inside(w.a) or not inside(w.b) or w.length <= 1e-6 or not (
                    isfinite(w.thickness) and w.thickness > 0 and isfinite(w.height) and w.height >= 0.25):
                raise ValueError(f'Pared inválida: {w}')
        for p in (start[:2],target):
            if any(w.clearance(p) < 0.12 for w in walls):
                raise ValueError('Inicio o salida sin holgura para Burger')
        if (segment_distance(start[:2],*opening) if opening else hypot(start[0]-target[0],start[1]-target[1])) <= radius:
            raise ValueError('Inicio dentro de la salida')
        return cls(width,height,start,target,radius,walls,opening)

    def reached_exit(self, p):
        if self.opening is None: return hypot(p[0]-self.exit[0],p[1]-self.exit[1])<=self.exit_radius
        return segment_distance(p,*self.opening)<=self.exit_radius

    def goal_in_initial_frame(self):
        x,y,yaw = self.start
        dx,dy = self.exit[0]-x,self.exit[1]-y
        return dx*cos(yaw)+dy*sin(yaw), -dx*sin(yaw)+dy*cos(yaw)

    def write(self, output, goal=None, tolerance=None):
        output = Path(output)
        output.parent.mkdir(parents=True, exist_ok=True)
        root = ET.Element('sdf', version='1.6')
        world = ET.SubElement(root, 'world', name='maze')
        _text(world,'gravity','0 0 -9.81')
        physics=ET.SubElement(world,'physics',name='ode',type='ode')
        _text(physics,'max_step_size','0.001')
        _text(physics,'real_time_update_rate','1000')
        light=ET.SubElement(world,'light',name='sun',type='directional')
        for k,v in {'pose':'0 0 10 0 0 0','diffuse':'0.9 0.9 0.9 1','specular':'0.2 0.2 0.2 1','direction':'-0.5 0.2 -1','cast_shadows':'false'}.items(): _text(light,k,v)
        ground=_static_link(world,'ground')
        _box(ground,'floor',(self.width/2,self.height/2,-0.05),(self.width+8,self.height+8,0.1),'0.72 0.72 0.72 1')
        link=_static_link(world,'maze_walls')
        for i,w in enumerate(self.walls):
            _box(link,f'wall_{i}',((w.a[0]+w.b[0])/2,(w.a[1]+w.b[1])/2,w.height/2),
                 (w.length,w.thickness,w.height),'0.28 0.40 0.52 1',yaw=w.yaw)
        markers=_static_link(world,'visual_markers')
        marker_goal=self.exit if goal is None else goal
        marker_radius=self.exit_radius if tolerance is None else tolerance
        for name,p,color in [('start',self.start,'0.1 0.7 0.2 1'),('exit',marker_goal,'0.8 0.2 0.6 1')]:
            if name=='exit' and self.opening and goal is None:
                a,b=self.opening
                _box(markers,name,(*p[:2],0.001),(hypot(b[0]-a[0],b[1]-a[1]),.08,.002),color,False,yaw=atan2(b[1]-a[1],b[0]-a[0]))
            elif name=='exit':
                marker=ET.SubElement(markers,'visual',name='exit_visual')
                _text(marker,'pose',f'{p[0]} {p[1]} 0.001 0 0 0')
                cyl=ET.SubElement(ET.SubElement(marker,'geometry'),'cylinder')
                _text(cyl,'radius',marker_radius); _text(cyl,'length',.002)
                material=ET.SubElement(marker,'material'); _text(material,'ambient',color); _text(material,'diffuse',color)
            else: _box(markers,name,(*p[:2],0.001),(0.25,0.25,0.002),color,False)
        plugin=ET.SubElement(world,'plugin',name='gazebo_ros_state',filename='libgazebo_ros_state.so')
        _text(ET.SubElement(plugin,'ros'),'namespace','/maze_sim')
        _text(plugin,'update_rate','10.0')
        gui=ET.SubElement(world,'gui',fullscreen='0')
        camera=ET.SubElement(gui,'camera',name='overview')
        _text(camera,'pose',f'{self.width/2} {self.height/2} {max(self.width,self.height)*1.4+2} 0 1.570796 0')
        ET.indent(root)
        ET.ElementTree(root).write(output,encoding='utf-8',xml_declaration=True)
        return output


def segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; length=dx*dx+dy*dy
    t=min(1.,max(0.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length)) if length else 0.
    return hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def _text(parent,name,value):
    ET.SubElement(parent,name).text=str(value)


def _static_link(world,name):
    model=ET.SubElement(world,'model',name=name)
    _text(model,'static','true')
    return ET.SubElement(model,'link',name='body')


def _box(link,name,xyz,size,color,collision=True,yaw=0):
    for kind in ('collision','visual') if collision else ('visual',):
        element=ET.SubElement(link,kind,name=f'{name}_{kind}')
        _text(element,'pose',' '.join(f'{v:.8f}' for v in (*xyz,0,0,yaw)))
        box=ET.SubElement(ET.SubElement(element,'geometry'),'box')
        _text(box,'size',' '.join(f'{v:.8f}' for v in size))
        if kind=='visual':
            material=ET.SubElement(element,'material')
            _text(material,'ambient',color); _text(material,'diffuse',color)
