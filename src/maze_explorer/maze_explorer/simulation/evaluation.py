"""Reference-only metrics in the initial robot frame; never used by planner."""
from math import cos,sin,atan2
import numpy as np


def world_to_initial(world,x,y):
    sx,sy,a=world.start; dx=x-sx; dy=y-sy
    return cos(a)*dx+sin(a)*dy,-sin(a)*dx+cos(a)*dy


def initial_to_world(world,x,y):
    sx,sy,a=world.start
    return sx+cos(a)*x-sin(a)*y, sy+sin(a)*x+cos(a)*y


def reference_coverage(world,data,width,height,res,origin,sample=.05):
    """Fraction of physical free space observed inside the fixed scenario boundary.

    Sample centres at a fixed metric spacing. Assumes map is in the initial robot
    frame. The result is an approximate coverage, not map area / growing map area.
    """
    xs=np.arange(sample/2,world.width,sample); ys=np.arange(sample/2,world.height,sample)
    x,y=np.meshgrid(xs,ys); free=np.ones(x.shape,dtype=bool)
    for w in world.walls:
        dx=x-(w.a[0]+w.b[0])/2; dy=y-(w.a[1]+w.b[1])/2; c,s=cos(w.yaw),sin(w.yaw)
        free &= ~((np.abs(c*dx+s*dy)<=w.length/2)&(np.abs(-s*dx+c*dy)<=w.thickness/2))
    count=int(free.sum())
    if not count: return None,None
    mx,my=world_to_initial(world,x[free],y[free]); dx=mx-origin[0]; dy=my-origin[1]; c,s=cos(origin[2]),sin(origin[2])
    ix=np.floor((c*dx+s*dy)/res).astype(int); iy=np.floor((-s*dx+c*dy)/res).astype(int)
    valid=(ix>=0)&(ix<width)&(iy>=0)&(iy<height)
    values=np.asarray(data).reshape(height,width)[iy[valid],ix[valid]]
    return float(100*np.count_nonzero(values>=0)/count),float(100*np.count_nonzero((values>=0)&(values<=25))/count)
