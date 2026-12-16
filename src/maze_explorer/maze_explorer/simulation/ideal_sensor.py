"""Ideal planar ray casting for offline tests only (not a replacement for SLAM).

Uses the continuous wall rectangles. Robot's pose is supplied by the test harness;
no scenario object or true pose is ever passed to the planning module.
"""
from math import cos,sin
import numpy as np


def raycast(world,position,angles,max_range=3.5):
    angles=np.asarray(angles,dtype=float)
    directions=np.stack((np.cos(angles),np.sin(angles)),axis=-1)
    hits=np.full(angles.shape,float(max_range))
    for wall in world.walls:
        c,s=cos(wall.yaw),sin(wall.yaw)
        rotation=np.array([[c,s],[-s,c]])
        center=(np.asarray(wall.a)+np.asarray(wall.b))/2
        o=rotation@(np.asarray(position)-center); d=directions@rotation.T
        half=np.array([wall.length/2,wall.thickness/2])
        parallel=np.abs(d)<1e-10
        if np.any(np.abs(o)>half):
            invalid=np.any(parallel&(np.abs(o)>half),axis=-1)
        else: invalid=np.zeros(angles.shape,dtype=bool)
        with np.errstate(divide='ignore',invalid='ignore'):
            t1=(-half-o)/np.where(parallel,1.,d); t2=(half-o)/np.where(parallel,1.,d)
        near=np.max(np.where(parallel,-np.inf,np.minimum(t1,t2)),axis=-1)
        far=np.min(np.where(parallel,np.inf,np.maximum(t1,t2)),axis=-1)
        hit=(~invalid)&(far>=np.maximum(near,0))
        hits=np.minimum(hits,np.where(hit,np.maximum(near,0),np.inf))
    return hits


class IdealObservedMap:
    """Dense noiseless visibility observations for regression of planning only.

    Occupancy is filled exclusively where a virtual ray reaches a sample. This
    is more idealized than a real LaserScan/SLAM and assumes perfect localization.
    """
    def __init__(self,world,res=.05):
        self.world=world; self.res=res; self.origin=(-1.,-1.,0.)
        self.width=int(np.ceil((world.width+2)/res)); self.height=int(np.ceil((world.height+2)/res))
        ys,xs=np.indices((self.height,self.width)); self.x=(xs+.5)*res+self.origin[0]; self.y=(ys+.5)*res+self.origin[1]
        self.data=np.full((self.height,self.width),-1,dtype=np.int16)
        self.wall_mask=np.zeros_like(self.data,dtype=bool)
        for wall in world.walls:
            dx=self.x-(wall.a[0]+wall.b[0])/2; dy=self.y-(wall.a[1]+wall.b[1])/2
            c,s=cos(wall.yaw),sin(wall.yaw)
            self.wall_mask |= (np.abs(c*dx+s*dy)<=wall.length/2)&(np.abs(-s*dx+c*dy)<=wall.thickness/2)
    def observe(self,position):
        dx=self.x-position[0]; dy=self.y-position[1]; d=np.hypot(dx,dy); angle=np.arctan2(dy,dx)
        selected=d<=3.5
        hits=raycast(self.world,position,angle[selected])
        dist=d[selected]; prev=self.data[selected]
        # Classify visible cell centres as free; a hit within half-cell is occupied.
        free=(dist<hits-1e-8)&~self.wall_mask[selected]; occupied=(hits<3.5)&(dist<=hits+self.res*.75)&self.wall_mask[selected]
        prev=np.where(free,0,prev); prev=np.where(occupied,100,prev); self.data[selected]=prev
        # Pose cell and immediate visible footprint are observed via ray geometry.
        from maze_explorer.perception.occupancy import ObservedMap
        return ObservedMap(self.data.ravel(),self.width,self.height,self.res,self.origin,radius=.12,margin=.025)
