"""Métrica interna de percepción: la rasterización de SLAM no es el grafo de decisiones."""
from math import cos, sin, floor, hypot, ceil
import numpy as np
from scipy import ndimage
from collections import deque


class ObservedMap:
    def __init__(self, data, width, height, resolution, origin, radius=.11, margin=.025):
        self.res = float(resolution)
        self.origin = tuple(origin)
        if self.res <= 0 or not np.isfinite([self.res,*origin,radius,margin]).all() or min(radius,margin)<0:
            raise ValueError('Geometría del mapa inválida')
        self.raw = np.asarray(data,dtype=np.int16).reshape(height,width).copy()
        self.free = (self.raw>=0)&(self.raw<=25)
        self.unknown = self.raw<0
        # Unknown/uncertain and outside map are not traversable. Include pixel half diagonal.
        self.clearance = ndimage.distance_transform_edt(np.pad(self.free,1))[1:-1,1:-1]*self.res
        self.safe = self.free & (self.clearance >= radius+margin+self.res*2**.5/2)
        self.frontier = self.free & ndimage.binary_dilation(self.unknown,
                                                           structure=ndimage.generate_binary_structure(2,1))
        # Map boundary has unobserved exterior.
        self.frontier[0,:] |= self.free[0,:]; self.frontier[-1,:] |= self.free[-1,:]
        self.frontier[:,0] |= self.free[:,0]; self.frontier[:,-1] |= self.free[:,-1]

    def cell(self, p):
        dx,dy=p[0]-self.origin[0],p[1]-self.origin[1]; a=self.origin[2]
        return floor((dx*cos(a)+dy*sin(a))/self.res),floor((-dx*sin(a)+dy*cos(a))/self.res)

    def xy(self, c):
        x,y=(c[0]+.5)*self.res,(c[1]+.5)*self.res; a=self.origin[2]
        return self.origin[0]+x*cos(a)-y*sin(a),self.origin[1]+x*sin(a)+y*cos(a)

    def valid(self,c):
        return 0<=c[0]<self.safe.shape[1] and 0<=c[1]<self.safe.shape[0] and bool(self.safe[c[1],c[0]])

    def neighbors(self,c):
        x,y=c
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            p=(x+dx,y+dy)
            if self.valid(p): yield p

    def reachable(self,start):
        if not self.valid(start): return {}
        parent={start:None}; q=deque([start])
        while q:
            c=q.popleft()
            for n in self.neighbors(c):
                if n not in parent: parent[n]=c; q.append(n)
        return parent

    def segment_safe(self,a,b):
        # Conservative supercover traversal, including both adjacent cells at a corner.
        # Sample much finer than a cell, plus validate every diagonal transition.
        n=max(1,ceil(hypot(a[0]-b[0],a[1]-b[1])/(self.res/5)))
        prev=None
        for i in range(n+1):
            c=self.cell((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n))
            if not self.valid(c): return False
            if prev and prev[0]!=c[0] and prev[1]!=c[1]:
                if not self.valid((prev[0],c[1])) or not self.valid((c[0],prev[1])): return False
            prev=c
        return True

    def frontier_targets(self,reachable, spacing=.50, standoff=.45):
        """Cluster observed/unknown boundaries; choose safe observation poses, not unknown cells."""
        if not reachable: return {}
        mask=np.zeros_like(self.safe)
        for x,y in reachable: mask[y,x]=True
        dist,idx=ndimage.distance_transform_edt(~mask,return_indices=True)
        labels,count=ndimage.label(self.frontier,structure=np.ones((3,3)))
        targets={}
        for label in range(1,count+1):
            ys,xs=np.where((labels==label)&(dist*self.res<=standoff))
            groups={}
            for y,x in zip(ys,xs):
                tx,ty=int(idx[1,y,x]),int(idx[0,y,x]); key=(floor(tx*self.res/spacing),floor(ty*self.res/spacing))
                # A frontier behind a wall is not visible from the nearest safe pose.
                steps=max(abs(tx-x),abs(ty-y),1)*2
                if any(not self.free[int(round(ty+(y-ty)*i/steps)),int(round(tx+(x-tx)*i/steps))] for i in range(steps+1)): continue
                score=(float(dist[y,x]),-float(self.clearance[ty,tx]))
                if key not in groups or score<groups[key][0]: groups[key]=(score,(tx,ty),(int(x),int(y)))
            for _,target,boundary in groups.values(): targets[target]=boundary
        return targets


def trace(parents,target):
    out=[]
    while target is not None:
        out.append(target); target=parents[target]
    return out[::-1]
