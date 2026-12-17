"""Trémaux-inspired frontier policy on a changing graph.

Mark *observed* passages, not commanded routes. A mark is an approximate
crossing of a corridor's central transverse gate (0, 1 or >=2 crossings).
The gates are reconstructed from current edge geometry, not grid indices.
Marks only rank alternatives; they never authorize movement.
"""
from math import hypot
import networkx as nx
import numpy as np


class TremauxMarks:
    def __init__(self):
        self.samples=[]
        self.last=None
        self.anchor=None

    def observe(self,xy,odom,now):
        # Separate continuous pieces when TF moves without comparable odometry,
        # time jumps, or data is absent. No marks for stationary SLAM jitter.
        if odom is None or not np.isfinite((*xy,*odom,now)).all():
            self.last=self.anchor=None
            return
        sample=(tuple(xy),tuple(odom),now)
        if self.last is not None:
            p,o,t=self.last
            dm=hypot(xy[0]-p[0],xy[1]-p[1]); do=hypot(odom[0]-o[0],odom[1]-o[1])
            if not 0<now-t<=1.5 or dm>.25 or do>.25 or abs(dm-do)>.10:
                self.anchor=None
        self.last=sample
        if self.anchor is None:
            self.samples.extend(((float('nan'),float('nan')),tuple(xy)))
            self.anchor=sample
            return
        p,o,_=self.anchor
        dm=hypot(xy[0]-p[0],xy[1]-p[1]); do=hypot(odom[0]-o[0],odom[1]-o[1])
        if dm>.25 or do>.25 or abs(dm-do)>.10:
            self.samples.extend(((float('nan'),float('nan')),tuple(xy)))
            self.anchor=sample
        elif do>=.025 and dm>=.015:
            self.samples.append(tuple(xy)); self.anchor=sample

    @staticmethod
    def marks(points,trajectory):
        """Count continuous crossings with hysteresis, invariant to edge direction."""
        if len(points)<2 or len(trajectory)<2: return 0
        p=np.asarray(points,dtype=float)
        lengths=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        length=lengths[-1]
        # Very short junction artefacts do not provide reliable passage evidence.
        if length<.12: return 0
        mid=length/2; span=min(.10,length*.25)
        def at(s): return np.array([np.interp(s,lengths,p[:,i]) for i in (0,1)])
        center=at(mid); tangent=at(mid+span)-at(mid-span)
        norm=np.linalg.norm(tangent)
        if norm<.04: return 0
        tangent/=norm
        delta=trajectory-center
        along=delta@tangent; lateral=delta@np.array([-tangent[1],tangent[0]])
        band=min(.07,length*.20)
        # Longitudinal hysteresis avoids counting repeated samples near the centre.
        # Lateral gate rejects adjacent corridors; no linking across missing samples.
        within=(np.abs(lateral)<=.12)&(np.abs(along)<=max(.25,band*3))
        side=0; count=0
        for s,ok in zip(along,within):
            if not ok: side=0; continue
            new=-1 if s<=-band else 1 if s>=band else 0
            if not new: continue
            if side and new!=side:
                count+=1
                if count==2: return 2
            side=new
        return count

    def choose(self,g,start,candidates):
        trajectory=np.asarray(self.samples,dtype=float).reshape(-1,2)
        for _,_,d in g.edges(data=True):
            d['tremaux_marks']=self.marks(d['points'],trajectory)
        # Lexicographic route cost: twice-marked edges, once-marked edges,
        # then metric length. Finite penalties allow safe transit through old
        # corridors if no other pending frontier can be reached.
        unit=1.+sum(d['weight'] for _,_,d in g.edges(data=True))
        twice=unit*(g.number_of_edges()+1)
        def cost(a,b,d):
            return d['weight']+(twice if d['tremaux_marks']==2 else unit if d['tremaux_marks']==1 else 0.)
        _,paths=nx.single_source_dijkstra(g,start,weight=cost)
        def key(n):
            route=paths[n]; edges=[g[a][b] for a,b in zip(route,route[1:])]
            marks=[d['tremaux_marks'] for d in edges]
            return (marks.count(2),marks[0],marks.count(1),sum(d['weight'] for d in edges),n)
        n=min(candidates,key=key)
        return n,paths[n]
