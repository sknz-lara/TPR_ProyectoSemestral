"""Sparse metric-topological decision graph derived only from observed traversable space."""
from dataclasses import dataclass, field
from math import hypot
from collections import defaultdict
import numpy as np
from skimage.morphology import skeletonize
from maze_explorer.perception.occupancy import trace


def distance(a,b): return hypot(a[0]-b[0],a[1]-b[1])


@dataclass
class Vertex:
    id: int
    xy: tuple
    kind: str
    pending: bool=False
    observed_boundary: tuple|None=None


@dataclass
class Edge:
    source: int
    target: int
    path: list
    length: float
    clearance: float


@dataclass
class DecisionGraph:
    vertices: dict=field(default_factory=dict)
    edges: list=field(default_factory=list)
    current: int|None=None
    goal: int|None=None

    def adjacency(self):
        adj=defaultdict(list)
        for e in self.edges:
            adj[e.source].append((e.target,e.length,e.path))
            adj[e.target].append((e.source,e.length,list(reversed(e.path))))
        return adj


class GraphBuilder:
    """Rebuild geometry on each observation; associate surviving nodes in metric space.

    Skeleton provides loops and junctions. Verified paths attach robot and frontier
    observation poses. Edges represent confirmed FREE geometry, not necessarily travelled.
    """
    def __init__(self): self.previous=DecisionGraph(); self.next_id=0

    def reset(self): self.previous=DecisionGraph()

    def build(self,obs,pose,goal=None):
        start=obs.cell(pose); parents=obs.reachable(start)
        g=DecisionGraph()
        if not parents: return g
        targets=obs.frontier_targets(parents)
        goal_cell=obs.cell(goal) if goal is not None else None
        if goal_cell not in parents: goal_cell=None
        mask=np.zeros_like(obs.safe)
        for x,y in parents: mask[y,x]=True
        sk=skeletonize(mask)
        cells={(int(x),int(y)) for y,x in np.argwhere(sk)}
        # Attach terminals via existing collision-free paths. This retains connectivity
        # even when skeleton thinning creates disconnected diagonals at a tight turn.
        anchors=set(targets)|{start}
        if goal_cell is not None: anchors.add(goal_cell)
        # Attach each terminal to nearest skeleton using parent paths; union of paths
        # from start keeps all terminals reachable. Keep skeleton loops as alternatives.
        for c in anchors: cells.update(trace(parents,c))
        def neighbors(c):
            x,y=c
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                n=x+dx,y+dy
                if n not in cells: continue
                if dx and dy:
                    if (x+dx,y) in cells or (x,y+dy) in cells: continue
                    if not obs.valid((x+dx,y)) or not obs.valid((x,y+dy)): continue
                yield n
        # Ensure connected skeleton components (typically one).
        remaining=set(cells)
        while remaining:
            first=start if start in remaining else min(remaining)
            seen={first}; stack=[first]
            while stack:
                for n in neighbors(stack.pop()):
                    if n not in seen: seen.add(n); stack.append(n)
            remaining-=seen
            if first!=start: cells.update(trace(parents,first))
        adj={c:list(neighbors(c)) for c in cells}
        keys={c for c,ns in adj.items() if len(ns)!=2}|anchors
        # Break long chains into metric waypoints so already mapped dead ends can be inspected.
        used=set(); chains=[]
        for c in sorted(keys):
            for n in adj[c]:
                pair=frozenset((c,n))
                if pair in used: continue
                used.add(pair); path=[c,n]; prev,cur=c,n
                while cur not in keys:
                    nxt=next(v for v in adj[cur] if v!=prev)
                    used.add(frozenset((cur,nxt))); path.append(nxt); prev,cur=cur,nxt
                # Split a closed short loop as well, retaining two distinct edges.
                if path[0]==path[-1] and len(path)>3:
                    mid=len(path)//2; chains.extend((path[:mid+1],path[mid:])); continue
                # split by physical length (not by cell count)
                chunk=[path[0]]; length=0.
                for p in path[1:]:
                    length+=distance(obs.xy(chunk[-1]),obs.xy(p)); chunk.append(p)
                    if length>=.65 or p==path[-1]:
                        if chunk[0]!=chunk[-1]: chains.append(chunk)
                        chunk=[p]; length=0.
        node_cells=anchors|{c for chain in chains for c in (chain[0],chain[-1])}
        old=dict(self.previous.vertices); ids={}
        for c in sorted(node_cells):
            xy=obs.xy(c); kind='junction' if len(adj[c])>2 else 'end' if len(adj[c])<2 else 'waypoint'
            if c in targets: kind='frontier'
            if c==goal_cell: kind='goal'
            if c==start: kind='robot'
            candidates=[v for v in old.values() if distance(v.xy,xy)<=.14 and (v.kind=='robot')==(kind=='robot')]
            if candidates:
                v=min(candidates,key=lambda v:distance(v.xy,xy)); ident=v.id; old.pop(ident)
            else: ident=self.next_id; self.next_id+=1
            ids[c]=ident; g.vertices[ident]=Vertex(ident,xy,kind,c in targets,obs.xy(targets[c]) if c in targets else None)
        for path in chains:
            coords=[obs.xy(c) for c in path]
            g.edges.append(Edge(ids[path[0]],ids[path[-1]],coords,sum(distance(a,b) for a,b in zip(coords,coords[1:])),
                                min(float(obs.clearance[y,x]) for x,y in path)))
        g.current=ids[start]; g.goal=ids.get(goal_cell); self.previous=g
        return g
