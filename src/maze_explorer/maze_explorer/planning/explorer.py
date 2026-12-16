"""Strategy on a changing metric graph; no scenario truth or simulator imports."""
from dataclasses import dataclass
from math import atan2, sin, cos, pi
from random import Random
from .graph import distance
from .search import search, distances

from maze_explorer.mission_goal import STRATEGIES

@dataclass
class Decision:
    target: tuple|None
    path: list
    expanded: int
    reason: str
    boundary: tuple|None=None

class ExplorationPlanner:
    def __init__(self,mode,strategy,seed=42):
        if strategy not in STRATEGIES.get(mode,()): raise ValueError('Modo/estrategia incompatibles')
        self.mode=mode; self.strategy=strategy; self.rng=Random(seed)
        self.visits=[]; self.attempts=[]; self.failed=[]; self.learned={}; self.preferred=None; self.revision=None

    def reset(self): self.visits.clear(); self.attempts.clear(); self.failed.clear(); self.learned.clear(); self.preferred=None; self.revision=None

    def observe(self,p):
        if not self.visits or distance(self.visits[-1],p)>.12: self.visits.append(p)

    def attempted(self,p,boundary=None): self.attempts.append(boundary or p); self.preferred=None
    def target_failed(self,p,now): self.failed.append((p,now)); self.preferred=None

    def observe_revision(self,revision):
        # A new geometry may make a previously inspected frontier useful again.
        if self.revision is not None and revision!=self.revision: self.attempts=self.attempts[-12:]
        self.revision=revision

    def plan(self,g,pose,heading,goal,now):
        if self.mode == 'uninformed' and (goal is not None or g.goal is not None):
            raise ValueError('El planificador no informado no admite la meta de misión')
        if g.current is None: return Decision(None,[],0,'pose_not_safe')
        costs,hops=distances(g,g.current)
        self.failed=[(p,t) for p,t in self.failed if now-t<15]
        def blocked(v): return any(distance(v.xy,p)<.18 for p,_ in self.failed)
        def seen(v): return any(distance(v.xy,p)<.20 for p in self.visits)
        def tried(v): return sum(distance(v.observed_boundary or v.xy,p)<.25 for p in self.attempts)
        if self.mode=='informed' and goal is None: return Decision(None,[],0,'missing_goal')
        if g.goal in costs and not blocked(g.vertices[g.goal]):
            target=g.vertices[g.goal]; reason='goal_reachable'
        else:
            candidates=[v for v in g.vertices.values() if v.id in costs and v.pending and not blocked(v) and tried(v)<2]
            if not candidates:
                candidates=[v for v in g.vertices.values() if v.id in costs and v.id!=g.current and not seen(v) and not blocked(v)]
                if not candidates:
                    return Decision(None,[],len(costs),'retry_blocked' if self.failed else 'no_reachable_frontiers')
            reason='frontier' if any(v.pending for v in candidates) else 'inspect_known'
            if self.mode=='informed':
                target=min(candidates,key=lambda v:distance(v.xy,goal)+(costs[v.id] if self.strategy=='astar' else 0)+.3*tried(v))
            elif self.strategy=='random':
                kept=[v for v in candidates if self.preferred is not None and distance(v.xy,self.preferred)<.18]
                target=min(kept,key=lambda v:distance(v.xy,self.preferred)) if kept else self.rng.choice(sorted(candidates,key=lambda v:v.id))
            elif self.strategy in ('wall_left','wall_right'):
                # Prefer the first branch of the actual route, not bearing through walls.
                def score(v):
                    path,_,_=search(g,g.current,v.id,'astar'); p=next((p for p in path if distance(p,pose)>.13),v.xy)
                    a=atan2(p[1]-pose[1],p[0]-pose[0])-heading; a=atan2(sin(a),cos(a))
                    desired=pi/2 if self.strategy=='wall_left' else -pi/2
                    return (tried(v),abs(atan2(sin(a-desired),cos(a-desired))),costs[v.id])
                target=min(candidates,key=score)
            elif self.strategy=='lrta':
                kept=[v for v in candidates if self.preferred is not None and distance(v.xy,self.preferred)<.18]
                target=min(kept,key=lambda v:distance(v.xy,self.preferred)) if kept else min(candidates,key=lambda v:(tried(v),costs[v.id],v.id))
            else: target=min(candidates,key=lambda v:(hops[v.id],costs[v.id],tried(v),v.id))
        if self.strategy in ('random','lrta'): self.preferred=target.xy
        strategy='greedy' if self.strategy=='greedy' else 'bfs' if self.strategy=='bfs_frontier' else 'astar'
        path,expanded,nodes=search(g,g.current,target.id,strategy)
        if self.strategy=='lrta' and target.id!=g.current:
            # LRTA* one-step heuristic update on weighted graph; re-evaluate at next node.
            adj=g.adjacency(); key=lambda n:(round(g.vertices[n].xy[0],1),round(g.vertices[n].xy[1],1),round(target.xy[0],1),round(target.xy[1],1))
            def h(n): return self.learned.get(key(n),distance(g.vertices[n].xy,target.xy))
            options=[(w+h(v),v,p) for v,w,p in adj[g.current]]
            if options:
                score,v,path=min(options,key=lambda item:(item[0],item[1])); self.learned[key(g.current)]=max(h(g.current),score)
                if v!=target.id: return Decision(g.vertices[v].xy,path,expanded+len(options),'lrta_step')
        return Decision(target.xy,path,expanded+len(costs),reason,target.observed_boundary if target.pending else None)
