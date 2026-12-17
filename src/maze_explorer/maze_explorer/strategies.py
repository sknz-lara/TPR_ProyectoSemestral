"""Persistent decision memory and eight goal-isolated exploration policies."""
from math import atan2,hypot,pi
from random import Random
import networkx as nx
from .goal import strategy_mode
from .environment import OCCUPIED, scene_signature, scene_changed
from scipy.spatial import cKDTree
from .tremaux import TremauxMarks


def distance(a,b): return hypot(a[0]-b[0],a[1]-b[1])


class ExplorationMemory:
    """Metric identities survive map resizing. Historical edges are not motion authority."""
    def __init__(self):
        self.graph=nx.Graph(); self.next_id=1; self.seq=None

    def pending_positions(self):
        return [(i,d['xy']) for i,d in self.graph.nodes(data=True)
                if d['frontier'] and d['state'] in ('pending','deferred')]

    @staticmethod
    def local_match(a,b,mapping,costmap):
        if distance(a,b)>.34: return False
        # Do not merge neighbours across a wall or unknown area.
        steps=max(1,int(distance(a,b)/(.5*costmap.resolution))+1)
        for k in range(steps+1):
            xy=tuple(x+(y-x)*k/steps for x,y in zip(a,b))
            for grid,limit in ((mapping,OCCUPIED),(costmap,99)):
                r,c=grid.cell(xy)
                if not (0<=r<grid.values.shape[0] and 0<=c<grid.values.shape[1] and 0<=grid.values[r,c]<limit): return False
        return True

    @staticmethod
    def same_evidence(a,b):
        if not a or not b: return False
        return float((cKDTree(a).query(b)[0]<.12).mean())>=.30 or float((cKDTree(b).query(a)[0]<.12).mean())>=.30

    def update(self,g,start,mapping,costmap,seq,now,visits):
        new_snapshot=seq!=self.seq; self.seq=seq; matched=set(); observed_fronts=set()
        position=g.nodes[start]['xy'] if start in g else None
        for _,d in self.graph.nodes(data=True): d['visible']=False
        for _,_,d in self.graph.edges(data=True): d['visible']=False
        for n in sorted(g,key=lambda n:(not g.nodes[n]['frontier'],g.nodes[n].get('recalled') is not None,n)):
            d=g.nodes[n]; xy=d['xy']; explicit=d.get('recalled')
            # Structural points of degree 2 and recovery waypoints are not memories.
            if n==start or d.get('retreat') or (not d['frontier'] and explicit is None and g.degree[n]<3 and not d.get('closed')):
                d['stable_id']=0; continue
            choices=[]
            for i,r in self.graph.nodes(data=True):
                if i==explicit: choices.append(i); continue
                if not self.local_match(xy,r['xy'],mapping,costmap): continue
                same_kind=bool(d['frontier'])==bool(r['frontier'])
                evidence=self.same_evidence(d['probes'],r['probes']) if d['frontier'] and r['probes'] else False
                if not same_kind and (d['frontier'] or r['frontier']) and not evidence: continue
                if d['frontier'] and not evidence and distance(xy,r['xy'])>.10: continue
                if i in matched and (distance(xy,r['xy'])>.16 or (d['frontier'] and not evidence)): continue
                choices.append(i)
            ident=min(choices,key=lambda i:(i!=explicit,distance(xy,self.graph.nodes[i]['xy']),i)) if choices else self.next_id
            if not choices:
                if explicit is not None: d['stable_id']=0; continue
                self.next_id+=1
                self.graph.add_node(ident,xy=xy,frontier=False,probes=[],state='structural',retry_at=0.,failures=0,misses=0,confirmed=0,visible=True)
            r=self.graph.nodes[ident]; d['stable_id']=ident
            if ident not in matched: r['xy']=xy
            matched.add(ident); r['visible']=True; r['misses']=0
            if d['frontier']:
                observed_fronts.add(ident)
                probes=d['probes']; old=r['probes']
                # Do not reset failed state just because the frontier moves by one cell.
                if r['state'] in ('structural','explored','exhausted'):
                    r['state']='pending'; r['retry_at']=0.; r['failures']=0; r.pop('failure_context',None)
                r['frontier']=True; r['probes']=probes; r['confirmed']=0
            elif not r['frontier']:
                r['state']='exhausted' if d.get('closed') else 'structural'
            d['memory_state']=r['state']
        for i,r in self.graph.nodes(data=True):
            if not r['visible'] and new_snapshot: r['misses']+=1
            if r['frontier'] and i not in observed_fronts and new_snapshot and r['probes']:
                known=0; observed_near=g.graph.get('observed_near')
                for xy in r['probes']:
                    a,b=mapping.cell(xy)
                    if observed_near is not None:
                        rr,cc=costmap.cell(xy)
                        if not (0<=rr<observed_near.shape[0] and 0<=cc<observed_near.shape[1] and observed_near[rr,cc]): continue
                    known+=int(0<=a<mapping.values.shape[0] and 0<=b<mapping.values.shape[1] and mapping.values[a,b]>=0)
                r['confirmed']=r['confirmed']+1 if known>=.9*len(r['probes']) else 0
                if r['confirmed']>=2: r['state']='explored'; r['frontier']=False; r['retry_at']=0.; r.pop('failure_context',None)
            if r['state']=='deferred' and now>=r['retry_at']:
                context=r.get('failure_context')
                changed=context is None or scene_changed(context['signature'],scene_signature(mapping,costmap,context['at']))
                moved=position is not None and context is not None and distance(position,context.get('position') or context['at'])>.55
                if changed or moved: r['state']='pending'
        # Consolidate historical duplicates only in known connected free space and
        # with matching frontier evidence. Keep the stronger failure/observation state.
        aliases={}; ids=list(self.graph)
        for i in ids:
            if i not in self.graph: continue
            a=self.graph.nodes[i]
            for j in ids:
                if j<=i or j not in self.graph: continue
                b=self.graph.nodes[j]
                if a['frontier']!=b['frontier'] or distance(a['xy'],b['xy'])>.16 or not self.local_match(a['xy'],b['xy'],mapping,costmap): continue
                if a['frontier'] and not self.same_evidence(a['probes'],b['probes']): continue
                if a['state']!=b['state'] and not a['frontier']: continue
                if b['state']=='deferred' or b['failures']>a['failures']:
                    for key in ('state','retry_at','failures','failure_context','attempt_xy'):
                        if key in b: a[key]=b[key]
                if b['visible'] and not a['visible']: a['xy']=b['xy']
                a['visible']|=b['visible']; a['probes']=list(set(a['probes']+b['probes']))
                for k,edge in list(self.graph[j].items()):
                    if k!=i and not self.graph.has_edge(i,k): self.graph.add_edge(i,k,**edge)
                self.graph.remove_node(j); aliases[j]=i
        self.aliases=getattr(self,'aliases',{}); self.aliases.update(aliases)
        for n,d in g.nodes(data=True):
            i=self.resolve(d.get('stable_id',0)); d['stable_id']=i
            if i in self.graph: d['memory_state']=self.graph.nodes[i]['state']
        for a,b,edge in g.edges(data=True):
            i,j=g.nodes[a].get('stable_id',0),g.nodes[b].get('stable_id',0)
            if i and j and i!=j: self.graph.add_edge(i,j,weight=edge['weight'],visible=True)

    def resolve(self,ident):
        while ident in getattr(self,'aliases',{}): ident=self.aliases[ident]
        return ident

    def available(self,n,g,now):
        i=g.nodes[n].get('stable_id',0)
        return bool(i in self.graph and self.graph.nodes[i]['frontier'] and self.graph.nodes[i]['state']=='pending' and now>=self.graph.nodes[i]['retry_at'])

    def outcome(self,ident,success,now,context=None):
        ident=self.resolve(ident)
        if ident not in self.graph: return
        r=self.graph.nodes[ident]; r['attempt_xy']=r['xy']
        if success and not r['frontier']: r['state']='explored'; r['failures']=0; return
        if not success: r['failures']+=1
        r['state']='deferred'; r['retry_at']=now+(6. if success else min(45.,12.*r['failures']))
        r['failure_context']=context

    def snapshot(self):
        return dict(nodes=[dict(id=i,**{k:v for k,v in d.items() if k!='probes'},probe_count=len(d['probes'])) for i,d in self.graph.nodes(data=True)],
                    edges=[dict(a=a,b=b,**d) for a,b,d in self.graph.edges(data=True)])


class Strategy:
    def __init__(self,name,seed=42):
        self.name=name; self.informed=strategy_mode(name)=='informed'
        self.rng=Random(seed); self.visits=[]; self.attempts=[]; self.failed=[]; self.learned={}
        self.memory=ExplorationMemory(); self.goal_retry=0.
        self.tremaux=TremauxMarks() if name=='tremaux' else None

    def observe(self,xy):
        if not self.visits or distance(xy,self.visits[-1])>.12: self.visits.append(xy)

    def choose(self,g,start,heading,goal=None,goal_node=None,now=0.):
        if not self.informed and (goal is not None or goal_node is not None): raise ValueError('Meta prohibida')
        if self.informed and goal is None: raise ValueError('Falta meta')
        if start is None or start not in g: return None
        xy=lambda n:g.nodes[n]['xy']; costs,paths=nx.single_source_dijkstra(g,start,weight='weight')
        def safe(n): return n!=start and distance(xy(n),xy(start))>.10 and g.nodes[n].get('safe',False) and not g.nodes[n].get('excluded',False)
        def astar(n): return nx.astar_path(g,start,n,heuristic=lambda a,b:distance(xy(a),xy(b)),weight='weight')
        if self.informed and goal_node in costs and now>=self.goal_retry and safe(goal_node):
            return goal_node,astar(goal_node) if self.name=='astar' else paths[goal_node],'goal_known'
        candidates=[n for n in costs if safe(n) and self.memory.available(n,g,now)]
        if not candidates: return None
        # Pending branches anywhere in the reachable graph stay eligible, even behind us.
        unique={}
        for n in sorted(candidates):
            i=g.nodes[n]['stable_id']; old=unique.get(i)
            if old is None or (g.nodes[n]['clearance'],-costs[n])>(g.nodes[old]['clearance'],-costs[old]): unique[i]=n
        candidates=sorted(unique.values())
        # Intermediate non-frontier junctions are transit points when a further
        # pending observation is already reachable through them.
        distal=[n for n in candidates if g.nodes[n]['frontier'] or
                not any(n in paths[q][1:-1] for q in candidates if q!=n)]
        candidates=distal or candidates
        if self.name=='astar':
            n=min(candidates,key=lambda n:(costs[n]+distance(xy(n),goal),not g.nodes[n]['frontier'],n)); route=astar(n)
        elif self.name=='greedy':
            n=min(candidates,key=lambda n:(distance(xy(n),goal),costs[n],n)); route=paths[n]
        elif self.name=='random':
            n=self.rng.choice(candidates); route=paths[n]
        elif self.name=='tremaux':
            n,route=self.tremaux.choose(g,start,candidates)
        elif self.name=='bfs_frontier':
            n=next(n for n in nx.bfs_tree(g,start) if n in candidates); route=paths[n]
        elif self.name in ('wall_left','wall_right'):
            sign=1 if self.name=='wall_left' else -1
            def key(n):
                a,b=xy(start),xy(paths[n][1]); angle=(atan2(b[1]-a[1],b[0]-a[0])-heading+pi)%(2*pi)-pi
                return (abs(angle)>2.6,-sign*angle,costs[n],n)
            n=min(candidates,key=key); route=paths[n]
        else:
            target=min(candidates,key=lambda n:costs[n]); target_id=g.nodes[target]['stable_id']; target_xy=xy(target)
            def key(n): return (g.nodes[n].get('stable_id') or tuple(round(v,1) for v in xy(n)),target_id)
            def h(n): return self.learned.get(key(n),distance(xy(n),target_xy))
            neighbors=[n for n in g[start] if n in costs]
            if neighbors:
                best=min(neighbors,key=lambda n:g[start][n]['weight']+h(n))
                self.learned[key(start)]=max(h(start),g[start][best]['weight']+h(best))
                if safe(best) and self.memory.available(best,g,now): return best,[start,best],'lrta_step'
            n=target; route=paths[n]
        return n,route,'explore'
