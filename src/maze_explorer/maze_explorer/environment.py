"""Sparse decision graph from SLAM and Nav2 costmap, never the scenario JSON."""
from dataclasses import dataclass
from math import cos, sin, floor, hypot, ceil
import networkx as nx
import numpy as np
from scipy import ndimage as ndi
from skimage.morphology import skeletonize
from skimage.graph import MCP_Geometric

@dataclass
class Grid:
    values: np.ndarray
    resolution: float
    origin: tuple

    def xy(self, cell):
        r,c=cell; x,y=(c+.5)*self.resolution,(r+.5)*self.resolution
        ox,oy,a=self.origin
        return ox+cos(a)*x-sin(a)*y,oy+sin(a)*x+cos(a)*y

    def cell(self, xy):
        x,y=xy[0]-self.origin[0],xy[1]-self.origin[1]; a=self.origin[2]
        return floor((-sin(a)*x+cos(a)*y)/self.resolution),floor((cos(a)*x+sin(a)*y)/self.resolution)

    def aligned(self, other):
        r,c=np.indices(other.values.shape); x,y=(c+.5)*other.resolution,(r+.5)*other.resolution
        ox,oy,a=other.origin
        x,y=ox+cos(a)*x-sin(a)*y-self.origin[0],oy+sin(a)*x+cos(a)*y-self.origin[1]
        a=self.origin[2]; rr=np.floor((-sin(a)*x+cos(a)*y)/self.resolution).astype(int)
        cc=np.floor((cos(a)*x+sin(a)*y)/self.resolution).astype(int)
        ok=(rr>=0)&(cc>=0)&(rr<self.values.shape[0])&(cc<self.values.shape[1])
        out=np.full(other.values.shape,-1,dtype=np.int16); out[ok]=self.values[rr[ok],cc[ok]]
        return out


# Occupancy from Cartographer is probabilistic (initial scans often 47..57).
# Nav2's lethal/inscribed cells always take precedence. Unknown is never traversed.
OCCUPIED = 65
TARGET_CLEARANCE = .05
MIN_UNKNOWN_AREA = .025
# Decision horizon, NOT a laser or collision range. Metres along known free cells.
OBSERVATION_HORIZON = 1.5


def observation_confidence(costmap, free, start, observations, horizon=OBSERVATION_HORIZON):
    """Trust nearby mapped free space along reachable corridors, not through walls.

    Historical samples permit long returns through already observed territory.
    This is an exploration proxy, not a calibrated sensor uncertainty model.
    """
    if observations is None: return free.copy()
    starts={start}
    for xy in observations:
        r,c=costmap.cell(xy)
        if 0<=r<free.shape[0] and 0<=c<free.shape[1] and free[r,c]: starts.add((r,c))
    distances,_=MCP_Geometric(np.where(free,1.,np.inf),fully_connected=False).find_costs(sorted(starts))
    return free & (distances*costmap.resolution<=horizon+1e-9)



def build_graph(mapping, costmap, position, goal=None, memory=None, retreat_points=(), goal_tolerance=.15, observations=None):
    raw = mapping.aligned(costmap); costs = costmap.values; res = costmap.resolution
    free = (raw >= 0) & (raw < OCCUPIED) & (costs >= 0) & (costs < 99)
    graph = nx.Graph()
    if not free.any(): return graph, None, None
    obstacle = (costs >= 100) | (raw >= OCCUPIED)
    clearance = ndi.distance_transform_edt(np.pad(~obstacle, 1), sampling=res)[1:-1,1:-1] - res / 2**.5
    safe = free & (clearance >= TARGET_CLEARANCE) & (costs <= 78)
    def inside(p): return 0 <= p[0] < free.shape[0] and 0 <= p[1] < free.shape[1]
    start = costmap.cell(position)
    if not inside(start) or not free[start]:
        start = min(map(tuple, np.argwhere(free)), key=lambda p: hypot(*np.subtract(costmap.xy(p),position)))
        if hypot(*np.subtract(costmap.xy(start),position)) > .10: return graph,None,None
    labels,_ = ndi.label(free); free &= labels == labels[start]; safe &= free
    trusted=observation_confidence(costmap,free,start,observations)
    # A mapped cell next to trusted space may be an observed wall. This mask is
    # only for resolving frontier evidence, never for allowing a motion.
    graph.graph['observed_near']=ndi.binary_dilation(trusted)
    cells = set(map(tuple,np.argwhere(free)))
    fine = nx.Graph(); fine.add_nodes_from(sorted(cells))
    for r,c in sorted(cells):
        for q in ((r+1,c),(r,c+1)):
            if q in cells:
                # Prefer the centre, but never invent a traversable cell.
                fine.add_edge((r,c),q,weight=res*(1+max(costs[r,c],costs[q])/100))
    # Fill tiny enclosed unknown islands ONLY for skeleton topology. The fine
    # graph still excludes them, and every edge is repaired through known free cells.
    unknown_labels,_=ndi.label(raw<0); counts=np.bincount(unknown_labels.ravel())
    small=(raw<0)&(counts[unknown_labels]*res*res<MIN_UNKNOWN_AREA)
    fill=np.zeros_like(free)
    for k in np.unique(unknown_labels[small]):
        island=unknown_labels==k; rim=ndi.binary_dilation(island)&~island
        if rim.any() and (free[rim]).all() and not island[0,:].any() and not island[-1,:].any() and not island[:,0].any() and not island[:,-1].any():
            fill|=island
    sk = set(map(tuple,np.argwhere(skeletonize(free|fill)&free)))
    thin = nx.Graph(); thin.add_nodes_from(sorted(sk))
    for r,c in sorted(sk):
        for dr,dc in ((1,0),(0,1),(1,1),(1,-1)):
            q=r+dr,c+dc
            if q not in sk: continue
            if dr and dc and ((r+dr,c) not in cells or (r,c+dc) not in cells or (r+dr,c) in sk or (r,c+dc) in sk): continue
            thin.add_edge((r,c),q,weight=hypot(dr,dc)*res)
    # Frontier evidence: ignore small unknown islands, and don't project through walls.
    unverified=free & ~trusted
    unknown=((raw<0)&(counts[unknown_labels]*res*res>=MIN_UNKNOWN_AREA)) | unverified
    # Virtual frontiers at the horizon remain eligible even if the distant map
    # looks fully known or ends in an apparent wall. Raw occupancy is unchanged.
    boundary=trusted & ndi.binary_dilation(unknown)
    # Project evidence onto safe centreline cells in a bounded neighbourhood.
    frontiers={}; targets=sorted(p for p in sk if safe[p] and trusted[p]); protected={start}
    if targets and boundary.any():
        target_mask=np.zeros(free.shape,bool)
        for p in targets: target_mask[p]=True
        dist,nearest=ndi.distance_transform_edt(~target_mask,sampling=res,return_indices=True)
        evidence={}
        for r,c in np.argwhere(boundary & (dist<=.45)):
            p=tuple(nearest[:,r,c]); q=(int(r),int(c))
            # A frontier and its observation pose must be connected locally in free space.
            steps=max(abs(p[0]-r),abs(p[1]-c),1)
            rr=np.rint(np.linspace(r,p[0],steps+1)).astype(int); cc=np.rint(np.linspace(c,p[1],steps+1)).astype(int)
            if not free[rr,cc].all(): continue
            probes=[costmap.xy((a,b)) for a,b in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)) if inside((a,b)) and unknown[a,b]]
            evidence.setdefault(p,[]).extend(probes)
        # Collapse neighbouring projections along the same skeleton, not across walls.
        remaining=set(evidence)
        while remaining:
            p=min(remaining,key=lambda q:(-len(evidence[q]),-clearance[q],q))
            nearby=nx.single_source_dijkstra_path_length(thin,p,cutoff=.40,weight='weight')
            group=remaining.intersection(nearby); remaining-=group
            probes=sorted(set(v for q in group for v in evidence[q]))
            if len(probes)*res < .15: continue
            # Select a central, well-cleared pose with evidence, rather than a boundary cell.
            p=max(group,key=lambda q:(clearance[q]-.35*hypot(q[0]-p[0],q[1]-p[1])*res,len(evidence[q]),q))
            # If the observation is effectively at a safe junction, use its
            # central representative rather than adding a second node beside it.
            nearby=nx.single_source_dijkstra_path_length(thin,p,cutoff=.15,weight='weight')
            joints=[q for q in nearby if thin.degree[q]>=3 and safe[q] and trusted[q]]
            if joints: p=max(joints,key=lambda q:(clearance[q],-nearby[q],q))
            frontiers[p]=sorted(set(frontiers.get(p,[])+probes)); protected.add(p)
    goal_cell=costmap.cell(goal) if goal is not None else None
    if goal_cell is not None and (goal_cell not in cells or not safe[goal_cell]):
        # A safe observation pose INSIDE the acceptance disk is sufficient.
        # The mission evaluator still checks the actual robot position independently.
        options=[tuple(q) for q in np.argwhere(safe) if hypot(*np.subtract(costmap.xy(q),goal))<=max(0.,goal_tolerance-.07)]
        goal_cell=min(options,key=lambda q:(hypot(*np.subtract(costmap.xy(q),goal)),-clearance[q],q)) if options else None
    if goal_cell is not None: protected.add(goal_cell)
    # Add remembered reachable observation poses without reviving old unsafe edges.
    recalled={}
    if memory is not None:
        for ident,xy in memory.pending_positions():
            p=costmap.cell(xy)
            if inside(p) and safe[p] and p not in frontiers:
                # A nearby structural junction alone must not hide an old pending frontier.
                # Only suppress a recall when the same evidence is already represented.
                probes=memory.graph.nodes[ident]['probes']
                if any(memory.local_match(xy,costmap.xy(q),mapping,costmap) and memory.same_evidence(probes,frontiers[q]) for q in frontiers): continue
                if p in recalled: continue
                recalled[p]=ident; protected.add(p)
    # Recovery uses previously traversed positions, validated on today's costmap.
    retreat=set()
    for xy in retreat_points:
        p=costmap.cell(xy)
        if not inside(p) or not free[p]: continue
        radius=max(1,ceil(.12/res)); r,c=p
        options=[]
        for q in map(tuple,np.argwhere(safe[max(0,r-radius):r+radius+1,max(0,c-radius):c+radius+1])):
            q=(q[0]+max(0,r-radius),q[1]+max(0,c-radius))
            if hypot(q[0]-r,q[1]-c)*res>.12: continue
            count=max(abs(q[0]-r),abs(q[1]-c),1)*2
            rr=np.rint(np.linspace(r,q[0],count+1)).astype(int); cc=np.rint(np.linspace(c,q[1],count+1)).astype(int)
            if free[rr,cc].all(): options.append(q)
        if options:
            p=max(options,key=lambda q:(clearance[q]-.4*hypot(q[0]-r,q[1]-c)*res,q))
            if p!=start: retreat.add(p); protected.add(p)
            if len(retreat)>=3: break
    # Connect each anchor to its nearest reachable skeleton point, not to the start.
    # This avoids the parallel grid paths / fake intersections of v0.6.0.
    if not thin: thin.add_node(start)
    missing=protected-set(thin)
    if missing:
        _,routes=nx.multi_source_dijkstra(fine,set(thin),weight='weight')
        for p in sorted(missing):
            route=routes[p]
            for a,b in zip(route,route[1:]): thin.add_edge(a,b,weight=res)
    # Repair genuinely disconnected skeleton components using a shortest free path.
    while thin and not nx.is_connected(thin):
        main=nx.node_connected_component(thin,start); others=set(thin)-main
        lengths,routes=nx.multi_source_dijkstra(fine,main,weight='weight')
        end=min(others,key=lambda q:lengths[q])
        for a,b in zip(routes[end],routes[end][1:]): thin.add_edge(a,b,weight=res)
    # Remove short non-decision spurs. Genuine terminal corridors are retained.
    changed=True
    while changed:
        changed=False
        for p in sorted(n for n in thin if thin.degree[n]==1 and n not in protected):
            if p not in thin: continue
            chain=[p]; length=0.
            while True:
                nxt=[q for q in thin[chain[-1]] if len(chain)==1 or q!=chain[-2]]
                if len(nxt)!=1: break
                q=nxt[0]; length+=thin[chain[-1]][q]['weight']; chain.append(q)
                if q in protected or thin.degree[q]!=2: break
            if length<.22 and thin.degree[chain[-1]]>=3:
                thin.remove_nodes_from(chain[:-1]); changed=True
    # Merge clusters of nearby junctions along actual skeleton edges, using a central
    # representative. Keep the internal paths for RViz / edge cost calculation.
    junctions={p for p in thin if thin.degree[p]>=3 and p not in protected}
    clusters=nx.Graph(); clusters.add_nodes_from(junctions)
    for p in sorted(junctions):
        for q in nx.single_source_dijkstra_path_length(thin,p,cutoff=.20,weight='weight'):
            if q in junctions: clusters.add_edge(p,q)
    rep={p:p for p in thin}
    for group in nx.connected_components(clusters):
        center=np.mean(list(group),axis=0)
        chosen=min(group,key=lambda p:(hypot(*np.subtract(p,center))-.3*clearance[p]/res,p))
        for p in group: rep[p]=chosen
    keys={p for p in thin if thin.degree[p]!=2}|(protected & set(thin)); used=set()
    if len(keys)==1 and len(thin)>2 and all(d==2 for _,d in thin.degree):
        lengths=nx.single_source_dijkstra_path_length(thin,next(iter(keys)),weight='weight'); keys.add(max(lengths,key=lengths.get))
    def add(p):
        graph.add_node(p,xy=costmap.xy(p),frontier=p in frontiers,probes=frontiers.get(p,[]),
                       recalled=recalled.get(p),retreat=p in retreat,safe=bool(safe[p]),clearance=float(clearance[p]),
                       verification=any(unverified[costmap.cell(q)] for q in frontiers.get(p,[])))
    for p in sorted(keys):
        add(rep[p])
        for q in sorted(thin[p]):
            if frozenset((p,q)) in used: continue
            chain=[p,q]; used.add(frozenset((p,q)))
            while chain[-1] not in keys:
                n=next(v for v in thin[chain[-1]] if v!=chain[-2]); used.add(frozenset((chain[-1],n))); chain.append(n)
            a,b=rep[chain[0]],rep[chain[-1]]
            if a==b: continue
            if a!=chain[0]: chain=nx.shortest_path(thin,a,chain[0],weight='weight')[:-1]+chain
            if b!=chain[-1]: chain+=nx.shortest_path(thin,chain[-1],b,weight='weight')[1:]
            length=sum(thin[u][v]['weight'] for u,v in zip(chain,chain[1:])); add(a); add(b)
            if not graph.has_edge(a,b):
                graph.add_edge(a,b,weight=length,points=[costmap.xy(c) for c in chain])
            else:
                # A simple NetworkX graph can retain an alternative loop by keeping
                # one midpoint instead of overwriting a different physical connection.
                mid=len(chain)//2; p2=chain[mid]
                if p2 not in graph and p2 not in (a,b):
                    add(p2)
                    for u,v,part in ((a,p2,chain[:mid+1]),(p2,b,chain[mid:])):
                        graph.add_edge(u,v,weight=sum(thin[x][y]['weight'] for x,y in zip(part,part[1:])),points=[costmap.xy(c) for c in part])
                elif graph[a][b]['weight']>length:
                    graph.add_edge(a,b,weight=length,points=[costmap.xy(c) for c in chain])
    mark_closed_branches(graph,mapping,goal_cell,trusted)
    return graph,start,goal_cell


def cell_value(grid,xy):
    r,c=grid.cell(xy)
    return int(grid.values[r,c]) if 0<=r<grid.values.shape[0] and 0<=c<grid.values.shape[1] else -1


def mark_closed_branches(graph,mapping,goal_node=None,trusted=None):
    """Conservative dead-end evidence: three rays in *observed* space hit a cap.
    No unknown frontier along the terminal branch. No geometry from Gazebo.
    This labels terminal nodes, never removes traversable edges or a known goal.
    """
    for tip in list(graph):
        d=graph.nodes[tip]; d['closed']=False
        if trusted is not None and not trusted[tip]: continue
        if graph.degree[tip]!=1 or d['frontier'] or d.get('recalled') or d.get('retreat') or tip==goal_node: continue
        branch=[tip]; prev=None; n=tip
        while True:
            nxt=[q for q in graph[n] if q!=prev]
            if len(nxt)!=1: break
            prev,n=n,nxt[0]; branch.append(n)
            if graph.degree[n]!=2: break
        # Ignore the junction at the root, but not a frontier on the branch.
        if any(graph.nodes[q]['frontier'] or graph.nodes[q].get('recalled') or q==goal_node for q in branch[:-1]): continue
        neighbor=next(iter(graph[tip])); points=graph[tip][neighbor]['points']; xy=d['xy']
        if hypot(*np.subtract(points[0],xy))>hypot(*np.subtract(points[-1],xy)): points=list(reversed(points))
        prior=next((p for p in points[1:] if hypot(*np.subtract(p,xy))>=.10),None)
        if prior is None: continue
        vx,vy=np.subtract(xy,prior); length=hypot(vx,vy)
        if length<1e-6: continue
        vx/=length; vy/=length
        def cap(offset):
            for step in np.arange(0.,.36,mapping.resolution/2):
                val=cell_value(mapping,(xy[0]+step*vx-offset*vy,xy[1]+step*vy+offset*vx))
                if val<0: return False
                if val>=OCCUPIED: return True
            return False
        d['closed']=all(cap(offset) for offset in (-.075,0.,.075))


def sample_path(points,step=.0125):
    if not points: return []
    samples=[tuple(points[0])]
    for a,b in zip(points,points[1:]):
        n=max(1,ceil(hypot(*np.subtract(a,b))/step))
        samples.extend(tuple(x+(y-x)*k/n for x,y in zip(a,b)) for k in range(1,n+1))
    return samples


def path_quality(mapping,costmap,points,target,start=None):
    """Validate the full Nav2 plan, including between poses. Costmap remains authoritative.
    Unknown and lethal/inscribed cells are never accepted as route segments.
    """
    if not points or not np.isfinite(points).all(): return dict(valid=False,reason='empty_or_invalid_path')
    if hypot(*np.subtract(points[-1],target))>.075: return dict(valid=False,reason='endpoint_mismatch')
    if start is not None and hypot(*np.subtract(points[0],start))>.20: return dict(valid=False,reason='start_mismatch')
    raw=mapping.aligned(costmap); costs=costmap.values
    obstacle=(raw>=OCCUPIED)|(costs>=100)
    clearance=ndi.distance_transform_edt(np.pad(~obstacle,1),sampling=costmap.resolution)[1:-1,1:-1]-costmap.resolution/2**.5
    min_clear=float('inf'); max_cost=0
    for xy in sample_path(points,min(mapping.resolution,costmap.resolution)/2):
        r,c=costmap.cell(xy); mv=cell_value(mapping,xy); cv=cell_value(costmap,xy)
        if mv<0 or cv<0 or mv>=OCCUPIED or cv>=99:
            return dict(valid=False,reason='unknown_or_blocked_segment',bad_xy=xy,map_value=mv,cost=cv)
        min_clear=min(min_clear,float(clearance[r,c])); max_cost=max(max_cost,cv)
    return dict(valid=True,reason='ok',length=sum(hypot(*np.subtract(a,b)) for a,b in zip(points,points[1:])),min_clearance=min_clear,max_cost=max_cost)


def scene_signature(mapping,costmap,xy):
    """Coarse local evidence, not timestamps or exact noisy probability values."""
    samples=[]
    for dx in np.linspace(-.3,.3,9):
        for dy in np.linspace(-.3,.3,9):
            p=(xy[0]+dx,xy[1]+dy); m=cell_value(mapping,p); c=cell_value(costmap,p)
            samples.append(-1 if m<0 or c<0 else 2 if m>=OCCUPIED or c>=99 else 1 if c>=78 else 0)
    return samples


def scene_changed(previous,current):
    return len(previous)==len(current) and sum(a!=b for a,b in zip(previous,current))>=max(5,ceil(.15*len(previous)))
