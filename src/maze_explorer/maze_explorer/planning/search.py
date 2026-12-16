"""Weighted graph search. BFS minimizes hops, A*/Dijkstra minimize metric length."""
from heapq import heappush,heappop
from collections import deque
from .graph import distance


def search(graph,start,goal,strategy='astar'):
    adj=graph.adjacency(); cost={start:0.}; parent={start:None}; expanded=0
    def h(n): return distance(graph.vertices[n].xy,graph.vertices[goal].xy)
    heap=[(0.,0.,start)]; queue=deque([start]); closed=set()
    while queue if strategy=='bfs' else heap:
        if strategy=='bfs': n=queue.popleft()
        else:
            _,g,n=heappop(heap)
            if g!=cost[n] or n in closed: continue
        closed.add(n); expanded+=1
        if n==goal:
            parts=[]; nodes=[n]
            while parent[n] is not None:
                n,path=parent[n]; parts.append(path); nodes.append(n)
            route=[]
            for p in reversed(parts): route.extend(p if not route else p[1:])
            return route or [graph.vertices[start].xy],expanded,list(reversed(nodes))
        for v,w,path in adj[n]:
            tentative=cost[n]+w
            if (v in parent if strategy=='bfs' else tentative>=cost.get(v,float('inf'))): continue
            if v in closed: continue
            cost[v]=tentative; parent[v]=(n,path)
            if strategy=='bfs': queue.append(v)
            else: heappush(heap,((h(v) if strategy=='greedy' else tentative+(h(v) if strategy=='astar' else 0)),tentative,v))
    return [],expanded,[]


def distances(graph,start):
    adj=graph.adjacency(); out={start:0.}; heap=[(0.,start)]; hops={start:0}; q=deque([start])
    while q:
        n=q.popleft()
        for v,_,_ in adj[n]:
            if v not in hops: hops[v]=hops[n]+1; q.append(v)
    while heap:
        d,n=heappop(heap)
        if d!=out[n]: continue
        for v,w,_ in adj[n]:
            if d+w<out.get(v,float('inf')): out[v]=d+w; heappush(heap,(d+w,v))
    return out,hops
