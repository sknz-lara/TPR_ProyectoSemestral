"""Reproducible ideal-sensor trial: tests decision logic, not SLAM or physics."""
import argparse
from math import atan2
from .gazebo_world import MazeWorld
from .ideal_sensor import IdealObservedMap
from maze_explorer.planning.graph import GraphBuilder,distance
from maze_explorer.planning.explorer import ExplorationPlanner
from maze_explorer.mission_goal import MissionGoal,STRATEGIES,goal_reached
from .evaluation import initial_to_world


def run(world,strategy,goal_xy,max_decisions=250,seed=42,tolerance=.15):
    spec=MissionGoal(strategy,goal_xy,tolerance)
    sensor=IdealObservedMap(world); builder=GraphBuilder(); planner=ExplorationPlanner(spec.mode,strategy,seed)
    p=world.start[:2]; heading=world.start[2]
    # The ideal sensor uses world coordinates; ROS uses map/initial coordinates.
    target_world=initial_to_world(world,*spec.xy)
    goal=target_world if spec.planning_goal is not None else None
    length=0.; expanded=0
    if goal_reached(target_world,tolerance,p): return dict(status='exit',decisions=0,distance_m=0.,expanded=0)
    for i in range(max_decisions):
        obs=sensor.observe(p); planner.observe(p); g=builder.build(obs,p,goal)
        d=planner.plan(g,p,heading,goal,i*5.); expanded+=d.expanded
        if not d.path: return dict(status=d.reason,decisions=i+1,distance_m=length,expanded=expanded)
        for target in d.path:
            if not obs.segment_safe(p,target): raise AssertionError('Ruta atraviesa espacio no transitable')
            previous=p
            if distance(target,p)>.001:
                heading=atan2(target[1]-p[1],target[0]-p[0]); length+=distance(p,target); p=target; planner.observe(p)
            if goal_reached(target_world,tolerance,p,previous): return dict(status='exit',decisions=i+1,distance_m=length,expanded=expanded)
        if d.boundary: planner.attempted(d.target,d.boundary)
    return dict(status='decision_limit',decisions=max_decisions,distance_m=length,expanded=expanded)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scenario')
    p.add_argument('--strategy',choices=[s for group in STRATEGIES.values() for s in group],required=True)
    p.add_argument('--goal-x',type=float,required=True,help='X en metros respecto al frame inicial')
    p.add_argument('--goal-y',type=float,required=True,help='Y en metros respecto al frame inicial')
    p.add_argument('--goal-tolerance',type=float,default=.15)
    p.add_argument('--max-decisions',type=int,default=250)
    p.add_argument('--seed',type=int,default=42)
    a=p.parse_args()
    print(run(MazeWorld.load(a.scenario),a.strategy,(a.goal_x,a.goal_y),a.max_decisions,a.seed,a.goal_tolerance))

if __name__=='__main__': main()
