"""One ROS coordinator. Navigation uses Nav2's asynchronous NavigateToPose action."""
import base64
import csv
import zlib
import json
from math import atan2, sin, cos, hypot, pi
from pathlib import Path
import time
import numpy as np
import networkx as nx
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from .environment import Grid, build_graph, OCCUPIED, cell_value, path_quality, scene_signature, scene_changed, sample_path
from .goal import MissionGoal
from .strategies import Strategy, distance


def yaw(q): return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Mission(Node):
    def __init__(self):
        super().__init__('maze_mission')
        for k,v in dict(strategy='astar',goal_x=1.,goal_y=0.,goal_tolerance=.15,seed=42,
                        autostart=False,mission_timeout=900.,action_timeout=90.,mission_file='results/mission_v060.csv',
                        trace_dir='results',trace_grids=True).items():
            self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.goal=MissionGoal(p('strategy'),(p('goal_x'),p('goal_y')),p('goal_tolerance'))
        self.seed=p('seed'); self.timeout=p('mission_timeout'); self.action_timeout=p('action_timeout'); self.file=p('mission_file')
        if self.timeout<=0 or self.action_timeout<=0: raise ValueError('Los tiempos deben ser positivos')
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status=self.create_publisher(String,'/maze/mission_status',qos)
        self.markers=self.create_publisher(MarkerArray,'/maze/decision_graph',qos)
        self.create_subscription(OccupancyGrid,'/map',lambda m:self.grid(m,'map'),qos)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:self.grid(m,'costmap'),qos)
        self.create_subscription(Odometry,'/odom',self.odom_callback,10)
        self.create_service(Trigger,'/maze/start',self.start_service)
        self.create_service(Trigger,'/maze/stop',self.stop_service)
        self.map=None; self.costmap=None; self.costmap_time=0.; self.odom=None
        self.active=False; self.pending=None; self.goal_handle=None; self.result=None; self.cancel=None
        self.state=''; self.finish_reason=None; self.target=None; self.last_attempt=0.; self.previous=None; self.previous_stamp=None
        self.recover_reason=None; self.target_id=None; self.target_reason=None; self.retreat_needed=False
        self.phase=None; self.approved_path=[]; self.visual_graph=None; self.navigation_goal=None; self.map_odom=None; self.odom_trail=[]; self.failed_routes=[]; self.goal_block=None; self.current_xy=None; self.preflight_failures=0; self.draw_at=-float('inf')
        self.trace_dir=p('trace_dir'); self.trace_grids=p('trace_grids'); self.trace_stream=None
        self.grid_meta={}; self.grid_seq=0; self.trace_saved={}; self.trace_pose_at=-float('inf'); self.trace_feedback_at=-float('inf')
        self.create_timer(.2,self.tick); self.report('idle')
        if p('autostart'): self.start()
        self.get_logger().info('Maze Explorer v0.6.0: rutas validadas / memoria / Cartographer / Nav2; '+self.goal.strategy)

    def now(self): return self.get_clock().now().nanoseconds/1e9

    def trace(self,event,**fields):
        if self.trace_stream is None: return
        try:
            def convert(value):
                if isinstance(value,np.generic): return value.item()
                raise TypeError(type(value).__name__)
            row=dict(event=event,ros_s=self.now(),wall_s=time.monotonic(),**fields)
            self.trace_stream.write(json.dumps(row,default=convert,separators=(',',':'))+'\n')
            self.trace_stream.flush()
        except (OSError,TypeError,ValueError) as e:
            self.get_logger().warning('Traza deshabilitada: '+str(e)); self.close_trace()

    def close_trace(self):
        if self.trace_stream is not None:
            stream=self.trace_stream; self.trace_stream=None
            try: stream.close()
            except OSError: pass

    def open_trace(self):
        self.close_trace(); self.trace_saved={}; self.trace_pose_at=-float('inf'); self.trace_feedback_at=-float('inf')
        if not self.trace_dir: return
        try:
            path=Path(self.trace_dir).expanduser(); path.mkdir(parents=True,exist_ok=True)
            name=path/('trace_v060_'+str(time.time_ns())+'.jsonl')
            self.trace_stream=name.open('x',encoding='utf-8')
            self.get_logger().info('Traza de ejecución: '+str(name.resolve()))
            self.trace('start',revision='rutas-validas',strategy=self.goal.strategy,goal=self.goal.xy,seed=self.seed,tolerance=self.goal.tolerance,mission_timeout=self.timeout,action_timeout=self.action_timeout,trace_grids=self.trace_grids)
        except OSError as e: self.get_logger().warning('No se pudo abrir la traza: '+str(e))

    def trace_graph(self,g,start,goal_node,decision,xy,heading,planning_wall_s):
        if self.trace_stream is None: return
        for name in ('map','costmap'):
            meta=self.grid_meta[name]; grid=getattr(self,name)
            if self.trace_saved.get(name)==meta['seq']: continue
            fields=dict(name=name,meta=meta,shape=grid.values.shape,origin=grid.origin,resolution=grid.resolution)
            if self.trace_grids:
                fields['encoding']='zlib+base64:int16-le:C'
                fields['data']=base64.b64encode(zlib.compress(grid.values.astype('<i2',copy=False).tobytes(),1)).decode('ascii')
            self.trace('grid',**fields); self.trace_saved[name]=meta['seq']
        xy_of=lambda n:g.nodes[n]['xy']
        def near(p,history,r): return any(distance(p,q)<r for q in history)
        nodes=[]
        for n,data in g.nodes(data=True):
            p=xy_of(n); nodes.append(dict(id=n,xy=p,frontier=data['frontier'],degree=g.degree[n],near_visit=near(p,self.strategy.visits,.16),near_attempt=near(p,self.strategy.attempts,.16),failed_count=sum(distance(p,q)<.20 for q in self.strategy.failed),distance_from_start=distance(p,xy_of(start)) if start in g else None,stable_id=data.get('stable_id'),memory_state=data.get('memory_state'),clearance=data.get('clearance'),safe=data.get('safe'),retreat=data.get('retreat',False),closed=data.get('closed',False)))
        self.trace('decision',index=self.decisions+1,position=xy,heading=heading,map_meta=self.grid_meta['map'],costmap_meta=self.grid_meta['costmap'],start=start,goal_node=goal_node,nodes=nodes,edges=[dict(a=a,b=b,weight=data['weight'],points=data['points']) for a,b,data in g.edges(data=True)],selected=None if decision is None else dict(node=decision[0],route=decision[1],reason=decision[2]),visits=self.strategy.visits,attempts=self.strategy.attempts,failed=self.strategy.failed,planning_wall_s=planning_wall_s,memory=self.strategy.memory.snapshot(),goal_diagnostic=self.goal_diagnostic(goal_node))

    def nav_feedback(self,msg):
        now=self.now()
        if self.trace_stream is None or now-self.trace_feedback_at<1.: return
        self.trace_feedback_at=now; f=msg.feedback; p=f.current_pose.pose.position
        self.trace('nav_feedback',target=self.target,position=(p.x,p.y),distance_remaining=f.distance_remaining,recoveries=f.number_of_recoveries,navigation_s=f.navigation_time.sec+f.navigation_time.nanosec/1e9,progress_age_s=now-self.progress_at,distance_odom_m=self.travel)

    def grid(self,msg,name):
        if msg.header.frame_id!='map' or msg.info.resolution<=0 or len(msg.data)!=msg.info.width*msg.info.height or not len(msg.data): return
        o=msg.info.origin
        setattr(self,name,Grid(np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width),msg.info.resolution,(o.position.x,o.position.y,yaw(o.orientation))))
        self.grid_seq+=1
        self.grid_meta[name]=dict(seq=self.grid_seq,stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,received_s=self.now())
        if name=='costmap': self.costmap_time=self.now()

    def odom_callback(self,msg):
        p=msg.pose.pose.position; xy=(p.x,p.y)
        if self.active and self.odom is not None:
            d=distance(xy,self.odom)
            if d<.3: self.travel+=d
        self.odom=xy
        if self.active and (not self.odom_trail or distance(xy,self.odom_trail[-1])>.10):
            self.odom_trail.append(xy)
            self.odom_trail=self.odom_trail[-400:]

    def report(self,state):
        if self.state!=state:
            self.get_logger().info(f'{self.state or "inicio"} -> {state}')
            self.trace('state',previous=self.state,state=state,target=self.target)
        self.state=state
        self.status.publish(String(data=json.dumps(dict(state=state,active=self.active,strategy=self.goal.strategy,target=self.target,
                     pending_alternatives=len(self.strategy.memory.pending_positions()) if self.active else 0,target_id=self.target_id))))

    def start(self):
        if self.active or self.pending is not None or self.goal_handle is not None: return False
        self.strategy=Strategy(self.goal.strategy,self.seed); self.active=True; self.finish_reason=None
        self.started=self.now(); self.wall_started=time.monotonic(); self.travel=0.; self.decisions=0; self.failures=0; self.planning_s=0.; self.previous=None; self.previous_stamp=None
        self.target=None; self.no_choice_since=None; self.last_attempt=-float('inf')
        self.phase=None; self.approved_path=[]; self.visual_graph=None; self.navigation_goal=None; self.odom_trail=[]; self.failed_routes=[]; self.goal_block=None; self.preflight_failures=0; self.current_xy=None; self.draw_at=-float('inf')
        self.target_id=None; self.target_reason=None; self.recover_reason=None; self.retreat_needed=False; self.cancel_logged=False
        self.retreat_attempts=0; self.retreat_failed=[]; self.required_seq={}
        self.wait_logged_at=-float('inf'); self.open_trace(); self.report('waiting_nav2'); return True

    def start_service(self,_,response):
        response.success=self.start(); response.message='Misión solicitada' if response.success else 'Misión activa o cancelando'; return response

    def stop_service(self,_,response):
        if self.active: self.finish('stopped')
        response.success=True; response.message='Detención solicitada; se cancela la acción Nav2'; return response

    def finish(self,reason):
        if self.finish_reason is None:
            self.finish_reason=reason; self.cancel_at=self.now()
            self.trace('finish_requested',reason=reason,target=self.target)
            if self.goal_handle is not None and self.cancel is None: self.cancel=self.goal_handle.cancel_goal_async()
        if self.pending is not None or self.goal_handle is not None: self.report('canceling')
        else: self.finalize()

    def finalize(self):
        self.active=False; self.target=None; self.report(self.finish_reason)
        row=dict(strategy=self.goal.strategy,status=self.state,success=int(self.state=='goal_reached_estimated'),elapsed_s=round(max(0.,self.now()-self.started),3),distance_odom_m=round(self.travel,3),decisions=self.decisions,navigation_failures=self.failures,planning_wall_s=round(self.planning_s,4),visited_samples=len(self.strategy.visits),known_free_m2=round(float(np.count_nonzero((self.map.values>=0)&(self.map.values<OCCUPIED))*self.map.resolution**2),3) if self.map else '')
        self.trace('final',preflight_failures=self.preflight_failures,**row); self.close_trace()
        self.approved_path=[]
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        path=Path(self.file).expanduser()
        try:
            path.parent.mkdir(parents=True,exist_ok=True); new=not path.exists() or path.stat().st_size==0
            if not new:
                with path.open(newline='') as f:
                    if next(csv.reader(f),[])!=list(row): raise ValueError('Cabecera CSV incompatible')
            with path.open('a',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=row)
                if new: writer.writeheader()
                writer.writerow(row)
        except (OSError,ValueError) as e: self.get_logger().error(str(e))

    def draw(self,g,start):
        """Existing RViz MarkerArray: graph, pending/exhausted nodes and approved route."""
        out=MarkerArray(); stamp=self.get_clock().now().to_msg()
        specs=[('edges',Marker.LINE_LIST,(.20,.65,1.),.015),('structural',Marker.SPHERE_LIST,(.30,.65,1.),.065),
               ('pending',Marker.SPHERE_LIST,(1.,.65,.08),.085),('deferred',Marker.SPHERE_LIST,(1.,.20,.15),.085),
               ('exhausted',Marker.SPHERE_LIST,(.45,.45,.45),.08),('approved_route',Marker.LINE_STRIP,(.1,1.,.35),.035),
               ('target',Marker.SPHERE_LIST,(.9,.2,.95),.11),('robot',Marker.SPHERE_LIST,(.2,.95,1.),.10)]
        def pt(xy,z=.07): return Point(x=float(xy[0]),y=float(xy[1]),z=z)
        for i,(kind,typ,color,size) in enumerate(specs):
            m=Marker(); m.header.frame_id='map'; m.header.stamp=stamp; m.ns='maze'; m.id=i; m.action=Marker.ADD
            m.type=typ; m.pose.orientation.w=1.; m.scale.x=m.scale.y=m.scale.z=size
            m.color.r,m.color.g,m.color.b=color; m.color.a=1.
            if kind=='edges':
                for _,_,data in g.edges(data=True):
                    for a,b in zip(data['points'],data['points'][1:]): m.points.extend([pt(a,.035),pt(b,.035)])
            elif kind=='approved_route': m.points=[pt(p,.10) for p in self.approved_path]
            elif kind=='target': m.points=[pt(self.target,.12)] if self.target is not None else []
            elif kind=='robot': m.points=[pt(self.current_xy,.12)] if self.current_xy is not None else []
            else:
                for _,data in g.nodes(data=True):
                    state=data.get('memory_state') or 'structural'
                    if data.get('closed') or state in ('exhausted','explored'): state='exhausted'
                    if state==kind: m.points.append(pt(data['xy']))
            # DELETE is required for an empty line strip/list in RViz.
            if not m.points: m.action=Marker.DELETE
            out.markers.append(m)
        self.markers.publish(out)

    def goal_diagnostic(self,goal_node):
        if self.goal.planning_goal is None: return None
        m=cell_value(self.map,self.goal.xy); c=cell_value(self.costmap,self.goal.xy)
        return dict(map_value=m,cost=c,represented=goal_node is not None,reason='reachable_graph' if goal_node is not None else
                    'unknown' if m<0 or c<0 else 'blocked' if m>=OCCUPIED or c>=99 else 'no_safe_connected_pose')

    def failure_context(self,at=None):
        at=at or self.current_xy or self.target
        return dict(at=at,position=self.current_xy,signature=scene_signature(self.map,self.costmap,at)) if at is not None and self.map is not None and self.costmap is not None else None

    def remember_failure(self):
        context=self.failure_context()
        if context is not None and self.target is not None:
            self.failed_routes.append(dict(target=self.target,**context))
            self.failed_routes=self.failed_routes[-40:]
        return context

    def repeated_block(self,points):
        samples=sample_path(points,.07)
        for failure in self.failed_routes:
            if distance(self.target,failure['target'])>.30: continue
            if scene_changed(failure['signature'],scene_signature(self.map,self.costmap,failure['at'])): continue
            if any(distance(p,failure['at'])<.22 for p in samples): return True
        return False

    def reject_plan(self,reason):
        self.preflight_failures+=1
        context=None if reason in ('stale_snapshot','planner_timeout','planner_rejected') else self.failure_context(self.target)
        # No motion occurred: do not trigger a retreat. Defer the failed option.
        if self.target_reason=='goal_known':
            self.strategy.goal_retry=self.now()+12.; self.goal_block=context
        elif self.target_reason=='retreat':
            self.retreat_failed.append(self.target); self.retreat_needed=self.retreat_attempts<2
        elif reason!='stale_snapshot': self.strategy.memory.outcome(self.target_id,False,self.now(),context)
        self.trace('plan_rejected',reason=reason,target=self.target,target_id=self.target_id)
        self.target=None; self.target_id=None; self.target_reason=None; self.phase=None; self.recover_reason=None; self.approved_path=[]
        self.last_attempt=self.now()-.8
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        self.report('planning_rejected')

    def accept_plan(self,result):
        if self.now()-self.started>=self.timeout:
            self.finish('timeout'); return
        if result.status!=GoalStatus.STATUS_SUCCEEDED or self.recover_reason:
            self.reject_plan(self.recover_reason or 'planner_failed'); return
        path=result.result.path
        if path.header.frame_id!='map': self.reject_plan('wrong_path_frame'); return
        points=[(p.pose.position.x,p.pose.position.y) for p in path.poses]
        if not self.coherent_maps(self.now()): self.reject_plan('stale_snapshot'); return
        quality=path_quality(self.map,self.costmap,points,self.target,self.current_xy)
        self.trace('plan_checked',target=self.target,target_id=self.target_id,points=points,**quality)
        if not quality['valid']: self.reject_plan(quality['reason']); return
        if self.target_reason!='retreat' and self.repeated_block(points): self.reject_plan('unchanged_failed_route'); return
        self.approved_path=points
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        # NavigateToPose retains standard Nav2 replanning and collision checks.
        self.phase='nav'; self.sent_at=self.progress_at=self.now(); self.progress_xy=self.odom; self.cancel_logged=False
        self.decisions+=1; self.trace_feedback_at=-float('inf')
        self.trace('nav_sent',index=self.decisions,target=self.target,yaw=yaw(self.navigation_goal.pose.pose.orientation),reason=self.target_reason,target_id=self.target_id,clearance=self.target_clearance)
        try: self.pending=self.nav.send_goal_async(self.navigation_goal,feedback_callback=self.nav_feedback)
        except Exception as e:
            self.trace('nav_send_error',error=str(e)); self.finish('navigation_error'); return
        self.report(self.target_reason)

    def retry_navigation(self,reason):
        """Cancel once; never send a new goal before the old action has finished."""
        if self.recover_reason is not None: return
        self.recover_reason=reason; self.cancel_at=self.now()
        self.trace('navigation_retry',reason=reason,target=self.target,target_id=self.target_id,
                   progress_age_s=self.now()-self.progress_at,odom=self.odom)
        if self.goal_handle is not None and self.cancel is None:
            self.cancel=self.goal_handle.cancel_goal_async()
        self.report('canceling_retry')

    def after_action(self,succeeded):
        now=self.now(); reason=self.target_reason
        if succeeded: self.strategy.attempts.append(self.target)
        else: self.failures+=1; self.strategy.failed.append(self.target)
        context=self.failure_context(self.target) if succeeded else self.remember_failure()
        if reason=='goal_known' and not succeeded:
            self.strategy.goal_retry=now+20.; self.goal_block=context
        if reason!='retreat':
            self.strategy.memory.outcome(self.target_id,succeeded,now,context)
        if succeeded:
            if reason=='retreat': self.retreat_needed=False
            self.retreat_attempts=0; self.retreat_failed=[]
        else:
            if reason=='retreat': self.retreat_failed.append(self.target)
            self.retreat_needed=self.retreat_attempts<2
        self.trace('memory_update',target_id=self.target_id,reason=reason,succeeded=succeeded,
                   retry_reason=self.recover_reason,memory=self.strategy.memory.snapshot())
        self.target=None; self.target_id=None; self.target_reason=None; self.recover_reason=None; self.phase=None; self.approved_path=[]
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        self.last_attempt=now; self.required_seq={k:v['seq'] for k,v in self.grid_meta.items()}
        self.report('observing' if succeeded else 'navigation_failed')

    def action_tick(self):
        if self.pending is not None and self.pending.done():
            future=self.pending; self.pending=None
            try: handle=future.result()
            except Exception as e:
                self.get_logger().error(str(e)); self.finish('navigation_error'); return
            self.trace('plan_response' if self.phase=='plan' else 'nav_response',accepted=handle.accepted,target=self.target)
            if not handle.accepted:
                if self.finish_reason: self.finalize()
                elif self.phase=='plan': self.reject_plan('planner_rejected')
                else: self.after_action(False)
                return
            self.goal_handle=handle; self.result=handle.get_result_async()
            if self.finish_reason or self.recover_reason: self.cancel=handle.cancel_goal_async()
        if self.cancel is not None and self.cancel.done() and not self.cancel_logged:
            self.cancel_logged=True
            try: self.trace('cancel_response',accepted=bool(self.cancel.result().goals_canceling),target=self.target)
            except Exception as e: self.trace('cancel_error',error=str(e))
            # Keep the future until the result arrives to prevent duplicate cancellation.
        if self.result is not None and self.result.done():
            try:
                action_result=self.result.result(); result_status=action_result.status
                succeeded=result_status==GoalStatus.STATUS_SUCCEEDED
            except Exception as e:
                self.trace('nav_result_error',error=str(e)); self.goal_handle=self.result=self.cancel=None; self.finish('navigation_error'); return
            self.trace('plan_result' if self.phase=='plan' else 'nav_result',status=result_status,succeeded=succeeded,target=self.target)
            self.goal_handle=self.result=self.cancel=None
            if self.finish_reason: self.finalize(); return
            if self.phase=='plan': self.accept_plan(action_result)
            else: self.after_action(succeeded)

    def coherent_maps(self,now):
        if self.map is None or self.costmap is None: return False
        m,c=(self.grid_meta[k] for k in ('map','costmap'))
        if any(not (-.2<=now-v['received_s']<=4.) for v in (m,c)): return False
        if abs(m['received_s']-c['received_s'])>2.5: return False
        if any(self.grid_meta[k]['seq']<=v for k,v in self.required_seq.items()): return False
        # Cartographer can retain the timestamp of an unchanged submap. Receipt
        # freshness and a fresh pair after each action are the gating conditions.
        return True

    def retreat_candidates(self,xy):
        if not self.retreat_needed: return []
        trail=[]
        if self.map_odom is not None and self.odom is not None:
            x,y,a=self.map_odom
            for ox,oy in reversed(self.odom_trail):
                if not .25<=distance((ox,oy),self.odom)<=.85: continue
                trail.append((x+cos(a)*ox-sin(a)*oy,y+sin(a)*ox+cos(a)*oy))
        return [p for p in trail if .22<=distance(p,xy)<=.95 and all(distance(p,q)>.20 for q in self.retreat_failed)]

    def tick(self):
        if not self.active: return
        self.action_tick()
        if not self.active: return
        now=self.now()
        if self.finish_reason or self.recover_reason:
            if now-self.cancel_at>6. and self.state!='cancel_unconfirmed':
                self.trace('cancel_unconfirmed',target=self.target); self.report('cancel_unconfirmed')
            return
        if now-self.started>self.timeout or time.monotonic()-self.wall_started>max(120.,self.timeout*5): self.finish('timeout'); return
        try:
            tr=self.tf.lookup_transform('map','base_footprint',Time()); t=tr.transform
            if abs(now-Time.from_msg(tr.header.stamp).nanoseconds/1e9)>2.: raise TransformException('TF antigua')
        except TransformException:
            if self.goal_handle is not None or self.pending is not None: self.finish('localization_lost')
            else: self.report('waiting_tf')
            return
        xy=(t.translation.x,t.translation.y); heading=yaw(t.rotation); self.current_xy=xy
        try:
            mo=self.tf.lookup_transform('map','odom',Time()).transform
            self.map_odom=(mo.translation.x,mo.translation.y,yaw(mo.rotation))
        except TransformException: self.map_odom=None
        self.strategy.observe(xy)
        # Independent termination: never send mission coordinates to goal-blind strategy.
        stamp=Time.from_msg(tr.header.stamp).nanoseconds/1e9
        previous=self.previous if self.previous is not None and self.previous_stamp is not None and 0<stamp-self.previous_stamp<.5 and distance(xy,self.previous)<.10 else None
        self.previous=xy; self.previous_stamp=stamp
        if self.trace_stream is not None and now-self.trace_pose_at>=1.:
            self.trace_pose_at=now; self.trace('pose',position=xy,heading=heading,tf_stamp_s=stamp,odom=self.odom,map_odom=self.map_odom,target=self.target,state=self.state,distance_odom_m=self.travel)
        if self.visual_graph is not None and now-self.draw_at>=1.:
            self.draw_at=now; self.draw(*self.visual_graph)
        if self.goal.reached(xy,previous): self.finish('goal_reached_estimated'); return
        if self.pending is not None or self.goal_handle is not None:
            if now-self.costmap_time>4.: self.finish('costmap_lost'); return
            if self.recover_reason: return
            if self.phase=='plan':
                if now-self.sent_at>10.: self.retry_navigation('planner_timeout')
                return
            if self.odom is not None and self.progress_xy is not None and distance(self.odom,self.progress_xy)>=.08:
                self.progress_xy=self.odom; self.progress_at=now
            if now-self.sent_at>self.action_timeout: self.retry_navigation('action_timeout')
            elif now-self.progress_at>18.: self.retry_navigation('no_odom_progress')
            return
        if not self.nav.server_is_ready() or not self.planner.server_is_ready() or self.map is None or self.costmap is None:
            self.report('waiting_nav2'); return
        if not self.coherent_maps(now):
            if now-self.wait_logged_at>3.:
                self.trace('waiting_snapshot',map_meta=self.grid_meta.get('map'),costmap_meta=self.grid_meta.get('costmap'),required_seq=self.required_seq); self.wait_logged_at=now
            self.report('waiting_snapshot'); return
        if now-self.last_attempt<1.2: return
        self.last_attempt=now
        begin=time.monotonic(); planning_goal=self.goal.planning_goal
        g,start,goal_node=build_graph(self.map,self.costmap,xy,planning_goal,self.strategy.memory,self.retreat_candidates(xy),self.goal.tolerance)
        self.strategy.memory.update(g,start,self.map,self.costmap,self.grid_meta['map']['seq'],now,self.strategy.visits)
        decision=None
        for n,d in g.nodes(data=True):
            d['excluded']=any(distance(d['xy'],f['target'])<.25 and distance(xy,f['at'])<.35 and not scene_changed(f['signature'],scene_signature(self.map,self.costmap,f['at'])) for f in self.failed_routes)
        if goal_node in g and self.goal_block is not None:
            context=self.goal_block
            if scene_changed(context['signature'],scene_signature(self.map,self.costmap,context['at'])) or distance(xy,context.get('position') or context['at'])>.55:
                self.goal_block=None
            else: g.nodes[goal_node]['excluded']=True
        if self.retreat_needed and start in g:
            lengths,paths=nx.single_source_dijkstra(g,start,weight='weight')
            choices=[n for n in lengths if g.nodes[n].get('retreat') and .20<=lengths[n]<=1.15]
            if choices:
                n=min(choices,key=lambda n:(abs(lengths[n]-.45),-g.nodes[n]['clearance'],n))
                decision=(n,paths[n],'retreat'); self.retreat_attempts+=1
            else: self.retreat_needed=False
        if decision is None:
            decision=self.strategy.choose(g,start,heading,planning_goal,goal_node,now)
        # No compulsory stop at an old junction: the whole return route is sent
        # to Nav2 when valid. A failed motion can still trigger a local retreat.
        elapsed=time.monotonic()-begin; self.planning_s+=elapsed
        self.trace_graph(g,start,goal_node,decision,xy,heading,elapsed)
        self.visual_graph=(g,start); self.draw(g,start)
        if decision is None:
            if self.no_choice_since is None: self.no_choice_since=now
            pending=bool(self.strategy.memory.pending_positions())
            if now-self.no_choice_since>(50. if pending else 12.): self.finish('blocked_pending_alternatives' if pending else 'no_reachable_alternatives')
            else: self.report('waiting_pending_alternatives' if pending else 'waiting_alternatives')
            return
        self.no_choice_since=None; node,route,reason=decision
        # Nav2 may choose a different feasible path to the selected observation pose.
        self.target=self.goal.xy if reason=='goal_known' and node==self.costmap.cell(self.goal.xy) else g.nodes[node]['xy']; self.target_id=g.nodes[node].get('stable_id'); self.target_reason=reason
        goal=NavigateToPose.Goal(); goal.pose.header.frame_id='map'; goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(self.target[0]); goal.pose.pose.position.y=float(self.target[1])
        # Use the final edge tangent, rather than the straight line across walls.
        prior=xy
        if len(route)>1:
            edge=g[route[-2]][route[-1]]['points']; edge=edge if distance(edge[-1],self.target)<distance(edge[0],self.target) else list(reversed(edge))
            prior=next((p for p in reversed(edge[:-1]) if distance(p,self.target)>.08),g.nodes[route[-2]]['xy'])
        a=atan2(self.target[1]-prior[1],self.target[0]-prior[0]); goal.pose.pose.orientation.z=sin(a/2); goal.pose.pose.orientation.w=cos(a/2)
        self.navigation_goal=goal; self.target_clearance=g.nodes[node]['clearance']; self.phase='plan'
        request=ComputePathToPose.Goal(); request.goal=goal.pose; request.planner_id='GridBased'; request.use_start=False
        self.sent_at=self.progress_at=now; self.progress_xy=self.odom; self.cancel_logged=False; self.approved_path=[]
        first=g.nodes[route[1]]['xy'] if len(route)>1 else self.target
        delta=(atan2(first[1]-xy[1],first[0]-xy[0])-heading+pi)%(2*pi)-pi
        self.trace('plan_sent',target=self.target,target_id=self.target_id,reason=reason,initial_turn_rad=delta,route=route)
        try: self.pending=self.planner.send_goal_async(request)
        except Exception as e:
            self.trace('plan_send_error',error=str(e)); self.reject_plan('planner_rejected'); return
        self.draw(g,start); self.report('validating_route')


def main():
    rclpy.init(); node=Mission()
    try: rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        # On orderly /maze/stop cancellation is acknowledged before final status.
        # The launch shuts down Nav2 as well on Ctrl+C.
        node.trace('shutdown',state=node.state,active=node.active,target=node.target); node.close_trace()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
