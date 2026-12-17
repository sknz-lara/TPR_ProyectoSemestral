"""One ROS coordinator. Navigation uses Nav2's asynchronous NavigateToPose action."""
import base64
import csv
import zlib
import json
from math import atan2, sin, cos, pi, isfinite
from pathlib import Path
import time
import signal
import threading
from concurrent.futures import Future
from copy import deepcopy
import numpy as np
import networkx as nx
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from . import __version__
from .environment import OBSERVATION_HORIZON, Grid, build_graph, OCCUPIED, cell_value, path_quality, scene_signature, scene_changed, sample_path
from .goal import MissionGoal
from .hardware import HardwareGate, FILTERED_TOPIC, scan_details, runtime_graph, GRAPH_PERIOD_S, scan_profile_reason, angular_gaps, test_twist_scale, TEST_TRAVEL_M, TEST_TIMEOUT_S
from .strategies import Strategy, distance


TF_MAX_AGE_S = 2.0
RECOVERY_LOG_S = 8.0
CANCEL_RETRY_S = 1.0
TF_RECOVERY_MAX_AGE_S = .5
TF_RECOVERY_SAMPLES = 3


def yaw(q): return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Mission(Node):
    def __init__(self):
        super().__init__('maze_mission')
        for k,v in dict(strategy='astar',goal_x=1.,goal_y=0.,goal_tolerance=.15,seed=42,
                        autostart=False,mission_timeout=900.,action_timeout=90.,mission_file='results/mission_v060.csv',
                        trace_dir='results',trace_grids=True,real_robot=False,exit_on_finish=False,publish_graph=True,hardware_checks=True,dry_run=False,allow_real=False,base_watchdog_verified=False).items():
            self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.goal=MissionGoal(p('strategy'),(p('goal_x'),p('goal_y')),p('goal_tolerance'))
        self.seed=p('seed'); self.timeout=p('mission_timeout'); self.action_timeout=p('action_timeout'); self.file=p('mission_file')
        if not all(isfinite(t) and t>0 for t in (self.timeout,self.action_timeout)): raise ValueError('Los tiempos deben ser positivos')
        self.real_robot=p('real_robot'); self.dry_run=self.real_robot and p('dry_run'); self.hardware_checks=p('hardware_checks'); self.motion_test=self.real_robot and not self.dry_run and not self.hardware_checks; self.exit_on_finish=p('exit_on_finish'); self.exit_requested=False
        if self.real_robot and (p('autostart') or p('use_sim_time')):
            raise ValueError('Hardware requiere inicio manual y use_sim_time=false')
        if self.real_robot and not self.dry_run and not (p('allow_real') and p('base_watchdog_verified')):
            raise ValueError('Movimiento real requiere las autorizaciones físicas explícitas')
        if self.motion_test: self.timeout=min(self.timeout,TEST_TIMEOUT_S)
        self.work=None; self.work_at=None; self.work_snapshot=None
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self,spin_thread=False)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status=self.create_publisher(String,'/maze/mission_status',qos)
        self.markers=self.create_publisher(MarkerArray,'/maze/decision_graph',qos) if p('publish_graph') else None
        self.create_subscription(OccupancyGrid,'/map',lambda m:self.grid(m,'map'),qos)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:self.grid(m,'costmap'),qos)
        self.create_subscription(Odometry,'/odom',self.odom_callback,qos_profile_sensor_data if self.real_robot else 10)
        self.create_service(Trigger,'/maze/start',self.start_service)
        self.create_service(Trigger,'/maze/stop',self.stop_service)
        self.map=None; self.costmap=None; self.costmap_time=0.; self.odom=None
        self.active=False; self.pending=None; self.goal_handle=None; self.result=None; self.cancel=None
        self.state=''; self.status_payload=None; self.status_at=-float('inf'); self.finish_reason=None; self.target=None; self.last_attempt=0.; self.previous=None; self.previous_stamp=None
        self.recover_reason=None; self.target_id=None; self.target_reason=None; self.retreat_needed=False
        self.phase=None; self.approved_path=[]; self.visual_graph=None; self.navigation_goal=None; self.map_odom=None; self.odom_trail=[]; self.failed_routes=[]; self.goal_block=None; self.current_xy=None; self.preflight_failures=0; self.draw_at=-float('inf')
        self.trace_dir=p('trace_dir'); self.trace_grids=p('trace_grids'); self.trace_stream=None
        self.grid_meta={}; self.grid_seq=0; self.trace_saved={}; self.trace_pose_at=-float('inf'); self.trace_feedback_at=-float('inf')
        self.guard=HardwareGate() if self.real_robot and not self.dry_run else None
        self.graph_info=None; self.graph_sample=None; self.graph_seen=None
        self.graph_stop=threading.Event(); self.graph_thread=None
        self.heartbeat_at=-float('inf')
        self.last_tick_wall=None
        self.localization_hold_at=None; self.localization_last_stamp=None; self.localization_good=0
        self.scan_info=None; self.last_scan_stamp=None
        self.recovery_reasons=set(); self.recovery_latched=None; self.recovery_log_at=0.; self.cancel_retry_at=0.
        if self.guard is not None:
            self.velocity=self.create_publisher(Twist,'/cmd_vel',1)
            self.create_subscription(Twist,FILTERED_TOPIC,self.filtered_velocity,1)
            self.create_subscription(LaserScan,'/scan',self.scan_callback,qos_profile_sensor_data)
            self.guard_clock=Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.1,self.guard_tick,clock=self.guard_clock)
            self.graph_thread=threading.Thread(target=self.sample_graph,daemon=True,name='maze-graph')
            self.graph_thread.start()
        self.idle_at=time.monotonic()
        self.create_timer(.2,self.tick)
        if self.real_robot: self.open_trace('startup')
        self.report('idle')
        if p('autostart'): self.start()
        self.get_logger().info(f'Maze Explorer v{__version__} [recuperacion-persistente]: rutas validadas / memoria / Cartographer / Nav2; '+self.goal.strategy)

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

    def open_trace(self,event='start'):
        self.close_trace(); self.trace_saved={}; self.trace_pose_at=-float('inf'); self.trace_feedback_at=-float('inf')
        if not self.trace_dir: return
        try:
            path=Path(self.trace_dir).expanduser(); path.mkdir(parents=True,exist_ok=True)
            name=path/(('trace_v062_'+('dry_' if self.dry_run else 'test_' if self.motion_test else '')) if self.real_robot else 'trace_v062_sim_')
            name=Path(str(name)+str(time.time_ns())+'.jsonl')
            self.trace_stream=name.open('x',encoding='utf-8')
            self.get_logger().info('Traza de ejecución: '+str(name.resolve()))
            self.trace(event,version=__version__,revision='recuperacion-persistente',**({'dry_run':self.dry_run,'hardware_checks':self.hardware_checks,'motion_test':self.motion_test} if self.real_robot else {}),observation_horizon_m=OBSERVATION_HORIZON,real_robot=self.real_robot,strategy=self.goal.strategy,goal=self.goal.xy,seed=self.seed,tolerance=self.goal.tolerance,mission_timeout=self.timeout,action_timeout=self.action_timeout,trace_grids=self.trace_grids)
        except OSError as e: self.get_logger().warning('No se pudo abrir la traza: '+str(e))

    def trace_graph(self,g,start,goal_node,decision,xy,heading,planning_wall_s,snapshot=None):
        if self.trace_stream is None: return
        mapping,costmap,metadata=(self.map,self.costmap,self.grid_meta) if snapshot is None else snapshot
        for name,grid in (('map',mapping),('costmap',costmap)):
            meta=metadata[name]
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
            p=xy_of(n); nodes.append(dict(id=n,xy=p,frontier=data['frontier'],degree=g.degree[n],near_visit=near(p,self.strategy.visits,.16),near_attempt=near(p,self.strategy.attempts,.16),failed_count=sum(distance(p,q)<.20 for q in self.strategy.failed),distance_from_start=distance(p,xy_of(start)) if start in g else None,stable_id=data.get('stable_id'),memory_state=data.get('memory_state'),clearance=data.get('clearance'),safe=data.get('safe'),retreat=data.get('retreat',False),closed=data.get('closed',False),verification=data.get('verification',False)))
        if self.strategy.tremaux is not None and any('tremaux_marks' in d for _,_,d in g.edges(data=True)):
            self.trace('tremaux_marks',edges=[dict(a=a,b=b,marks=d.get('tremaux_marks',0)) for a,b,d in g.edges(data=True)])
        self.trace('decision',index=self.decisions+1,position=xy,heading=heading,map_meta=metadata['map'],costmap_meta=metadata['costmap'],start=start,goal_node=goal_node,nodes=nodes,edges=[dict(a=a,b=b,weight=data['weight'],points=data['points']) for a,b,data in g.edges(data=True)],selected=None if decision is None else dict(node=decision[0],route=decision[1],reason=decision[2]),visits=self.strategy.visits,attempts=self.strategy.attempts,failed=self.strategy.failed,planning_wall_s=planning_wall_s,memory=self.strategy.memory.snapshot(),goal_diagnostic=self.goal_diagnostic(goal_node,mapping,costmap))

    def nav_feedback(self,msg):
        now=self.now()
        if self.trace_stream is None or now-self.trace_feedback_at<1.: return
        self.trace_feedback_at=now; f=msg.feedback; p=f.current_pose.pose.position
        self.trace('nav_feedback',target=self.target,position=(p.x,p.y),distance_remaining=f.distance_remaining,recoveries=f.number_of_recoveries,navigation_s=f.navigation_time.sec+f.navigation_time.nanosec/1e9,progress_age_s=now-self.progress_at,distance_odom_m=self.travel)

    def grid(self,msg,name):
        if msg.header.frame_id!='map' or msg.info.resolution<=0 or len(msg.data)!=msg.info.width*msg.info.height or not len(msg.data): return
        o=msg.info.origin
        values=np.array(msg.data,dtype=np.int16,copy=True).reshape(msg.info.height,msg.info.width); values.setflags(write=False)
        setattr(self,name,Grid(values,msg.info.resolution,(o.position.x,o.position.y,yaw(o.orientation))))
        self.grid_seq+=1
        self.grid_meta[name]=dict(seq=self.grid_seq,stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,received_s=self.now())
        if name=='costmap': self.costmap_time=self.now()

    def sensor_fresh(self,msg,limit):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        return -.2 <= self.now()-stamp <= limit

    def scan_callback(self,msg):
        info=scan_details(msg.ranges,msg.range_min,msg.range_max,msg.angle_increment)
        fresh=self.sensor_fresh(msg,.7)
        try:
            transform=self.tf.lookup_transform('base_footprint',msg.header.frame_id,Time())
            info.update(angular_gaps(msg.ranges,msg.range_min,msg.range_max,msg.angle_min,msg.angle_increment,yaw(transform.transform.rotation)))
            tf_ok=True
        except (TransformException,ValueError): tf_ok=False
        reason=scan_profile_reason(info,self.motion_test) if fresh and tf_ok else ('scan_timestamp' if not fresh else 'scan_tf')
        self.scan_info=dict(info,strict_reason=info['reason'],reason=reason,age_s=round(self.now()-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9,3),tf_ok=bool(tf_ok))
        now=time.monotonic(); g=self.guard
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if fresh:
            if self.last_scan_stamp is not None and stamp<=self.last_scan_stamp:
                reason='scan_stamp_not_advancing'; self.scan_info['reason']=reason
            self.last_scan_stamp=stamp
        ok=reason=='ok'
        # Recovery is managed by the coordinator, not the old 3 s gate timer.
        # Bad scans (even severe gaps) never authorize movement.
        g.scan(now,ok,False,age=self.now()-stamp)
        if self.active and not ok:
            self.hardware_fault('scan_invalid')

    def sample_graph(self):
        # Read-only ROS introspection, off the mission executor. One atomic
        # immutable-by-convention snapshot; the worker never publishes/moves.
        while not self.graph_stop.is_set():
            began=time.monotonic()
            try: detail=runtime_graph(self)
            except Exception as e: detail=dict(missing=['consulta DDS: '+str(e)],conflicts=[],endpoints={})
            self.graph_sample=(began,time.monotonic(),detail)
            self.graph_stop.wait(GRAPH_PERIOD_S)

    def check_graph(self):
        sample=self.graph_sample
        if sample is None or sample is self.graph_seen: return
        self.graph_seen=sample
        began,ended,detail=sample
        previous=self.graph_info
        self.graph_info=dict(detail,query_s=round(ended-began,4))
        now=time.monotonic()
        self.guard.graph(now,began,detail['missing'],detail['conflicts'])
        if previous is None or any(previous[k]!=detail[k] for k in ('missing','conflicts')):
            self.trace('graph_change',**self.graph_info)
            if detail['missing'] or detail['conflicts']:
                self.get_logger().warning('Grafo DDS: '+'; '.join(detail['conflicts']+detail['missing']))

    def zero_velocity(self):
        if self.guard is not None:
            self.velocity.publish(Twist()); self.guard.forwarded=False

    def hardware_fault(self,reason):
        self.zero_velocity()
        if not self.active or self.finish_reason is not None: return
        if reason in ('scan_stale','scan_recovery_timeout'):
            self.guard.good_scans=0; self.guard.scan_ok=False
        if reason=='odom_invalid':
            self.guard.odom_at=self.guard.odom_stamp_at=-float('inf')
        # A foreign velocity publisher or invalid command is not a transient
        # sensor dropout. Require operator intervention, never auto-resume.
        if reason in ('ros_graph_conflict','invalid_velocity'):
            self.guard.fault=reason; self.recovery_latched=reason
        self.begin_localization_hold(reason)

    def navigating(self):
        return (self.active and self.phase=='nav' and self.goal_handle is not None
                and self.finish_reason is None and self.recover_reason is None
                and self.localization_hold_at is None)

    def filtered_velocity(self,msg):
        g=self.guard
        self.check_graph(); now=time.monotonic()
        values=(msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
        if not all(isfinite(v) for v in values) or any(abs(v)>1e-6 for v in values[1:5]) or not -.081<=values[0]<=.121 or abs(values[-1])>.651:
            if self.active: self.hardware_fault('invalid_velocity')
            return
        if g.allowed(now,self.navigating()):
            if self.motion_test and (self.travel>=TEST_TRAVEL_M or now-self.wall_started>=TEST_TIMEOUT_S):
                self.zero_velocity(); return
            if self.previous_stamp is None or abs(self.now()-self.previous_stamp)>TF_MAX_AGE_S:
                self.begin_localization_hold('velocity_tf_stale'); return
            if self.motion_test:
                # A blind sector in the travel direction is not treated as free.
                gap=(self.scan_info or {}).get('front_gap_deg' if values[0]>0 else 'rear_gap_deg')
                if abs(values[0])>1e-6 and (gap is None or gap>10.):
                    if now-getattr(self,'direction_log_at',-float('inf'))>=1.:
                        self.direction_log_at=now; self.trace('direction_hold',gap_deg=gap,linear=values[0])
                    self.zero_velocity(); return
                scale=test_twist_scale(values[0],values[-1]); msg.linear.x*=scale; msg.angular.z*=scale
            if self.now()-self.costmap_time>4. or self.now()-self.grid_meta.get('map',{}).get('received_s',-float('inf'))>4.:
                self.hardware_fault('costmap_lost'); return
            self.velocity.publish(msg); g.command_at=now
            g.forwarded=bool(abs(msg.linear.x)>1e-6 or abs(msg.angular.z)>1e-6)
            if self.motion_test and g.forwarded and now-getattr(self,'motion_log_at',-float('inf'))>=1.:
                self.motion_log_at=now
                self.trace('test_velocity_published',linear=msg.linear.x,angular=msg.angular.z,odom=self.odom,distance_odom_m=self.travel)
        elif g.forwarded: self.zero_velocity()

    def guard_tick(self):
        g=self.guard; self.check_graph(); now=time.monotonic(); issue=g.health(now)
        if self.active and issue: self.hardware_fault(issue)
        if self.localization_hold_at is not None:
            self.zero_velocity(); return
        if self.motion_test and self.active and self.finish_reason is None:
            if self.travel>=TEST_TRAVEL_M: self.finish('test_distance_limit'); return
            if now-self.wall_started>=TEST_TIMEOUT_S: self.finish('test_time_limit'); return
        if self.navigating() and (self.previous_stamp is None or abs(self.now()-self.previous_stamp)>TF_MAX_AGE_S):
            self.begin_localization_hold('guard_tf_stale')
        # Never replay a nonzero command. If the last command stream stalls,
        # publish zero; the base's independent watchdog is still mandatory.
        if not g.allowed(now,self.navigating()) or now-g.command_at>.35:
            if g.forwarded or self.active: self.zero_velocity()

    def odom_callback(self,msg):
        p=msg.pose.pose.position; xy=(p.x,p.y)
        if self.guard is not None:
            if not all(isfinite(v) for v in xy) or not self.sensor_fresh(msg,.5):
                if self.active: self.hardware_fault('odom_invalid')
                return
            self.guard.odom_at=time.monotonic()
            self.guard.odom_stamp_at=self.guard.odom_at-max(0., self.now()-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9)
        if self.active and self.odom is not None:
            d=distance(xy,self.odom)
            if d<.3: self.travel+=d
        self.odom=xy
        if self.active and (not self.odom_trail or distance(xy,self.odom_trail[-1])>.10):
            self.odom_trail.append(xy)
            self.odom_trail=self.odom_trail[-400:]

    def report(self,state,force=False):
        changed=self.state!=state
        if changed:
            self.get_logger().info(f'{self.state or "inicio"} -> {state}')
            self.trace('state',previous=self.state,state=state,target=self.target)
        self.state=state
        if self.real_robot and not (changed or force) and time.monotonic()-self.status_at<1.: return
        payload=dict(version=__version__,state=state,active=self.active,strategy=self.goal.strategy,target=self.target,
                     pending_alternatives=len(self.strategy.memory.pending_positions()) if self.active else 0,target_id=self.target_id)
        if self.real_robot:
            payload.update(revision='recuperacion-persistente',dry_run=self.dry_run,hardware_checks=self.hardware_checks,motion_test=self.motion_test,
                           localization_recovering=self.localization_hold_at is not None,localization_good=self.localization_good,
                           recovery_reasons=sorted(self.recovery_reasons),recovery_latched=self.recovery_latched,
                           recovery_elapsed_s=round(time.monotonic()-self.localization_hold_at,3) if self.localization_hold_at is not None else None)
        if self.dry_run: payload.update(hardware_health='diagnostic_only')
        if self.guard is not None:
            payload['hardware_health']=self.guard.fault or self.guard.health(time.monotonic()) or 'ready'
            payload['scan_detail']=self.scan_info
            payload['good_scans']=self.guard.good_scans
            payload['scan_recovering']=self.localization_hold_at is not None and any(r.startswith('scan_') for r in self.recovery_reasons)
            payload['graph_detail']=self.graph_info
            payload['graph_age_s']=round(time.monotonic()-self.guard.graph_at,3) if isfinite(self.guard.graph_at) else None
            payload['scan_receive_age_s']=round(time.monotonic()-self.guard.scan_at,3) if isfinite(self.guard.scan_at) else None
            payload['odom_receive_age_s']=round(time.monotonic()-self.guard.odom_at,3) if isfinite(self.guard.odom_at) else None
        data=json.dumps(payload); now=time.monotonic()
        if self.real_robot or data!=self.status_payload or (self.active and now-self.status_at>=1.):
            self.status.publish(String(data=data)); self.status_payload=data; self.status_at=now
        if self.real_robot and now-self.heartbeat_at>=1.:
            self.heartbeat_at=now; self.trace('heartbeat',**payload)

    def start(self):
        if self.active or self.exit_requested or self.pending is not None or self.goal_handle is not None or self.work is not None and not self.work.done(): return False
        self.work=None; self.work_snapshot=None
        if self.guard is not None:
            self.check_graph()
            if self.guard.health(time.monotonic()) or not self.nav.server_is_ready() or not self.planner.server_is_ready(): return False
            self.guard.fault=None; self.guard.command_at=-float('inf')
        self.strategy=Strategy(self.goal.strategy,self.seed); self.active=True; self.finish_reason=None
        self.started=self.now(); self.wall_started=time.monotonic(); self.travel=0.; self.decisions=0; self.failures=0; self.planning_s=0.; self.previous=None; self.previous_stamp=None
        self.target=None; self.no_choice_since=None; self.last_attempt=-float('inf')
        self.phase=None; self.approved_path=[]; self.visual_graph=None; self.navigation_goal=None; self.odom_trail=[]; self.failed_routes=[]; self.goal_block=None; self.preflight_failures=0; self.current_xy=None; self.draw_at=-float('inf')
        self.target_id=None; self.target_reason=None; self.recover_reason=None; self.retreat_needed=False; self.cancel_logged=False
        self.retreat_attempts=0; self.retreat_failed=[]; self.required_seq={}
        self.min_goal_distance=None; self.metrics_saved=False; self.localization_sample=None
        self.localization_hold_at=None; self.localization_last_stamp=None; self.localization_good=0
        self.wait_logged_at=-float('inf')
        self.recovery_reasons.clear(); self.recovery_latched=None; self.recovery_log_at=0.; self.cancel_retry_at=0.
        if self.real_robot: self.trace('start',version=__version__,revision='recuperacion-persistente',real_robot=True,dry_run=self.dry_run,hardware_checks=self.hardware_checks,motion_test=self.motion_test,observation_horizon_m=OBSERVATION_HORIZON,strategy=self.goal.strategy,goal=self.goal.xy,seed=self.seed,tolerance=self.goal.tolerance,mission_timeout=self.timeout,action_timeout=self.action_timeout,trace_grids=self.trace_grids)
        else: self.open_trace()
        self.report('waiting_nav2'); return True

    def start_service(self,_,response):
        began=time.monotonic()
        self.get_logger().info('/maze/start: solicitud recibida'); self.trace('start_request')
        try: response.success=self.start()
        except Exception as e:
            self.trace('start_exception',error=repr(e)); self.get_logger().error('/maze/start: '+repr(e))
            if self.active: self.finish('start_error')
            response.success=False; response.message='Error interno de inicio: '+str(e)
            return response
        response.message=('Diagnóstico iniciado (sin movimiento)' if self.dry_run else 'Prueba física supervisada solicitada' if self.motion_test else 'Misión solicitada') if response.success else ('No disponible: '+(self.guard.health(time.monotonic()) or 'Nav2 no listo, misión activa o cerrando') if self.guard is not None else 'Misión activa o cancelando')
        self.trace('start_response',success=response.success,message=response.message,elapsed_s=time.monotonic()-began)
        self.get_logger().info('/maze/start: '+response.message)
        if self.real_robot: self.report(self.state,force=True)
        return response

    def stop_service(self,_,response):
        self.trace('stop_request')
        if self.active: self.finish('stopped')
        elif self.exit_on_finish: self.zero_velocity(); self.exit_requested=True
        response.success=True; response.message='Detención solicitada; se cancela la acción Nav2'; return response

    def finish(self,reason):
        if self.finish_reason is None:
            self.finish_reason=reason; self.cancel_at=self.now()
            self.zero_velocity()
            self.trace('finish_requested',reason=reason,target=self.target)
            if self.goal_handle is not None and self.cancel is None: self.request_cancel()
        if self.pending is not None or self.goal_handle is not None: self.report('canceling')
        else: self.finalize()

    def finalize(self):
        self.localization_hold_at=None; self.localization_good=0; self.localization_last_stamp=None
        self.recovery_reasons.clear(); self.recovery_latched=None
        self.active=False; self.target=None; self.target_id=None; self.zero_velocity(); self.report(self.finish_reason)
        if self.work is not None: self.trace('planning_discarded',reason='mission_finished')
        self.save_metrics(self.state)
        self.approved_path=[]
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        if self.exit_on_finish: self.exit_requested=True

    def save_metrics(self,status):
        # Record an interrupted mission even if Nav2 disappears before acknowledging cancellation.
        if self.metrics_saved: return
        self.metrics_saved=True
        row=dict(strategy=self.goal.strategy,status=status,success=int(status=='goal_reached_estimated'),elapsed_s=round(max(0.,self.now()-self.started),3),distance_odom_m=round(self.travel,3),decisions=self.decisions,navigation_failures=self.failures,planning_wall_s=round(self.planning_s,4),visited_samples=len(self.strategy.visits),known_free_m2=round(float(np.count_nonzero((self.map.values>=0)&(self.map.values<OCCUPIED))*self.map.resolution**2),3) if self.map else '')
        self.trace('final',preflight_failures=self.preflight_failures,min_goal_distance_m=self.min_goal_distance,**row)
        if not self.real_robot: self.close_trace()
        if self.dry_run or self.motion_test: return  # tests never contaminate physical experiment CSV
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
        if self.markers is None: return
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
        # Fixed mission disk, distinct from the current Nav2 target. Visualization only.
        m=Marker(); m.header.frame_id='map'; m.header.stamp=stamp; m.ns='maze'; m.id=8
        m.type=Marker.CYLINDER; m.action=Marker.ADD; m.pose.orientation.w=1.
        m.pose.position=pt(self.goal.xy,.025); m.scale.x=m.scale.y=2*self.goal.tolerance; m.scale.z=.01
        m.color.g=1.; m.color.a=.45; out.markers.append(m)
        self.markers.publish(out)

    def goal_diagnostic(self,goal_node,mapping=None,costmap=None):
        if self.goal.planning_goal is None: return None
        m=cell_value(mapping if mapping is not None else self.map,self.goal.xy); c=cell_value(costmap if costmap is not None else self.costmap,self.goal.xy)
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
        if self.guard is not None and (issue:=self.guard.health(time.monotonic())):
            self.hardware_fault(issue)
            return
        self.approved_path=points
        if self.dry_run:
            self.trace('diagnostic_path_valid',target=self.target,target_id=self.target_id,points=len(points))
            self.finish('diagnostic_path_valid'); return
        if self.visual_graph is not None: self.draw(*self.visual_graph)
        # NavigateToPose retains standard Nav2 replanning and collision checks.
        self.phase='nav'; self.sent_at=self.progress_at=self.now(); self.progress_xy=self.odom; self.cancel_logged=False
        self.decisions+=1; self.trace_feedback_at=-float('inf')
        self.trace('nav_sent',index=self.decisions,target=self.target,yaw=yaw(self.navigation_goal.pose.pose.orientation),reason=self.target_reason,target_id=self.target_id,clearance=self.target_clearance)
        try: self.pending=self.nav.send_goal_async(self.navigation_goal,feedback_callback=self.nav_feedback)
        except Exception as e:
            self.trace('nav_send_error',error=str(e)); self.uncertain_action('goal_send_unknown'); return
        self.report(self.target_reason)

    def retry_navigation(self,reason):
        """Cancel once; never send a new goal before the old action has finished."""
        if self.recover_reason is not None: return
        self.recover_reason=reason; self.cancel_at=self.now(); self.zero_velocity()
        self.trace('navigation_retry',reason=reason,target=self.target,target_id=self.target_id,
                   progress_age_s=self.now()-self.progress_at,odom=self.odom)
        if self.goal_handle is not None and self.cancel is None:
            self.request_cancel()
        self.report('canceling_retry')

    def after_action(self,succeeded):
        now=self.now(); reason=self.target_reason; self.zero_velocity()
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

    def request_cancel(self):
        if self.goal_handle is None or self.cancel is not None: return
        self.cancel_retry_at=time.monotonic()+CANCEL_RETRY_S
        self.cancel_logged=False
        try: self.cancel=self.goal_handle.cancel_goal_async()
        except Exception as e: self.trace('cancel_error',error=str(e))

    def uncertain_action(self,reason):
        # An exception is not proof that the server stopped the old goal.
        # Retain any known handle; block new motion until manual intervention.
        if not self.real_robot or self.finish_reason is not None:
            self.finish('navigation_error'); return
        self.recovery_latched=reason
        self.begin_localization_hold(reason)

    def action_tick(self):
        if self.pending is not None and self.pending.done():
            future=self.pending; self.pending=None
            try: handle=future.result()
            except Exception as e:
                self.get_logger().error(str(e)); self.uncertain_action('goal_response_unknown'); return
            self.trace('plan_response' if self.phase=='plan' else 'nav_response',accepted=handle.accepted,target=self.target)
            if not handle.accepted:
                if self.finish_reason: self.finalize()
                elif self.localization_hold_at is not None: self.clear_localization_action()
                elif self.phase=='plan': self.reject_plan('planner_rejected')
                else: self.after_action(False)
                return
            self.goal_handle=handle
            try: self.result=handle.get_result_async()
            except Exception as e:
                self.trace('nav_result_error',error=str(e)); self.uncertain_action('goal_result_unknown'); return
            if self.finish_reason or self.recover_reason or self.localization_hold_at is not None:
                self.request_cancel()
        if self.cancel is not None and self.cancel.done() and not self.cancel_logged:
            self.cancel_logged=True
            accepted=False
            try:
                accepted=bool(self.cancel.result().goals_canceling)
                self.trace('cancel_response',accepted=accepted,target=self.target)
            except Exception as e: self.trace('cancel_error',error=str(e))
            # Retry a rejected/failed cancellation of the SAME handle only.
            if not accepted and self.localization_hold_at is not None:
                self.cancel=None

        if self.result is not None and self.result.done():
            try:
                action_result=self.result.result(); result_status=action_result.status
                succeeded=result_status==GoalStatus.STATUS_SUCCEEDED
            except Exception as e:
                self.trace('nav_result_error',error=str(e)); self.result=None
                if not self.real_robot or self.finish_reason is not None: self.goal_handle=self.cancel=None
                self.uncertain_action('goal_result_unknown'); return
            if self.real_robot and result_status not in (4,5,6):
                self.result=None; self.uncertain_action('goal_terminal_unknown'); return
            self.trace('plan_result' if self.phase=='plan' else 'nav_result',status=result_status,succeeded=succeeded,target=self.target)
            self.goal_handle=self.result=self.cancel=None
            if self.finish_reason: self.finalize(); return
            if self.localization_hold_at is not None:
                self.clear_localization_action(); return
            if self.phase=='plan': self.accept_plan(action_result)
            else: self.after_action(succeeded)

    def begin_localization_hold(self,reason):
        if not self.active or self.finish_reason is not None: return
        self.zero_velocity()
        if reason not in self.recovery_reasons:
            self.recovery_reasons.add(reason)
            self.trace('recovery_issue',reason=reason,scan_detail=self.scan_info,
                       last_tf_stamp_s=self.previous_stamp,target=self.target)
        if self.localization_hold_at is not None: return
        self.localization_hold_at=time.monotonic(); self.localization_good=0
        self.recovery_log_at=self.localization_hold_at
        self.localization_last_stamp=self.previous_stamp
        self.trace('localization_hold',reason=reason,last_tf_stamp_s=self.previous_stamp,target=self.target)
        self.previous=None; self.previous_stamp=None; self.localization_sample=None
        self.cancel_at=self.now()
        if self.guard is not None: self.guard.command_at=-float('inf')
        if self.cancel is not None and self.cancel.done() and self.cancel_logged:
            try: accepted=bool(self.cancel.result().goals_canceling)
            except Exception: accepted=False
            if not accepted: self.cancel=None
        self.request_cancel()
        self.report('recovering_sensors')

    def clear_localization_action(self):
        # An interruption of localization is not evidence of a blocked branch.
        # Do not record failure or success for this interrupted target.
        self.trace('localization_action_discarded',target=self.target,phase=self.phase)
        self.target=None; self.target_id=None; self.target_reason=None
        self.phase=None; self.recover_reason=None; self.navigation_goal=None
        self.approved_path=[]

    def localization_recovery_tick(self,now):
        self.zero_velocity()
        self.action_tick()
        if not self.active or self.finish_reason is not None: return
        wall=time.monotonic()
        # A wait has no recovery deadline. Explicit motion budgets still cap
        # automatic resumption. Keep the node alive and stopped if exhausted.
        limit=self.motion_limit_reason(now,wall)
        if limit and self.recovery_latched is None:
            self.recovery_latched=limit
            self.trace('recovery_budget_exhausted',reason=limit)
        if wall-self.recovery_log_at>=RECOVERY_LOG_S:
            self.recovery_log_at=wall
            self.trace('recovery_waiting',elapsed_s=wall-self.localization_hold_at,
                       reasons=sorted(self.recovery_reasons),latched=self.recovery_latched,
                       good=self.localization_good,action_pending=self.pending is not None or self.goal_handle is not None)
        if self.goal_handle is not None and self.cancel is None and wall>=self.cancel_retry_at:
            self.request_cancel()
        if self.pending is not None or self.goal_handle is not None: return
        if self.work is not None:
            if not self.work.done(): return
            self.trace('planning_discarded',reason='sensor_interrupted')
            self.work=None; self.work_snapshot=None
        if self.recovery_latched is not None:
            self.report('recovery_operator_required'); return
        if self.guard is not None and (self.guard.fault or self.guard.health(wall)):
            self.localization_good=0; return
        try:
            tr=self.tf.lookup_transform('map','base_footprint',Time())
            stamp=Time.from_msg(tr.header.stamp).nanoseconds/1e9
            if not -.2<=now-stamp<=TF_RECOVERY_MAX_AGE_S:
                raise TransformException('TF no reciente para recuperación')
            t=tr.transform
            if not all(isfinite(v) for v in (t.translation.x,t.translation.y,yaw(t.rotation))):
                raise TransformException('TF no finita')
        except TransformException:
            self.localization_good=0; return
        if self.localization_last_stamp is None or stamp>self.localization_last_stamp:
            self.localization_good+=1; self.localization_last_stamp=stamp
        elif stamp<self.localization_last_stamp:
            self.localization_good=0; self.localization_last_stamp=stamp
        if self.localization_good<TF_RECOVERY_SAMPLES: return
        if self.phase is not None or self.target is not None: self.clear_localization_action()
        self.trace('localization_recovered',elapsed_s=wall-self.localization_hold_at,
                   tf_stamp_s=stamp,good=self.localization_good,reasons=sorted(self.recovery_reasons))
        self.trace('recovery_complete',reasons=sorted(self.recovery_reasons),elapsed_s=wall-self.localization_hold_at)
        if any(r.startswith('scan_') for r in self.recovery_reasons):
            self.trace('scan_recovered',**(self.scan_info or {}))
        self.localization_hold_at=None; self.localization_good=0; self.localization_last_stamp=None
        self.recovery_reasons.clear(); self.recovery_latched=None
        self.previous=None; self.previous_stamp=None; self.localization_sample=None
        self.required_seq={k:v['seq'] for k,v in self.grid_meta.items()}
        self.last_attempt=now; self.no_choice_since=None
        self.report('waiting_snapshot')

    def motion_limit_reason(self,now,wall):
        if self.motion_test and self.travel>=TEST_TRAVEL_M: return 'test_distance_limit'
        if self.motion_test and wall-self.wall_started>=TEST_TIMEOUT_S: return 'test_time_limit'
        if now-self.started>self.timeout or wall-self.wall_started>max(120.,self.timeout*5): return 'timeout'
        return None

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

    def check_cancel_timeout(self,now):
        if now-self.cancel_at>6. and self.state!='cancel_unconfirmed':
            self.trace('cancel_unconfirmed',target=self.target); self.report('cancel_unconfirmed')
            if self.real_robot and self.finish_reason is None:
                self.begin_localization_hold('cancel_unconfirmed')
            elif self.exit_on_finish:
                self.finish_reason='cancel_unconfirmed'; self.finalize()

    def tick(self):
        if self.real_robot:
            wall=time.monotonic()
            if self.last_tick_wall is not None and wall-self.last_tick_wall>.6:
                self.trace('executor_gap',elapsed_s=wall-self.last_tick_wall)
            self.last_tick_wall=wall
            if self.guard is not None: self.check_graph()
            self.report(self.state)
        if not self.active:
            if self.real_robot and not self.exit_requested:
                if time.monotonic()-self.idle_at>120.:
                    self.report('idle_timeout'); self.exit_requested=True
            return
        now=self.now()
        if self.finish_reason:
            self.action_tick()
            if self.active: self.check_cancel_timeout(now)
            return
        if self.guard is not None and (issue:=self.guard.health(time.monotonic())):
            self.hardware_fault(issue)
        if self.localization_hold_at is not None:
            self.localization_recovery_tick(now); return
        if (limit:=self.motion_limit_reason(now,time.monotonic())):
            self.finish(limit); return
        try:
            tr=self.tf.lookup_transform('map','base_footprint',Time()); t=tr.transform
            if abs(now-Time.from_msg(tr.header.stamp).nanoseconds/1e9)>TF_MAX_AGE_S: raise TransformException('TF antigua')
            if not all(isfinite(v) for v in (t.translation.x,t.translation.y,yaw(t.rotation))): raise TransformException('TF no finita')
        except TransformException as e:
            if self.real_robot:
                self.begin_localization_hold(str(e)); return
            if self.recover_reason:
                self.action_tick()
                if self.active and self.recover_reason: self.check_cancel_timeout(now)
                return
            if self.goal_handle is not None or self.pending is not None: self.finish('localization_lost')
            else: self.report('waiting_tf')
            return
        xy=(t.translation.x,t.translation.y); heading=yaw(t.rotation); self.current_xy=xy
        try:
            mo=self.tf.lookup_transform('map','odom',Time()).transform
            self.map_odom=(mo.translation.x,mo.translation.y,yaw(mo.rotation))
        except TransformException: self.map_odom=None
        # Log large discrepancies on a one-second window. Do not infer absolute
        # error or reset SLAM: a legitimate loop closure can also shift map.
        if self.odom is not None:
            sample=self.localization_sample
            if sample is None or now-sample[0]>=1.:
                if sample is not None and now-sample[0]<=1.5:
                    dm,do=distance(xy,sample[1]),distance(self.odom,sample[2])
                    if dm-do>.15:
                        self.trace('localization_shift',map_displacement_m=dm,odom_displacement_m=do,interval_s=now-sample[0],position=xy,map_odom=self.map_odom)
                        self.get_logger().warning(f'Corrección de localización: map={dm:.2f} m, odom={do:.2f} m; no implica error absoluto')
                self.localization_sample=(now,xy,self.odom)
        # The worker copies this strategy; do not mutate it during that copy.
        if self.work is None:
            self.strategy.observe(xy)
            if self.strategy.tremaux is not None:
                self.strategy.tremaux.observe(xy,self.odom,now)
        # Independent termination: never send mission coordinates to goal-blind strategy.
        stamp=Time.from_msg(tr.header.stamp).nanoseconds/1e9
        previous=self.previous if self.previous is not None and self.previous_stamp is not None and 0<stamp-self.previous_stamp<.5 and distance(xy,self.previous)<.10 else None
        self.previous=xy; self.previous_stamp=stamp
        goal_distance=distance(xy,self.goal.xy)
        if self.min_goal_distance is None or goal_distance<self.min_goal_distance: self.min_goal_distance=goal_distance
        if self.trace_stream is not None and now-self.trace_pose_at>=1.:
            self.trace_pose_at=now; self.trace('pose',position=xy,heading=heading,tf_stamp_s=stamp,odom=self.odom,map_odom=self.map_odom,target=self.target,state=self.state,distance_odom_m=self.travel,goal_distance_m=goal_distance)
        if self.visual_graph is not None and now-self.draw_at>=1.:
            self.draw_at=now; self.draw(*self.visual_graph)
        if self.goal.reached(xy,previous):
            self.trace('goal_reached',position=xy,previous=previous,goal=self.goal.xy,distance_m=goal_distance,tolerance=self.goal.tolerance)
            self.finish('goal_reached_estimated'); return
        # Check arrival before a planner result can dispatch another motion, even during recovery.
        self.action_tick()
        if not self.active or self.finish_reason: return
        if self.recover_reason:
            self.check_cancel_timeout(now); return
        if self.pending is not None or self.goal_handle is not None:
            if now-self.costmap_time>4. or (self.guard is not None and now-self.grid_meta.get('map',{}).get('received_s',-float('inf'))>4.):
                if self.real_robot: self.begin_localization_hold('costmap_lost')
                else: self.finish('costmap_lost')
                return
            if self.recover_reason: return
            if self.phase=='plan':
                if now-self.sent_at>10.: self.retry_navigation('planner_timeout')
                return
            if self.odom is not None and self.progress_xy is not None and distance(self.odom,self.progress_xy)>=.08:
                self.progress_xy=self.odom; self.progress_at=now
            if now-self.sent_at>self.action_timeout: self.retry_navigation('action_timeout')
            elif now-self.progress_at>18.: self.retry_navigation('no_odom_progress')
            return
        if self.work is not None:
            self.collect_decision(xy,heading,now); return
        if not self.nav.server_is_ready() or not self.planner.server_is_ready() or self.map is None or self.costmap is None:
            self.report('waiting_nav2'); return
        if not self.coherent_maps(now):
            if now-self.wait_logged_at>3.:
                self.trace('waiting_snapshot',map_meta=self.grid_meta.get('map'),costmap_meta=self.grid_meta.get('costmap'),required_seq=self.required_seq); self.wait_logged_at=now
            self.report('waiting_snapshot'); return
        if now-self.last_attempt<1.2: return
        self.last_attempt=now
        snapshot=(self.map,self.costmap,deepcopy(self.grid_meta))
        self.work_snapshot=(snapshot,xy,heading,now)
        self.work_at=time.monotonic(); future=Future(); self.work=future
        args=(*snapshot,xy,heading,now,self.goal,self.strategy,self.retreat_candidates(xy),tuple(self.failed_routes),self.goal_block,self.retreat_needed,self.retreat_attempts)
        def run(job,compute,arguments):
            try: job.set_result(compute(*arguments))
            except Exception as e: job.set_exception(e)
        threading.Thread(target=run,args=(future,Mission.compute_decision,args),daemon=True,name='maze-planning').start()
        self.trace('planning_started',map_seq=snapshot[2]['map']['seq'],costmap_seq=snapshot[2]['costmap']['seq'])
        self.report('planning_graph')

    @staticmethod
    def compute_decision(mapping,costmap,metadata,xy,heading,now,goal,strategy,retreat_points,failed_routes,goal_block,retreat_needed,retreat_attempts):
        begin=time.monotonic(); strategy=deepcopy(strategy); planning_goal=goal.planning_goal
        g,start,goal_node=build_graph(mapping,costmap,xy,planning_goal,strategy.memory,retreat_points,goal.tolerance,observations=strategy.visits)
        strategy.memory.update(g,start,mapping,costmap,metadata['map']['seq'],now,strategy.visits)
        decision=None
        for n,d in g.nodes(data=True):
            d['excluded']=any(distance(d['xy'],f['target'])<.25 and distance(xy,f['at'])<.35 and not scene_changed(f['signature'],scene_signature(mapping,costmap,f['at'])) for f in failed_routes)
        if goal_node in g and goal_block is not None:
            context=goal_block
            if scene_changed(context['signature'],scene_signature(mapping,costmap,context['at'])) or distance(xy,context.get('position') or context['at'])>.55:
                goal_block=None
            else: g.nodes[goal_node]['excluded']=True
        if retreat_needed and start in g:
            lengths,paths=nx.single_source_dijkstra(g,start,weight='weight')
            choices=[n for n in lengths if g.nodes[n].get('retreat') and .20<=lengths[n]<=1.15]
            if choices:
                n=min(choices,key=lambda n:(abs(lengths[n]-.45),-g.nodes[n]['clearance'],n))
                decision=(n,paths[n],'retreat'); retreat_attempts+=1
            else: retreat_needed=False
        if decision is None:
            decision=strategy.choose(g,start,heading,planning_goal,goal_node,now)
        return (g,start,goal_node,decision,strategy,goal_block,retreat_needed,retreat_attempts,time.monotonic()-begin)

    def collect_decision(self,xy,heading,now):
        if not self.work.done():
            if time.monotonic()-self.work_at>10.:
                if self.real_robot: self.begin_localization_hold('graph_planning_timeout')
                else: self.finish('graph_planning_timeout')
            return
        future=self.work; self.work=None
        snapshot,origin,old_heading,_=self.work_snapshot; self.work_snapshot=None
        try: g,start,goal_node,decision,strategy,goal_block,retreat_needed,retreat_attempts,elapsed=future.result()
        except Exception as e:
            self.trace('planning_error',error=repr(e))
            if self.real_robot: self.begin_localization_hold('graph_planning_error')
            else: self.finish('graph_planning_error')
            return
        self.planning_s+=elapsed
        if (distance(origin,xy)>.08 or abs((heading-old_heading+pi)%(2*pi)-pi)>.15
                or not self.coherent_maps(now) or any(now-v['received_s']>4. for v in snapshot[2].values())):
            self.trace('planning_discarded',reason='stale_snapshot_or_pose',planning_wall_s=elapsed)
            self.report('waiting_snapshot'); return
        self.strategy=strategy; self.goal_block=goal_block; self.retreat_needed=retreat_needed; self.retreat_attempts=retreat_attempts
        self.trace_graph(g,start,goal_node,decision,origin,old_heading,elapsed,snapshot)
        self.visual_graph=(g,start); self.draw(g,start)
        if decision is None:
            if self.no_choice_since is None: self.no_choice_since=now
            pending=bool(self.strategy.memory.pending_positions())
            if now-self.no_choice_since>(50. if pending else 12.): self.finish('blocked_pending_alternatives' if pending else 'no_reachable_alternatives')
            else: self.report('waiting_pending_alternatives' if pending else 'waiting_alternatives')
            return
        self.no_choice_since=None; node,route,reason=decision
        # Nav2 may choose a different feasible path to the selected observation pose.
        self.target=self.goal.xy if reason=='goal_known' and node==snapshot[1].cell(self.goal.xy) else g.nodes[node]['xy']; self.target_id=g.nodes[node].get('stable_id'); self.target_reason=reason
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
            self.trace('plan_send_error',error=str(e))
            if self.real_robot: self.uncertain_action('plan_send_unknown')
            else: self.reject_plan('planner_rejected')
            return
        self.draw(g,start); self.report('validating_route')


def main():
    # Keep the ROS context valid during Ctrl+C/SIGTERM so we can send zero and
    # request cancellation. Launch owns and terminates the rest of the stack.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    old_term=signal.getsignal(signal.SIGTERM)
    def interrupted(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    node=None
    try:
        node=Mission()
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node,timeout_sec=.1)
    except (KeyboardInterrupt,ExternalShutdownException):
        if node is not None and rclpy.ok() and node.active:
            try:
                node.finish('stopped')
                until=time.monotonic()+2.
                while node.active and time.monotonic()<until and rclpy.ok():
                    rclpy.spin_once(node,timeout_sec=.05)
            except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        try:
            if node is not None:
                if node.guard is not None and rclpy.ok():
                    # A bounded best-effort stop before destroying the publisher.
                    for _ in range(4): node.zero_velocity(); time.sleep(.05)
                node.trace('shutdown',state=node.state,active=node.active,target=node.target)
                if node.active:
                    status='cancel_unconfirmed' if node.pending is not None or node.goal_handle is not None else 'interrupted'
                    node.save_metrics(status)
                node.graph_stop.set()
                if node.graph_thread is not None: node.graph_thread.join(timeout=1.)
                node.close_trace(); node.destroy_node()
        finally:
            signal.signal(signal.SIGTERM,old_term)
            if rclpy.ok(): rclpy.shutdown()
