"""ROS integration: observe -> build graph -> select -> execute safe metric segments."""
import json
import math
import time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from tf2_ros import Buffer,TransformListener,TransformException
from geometry_msgs.msg import Twist,Point,PoseStamped
from nav_msgs.msg import OccupancyGrid,Odometry,Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker,MarkerArray
from maze_explorer.perception.occupancy import ObservedMap
from maze_explorer.perception.laser import scan_points,motion_safe
from maze_explorer.planning.graph import GraphBuilder,distance
from maze_explorer.planning.explorer import ExplorationPlanner
from maze_explorer.control.motion import StepController,angle_difference
from maze_explorer.metrics import MissionMetrics,save_csv
from maze_explorer.mission_goal import MissionGoal


def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def stamp(s): return s.sec+s.nanosec*1e-9


class Mission(Node):
    def __init__(self):
        super().__init__('maze_mission')
        defaults={'strategy':'','goal_x':float('nan'),'goal_y':float('nan'),'goal_tolerance':.15,
                  'radius':.12,'margin':.025,'max_linear':.12,'max_angular':.65,'seed':42,
                  'mission_file':'results/mission_v050.csv','autostart':False,
                  'map_timeout':12.,'mission_timeout':600.}
        for name,value in defaults.items(): self.declare_parameter(name,value)
        p=lambda k:self.get_parameter(k).value
        self.mission_goal=MissionGoal(p('strategy'),(p('goal_x'),p('goal_y')),p('goal_tolerance'))
        self.planner=ExplorationPlanner(self.mission_goal.mode,self.mission_goal.strategy,p('seed'))
        self.planning_goal=self.mission_goal.planning_goal
        self.previous_goal_sample=None
        self.radius=p('radius'); self.margin=p('margin')
        if not math.isfinite(self.radius) or not math.isfinite(self.margin) or self.radius<.12 or self.margin<0: raise ValueError('Radio/margen inválidos')
        if not 0<p('max_linear')<=.18 or not 0<p('max_angular')<=1.: raise ValueError('Velocidad fuera del límite experimental')
        self.controller=StepController(p('max_linear'),p('max_angular'),.30,1.5)
        self.builder=GraphBuilder(); self.map=None; self.scan=None; self.odom=None; self.map_received=0.; self.scan_received=0.; self.odom_received=0.
        self.map_msg=None; self.map_dirty=False; self.map_revision=0; self.planned_revision=0; self.plan_pose=None; self.active=False; self.auto_pending=p('autostart'); self.status='idle'; self.metrics=None
        self.queue=deque(); self.decision=None; self.waypoint=None; self.last_odom=None; self.last_tick=time.monotonic(); self.last_plan=0.; self.last_tf=None
        self.started=0.; self.segment_started=0.; self.wait_started=None; self.inspect_until=0.; self.inspect_heading=None; self.inspect_start=None; self.unsafe_since=None
        self.missing_since=None; self.last_ros=None
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd=self.create_publisher(Twist,'/maze/cmd_vel_raw',1)
        self.status_pub=self.create_publisher(String,'/maze/mission_status',qos)
        self.path_pub=self.create_publisher(Path,'/maze/planned_path',qos)
        self.graph_pub=self.create_publisher(MarkerArray,'/maze/decision_graph',qos)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_service(Trigger,'/maze/start',self.start)
        self.create_service(Trigger,'/maze/stop',self.stop)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.10,self.tick,clock=self.steady)
        self.set_status('idle')

    def now(self): return self.get_clock().now().nanoseconds/1e9
    def on_map(self,msg):
        if msg.header.frame_id!='map': return
        i=msg.info
        if not i.width or not i.height or i.width*i.height!=len(msg.data): return
        self.map_msg=msg; self.map_dirty=True; self.map_received=time.monotonic()
    def on_scan(self,msg): self.scan=msg; self.scan_received=time.monotonic()
    def on_odom(self,msg):
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_footprint': return
        p=msg.pose.pose.position
        if not all(math.isfinite(v) for v in (p.x,p.y)): return
        self.odom=msg; self.odom_received=time.monotonic()
        current=(p.x,p.y,stamp(msg.header.stamp))
        if self.active and self.metrics is not None and self.last_odom and current[2]>self.last_odom[2]:
            self.metrics.distance_m+=distance(current,self.last_odom)
        self.last_odom=current
    def set_status(self,status):
        self.status=status
        m=String(); m.data=json.dumps({'state':status,'active':self.active,'strategy':self.planner.strategy})
        self.status_pub.publish(m)
    def publish(self,v=0.,w=0.):
        m=Twist(); m.linear.x=float(v); m.angular.z=float(w); self.cmd.publish(m)
    def clear_route(self):
        self.controller.cancel(); self.queue.clear(); self.waypoint=None; self.decision=None; self.inspect_heading=None; self.inspect_until=0.
        m=Path(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg(); self.path_pub.publish(m)
    def start(self,req,res):
        if self.active: res.message='Misión activa'; return res
        self.begin(); res.success=True; res.message='Misión solicitada; esperando sensores y mapa seguros'; return res
    def begin(self):
        self.active=True; self.auto_pending=False; self.planner.reset(); self.builder.reset(); self.clear_route(); self.last_tf=None; self.last_odom=None; self.visited_graph=set()
        self.previous_goal_sample=None
        self.started=self.now(); self.unsafe_since=None; self.last_plan=0.; self.wait_started=None; self.last_ros=None; self.missing_since=None
        self.metrics=MissionMetrics(goal_x=self.mission_goal.xy[0],goal_y=self.mission_goal.xy[1],goal_tolerance_m=self.mission_goal.tolerance,environment='gazebo' if self.get_parameter('use_sim_time').value else 'robot_real',mode=self.planner.mode,strategy=self.planner.strategy,distance_m=0.,expanded_nodes=0,replans=0,blocked_goals=0,visited_nodes=0,graph_nodes=0,graph_edges=0,safety_stops=0)
        self.set_status('waiting_sensors')
    def stop(self,req,res):
        self.auto_pending=False
        if self.active: self.finish('stopped')
        else: self.publish()
        res.success=True; res.message='Robot detenido'; return res
    def finish(self,status):
        self.active=False; self.auto_pending=False; self.publish(); self.clear_route(); self.set_status(status)
        if self.metrics is not None:
            m=self.metrics; self.metrics=None; m.status=status; m.elapsed_s=max(0.,self.now()-self.started)
            if self.map_msg is not None: m.update_map(self.map_msg.data,self.map_msg.info.resolution)
            try: save_csv(m,self.get_parameter('mission_file').value)
            except (OSError,ValueError) as exc: self.get_logger().error(f'CSV: {exc}')
    def update_map(self):
        if self.map_dirty:
            m=self.map_msg; i=m.info; o=i.origin
            new=ObservedMap(m.data,i.width,i.height,i.resolution,(o.position.x,o.position.y,yaw(o.orientation)),self.radius,self.margin)
            import numpy as np
            if self.map is None or self.map.origin!=new.origin or self.map.res!=new.res or not np.array_equal(self.map.raw,new.raw): self.map_revision+=1
            self.map=new; self.map_dirty=False
    def sensors(self):
        wall=time.monotonic(); now=self.now()
        if not self.scan or not self.odom or not self.map_msg or now<=0 or wall-self.scan_received>1.0 or wall-self.odom_received>1.0 or wall-self.map_received>self.get_parameter('map_timeout').value:
            raise ValueError('Sensores/mapa ausentes o antiguos')
        if not 0<=now-stamp(self.scan.header.stamp)<1.0 or not 0<=now-stamp(self.odom.header.stamp)<1.0: raise ValueError('Sellos de sensores antiguos')
        t=self.tf.lookup_transform('map','base_footprint',Time()); tr=t.transform
        if not -.25<=now-stamp(t.header.stamp)<1.0: raise ValueError('TF antigua')
        correction=self.tf.lookup_transform('map','odom',Time()).transform
        scan_tf=self.tf.lookup_transform('base_footprint',self.scan.header.frame_id,Time()).transform
        p=(tr.translation.x,tr.translation.y); theta=yaw(tr.rotation)
        c=(correction.translation.x,correction.translation.y,yaw(correction.rotation))
        if not all(math.isfinite(v) for v in (*p,theta,*c)): raise ValueError('TF inválida')
        pts=scan_points(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,self.scan.range_min,self.scan.range_max,(scan_tf.translation.x,scan_tf.translation.y,yaw(scan_tf.rotation)))
        return p,theta,c,pts
    def visualize(self,g,path):
        stamp_=self.get_clock().now().to_msg(); arr=MarkerArray(); delete=Marker(); delete.header.frame_id='map'; delete.header.stamp=stamp_; delete.action=Marker.DELETEALL; arr.markers.append(delete)
        def marker(id,type_,ns):
            m=Marker(); m.header.frame_id='map'; m.header.stamp=stamp_; m.id=id; m.ns=ns; m.type=type_; m.action=Marker.ADD; m.pose.orientation.w=1.; return m
        lines=marker(0,Marker.LINE_LIST,'edges'); lines.scale.x=.018; lines.color.r=.15; lines.color.g=.65; lines.color.b=1.; lines.color.a=1.
        def point_(p): return Point(x=float(p[0]),y=float(p[1]),z=.06)
        for e in g.edges:
            for a,b in zip(e.path,e.path[1:]): lines.points.extend((point_(a),point_(b)))
        arr.markers.append(lines)
        for v in g.vertices.values():
            m=marker(v.id,Marker.SPHERE,'nodes'); m.pose.position=point_(v.xy); m.scale.x=m.scale.y=m.scale.z=.08
            m.color.r=1. if v.pending else .1; m.color.g=.65 if v.pending else .8; m.color.b=.05 if v.pending else .8; m.color.a=1.; arr.markers.append(m)
        self.graph_pub.publish(arr)
        msg=Path(); msg.header.frame_id='map'; msg.header.stamp=stamp_
        for p in path:
            pose=PoseStamped(); pose.header=msg.header; pose.pose.position=point_(p); pose.pose.orientation.w=1.; msg.poses.append(pose)
        self.path_pub.publish(msg)
    def route_segments(self,p,path):
        # Compress safe metric segments up to 0.30 m. Never cut across occupied/unknown.
        out=[]; i=0; a=p
        while i<len(path):
            if distance(a,path[i])<.015: i+=1; continue
            j=i
            if not self.map.segment_safe(a,path[j]): return []
            while j+1<len(path) and distance(a,path[j+1])<=.30 and self.map.segment_safe(a,path[j+1]): j+=1
            a=path[j]; out.append(a); i=j+1
        return out
    def block(self,p,now):
        self.publish(); self.metrics.blocked_goals+=1; self.metrics.safety_stops+=1
        if self.decision and self.decision.target: self.planner.target_failed(self.decision.target,now)
        self.clear_route(); self.last_plan=now; self.set_status('blocked_replanning')
    def inspect(self,p,theta,now,boundary):
        # Orient towards the pending unknown boundary; stop to let SLAM update.
        self.inspect_heading=math.atan2(boundary[1]-p[1],boundary[0]-p[0]) if boundary and distance(p,boundary)>.05 else theta+math.pi/2
        self.inspect_start=now; self.inspect_until=0.
    def tick(self):
        wall=time.monotonic(); dt=min(.2,max(.001,wall-self.last_tick)); self.last_tick=wall; now=self.now()
        if self.auto_pending and not self.active: self.begin()
        if not self.active: return
        try:
            if self.last_ros is not None and now<self.last_ros: self.finish('clock_reset'); return
            if self.last_ros is not None and now==self.last_ros:
                self.publish(); return
            if self.last_ros is not None: dt=min(.20,max(.001,now-self.last_ros))
            self.last_ros=now
            if now-self.started>self.get_parameter('mission_timeout').value: self.finish('timeout'); return
            self.update_map(); p,theta,c,points=self.sensors()
        except (ValueError,TransformException,AttributeError) as exc:
            self.publish(); self.clear_route(); self.previous_goal_sample=None; self.set_status('waiting_sensors')
            if self.missing_since is None: self.missing_since=wall
            if wall-self.missing_since>30: self.finish('sensor_timeout')
            return
        self.missing_since=None
        # Loop closure can change map geometry. Cancel active route and discard stale metric memory.
        if self.last_tf is not None and (distance(c,self.last_tf)>.15 or abs(angle_difference(c[2],self.last_tf[2]))>.20):
            self.publish(); self.clear_route(); self.builder.reset(); self.planner.reset(); self.wait_started=None; self.set_status('map_correction')
            self.last_tf=c; self.previous_goal_sample=None
        elif self.last_tf is None:
            self.last_tf=c
        self.planner.observe(p)
        # Same termination test for both strategy families. Do not interpret TF
        # jumps, stale samples or SLAM corrections as traversed physical segments.
        previous=None
        if self.previous_goal_sample is not None:
            old_p,old_c,old_time=self.previous_goal_sample
            if (0<now-old_time<=.35 and distance(p,old_p)<=.10
                    and distance(c,old_c)<=.015 and abs(angle_difference(c[2],old_c[2]))<=.02):
                previous=old_p
        self.previous_goal_sample=(p,c,now)
        if self.mission_goal.reached(p,previous):
            self.finish('goal_reached_estimated'); return
        if not self.map.valid(self.map.cell(p)):
            self.clear_route(); self.set_status('pose_not_safe_scan')
            if self.unsafe_since is None: self.unsafe_since=now
            if now-self.unsafe_since>22.: self.finish('pose_not_safe'); return
            # Only rotate when the full circular footprint is clear in a fresh scan.
            # Never translate from an unverified pose.
            self.publish(0.,.30) if motion_safe(points,0.,.30,self.radius,self.margin) else self.publish()
            return
        self.unsafe_since=None
        if self.inspect_heading is not None:
            error=angle_difference(self.inspect_heading,theta)
            if abs(error)<.10 or now-self.inspect_start>8.:
                self.publish()
                if not self.inspect_until: self.inspect_until=now+1.5
                if now>=self.inspect_until:
                    self.inspect_heading=None; self.inspect_until=0.; self.decision=None
                return
            w=max(-.35,min(.35,error*1.5))
            if not motion_safe(points,0.,w,self.radius,self.margin): self.block(p,now); return
            self.publish(0.,w); return
        if self.waypoint is not None:
            if not self.map.segment_safe(p,self.waypoint) or now-self.segment_started>18.: self.block(p,now); return
            cmd=self.controller.update(*p,theta,dt)
            if cmd.arrived:
                self.publish(); self.waypoint=None
            elif not motion_safe(points,cmd.linear,cmd.angular,self.radius,self.margin): self.block(p,now); return
            else: self.publish(cmd.linear,cmd.angular); return
        if self.queue and self.plan_pose is not None and self.map_revision!=self.planned_revision and distance(p,self.plan_pose)>.9:
            self.clear_route(); self.last_plan=0.
        if self.queue:
            self.waypoint=self.queue.popleft(); self.segment_started=now; self.controller.begin(*self.waypoint); return
        if self.decision is not None:
            d=self.decision; self.decision=None
            if d.boundary:
                self.planner.attempted(d.target,d.boundary); self.inspect(p,theta,now,d.boundary); return
        if now-self.last_plan<.7: self.publish(); return
        self.last_plan=now
        self.plan_pose=p; self.planned_revision=self.map_revision
        try:
            g=self.builder.build(self.map,p,self.planning_goal)
            self.planner.observe_revision(self.map_revision)
            d=self.planner.plan(g,p,theta,self.planning_goal,now)
        except (ValueError,RuntimeError,KeyError) as exc:
            self.get_logger().error(f'Planificación: {exc}'); self.finish('planning_error'); return
        self.visited_graph.update(v.id for v in g.vertices.values() if v.kind!='robot' and any(distance(v.xy,q)<.12 for q in self.planner.visits))
        self.metrics.visited_nodes=len(self.visited_graph)
        self.metrics.expanded_nodes+=d.expanded; self.metrics.replans+=1; self.metrics.graph_nodes=len(g.vertices); self.metrics.graph_edges=len(g.edges)
        self.visualize(g,d.path)
        if d.target is None:
            self.publish(); self.set_status(d.reason)
            if self.wait_started is None: self.wait_started=now
            if now-self.wait_started>18.: self.finish('exploration_exhausted' if d.reason=='no_reachable_frontiers' else d.reason)
            return
        self.wait_started=None; self.decision=d; route=self.route_segments(p,d.path)
        if not route and distance(p,d.target)>.045: self.block(p,now); return
        self.queue.extend(route); self.set_status('executing_'+d.reason)


def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=Mission(); rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if node is not None:
            if rclpy.ok():
                if node.active: node.finish('interrupted')
                node.publish()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
