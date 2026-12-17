"""Simulation-only observer. Ground truth never enters planning or mission termination.

Contacts are counted at onset of wall contact (not per message). The CSV is
independent of mission metrics and contains the physical evaluation.
"""
import csv
import json
from pathlib import Path
from math import hypot,atan2,sin,cos,sqrt,isfinite
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from gazebo_msgs.msg import ModelStates,ContactsState
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.time import Time
from std_msgs.msg import String
from maze_explorer.world import MazeWorld
from maze_explorer.goal import goal_reached
from maze_explorer.evaluation import reference_coverage,world_to_initial

def yaw(q): return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Evaluator(Node):
    def __init__(self):
        super().__init__('maze_evaluator')
        for k,v in {'goal_world_x':float('nan'),'goal_world_y':float('nan'),'goal_tolerance':.15,'evaluation_file':'results/evaluation_v060.csv','contact_sensors':False,'scenario_file':''}.items(): self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.goal=p('goal_world_x'),p('goal_world_y'); self.radius=p('goal_tolerance')
        if not all(isfinite(v) for v in (*self.goal,self.radius)) or self.radius<=0: raise ValueError('Meta de evaluación inválida')
        self.file=p('evaluation_file'); self.contacts_enabled=p('contact_sensors'); self.world=MazeWorld.load(p('scenario_file')) if p('scenario_file') else None
        self.active=False; self.success=False; self.min_distance=None; self.position=None; self.previous=None; self.previous_time=None; self.distance=0.; self.contacts=0; self.touching={}; self.seen_contacts=False; self.started=0.; self.samples=0; self.error_n=0; self.error_xy=0.; self.error_yaw=0.; self.grid=None; self.strategy=''
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.create_subscription(ModelStates,'/maze_sim/model_states',self.on_states,qos_profile_sensor_data)
        self.create_subscription(String,'/maze/mission_status',self.on_status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid,'/map',self.on_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.contacts_enabled:
            self.create_subscription(ContactsState,'/maze_sim/contacts',self.on_contacts,qos_profile_sensor_data)
    def on_map(self,msg):
        if msg.header.frame_id=='map' and msg.info.resolution>0 and msg.info.width*msg.info.height==len(msg.data): self.grid=msg
    def now(self): return self.get_clock().now().nanoseconds/1e9
    def on_states(self,msg):
        if 'burger' not in msg.name: return
        i=msg.name.index('burger'); p=msg.pose[i].position; self.position=(p.x,p.y)
        if not self.active: return
        self.samples+=1
        if self.world is not None:
            try:
                tr=self.tf.lookup_transform('map','base_footprint',Time())
                age=self.now()-(tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9)
                if -.25<=age<=.25:
                    x,y=world_to_initial(self.world,p.x,p.y); t=tr.transform
                    dx,dy=t.translation.x-x,t.translation.y-y
                    angle=yaw(t.rotation)-(yaw(msg.pose[i].orientation)-self.world.start[2])
                    if all(isfinite(v) for v in (dx,dy,angle)):
                        self.error_n+=1; self.error_xy+=dx*dx+dy*dy; self.error_yaw+=atan2(sin(angle),cos(angle))**2
            except TransformException: pass
        now=self.now(); previous=None
        if self.previous is not None:
            step=hypot(p.x-self.previous[0],p.y-self.previous[1]); self.distance+=step
            if self.previous_time is not None and 0<=now-self.previous_time<=.35 and step<=.10:
                previous=self.previous
        dist=hypot(p.x-self.goal[0],p.y-self.goal[1])
        if self.min_distance is None or dist<self.min_distance: self.min_distance=dist
        if not self.success and goal_reached(self.goal,self.radius,self.position,previous):
            self.success=True; self.get_logger().info(f'Meta física alcanzada: t={now:.3f}s, distancia={dist:.3f}m')
        self.previous=self.position; self.previous_time=now
    def on_contacts(self,msg):
        # Multiple link sensors may publish to the same topic. Track last contact time per pair.
        self.seen_contacts=True
        if not self.active: return
        now=self.now()
        self.touching={pair:t for pair,t in self.touching.items() if now-t<.35}
        for contact in msg.states:
            pair=tuple(sorted((contact.collision1_name,contact.collision2_name)))
            if not any('maze_walls' in name for name in pair): continue
            if pair not in self.touching: self.contacts+=1
            self.touching[pair]=now
    def on_status(self,msg):
        try: state=json.loads(msg.data)
        except ValueError: return
        if state.get('active') and not self.active:
            self.active=True; self.success=False; self.min_distance=None; self.previous=None; self.previous_time=None; self.distance=0.; self.contacts=0; self.touching={}; self.started=self.now(); self.samples=0; self.error_n=0; self.error_xy=0.; self.error_yaw=0.; self.strategy=state.get('strategy','')
        elif not state.get('active') and self.active:
            self.active=False
            self.save(state.get('state','unknown'),state.get('strategy',''))
    def save(self,status,strategy):
        self.get_logger().info(f'Evaluación física: éxito={self.success}, distancia mínima muestreada={self.min_distance} m')
        coverage=free_coverage=None
        if self.world is not None and self.grid is not None:
            info=self.grid.info; o=info.origin
            coverage,free_coverage=reference_coverage(self.world,self.grid.data,info.width,info.height,info.resolution,(o.position.x,o.position.y,yaw(o.orientation)))
        row={'strategy':strategy or self.strategy,'status':status,'goal_world_x':self.goal[0],'goal_world_y':self.goal[1],'goal_tolerance_m':self.radius,'success_ground_truth':int(self.success) if self.samples else '',
             'ground_truth_samples':self.samples,'reference_free_observed_pct':coverage,'reference_free_classified_pct':free_coverage,
             'localization_samples':self.error_n,'position_rmse_m':sqrt(self.error_xy/self.error_n) if self.error_n else '',
             'heading_rmse_rad':sqrt(self.error_yaw/self.error_n) if self.error_n else '',
             'elapsed_s':max(0.,self.now()-self.started),'distance_ground_truth_m':self.distance if self.samples else '',
             'wall_contact_events':self.contacts if self.contacts_enabled and self.seen_contacts else ''}
        path=Path(self.file).expanduser()
        try:
            path.parent.mkdir(parents=True,exist_ok=True); new=not path.exists() or not path.stat().st_size
            if not new:
                with path.open(newline='') as f:
                    if next(csv.reader(f),[])!=list(row): raise ValueError('Cabecera de evaluación incompatible')
            with path.open('a',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(row))
                if new: writer.writeheader()
                writer.writerow(row)
        except (OSError,ValueError) as e: self.get_logger().error(str(e))


def main(args=None):
    rclpy.init(args=args); node=Evaluator()
    try: rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if node.active: node.save('interrupted','')
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
